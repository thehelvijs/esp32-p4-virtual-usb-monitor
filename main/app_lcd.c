/*
 * SPDX-FileCopyrightText: 2026 Helvijs Adams
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Raspberry Pi 7" Touch Display v1.1 driver: MIPI-DSI -> TC358762 DSI-to-DPI bridge,
 * plus the ATtiny88 power/backlight controller that shares the touch controller's I2C bus.
 *
 * Register addresses, init sequence and panel timing are cross-referenced against the
 * Linux kernel (GPL-2.0, raspberrypi/linux, rpi-6.6.y):
 *   drivers/gpu/drm/bridge/tc358762.c
 *   drivers/gpu/drm/panel/panel-raspberrypi-touchscreen.c
 *   drivers/regulator/rpi-panel-attiny-regulator.c
 */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_ldo_regulator.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_lcd_types.h"
#include "hal/mipi_dsi_hal.h"
#include "hal/mipi_dsi_ll.h"
#include "hal/mipi_dsi_types.h"
#include "driver/i2c_master.h"
#include "driver/jpeg_decode.h"
#include "app_lcd.h"
#include "sdkconfig.h"

static const char *TAG = "app_lcd";

/* ---- ATtiny88 power/backlight controller (I2C, shared bus with FT5406 touch) ---- */
#define ATTINY88_I2C_ADDR       0x45
#define ATTINY88_I2C_HZ         400000

#define REG_ID                  0x80
#define REG_PORTA               0x81
#define REG_PORTB               0x82
#define REG_PORTC               0x83
#define REG_PWM                 0x86
#define REG_ADDR_L              0x8c
#define REG_ADDR_H              0x8d
#define REG_WRITE_DATA_H        0x90
#define REG_WRITE_DATA_L        0x91

#define PA_LCD_LR               (1 << 2)
#define PB_LCD_MAIN             (1 << 7)
#define PC_LED_EN               (1 << 0)
#define PC_RST_TP_N             (1 << 1)
#define PC_RST_LCD_N            (1 << 2)
#define PC_RST_BRIDGE_N         (1 << 3)

/* ---- TC358762 DSI-to-DPI bridge registers (DSI Generic Long Write, VC 0) ---- */
#define TC_DSI_LANEENABLE       0x0210
#define TC_PPI_D0S_CLRSIPOCOUNT 0x0164
#define TC_PPI_D1S_CLRSIPOCOUNT 0x0168
#define TC_PPI_D0S_ATMR         0x0144
#define TC_PPI_D1S_ATMR         0x0148
#define TC_PPI_LPTXTIMECNT      0x0114
#define TC_SPICMR               0x0450
#define TC_LCDCTRL              0x0420
#define TC_SYSCTRL              0x0464
#define TC_LCD_HS_HBP           0x0424
#define TC_LCD_HDISP_HFP        0x0428
#define TC_LCD_VS_VBP           0x042c
#define TC_LCD_VDISP_VFP        0x0430
#define TC_PPI_STARTPPI         0x0104
#define TC_DSI_STARTDSI         0x0204

#define TC_LANEENABLE_CLEN      (1 << 0)
#define TC_LANEENABLE_L0EN      (1 << 1)
#define TC_LCDCTRL_VSDELAY(v)   (((v) & 0xfff) << 20)
#define TC_LCDCTRL_RGB888       (1 << 8)
#define TC_LCDCTRL_UNK6         (1 << 6)
#define TC_LCDCTRL_VTGEN        (1 << 4)

/*
 * Panel timing. panel-raspberrypi-touchscreen.c's literal mode line (HFP=1, HSW=2,
 * HBP=46, VFP=7, VSW=2, VBP=21) rolled vertically on real hardware here -- with
 * TC358762's VTGEN=1 the bridge free-runs its own DPI output clock from these same
 * porch registers, decoupled from the DSI input rate, so the two sides only need to
 * agree on average line/frame time, not exact porches. The wider porches below give
 * the bridge's input FIFO enough slack to absorb the mismatch between ESP32-P4's
 * achievable DPI clock divider and the bridge's free-running rate; confirmed stable
 * (no roll) on this exact P4 + TC358762 pairing.
 */
#define RPI_H_ACTIVE            800
#define RPI_HFP                 210
#define RPI_HSW                 2
#define RPI_HBP                 46
#define RPI_V_ACTIVE            480
#define RPI_VFP                 22
#define RPI_VSW                 20
#define RPI_VBP                 4
#define RPI_DOT_CLOCK_MHZ       25.98f

#define RPI_DSI_LANE_NUM        1
#define RPI_DSI_LANE_BITRATE_MBPS 600

static i2c_master_bus_handle_t s_i2c_bus = NULL;
static i2c_master_dev_handle_t s_attiny_dev = NULL;
static esp_lcd_dsi_bus_handle_t s_dsi_bus = NULL;
static esp_lcd_panel_handle_t s_panel = NULL;
static jpeg_decoder_handle_t s_jpgd = NULL;
static void *s_fb[EXAMPLE_LCD_BUF_NUM];
static uint8_t s_fb_index = 0;
static bool s_blanked = false;

static jpeg_decode_cfg_t s_decode_cfg = {
    .output_format = JPEG_DECODE_OUT_FORMAT_RGB888,
    .rgb_order = JPEG_DEC_RGB_ELEMENT_ORDER_BGR,
};

/*
 * esp_lcd_new_dsi_bus() only returns an opaque handle, and the public DBI/DCS panel IO
 * (esp_lcd_panel_io_dbi.c) can only send DCS packets -- TC358762 ignores those and only
 * accepts Generic Long Write (it forwards DCS packets downstream instead of consuming
 * them). Reaching mipi_dsi_hal_host_gen_write_long_packet() needs the bus's real layout.
 * Mirrors esp-idf-v6.0.2/components/esp_lcd/dsi/mipi_dsi_priv.h's esp_lcd_dsi_bus_t for
 * its leading fields (trailing pm_lock field omitted -- doesn't affect earlier offsets).
 * ponytail: private-struct peek, pinned to esp-idf-v6.0.2; re-check mipi_dsi_priv.h if
 * the IDF version ever changes.
 */
typedef struct {
    int bus_id;
    mipi_dsi_hal_context_t hal;
} dsi_bus_peek_t;

static void tc358762_write(uint16_t reg, uint32_t val)
{
    dsi_bus_peek_t *bus = (dsi_bus_peek_t *)s_dsi_bus;
    uint8_t payload[6] = {
        reg & 0xFF, (reg >> 8) & 0xFF,
        val & 0xFF, (val >> 8) & 0xFF, (val >> 16) & 0xFF, (val >> 24) & 0xFF,
    };
    mipi_dsi_hal_host_gen_write_long_packet(&bus->hal, 0, MIPI_DSI_DT_GENERIC_LONG_WRITE, payload, sizeof(payload));
}

static esp_err_t attiny_write(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_attiny_dev, buf, sizeof(buf), 50);
}

static esp_err_t attiny_read(uint8_t reg, uint8_t *val)
{
    return i2c_master_transmit_receive(s_attiny_dev, &reg, 1, val, 1, 50);
}

static esp_err_t i2c_bus_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = -1,
        .sda_io_num = CONFIG_APP_LCD_I2C_SDA_GPIO,
        .scl_io_num = CONFIG_APP_LCD_I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_cfg, &s_i2c_bus), TAG, "I2C bus init failed");

    i2c_device_config_t attiny_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = ATTINY88_I2C_ADDR,
        .scl_speed_hz = ATTINY88_I2C_HZ,
    };
    return i2c_master_bus_add_device(s_i2c_bus, &attiny_cfg, &s_attiny_dev);
}

i2c_master_bus_handle_t app_lcd_get_i2c_bus(void)
{
    return s_i2c_bus;
}

/* attiny_lcd_power_enable() from rpi-panel-attiny-regulator.c */
static esp_err_t attiny_power_on(void)
{
    uint8_t fw_id = 0;
    if (attiny_read(REG_ID, &fw_id) == ESP_OK) {
        ESP_LOGI(TAG, "ATtiny88 firmware ID: 0x%02x (0xde=v1, 0xc3=v2)", fw_id);
    } else {
        ESP_LOGW(TAG, "ATtiny88 ID read failed -- check I2C wiring on GPIO%d/%d",
                 CONFIG_APP_LCD_I2C_SDA_GPIO, CONFIG_APP_LCD_I2C_SCL_GPIO);
    }

    ESP_RETURN_ON_ERROR(attiny_write(REG_PORTC, 0), TAG, "assert resets");
    vTaskDelay(pdMS_TO_TICKS(10));
    ESP_RETURN_ON_ERROR(attiny_write(REG_PORTA, PA_LCD_LR), TAG, "scan direction");
    vTaskDelay(pdMS_TO_TICKS(10));
    ESP_RETURN_ON_ERROR(attiny_write(REG_PORTB, PB_LCD_MAIN), TAG, "main regulator on");
    vTaskDelay(pdMS_TO_TICKS(10));
    ESP_RETURN_ON_ERROR(attiny_write(REG_PORTC, PC_LED_EN), TAG, "backlight LED on");
    vTaskDelay(pdMS_TO_TICKS(80));
    return ESP_OK;
}

/* attiny_gpio_set(RST_BRIDGE_N, 1): release bridge+LCD reset, then proxy-write the
 * TC358762's SYSPMCTRL register (0x047c) = 0 through the ATtiny's indirect interface. */
static esp_err_t attiny_release_bridge_reset(void)
{
    ESP_RETURN_ON_ERROR(attiny_write(REG_PORTC, PC_LED_EN | PC_RST_LCD_N | PC_RST_BRIDGE_N), TAG, "release bridge/lcd reset");
    vTaskDelay(pdMS_TO_TICKS(8));
    ESP_RETURN_ON_ERROR(attiny_write(REG_ADDR_H, 0x04), TAG, "addr_h");
    vTaskDelay(pdMS_TO_TICKS(8));
    ESP_RETURN_ON_ERROR(attiny_write(REG_ADDR_L, 0x7c), TAG, "addr_l");
    vTaskDelay(pdMS_TO_TICKS(8));
    ESP_RETURN_ON_ERROR(attiny_write(REG_WRITE_DATA_H, 0x00), TAG, "write_data_h");
    vTaskDelay(pdMS_TO_TICKS(8));
    ESP_RETURN_ON_ERROR(attiny_write(REG_WRITE_DATA_L, 0x00), TAG, "write_data_l");
    vTaskDelay(pdMS_TO_TICKS(100));
    return ESP_OK;
}

static esp_err_t attiny_release_touch_reset(void)
{
    esp_err_t ret = attiny_write(REG_PORTC, PC_LED_EN | PC_RST_TP_N | PC_RST_LCD_N | PC_RST_BRIDGE_N);
    vTaskDelay(pdMS_TO_TICKS(10));
    return ret;
}

/* tc358762_init() from tc358762.c -- register values verbatim from the kernel driver */
static void tc358762_bridge_init(void)
{
    tc358762_write(TC_DSI_LANEENABLE, TC_LANEENABLE_L0EN | TC_LANEENABLE_CLEN);
    tc358762_write(TC_PPI_D0S_CLRSIPOCOUNT, 5);
    tc358762_write(TC_PPI_D1S_CLRSIPOCOUNT, 5);
    tc358762_write(TC_PPI_D0S_ATMR, 0);
    tc358762_write(TC_PPI_D1S_ATMR, 0);
    tc358762_write(TC_PPI_LPTXTIMECNT, 3);
    tc358762_write(TC_SPICMR, 0);
    tc358762_write(TC_LCDCTRL, TC_LCDCTRL_VSDELAY(1) | TC_LCDCTRL_RGB888 | TC_LCDCTRL_UNK6 | TC_LCDCTRL_VTGEN);
    tc358762_write(TC_SYSCTRL, 0x040f);
    tc358762_write(TC_LCD_HS_HBP,    RPI_HSW | (RPI_HBP << 16));
    tc358762_write(TC_LCD_HDISP_HFP, RPI_H_ACTIVE | (RPI_HFP << 16));
    tc358762_write(TC_LCD_VS_VBP,    RPI_VSW | (RPI_VBP << 16));
    tc358762_write(TC_LCD_VDISP_VFP, RPI_V_ACTIVE | (RPI_VFP << 16));
    vTaskDelay(pdMS_TO_TICKS(100));
    tc358762_write(TC_PPI_STARTPPI, 1);
    tc358762_write(TC_DSI_STARTDSI, 1);
    vTaskDelay(pdMS_TO_TICKS(100));
}

static esp_err_t dsi_panel_init(void)
{
    esp_ldo_channel_handle_t ldo = NULL;
    esp_ldo_channel_config_t ldo_cfg = {
        .chan_id = CONFIG_APP_LCD_DSI_PHY_LDO_CHAN,
        .voltage_mv = 2500,
    };
    ESP_RETURN_ON_ERROR(esp_ldo_acquire_channel(&ldo_cfg, &ldo), TAG, "DSI PHY LDO failed");

    esp_lcd_dsi_bus_config_t bus_cfg = {
        .bus_id = 0,
        .num_data_lanes = RPI_DSI_LANE_NUM,
        .phy_clk_src = MIPI_DSI_PHY_CLK_SRC_DEFAULT,
        .lane_bit_rate_mbps = RPI_DSI_LANE_BITRATE_MBPS,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_dsi_bus(&bus_cfg, &s_dsi_bus), TAG, "DSI bus init failed");

    /* Latch LP speed mode for generic long writes into the DSI controller hardware; the
     * IO object itself isn't otherwise used (TC358762 needs Generic, not DCS, packets). */
    esp_lcd_panel_io_handle_t lp_io = NULL;
    esp_lcd_dbi_io_config_t lp_cfg = { .virtual_channel = 0, .lcd_cmd_bits = 8, .lcd_param_bits = 8 };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_dbi(s_dsi_bus, &lp_cfg, &lp_io), TAG, "LP mode setup failed");
    esp_lcd_panel_io_del(lp_io);

    esp_lcd_dpi_panel_config_t panel_cfg = {
        .dpi_clk_src = MIPI_DSI_DPI_CLK_SRC_DEFAULT,
        .dpi_clock_freq_mhz = RPI_DOT_CLOCK_MHZ,
        .virtual_channel = 0,
        /* Same format both sides -- deliberately not RGB565->RGB888 bridge conversion.
         * On this chip's pre-3.0 silicon revision, mipi_dsi_brg_ll_set_input_color_format()
         * and ..._set_output_color_format() write the SAME hardware register
         * (dev->pixel_type.raw_type); calling both with different formats makes the second
         * call silently clobber the first, so the bridge ends up reading the (16bpp) frame
         * buffer as if it were 24bpp -- wrong stride, reads past real data. Confirmed by
         * reading esp_hal_lcd/esp32p4/include/hal/mipi_dsi_brg_ll.h's #if
         * HAL_CONFIG(CHIP_SUPPORT_MIN_REV) >= 300 vs #else branches directly; rev>=3.0 has
         * an independent output field and wouldn't hit this. */
        .in_color_format = LCD_COLOR_FMT_RGB888,
        .out_color_format = LCD_COLOR_FMT_RGB888,
        .num_fbs = EXAMPLE_LCD_BUF_NUM,
        .video_timing = {
            .h_size = RPI_H_ACTIVE,
            .v_size = RPI_V_ACTIVE,
            .hsync_pulse_width = RPI_HSW,
            .hsync_back_porch = RPI_HBP,
            .hsync_front_porch = RPI_HFP,
            .vsync_pulse_width = RPI_VSW,
            .vsync_back_porch = RPI_VBP,
            .vsync_front_porch = RPI_VFP,
        },
        .flags = {
            .disable_lp = 0, /* keep LP data-lane windows so generic writes land in vblank */
        },
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_dpi(s_dsi_bus, &panel_cfg, &s_panel), TAG, "DPI panel create failed");

    /* esp_lcd_new_panel_dpi() hardcodes burst-with-sync-pulses; TC358762/Linux expects
     * non-burst-with-sync-pulses (MIPI_DSI_MODE_VIDEO_SYNC_PULSE, no _BURST flag). */
    dsi_bus_peek_t *bus = (dsi_bus_peek_t *)s_dsi_bus;
    mipi_dsi_host_ll_dpi_set_video_burst_type(bus->hal.host, MIPI_DSI_LL_VIDEO_NON_BURST_WITH_SYNC_PULSES);

    ESP_RETURN_ON_ERROR(esp_lcd_panel_init(s_panel), TAG, "DPI panel init failed");

    /* Force continuous HS clock: TC358762's FLL needs a stable HS reference to receive
     * the Generic Long Write commands below, which the DSI host schedules in the vblank
     * LP window. It doesn't BTA-ack commands either, so leave ACK waiting disabled. */
    mipi_dsi_host_ll_set_clock_lane_state(bus->hal.host, MIPI_DSI_LL_CLOCK_LANE_STATE_HS);
    mipi_dsi_host_ll_enable_cmd_ack(bus->hal.host, false);

    ESP_RETURN_ON_ERROR(attiny_release_bridge_reset(), TAG, "bridge reset release failed");
    tc358762_bridge_init();

    if (EXAMPLE_LCD_BUF_NUM == 1) {
        ESP_RETURN_ON_ERROR(esp_lcd_dpi_panel_get_frame_buffer(s_panel, 1, &s_fb[0]), TAG, "get fb failed");
    } else {
        ESP_RETURN_ON_ERROR(esp_lcd_dpi_panel_get_frame_buffer(s_panel, 2, &s_fb[0], &s_fb[1]), TAG, "get fb failed");
    }

    ESP_RETURN_ON_ERROR(attiny_release_touch_reset(), TAG, "touch reset release failed");
    attiny_write(REG_PWM, 255);
    return ESP_OK;
}

void app_lcd_set_blank(bool blank)
{
    if (blank == s_blanked) {
        return;
    }
    attiny_write(REG_PWM, blank ? 0 : 255);
    s_blanked = blank;
    ESP_LOGI(TAG, "Panel %s", blank ? "blanked (source quiet)" : "restored");
}

void app_lcd_draw(uint8_t *buf, uint32_t len, uint16_t width, uint16_t height)
{
    app_lcd_set_blank(false);

    static int fps_count = 0;
    static int64_t start_time = 0;
    fps_count++;
    if (fps_count == 50) {
        int64_t end_time = esp_timer_get_time();
        ESP_LOGI(TAG, "fps: %f", 1000000.0 / ((end_time - start_time) / 50.0));
        start_time = end_time;
        fps_count = 0;
    }

    uint32_t out_size = 0;
    esp_err_t ret = jpeg_decoder_process(s_jpgd, &s_decode_cfg, buf, len, s_fb[s_fb_index], EXAMPLE_LCD_BUF_LEN, &out_size);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "jpeg decode failed: %s (len=%lu)", esp_err_to_name(ret), (unsigned long)len);
        return;
    }
    esp_lcd_panel_draw_bitmap(s_panel, 0, 0, EXAMPLE_LCD_H_RES, EXAMPLE_LCD_V_RES, s_fb[s_fb_index]);
    s_fb_index = (s_fb_index + 1) == EXAMPLE_LCD_BUF_NUM ? 0 : (s_fb_index + 1);

    static bool logged_first_draw = false;
    if (!logged_first_draw) {
        logged_first_draw = true;
        ESP_LOGI(TAG, "first frame drawn (decoded %lu -> %lu bytes)", (unsigned long)len, (unsigned long)out_size);
    }
}

esp_err_t app_lcd_init(void)
{
    jpeg_decode_engine_cfg_t decode_eng_cfg = { .intr_priority = 1, .timeout_ms = 50 };
    ESP_RETURN_ON_ERROR(jpeg_new_decoder_engine(&decode_eng_cfg, &s_jpgd), TAG, "JPEG decoder init failed");

    ESP_RETURN_ON_ERROR(i2c_bus_init(), TAG, "I2C bus init failed");
    ESP_RETURN_ON_ERROR(attiny_power_on(), TAG, "ATtiny88 power-on failed");
    ESP_RETURN_ON_ERROR(dsi_panel_init(), TAG, "DSI panel init failed");

    ESP_LOGI(TAG, "Raspberry Pi 7\" Touch Display v1.1 initialized (%dx%d)", EXAMPLE_LCD_H_RES, EXAMPLE_LCD_V_RES);
    return ESP_OK;
}
