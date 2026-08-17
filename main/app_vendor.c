/*
 * SPDX-FileCopyrightText: 2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "esp_log.h"
#include "app_usb.h"
#include "app_lcd.h"
#include "esp_timer.h"
#include "esp_rom_crc.h"
#include "usb_frame.h"
#include "usb_descriptors.h"

static const char *TAG = "app_vendor";
static frame_t *current_frame = NULL;

// No frame within this window (screensaver/sleep/shutdown all just stop sending) blanks the panel.
#define FRAME_TIMEOUT_MS 60000

// Recomposition on another monitor can resend a byte-identical frame for this one; drop it
// so it doesn't count as activity (e.g. wake the panel back up from blank).
static uint32_t s_last_frame_crc;
static bool s_have_last_frame_crc = false;

//--------------------------------------------------------------------+
// Vendor callbacks
//--------------------------------------------------------------------+

#define CONFIG_USB_VENDOR_RX_BUFSIZE  VENDOR_BUF_SIZE

// -- Display Packets
#define UDISP_TYPE_RGB565  0
#define UDISP_TYPE_RGB888  1
#define UDISP_TYPE_YUV420  2
#define UDISP_TYPE_JPG     3
#define UDISP_TYPE_END     0xff

typedef struct {
    uint16_t crc16;
    uint8_t  type;
    uint8_t cmd;
    uint16_t x;
    uint16_t y;
    uint16_t width;
    uint16_t height;
    uint32_t frame_id: 10;
    uint32_t payload_total: 22; //padding 32bit align
} __attribute__((packed)) udisp_frame_header_t;

void transfer_task(void *pvParameter)
{
    frame_allocate(6, CONFIG_USB_EXTEND_SCREEN_FRAME_LIMIT_B);
    frame_t *usr_frame = NULL;
    while (1) {
        usr_frame = frame_get_filled(pdMS_TO_TICKS(FRAME_TIMEOUT_MS));
        if (!usr_frame) {
            app_lcd_set_blank(true);
            continue;
        }

        uint32_t crc = esp_rom_crc32_le(0, usr_frame->data, usr_frame->info.total);
        bool is_duplicate = s_have_last_frame_crc && crc == s_last_frame_crc;
        s_last_frame_crc = crc;
        s_have_last_frame_crc = true;

        if (!is_duplicate) {
            app_lcd_draw(usr_frame->data,  usr_frame->info.total, usr_frame->info.width, usr_frame->info.height);
        }
        frame_return_empty(usr_frame);
    }
}

static bool buffer_skip(frame_info_t *frame_info, uint32_t len)
{
    if (frame_info->received + len >= frame_info->total) {
        return true;
    }
    frame_info->received += len;
    return false;
}

static bool start_skip_frame(frame_info_t *frame_info, uint32_t total, uint32_t received)
{
    memset(frame_info, 0, sizeof(*frame_info));
    frame_info->total = total;
    return !buffer_skip(frame_info, received);
}

static bool buffer_fill(frame_t *frame, uint8_t *buf, uint32_t len)
{
    if (0 == len) {
        return false;
    }

    if (frame_add_data(frame, buf, len) != ESP_OK) {
        ESP_LOGW(TAG, "Drop frame: payload overflow, total=%"PRIu32", received=%"PRIu32", len=%"PRIu32,
                 frame->info.total, frame->info.received, len);
        frame_return_empty(frame);
        return true;
    }
    frame->info.received += len;

    if (frame->info.received >= frame->info.total) {
        frame_send_filled(frame);
        return true;
    }
    return false;
}

void tud_vendor_rx_cb(uint8_t itf, uint8_t const* buffer, uint16_t bufsize)
{
    static uint8_t rx_buf[CONFIG_USB_VENDOR_RX_BUFSIZE];
    static bool skip_frame = false;
    static frame_info_t skip_frame_info = {0};

    while (tud_vendor_n_available(itf)) {
        if (!current_frame && !skip_frame && tud_vendor_n_available(itf) < sizeof(udisp_frame_header_t)) {
            break;
        }

        int read_res = tud_vendor_n_read(itf, rx_buf, CONFIG_USB_VENDOR_RX_BUFSIZE);
        if (read_res > 0) {
            if (!current_frame && !skip_frame) {
                if (read_res < sizeof(udisp_frame_header_t)) {
                    ESP_LOGW(TAG, "Drop short frame header: %d", read_res);
                    continue;
                }

                udisp_frame_header_t *pblt = (udisp_frame_header_t *)rx_buf;
                uint32_t first_payload_len = read_res - sizeof(udisp_frame_header_t);

                switch (pblt->type) {
                case UDISP_TYPE_RGB565:
                case UDISP_TYPE_RGB888:
                case UDISP_TYPE_YUV420:
                    ESP_LOGW(TAG, "Drop unsupported frame type: %u", pblt->type);
                    skip_frame = start_skip_frame(&skip_frame_info, pblt->payload_total, first_payload_len);
                    break;
                case UDISP_TYPE_JPG: {
                    if (pblt->x != 0 || pblt->y != 0 || pblt->width != EXAMPLE_LCD_H_RES || pblt->height != EXAMPLE_LCD_V_RES) {
                        ESP_LOGW(TAG, "Drop frame with unexpected area: x=%u y=%u w=%u h=%u",
                                 pblt->x, pblt->y, pblt->width, pblt->height);
                        skip_frame = start_skip_frame(&skip_frame_info, pblt->payload_total, first_payload_len);
                        break;
                    }
                    if (pblt->payload_total == 0 || pblt->payload_total > CONFIG_USB_EXTEND_SCREEN_FRAME_LIMIT_B) {
                        ESP_LOGW(TAG, "Drop frame: payload_total=%"PRIu32", limit=%u",
                                 (uint32_t)pblt->payload_total, CONFIG_USB_EXTEND_SCREEN_FRAME_LIMIT_B);
                        skip_frame = start_skip_frame(&skip_frame_info, pblt->payload_total, first_payload_len);
                        break;
                    }

                    static bool logged_first = false;
                    if (!logged_first) {
                        logged_first = true;
                        ESP_LOGI(TAG, "first JPG frame header: %ux%u total=%"PRIu32, pblt->width, pblt->height, (uint32_t)pblt->payload_total);
                    }

                    static int fps_count = 0;
                    static int64_t start_time = 0;
                    fps_count++;
                    if (fps_count == 50) {
                        int64_t end_time = esp_timer_get_time();
                        ESP_LOGI(TAG, "Input fps: %f", 1000000.0 / ((end_time - start_time) / 50.0));
                        start_time = end_time;
                        fps_count = 0;
                    }

                    current_frame = frame_get_empty();
                    if (current_frame) {
                        current_frame->info.width = pblt->width;
                        current_frame->info.height = pblt->height;
                        current_frame->info.total = pblt->payload_total;
                        current_frame->info.received = 0;
                        ESP_LOGD(TAG, "read_res: %d, rx bblt x:%d y:%d w:%d h:%d total:%"PRIu32" (%d)", read_res, pblt->x, pblt->y, pblt->width, pblt->height, current_frame->info.total, (pblt->width) * (pblt->height) * 2);
                        if (buffer_fill(current_frame, &rx_buf[sizeof(udisp_frame_header_t)], first_payload_len)) {
                            current_frame = NULL;
                        }
                    } else {
                        skip_frame = start_skip_frame(&skip_frame_info, pblt->payload_total, first_payload_len);
                        ESP_LOGE(TAG, "Get frame is null");
                        // Feed the task dog
                        vTaskDelay(1 / portTICK_PERIOD_MS);
                    }
                    break;
                }
                case UDISP_TYPE_END:
                    break;
                default:
                    ESP_LOGE(TAG, "error cmd");
                    break;
                }
            } else if (skip_frame) {
                if (buffer_skip(&skip_frame_info, read_res)) {
                    current_frame = NULL;
                    skip_frame = false;
                }
            } else {
                if (buffer_fill(current_frame, rx_buf, read_res)) {
                    current_frame = NULL;
                }
            }
        }
    }
}

// Answers the vendor control request that Windows sends to fetch the Microsoft OS 2.0
// descriptor set declared in usb_descriptors.c -- this is what makes Windows 8.1+
// auto-bind winusb.sys to this interface without a manual driver install.
bool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const *request)
{
    if (stage != CONTROL_STAGE_SETUP) {
        return true;
    }

    if (request->bmRequestType_bit.type == TUSB_REQ_TYPE_VENDOR &&
        request->bRequest == VENDOR_REQUEST_MICROSOFT && request->wIndex == 7) {
        uint16_t total_len;
        memcpy(&total_len, desc_ms_os_20 + 8, 2);
        return tud_control_xfer(rhport, request, (void *)(uintptr_t)desc_ms_os_20, total_len);
    }

    return false;
}

esp_err_t app_vendor_init(void)
{
    xTaskCreatePinnedToCore(transfer_task, "transfer_task", 4096, NULL, CONFIG_VENDOR_TASK_PRIORITY, NULL, 1);
    return ESP_OK;
}
