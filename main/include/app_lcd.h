/*
 * SPDX-FileCopyrightText: 2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ESP_LCD_H
#define ESP_LCD_H

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_lcd_panel_ops.h"
#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Kconfig prompts are inherited from Espressif's example verbatim (upstream names
 * HEIGHT/WIDTH the opposite of what they hold: HEIGHT is the horizontal resolution). */
#define EXAMPLE_LCD_H_RES                   (CONFIG_USB_EXTEND_SCREEN_HEIGHT)
#define EXAMPLE_LCD_V_RES                   (CONFIG_USB_EXTEND_SCREEN_WIDTH)

#define EXAMPLE_LCD_BUF_NUM                 (CONFIG_EXAMPLE_LCD_BUF_COUNT)

#if CONFIG_LCD_PIXEL_FORMAT_RGB565
#define EXAMPLE_LCD_BIT_PER_PIXEL           (16)
#elif CONFIG_LCD_PIXEL_FORMAT_RGB888
#define EXAMPLE_LCD_BIT_PER_PIXEL           (24)
#endif

#define EXAMPLE_LCD_BUF_LEN                 EXAMPLE_LCD_H_RES * EXAMPLE_LCD_V_RES * EXAMPLE_LCD_BIT_PER_PIXEL / 8

/**
 * @brief Initialize the LCD panel.
 *
 * This function initializes the LCD panel with the provided panel handle. It powers on the LCD,
 * installs the LCD driver, configures the bus, and sets up the panel.
 *
 * @return
 *    - ESP_OK: Success
 *    - ESP_FAIL: Failure
 */
esp_err_t app_lcd_init(void);

void app_lcd_draw(uint8_t *buf, uint32_t len, uint16_t width, uint16_t height);

/**
 * @brief Cut or restore the backlight (no-op if already in the requested state).
 *
 * Used to blank the panel when the source has gone quiet (host asleep/off) instead
 * of leaving the last received frame on screen forever.
 */
void app_lcd_set_blank(bool blank);

/**
 * @brief Get the I2C bus shared with the display's power/backlight controller.
 *
 * The touch controller (FT5406) lives on the same physical I2C bus as the display's
 * ATtiny88 power controller, so app_touch reuses this bus instead of creating its own.
 */
i2c_master_bus_handle_t app_lcd_get_i2c_bus(void);

#ifdef __cplusplus
}
#endif

#endif
