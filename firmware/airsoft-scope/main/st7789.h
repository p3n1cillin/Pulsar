#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

// Initialise the ST7789V panel on the SPI pins defined in pins.h. The panel
// orientation is taken from CONFIG_AIRSOFT_DISPLAY_ROTATION.
esp_err_t st7789_init(void);

// Queue a full panel-sized RGB565 framebuffer (st7789_panel_width x
// st7789_panel_height) for DMA to the display. Returns once queued; call
// st7789_wait_idle() before modifying that buffer again.
esp_err_t st7789_blit(const uint16_t *framebuffer);

// Block until the last queued frame has been clocked out (no-op if none).
void st7789_wait_idle(void);

// True once st7789_init has succeeded.
bool st7789_ready(void);

// Panel dimensions after rotation: 320x240 for 0/180, 240x320 for 90/270.
int st7789_panel_width(void);
int st7789_panel_height(void);

// Set backlight brightness (0-100 %, PWM on the BL pin). No-op if PWM setup
// failed, in which case the backlight stays fully on.
void st7789_set_backlight(uint8_t percent);
