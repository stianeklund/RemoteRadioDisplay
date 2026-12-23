#pragma once

#include "esp_err.h"

/**
 * Makes every flash write go out in pieces of at most 8 bytes, so saving does not disturb
 * the RGB panel.
 *
 * On ESP32-S3 the flash and the PSRAM holding the frame buffer share one bus. Flash data is
 * written over a single line, and a normal 32 byte piece holds the bus longer than the panel's
 * small FIFO lasts: the picture then breaks up until the next frame. Measured on the Sunton
 * panel by camera, 175 writes per size: 32 bytes 43 disturbances, 16 bytes 1, 8 bytes none.
 * Reading and erasing do not disturb it. Writing takes longer, about 8 ms for 512 bytes.
 */
esp_err_t flash_write_limit_install(void);
