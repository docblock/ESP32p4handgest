#pragma once

#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"

/**
 * @brief Initialize MJPEG server: allocate shared frame buffer,
 *        create synchronization primitives, and start HTTP server on port 80.
 *        Serves the viewer page at "/" and the MJPEG stream at "/stream".
 *
 * @param jpeg_buf_size  Maximum size of a single JPEG frame in bytes.
 * @return ESP_OK on success, ESP_ERR_NO_MEM or ESP_FAIL on error.
 */
esp_err_t mjpeg_server_init(size_t jpeg_buf_size);

/**
 * @brief Push a new JPEG frame to the MJPEG stream.
 *        Thread-safe, can be called from any task context.
 *        Drops the frame silently if the mutex cannot be acquired within 10 ms.
 *
 * @param data  Pointer to JPEG-encoded frame data.
 * @param size  Size of the JPEG data in bytes.
 */
void mjpeg_server_push_frame(const uint8_t *data, size_t size);
