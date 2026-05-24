#pragma once

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize gesture recognition: allocate frame buffer and
 *        synchronization primitives, then start the gesture FreeRTOS task
 *        on Core 0. Models (HandDetect + HandGestureRecognizer) are loaded
 *        lazily inside the task at startup.
 */
void gesture_task_init(void);

/**
 * @brief Post an RGB888 frame for gesture inference (non-blocking).
 *        If the gesture task is still processing the previous frame,
 *        this call returns immediately without blocking the caller.
 *        Expected dimensions: 224 x 224, 3 bytes per pixel (RGB888).
 *
 * @param rgb888  Pointer to RGB888 pixel data.
 * @param width   Frame width in pixels.
 * @param height  Frame height in pixels.
 */
void gesture_task_post_frame(const uint8_t *rgb888, int width, int height);

/**
 * @brief Thread-safe read of the latest recognized gesture.
 *        Returns "no_gesture" / "no_hand" until the first inference completes.
 *
 * @param buf      Output buffer for the gesture label string.
 * @param buf_len  Size of output buffer (including null terminator).
 * @param score    Optional: receives the confidence score [0.0 .. 1.0].
 */
void gesture_task_get_result(char *buf, size_t buf_len, float *score);

#ifdef __cplusplus
}
#endif
