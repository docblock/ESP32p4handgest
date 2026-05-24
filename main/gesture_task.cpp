/*
 * Gesture recognition task — C++ implementation with extern "C" wrappers
 * so that plain-C files can call gesture_task_init / _post_frame / _get_result.
 *
 * Pipeline per inference cycle:
 *   1. gesture_task_post_frame() copies the 224×224 RGB888 frame (non-blocking).
 *   2. The gesture task wakes up, runs HandDetect → HandGestureRecognizer.
 *   3. Result (label + score) is stored in a mutex-protected struct and
 *      logged via ESP_LOGI. The HTTP /gesture endpoint reads the struct.
 *
 * Task pinning:
 *   Core 0  – gesture task  (heavy inference; camera stream runs on Core 1)
 *   Core 1  – frame_processing_task (PPA + JPEG, see image_processor.c)
 */

#include "gesture_task.h"

#include "hand_detect.hpp"
#include "hand_gesture_recognition.hpp"

#include "esp_log.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include <atomic>
#include <cstring>

static const char *TAG = "gesture";

// ── Frame dimensions (must match PPA output in image_processor.c) ───────────
#define GESTURE_IMG_WIDTH  224
#define GESTURE_IMG_HEIGHT 224
#define GESTURE_IMG_BYTES  (GESTURE_IMG_WIDTH * GESTURE_IMG_HEIGHT * 3)

// ── Model instances (created once inside the task) ───────────────────────────
static HandDetect            *g_hand_detect     = nullptr;
static HandGestureRecognizer *g_hand_recognizer = nullptr;

// ── Frame ping-pong ──────────────────────────────────────────────────────────
// Single private buffer; protected by the busy flag.
static uint8_t               *g_frame_buf  = nullptr;
static SemaphoreHandle_t      g_frame_sem  = nullptr;  // binary: signals new frame
static std::atomic<bool>      g_frame_busy{false};     // true while task is busy

// ── Result storage ───────────────────────────────────────────────────────────
static SemaphoreHandle_t g_result_mutex = nullptr;
// Keep the last detected gesture visible for this many ms before reverting to
// "no_hand".  Prevents rapid per-frame resets from hiding short detections.
#define GESTURE_HOLD_MS 2000
static struct {
    char      name[32];
    float     score;
    TickType_t last_detection_tick;  // tick of last non-"no_hand" result
} g_result = {"no_gesture", 0.0f, 0};

// ── Task function ─────────────────────────────────────────────────────────────
static void gesture_task_fn(void * /*arg*/)
{
    ESP_LOGI(TAG, "Task fn started (free stack: %u)", uxTaskGetStackHighWaterMark(NULL));

    // Suppress per-frame "No hand detected" warnings from the esp-dl library.
    esp_log_level_set("HandGestureRecognizer", ESP_LOG_ERROR);

    // Load models here (inside the task) so that the caller's init sequence
    // is not blocked by flash reads that may take hundreds of milliseconds.
    ESP_LOGI(TAG, "Creating HandDetect...");
    g_hand_detect     = new HandDetect();
    ESP_LOGI(TAG, "HandDetect OK, creating HandGestureRecognizer...");
    g_hand_recognizer = new HandGestureRecognizer();
    ESP_LOGI(TAG, "Models loaded — ready");

    TickType_t last_log_tick = 0;
    while (true) {
        // Block until a new frame has been posted.
        xSemaphoreTake(g_frame_sem, portMAX_DELAY);

        // Build esp-dl image descriptor (points into our private buffer).
        dl::image::img_t img;
        img.data     = g_frame_buf;
        img.width    = GESTURE_IMG_WIDTH;
        img.height   = GESTURE_IMG_HEIGHT;
        img.pix_type = dl::image::DL_IMAGE_PIX_TYPE_RGB888;

        // Detection first; only run classifier if a hand was found.
        // Avoids HandGestureRecognizer "No hand detected" warning spam.
        const std::list<dl::detect::result_t> &detect_res = g_hand_detect->run(img);
        std::vector<dl::cls::result_t> cls_res;
        if (!detect_res.empty()) {
            cls_res = g_hand_recognizer->recognize(img, detect_res);
        }

        // Store result under mutex and log throttled to once per second.
        if (xSemaphoreTake(g_result_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            if (!cls_res.empty()) {
                strncpy(g_result.name, cls_res[0].cat_name, sizeof(g_result.name) - 1);
                g_result.name[sizeof(g_result.name) - 1] = '\0';
                g_result.score = cls_res[0].score;
                g_result.last_detection_tick = xTaskGetTickCount();
            } else {
                // Only revert to "no_hand" / "no_gesture" after the hold time
                // has expired so short detection gaps don't flash through.
                TickType_t now = xTaskGetTickCount();
                if ((now - g_result.last_detection_tick) >= pdMS_TO_TICKS(GESTURE_HOLD_MS)) {
                    strncpy(g_result.name, detect_res.empty() ? "no_hand" : "no_gesture",
                            sizeof(g_result.name) - 1);
                    g_result.name[sizeof(g_result.name) - 1] = '\0';
                    g_result.score = 0.0f;
                }
            }
            TickType_t now = xTaskGetTickCount();
            if ((now - last_log_tick) >= pdMS_TO_TICKS(500)) {
                ESP_LOGI(TAG, "%s (%.1f%%)", g_result.name, g_result.score * 100.0f);
                last_log_tick = now;
            }
            xSemaphoreGive(g_result_mutex);
        }

        // Allow the next frame to be posted.
        g_frame_busy.store(false);
    }
}

// ── Public C-linkage API ──────────────────────────────────────────────────────
extern "C" {

void gesture_task_init(void)
{
    ESP_LOGI(TAG, "gesture_task_init entered");

    g_frame_buf = static_cast<uint8_t *>(
        heap_caps_malloc(GESTURE_IMG_BYTES, MALLOC_CAP_SPIRAM));
    ESP_LOGI(TAG, "frame buf alloc: %p (need %d bytes)", g_frame_buf, GESTURE_IMG_BYTES);
    if (!g_frame_buf) {
        ESP_LOGE(TAG, "Failed to allocate frame buffer");
        return;
    }

    g_frame_sem    = xSemaphoreCreateBinary();
    g_result_mutex = xSemaphoreCreateMutex();
    if (!g_frame_sem || !g_result_mutex) {
        ESP_LOGE(TAG, "Failed to create synchronization primitives");
        return;
    }

    // Pin to Core 0; frame_processing_task runs on Core 1.
    // 64 KB stack: esp-dl C++ objects need generous stack space.
    BaseType_t rc = xTaskCreatePinnedToCore(
        gesture_task_fn, "gesture", 65536, nullptr, 4, nullptr, 0);
    if (rc != pdPASS) {
        ESP_LOGE(TAG, "xTaskCreatePinnedToCore failed (%d)", rc);
        return;
    }
    ESP_LOGI(TAG, "Gesture task started on Core 0 (stack 64KB)");
}

void gesture_task_post_frame(const uint8_t *rgb888, int width, int height)
{
    if (!g_frame_buf || !g_frame_sem) {
        return;
    }
    // Non-blocking: drop frame if task is still processing the previous one.
    bool expected = false;
    if (!g_frame_busy.compare_exchange_strong(expected, true)) {
        return;
    }
    size_t copy_len = (size_t)(width * height * 3);
    if (copy_len > GESTURE_IMG_BYTES) {
        copy_len = GESTURE_IMG_BYTES;
    }
    memcpy(g_frame_buf, rgb888, copy_len);
    xSemaphoreGive(g_frame_sem);
}

void gesture_task_get_result(char *buf, size_t buf_len, float *score)
{
    if (!buf || buf_len == 0) {
        return;
    }
    if (g_result_mutex &&
        xSemaphoreTake(g_result_mutex, pdMS_TO_TICKS(10)) == pdTRUE)
    {
        strncpy(buf, g_result.name, buf_len - 1);
        buf[buf_len - 1] = '\0';
        if (score) {
            *score = g_result.score;
        }
        xSemaphoreGive(g_result_mutex);
    } else {
        strncpy(buf, "unknown", buf_len - 1);
        buf[buf_len - 1] = '\0';
        if (score) {
            *score = 0.0f;
        }
    }
}

} // extern "C"
