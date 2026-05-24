/*
 * SPDX-FileCopyrightText: 2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Die meisten edge-computing KI-Modelle erwarten Bilder mit einer Auflösung von 224x224.
 * 224 ist durch 16 teilbar – das passt gut zu den Hardware-Skalierungsstufen des PPA (1/16-Raster).
 */

#include "image_processor.h"
#include "camera_controller.h"  // frame_event_t
#include "mjpeg_server.h"
#include "gesture_task.h"
#include "example_config.h"     // CAMERA_WIDTH, CAMERA_HEIGHT
#include <string.h>
#include "esp_log.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "driver/ppa.h"
#include "driver/jpeg_encode.h"

static const char *TAG = "img_proc";

// Zielauflösung für KI-Inferenz
#define FINAL_WIDTH               224
#define FINAL_HEIGHT              224
// Ausgabe-Buffer-Größe: RGB888, auf 64 Byte aufgerundet
#define FINAL_BUFFER_SIZE_ALIGNED (((FINAL_WIDTH * FINAL_HEIGHT * 3) + 63) & ~63)
// JPEG-Buffer: großzügige Schätzung (~1/5 der unkomprimierten RGB565-Framegröße)
#define JPEG_BUFFER_SIZE          (CAMERA_WIDTH * CAMERA_HEIGHT * 2 / 5)

static ppa_client_handle_t   ppa_srm_handle   = NULL;
static uint8_t              *ppa_output_buffer = NULL;
static jpeg_encoder_handle_t jpeg_handle       = NULL;
static uint8_t              *jpeg_buffer       = NULL;
static QueueHandle_t         s_frame_queue     = NULL;
static QueueHandle_t         s_buffer_pool     = NULL;

static jpeg_encode_cfg_t enc_config = {
    .src_type      = JPEG_ENCODE_IN_FORMAT_RGB888,
    .sub_sample    = JPEG_DOWN_SAMPLING_YUV422,
    .image_quality = 80,
    .width         = FINAL_WIDTH,
    .height        = FINAL_HEIGHT,
};

/*
 * PPA (Pixel Processing Accelerator): Hardware-beschleunigte Bildtransformation.
 * Führt in einem Schritt aus:
 *   - Zentrierter Crop aus dem 800x800-Kamerabild
 *   - Skalierung auf 224x224 (optimaler Faktor im 1/16-Raster)
 *   - Horizontale Spiegelung
 *   - Farbraumkonvertierung RGB565 → RGB888
 */
static esp_err_t transform_image_with_ppa(const uint8_t *src, uint8_t *dst)
{
    float    scale_factor = 1.0f;
    uint16_t crop_w       = FINAL_WIDTH;
    uint16_t crop_h       = FINAL_HEIGHT;

    // Größtmöglichen Bildausschnitt finden, der sich exakt auf FINAL_WIDTH/HEIGHT
    // skalieren lässt (Hardware-Raster: n/16, n = 1..16).
    for (int n = 1; n <= 16; n++) {
        // Ceiling-Division sichert: crop * scale >= FINAL_WIDTH
        uint16_t test_crop_w = (FINAL_WIDTH  * 16 + (n - 1)) / n;
        uint16_t test_crop_h = (FINAL_HEIGHT * 16 + (n - 1)) / n;
        if (test_crop_w <= CAMERA_WIDTH && test_crop_h <= CAMERA_HEIGHT) {
            scale_factor = (float)n / 16.0f;
            crop_w = test_crop_w;
            crop_h = test_crop_h;
            break;
        }
    }

    uint16_t offset_x = (CAMERA_WIDTH  - crop_w) / 2;
    uint16_t offset_y = (CAMERA_HEIGHT - crop_h) / 2;

    /*
    ESP_LOGI(TAG, "PPA Auto-Config: Crop %dx%d -> %dx%d | Scale %.4f (Offset %d,%d)",
             crop_w, crop_h, FINAL_WIDTH, FINAL_HEIGHT, scale_factor, offset_x, offset_y);
    */

    ppa_srm_oper_config_t srm_config = {
        .in = {
            .buffer         = src,
            .pic_w          = CAMERA_WIDTH,
            .pic_h          = CAMERA_HEIGHT,
            .block_w        = crop_w,
            .block_h        = crop_h,
            .block_offset_x = offset_x,
            .block_offset_y = offset_y,
            .srm_cm         = PPA_SRM_COLOR_MODE_RGB565,
        },
        .out = {
            .buffer         = dst,
            .buffer_size    = FINAL_BUFFER_SIZE_ALIGNED,
            .pic_w          = FINAL_WIDTH,
            .pic_h          = FINAL_HEIGHT,
            .block_offset_x = 0,
            .block_offset_y = 0,
            .srm_cm         = PPA_SRM_COLOR_MODE_RGB888,
        },
        .rotation_angle = PPA_SRM_ROTATION_ANGLE_0,
        .scale_x        = scale_factor,
        .scale_y        = scale_factor,
        .rgb_swap       = 0,
        .byte_swap      = 0,
        .mode           = PPA_TRANS_MODE_BLOCKING,
        .mirror_x       = true,
        .mirror_y       = false,
    };

    esp_err_t ret = ppa_do_scale_rotate_mirror(ppa_srm_handle, &srm_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "PPA transform failed: %s", esp_err_to_name(ret));
    }
    return ret;
}

/*
 * Frame-Verarbeitungs-Task (läuft auf Core 1).
 * Pipeline pro Frame:
 *   1. PPA-Transform: RGB565 800x800 → RGB888 224x224
 *   2. Kamera-Buffer sofort in den Pool zurückgeben
 *   3. JPEG-Encoding des transformierten Bildes
 *   4. Fertiges JPEG an MJPEG-Server übergeben
 */
static void frame_processing_task(void *arg)
{
    frame_event_t evt;
    while (1) {
        if (xQueueReceive(s_frame_queue, &evt, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        // Schritt 1: PPA – Crop + Skalierung + Spiegelung + RGB565→RGB888
        esp_err_t ppa_ret = transform_image_with_ppa(
            (const uint8_t *)evt.buffer, ppa_output_buffer);

        // Kamera-Buffer sofort freigeben; PPA hat gelesen, JPEG liest aus ppa_output_buffer
        xQueueSend(s_buffer_pool, &evt.buffer, 0);

        if (ppa_ret != ESP_OK) {
            continue;  // Fehler bereits in transform_image_with_ppa geloggt
        }

        // Schritt 1b: RGB888-Frame nicht-blockierend an Gestenerkennung weitergeben
        gesture_task_post_frame(ppa_output_buffer, FINAL_WIDTH, FINAL_HEIGHT);

        // Schritt 2: JPEG-Encoding (RGB888, 224x224)
        uint32_t  jpeg_size = 0;
        esp_err_t ret = jpeg_encoder_process(jpeg_handle, &enc_config,
                                             ppa_output_buffer, FINAL_BUFFER_SIZE_ALIGNED,
                                             jpeg_buffer, JPEG_BUFFER_SIZE,
                                             &jpeg_size);
        if (ret == ESP_OK) {
            //ESP_LOGI(TAG, "JPEG encoded: %u bytes", jpeg_size);
            mjpeg_server_push_frame(jpeg_buffer, jpeg_size);
        } else {
            ESP_LOGE(TAG, "JPEG encode failed: %s", esp_err_to_name(ret));
        }
    }
}

esp_err_t image_processor_init(QueueHandle_t frame_queue, QueueHandle_t buffer_pool)
{
    s_frame_queue = frame_queue;
    s_buffer_pool = buffer_pool;

    // PPA-Client registrieren
    ppa_client_config_t ppa_client_config = { .oper_type = PPA_OPERATION_SRM };
    ESP_ERROR_CHECK(ppa_register_client(&ppa_client_config, &ppa_srm_handle));
    ESP_LOGI(TAG, "PPA engine initialized");

    // Ausgabe-Buffer für das transformierte Bild (RGB888, 224x224)
    ppa_output_buffer = heap_caps_aligned_calloc(64, 1, FINAL_BUFFER_SIZE_ALIGNED, MALLOC_CAP_SPIRAM);
    if (!ppa_output_buffer) {
        ESP_LOGE(TAG, "Failed to alloc PPA output buffer");
        return ESP_ERR_NO_MEM;
    }

    // JPEG-Encoder initialisieren
    jpeg_encode_engine_cfg_t jpeg_eng_cfg = { .intr_priority = 0, .timeout_ms = 40 };
    ESP_ERROR_CHECK(jpeg_new_encoder_engine(&jpeg_eng_cfg, &jpeg_handle));

    // JPEG-Ausgabe-Buffer
    jpeg_buffer = heap_caps_aligned_calloc(64, 1, JPEG_BUFFER_SIZE, MALLOC_CAP_SPIRAM);
    if (!jpeg_buffer) {
        ESP_LOGE(TAG, "Failed to alloc JPEG buffer");
        return ESP_ERR_NO_MEM;
    }

    // MJPEG-Streaming-Server starten
    ESP_ERROR_CHECK(mjpeg_server_init(JPEG_BUFFER_SIZE));

    return ESP_OK;
}

void image_processor_start_task(void)
{
    xTaskCreatePinnedToCore(frame_processing_task, "frame_proc", 8192, NULL, 5, NULL, 1);
}
