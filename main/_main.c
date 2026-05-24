/*
 * SPDX-FileCopyrightText: 2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "sdkconfig.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include "wifi_manager.h"
#include "camera_controller.h"
#include "image_processor.h"
#include "gesture_task.h"

static const char *TAG = "cam_csi";

void app_main(void)
{
    // NVS initialisieren (wird von WiFi benoetigt)
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    if (CONFIG_LOG_MAXIMUM_LEVEL > CONFIG_LOG_DEFAULT_LEVEL) {
        esp_log_level_set("wifi", CONFIG_LOG_MAXIMUM_LEVEL);
    }

    // WiFi verbinden
    ESP_LOGI(TAG, "ESP_WIFI_MODE_STA");
    wifi_manager_init_sta();

    // Kamera-Hardware initialisieren (LDO, Sensor, CSI, ISP, Buffer-Pool, Queues)
    ESP_ERROR_CHECK(camera_controller_init());

    // Bildverarbeitungs-Pipeline initialisieren (PPA, JPEG, MJPEG-Server)
    ESP_ERROR_CHECK(image_processor_init(
        camera_controller_get_frame_queue(),
        camera_controller_get_buffer_pool()
    ));

    // Gestenerkennung initialisieren und Task auf Core 0 starten
    gesture_task_init();

    // Verarbeitungs-Task starten, dann erst Kamera freigeben
    image_processor_start_task();
    ESP_ERROR_CHECK(camera_controller_start());

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        ESP_LOGI(TAG, "in main loop");
    }
}
