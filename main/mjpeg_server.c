/*
 * SPDX-FileCopyrightText: 2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "mjpeg_server.h"
#include "gesture_task.h"

#include <string.h>
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "mjpeg_server";

// ---------------------------------------------------------------------------
// Private state
// ---------------------------------------------------------------------------
static uint8_t          *s_shared_buf   = NULL;
static size_t            s_shared_size  = 0;
static size_t            s_buf_capacity = 0;
static SemaphoreHandle_t s_frame_ready  = NULL;
static SemaphoreHandle_t s_buf_mutex    = NULL;
static httpd_handle_t    s_server       = NULL;

// ---------------------------------------------------------------------------
// Server-Sent Events (SSE) state
// ---------------------------------------------------------------------------
#define SSE_MAX_CLIENTS 2

typedef struct {
    httpd_req_t *req;  // async request handle; NULL = slot free
} sse_client_t;

static sse_client_t      s_sse_clients[SSE_MAX_CLIENTS];
static SemaphoreHandle_t s_sse_mutex = NULL;

// Background task: detects gesture changes and pushes SSE events to all
// connected browsers. Each connected EventSource counts as one slot.
static void sse_sender_task(void *arg)
{
    char cur_gesture[32] = "";
    char event_buf[128];

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(100));

        char  name[32];
        float score;
        gesture_task_get_result(name, sizeof(name), &score);

        bool changed = (strcmp(name, cur_gesture) != 0);
        if (changed) {
            memcpy(cur_gesture, name, sizeof(cur_gesture));
            cur_gesture[sizeof(cur_gesture) - 1] = '\0';
        }

        if (xSemaphoreTake(s_sse_mutex, pdMS_TO_TICKS(50)) != pdTRUE) {
            continue;
        }

        if (!changed) {
            xSemaphoreGive(s_sse_mutex);
            continue;
        }

        int len = snprintf(event_buf, sizeof(event_buf),
                           "data:{\"gesture\":\"%s\",\"score\":%.4f}\n\n",
                           name, score);

        for (int i = 0; i < SSE_MAX_CLIENTS; i++) {
            if (!s_sse_clients[i].req) {
                continue;
            }
            if (httpd_resp_send_chunk(s_sse_clients[i].req, event_buf, len) != ESP_OK) {
                httpd_req_async_handler_complete(s_sse_clients[i].req);
                s_sse_clients[i].req = NULL;
                ESP_LOGI(TAG, "SSE client %d disconnected", i);
            }
        }

        xSemaphoreGive(s_sse_mutex);
    }
}

static esp_err_t sse_handler(httpd_req_t *req)
{
    // Find a free slot.
    int slot = -1;
    if (xSemaphoreTake(s_sse_mutex, pdMS_TO_TICKS(200)) == pdTRUE) {
        for (int i = 0; i < SSE_MAX_CLIENTS; i++) {
            if (!s_sse_clients[i].req) { slot = i; break; }
        }
        xSemaphoreGive(s_sse_mutex);
    }
    if (slot < 0) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "SSE full");
        return ESP_FAIL;
    }

    // Send SSE response headers and the current gesture as the first event.
    // Must happen here (recv-task context) before handing off async.
    httpd_resp_set_type(req, "text/event-stream");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "X-Accel-Buffering", "no");

    char  init_name[32];
    float init_score;
    gesture_task_get_result(init_name, sizeof(init_name), &init_score);
    char init_ev[128];
    int  init_len = snprintf(init_ev, sizeof(init_ev),
                             "data:{\"gesture\":\"%s\",\"score\":%.4f}\n\n",
                             init_name, init_score);
    if (httpd_resp_send_chunk(req, init_ev, init_len) != ESP_OK) {
        return ESP_FAIL;
    }

    // Hand the socket to the sender task; handler returns immediately.
    httpd_req_t *async_req;
    if (httpd_req_async_handler_begin(req, &async_req) != ESP_OK) {
        httpd_resp_send_chunk(req, NULL, 0);
        return ESP_FAIL;
    }

    if (xSemaphoreTake(s_sse_mutex, pdMS_TO_TICKS(200)) == pdTRUE) {
        s_sse_clients[slot].req = async_req;
        xSemaphoreGive(s_sse_mutex);
        ESP_LOGI(TAG, "SSE client %d connected", slot);
    } else {
        httpd_req_async_handler_complete(async_req);
        return ESP_FAIL;
    }

    return ESP_OK;
}

// ---------------------------------------------------------------------------
// HTML viewer page
// ---------------------------------------------------------------------------
static const char STREAM_PAGE_HTML[] =
    "<!DOCTYPE html><html lang='de'><head>"
    "<meta charset='UTF-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>Camera</title>"
    "<style>"
    "body{margin:0;background:#111;color:#eee;font-family:Arial,sans-serif;"
    "display:flex;flex-direction:column;align-items:center;padding:20px}"
    "h1{color:#4fc3f7;margin-bottom:16px}"
    ".wrap{display:inline-block}"
    "#frame{border:2px solid #444;border-radius:4px;background:#000;"
    "max-width:100%;display:block}"
    "#gest-box{margin-top:14px;width:100%;text-align:center;"
    "background:#1e1e1e;border:1px solid #333;border-radius:6px;padding:12px 0}"
    "#gest-label{font-size:13px;color:#888;text-transform:uppercase;"
    "letter-spacing:1px;margin-bottom:4px}"
    "#gest{font-size:28px;font-weight:bold;color:#888}"
    ".btn-row{margin-top:14px;display:flex;gap:12px}"
    "button{padding:10px 28px;font-size:15px;border:none;border-radius:4px;cursor:pointer}"
    "#btn-start{background:#43a047;color:#fff}"
    "#btn-stop{background:#e53935;color:#fff}"
    "button:hover{filter:brightness(1.15)}"
    "</style></head><body>"
    "<h1>Camera MJPEG Stream</h1>"
    "<div class='wrap'>"
    "<img id='frame' width='800' height='800' alt='...'>"
    "<div id='gest-box'>"
    "<div id='gest-label'>Erkannte Geste</div>"
    "<div id='gest'>-</div>"
    "</div>"
    "<div class='btn-row'>"
    "<button id='btn-start' onclick=\"startStream()\">&#9654; Start</button>"
    "<button id='btn-stop'  onclick=\"stopStream()\">&#9632; Stop</button>"
    "</div>"
    "</div>"
    "<script>"
    "var img=document.getElementById('frame');"
    "var gest=document.getElementById('gest');"
    "var streaming=false;"
    "function startStream(){streaming=true;img.src='/stream?t='+Date.now();}"
    "function stopStream(){streaming=false;img.src='';}"
    "var evtSrc=new EventSource('/gesture-events');"
    "evtSrc.onopen=function(){if(!streaming)startStream();};"
    "evtSrc.onmessage=function(e){"
    "var d=JSON.parse(e.data);"
    "var txt=d.gesture==='no_hand'?'no_hand':d.gesture+' '+(d.score*100).toFixed(1)+'%';"
    "gest.textContent=txt;"
    "gest.style.color=d.gesture==='no_hand'?'#888':'#4fc3f7';};"
    "evtSrc.onerror=function(){"
    "gest.textContent='...';gest.style.color='#555';};"
    "</script>"
    "</body></html>";

// ---------------------------------------------------------------------------
// MJPEG boundary / content-type
// ---------------------------------------------------------------------------
#define STREAM_BOUNDARY     "frame"
#define STREAM_CONTENT_TYPE "multipart/x-mixed-replace;boundary=" STREAM_BOUNDARY

// ---------------------------------------------------------------------------
// HTTP handlers
// ---------------------------------------------------------------------------
static esp_err_t root_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, STREAM_PAGE_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t gesture_handler(httpd_req_t *req)
{
    char  name[32] = "no_gesture";
    float score    = 0.0f;
    gesture_task_get_result(name, sizeof(name), &score);

    char response[128];
    int  len = snprintf(response, sizeof(response),
                        "{\"gesture\":\"%s\",\"score\":%.6f}", name, score);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    return httpd_resp_send(req, response, len);
}

static esp_err_t stream_handler(httpd_req_t *req)
{
    char      part_hdr[96];
    esp_err_t res;

    uint8_t *local_buf = (uint8_t *)heap_caps_malloc(s_buf_capacity, MALLOC_CAP_SPIRAM);
    if (!local_buf) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");

    res = ESP_OK;
    while (res == ESP_OK) {
        // Warten auf neuen Frame; Timeout damit der Handler sich beenden
        // kann, falls der Client zwischenzeitlich getrennt wurde.
        if (xSemaphoreTake(s_frame_ready, pdMS_TO_TICKS(5000)) != pdTRUE) {
            continue;
        }

        size_t local_size = 0;
        if (xSemaphoreTake(s_buf_mutex, pdMS_TO_TICKS(200)) == pdTRUE) {
            memcpy(local_buf, s_shared_buf, s_shared_size);
            local_size = s_shared_size;
            xSemaphoreGive(s_buf_mutex);
        }
        if (local_size == 0) {
            continue;
        }

        int hlen = snprintf(part_hdr, sizeof(part_hdr),
                            "--" STREAM_BOUNDARY "\r\n"
                            "Content-Type: image/jpeg\r\n"
                            "Content-Length: %u\r\n\r\n",
                            (unsigned)local_size);
        res = httpd_resp_send_chunk(req, part_hdr, hlen);
        if (res != ESP_OK) break;
        res = httpd_resp_send_chunk(req, (const char *)local_buf, (ssize_t)local_size);
        if (res != ESP_OK) break;
        res = httpd_resp_send_chunk(req, "\r\n", 2);
    }

    free(local_buf);
    httpd_resp_send_chunk(req, NULL, 0);
    return res == ESP_OK ? ESP_OK : ESP_FAIL;
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------
esp_err_t mjpeg_server_init(size_t jpeg_buf_size)
{
    s_buf_capacity = jpeg_buf_size;

    s_shared_buf = (uint8_t *)heap_caps_aligned_calloc(64, 1, jpeg_buf_size, MALLOC_CAP_SPIRAM);
    if (!s_shared_buf) {
        ESP_LOGE(TAG, "Failed to alloc shared JPEG buffer");
        return ESP_ERR_NO_MEM;
    }

    s_frame_ready = xSemaphoreCreateBinary();
    s_buf_mutex   = xSemaphoreCreateMutex();
    if (!s_frame_ready || !s_buf_mutex) {
        ESP_LOGE(TAG, "Failed to create semaphores");
        return ESP_ERR_NO_MEM;
    }

    httpd_config_t config   = HTTPD_DEFAULT_CONFIG();
    config.server_port      = 80;
    config.ctrl_port        = 32768;
    config.max_open_sockets = 7;   // stream + SSE + page loads + spare
    config.stack_size       = 8192;
    if (httpd_start(&s_server, &config) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start HTTP server");
        return ESP_FAIL;
    }

    httpd_uri_t root_uri = {
        .uri     = "/",
        .method  = HTTP_GET,
        .handler = root_handler,
    };
    httpd_register_uri_handler(s_server, &root_uri);

    httpd_uri_t stream_uri = {
        .uri     = "/stream",
        .method  = HTTP_GET,
        .handler = stream_handler,
    };
    httpd_register_uri_handler(s_server, &stream_uri);

    httpd_uri_t gesture_uri = {
        .uri     = "/gesture",
        .method  = HTTP_GET,
        .handler = gesture_handler,
    };
    httpd_register_uri_handler(s_server, &gesture_uri);

    httpd_uri_t sse_uri = {
        .uri     = "/gesture-events",
        .method  = HTTP_GET,
        .handler = sse_handler,
    };
    httpd_register_uri_handler(s_server, &sse_uri);

    // SSE mutex and sender task
    s_sse_mutex = xSemaphoreCreateMutex();
    if (!s_sse_mutex) {
        ESP_LOGE(TAG, "Failed to create SSE mutex");
        return ESP_ERR_NO_MEM;
    }
    xTaskCreatePinnedToCore(sse_sender_task, "sse_sender", 4096, NULL, 3, NULL, 1);

    ESP_LOGI(TAG, "HTTP server started on port %d", config.server_port);
    return ESP_OK;
}

void mjpeg_server_push_frame(const uint8_t *data, size_t size)
{
    if (!s_buf_mutex || !s_frame_ready || !s_shared_buf) {
        return;
    }
    if (size > s_buf_capacity) {
        return;
    }
    if (xSemaphoreTake(s_buf_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        memcpy(s_shared_buf, data, size);
        s_shared_size = size;
        xSemaphoreGive(s_buf_mutex);
        xSemaphoreGive(s_frame_ready);
    }
}
