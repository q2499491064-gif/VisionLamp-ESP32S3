#include <cstdio>
#include <cstring>
#include <cmath>
#include <list>
#include <new>

#include "dl_image_jpeg.hpp"
#include "driver/ledc.h"
#include "esp_camera.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "human_face_detect.hpp"
#include "nvs_flash.h"
#include "pose_classifier.hpp"

#ifndef CONFIG_AILAMP_CAMERA_NODE_WIFI_SSID
#define CONFIG_AILAMP_CAMERA_NODE_WIFI_SSID ""
#endif

#ifndef CONFIG_AILAMP_CAMERA_NODE_WIFI_PASSWORD
#define CONFIG_AILAMP_CAMERA_NODE_WIFI_PASSWORD ""
#endif

#ifndef CONFIG_AILAMP_CAMERA_NODE_STREAM_TARGET_FPS
#define CONFIG_AILAMP_CAMERA_NODE_STREAM_TARGET_FPS 10
#endif

#ifndef CONFIG_AILAMP_CAMERA_NODE_CONTROLLER_IP
#define CONFIG_AILAMP_CAMERA_NODE_CONTROLLER_IP "172.20.10.12"
#endif

#ifndef CONFIG_AILAMP_CAMERA_NODE_AUTO_POSE_ENABLE
#define CONFIG_AILAMP_CAMERA_NODE_AUTO_POSE_ENABLE 1
#endif

#ifndef CONFIG_AILAMP_CAMERA_NODE_POSE_INTERVAL_MS
#define CONFIG_AILAMP_CAMERA_NODE_POSE_INTERVAL_MS 1000
#endif

#ifndef CONFIG_AILAMP_CAMERA_NODE_MIN_FACE_SCORE
#define CONFIG_AILAMP_CAMERA_NODE_MIN_FACE_SCORE 55
#endif

namespace {

using vision_pose::FaceBox;
using vision_pose::PoseState;
using vision_pose::PoseStabilityTracker;
using vision_pose::PoseStepResult;
using vision_pose::pose_state_to_controller_state;
using vision_pose::pose_state_to_text;

constexpr const char *TAG = "visionlamp_camera";
constexpr const char *STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=frame";
constexpr const char *STREAM_BOUNDARY = "--frame\r\n";
constexpr const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";
constexpr int WIFI_MAXIMUM_RETRY = 8;
constexpr EventBits_t WIFI_CONNECTED_BIT = BIT0;
constexpr EventBits_t WIFI_FAIL_BIT = BIT1;

EventGroupHandle_t s_wifi_event_group = nullptr;
SemaphoreHandle_t s_camera_mutex = nullptr;
int s_retry_num = 0;
char s_ip_addr[16] = "0.0.0.0";
volatile bool s_reset_baseline_requested = false;

esp_err_t init_nvs()
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    return err;
}

void wifi_event_handler(void *, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_retry_num < WIFI_MAXIMUM_RETRY) {
            s_retry_num++;
            ESP_LOGW(TAG, "wifi disconnected, retry %d/%d", s_retry_num, WIFI_MAXIMUM_RETRY);
            esp_wifi_connect();
        } else {
            xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        auto *event = static_cast<ip_event_got_ip_t *>(event_data);
        s_retry_num = 0;
        std::snprintf(s_ip_addr, sizeof(s_ip_addr), IPSTR, IP2STR(&event->ip_info.ip));
        ESP_LOGI(TAG, "wifi connected, ip: " IPSTR, IP2STR(&event->ip_info.ip));
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

esp_err_t wifi_start()
{
    if (std::strlen(CONFIG_AILAMP_CAMERA_NODE_WIFI_SSID) == 0) {
        ESP_LOGE(TAG, "Wi-Fi SSID is empty; configure it in menuconfig -> VisionLamp Camera Node");
        return ESP_ERR_INVALID_ARG;
    }

    s_wifi_event_group = xEventGroupCreate();
    if (s_wifi_event_group == nullptr) {
        return ESP_ERR_NO_MEM;
    }

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    esp_event_handler_instance_t instance_any_id;
    esp_event_handler_instance_t instance_got_ip;
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, nullptr, &instance_any_id));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, nullptr, &instance_got_ip));

    wifi_config_t wifi_config = {};
    std::strncpy(reinterpret_cast<char *>(wifi_config.sta.ssid),
                 CONFIG_AILAMP_CAMERA_NODE_WIFI_SSID,
                 sizeof(wifi_config.sta.ssid) - 1);
    std::strncpy(reinterpret_cast<char *>(wifi_config.sta.password),
                 CONFIG_AILAMP_CAMERA_NODE_WIFI_PASSWORD,
                 sizeof(wifi_config.sta.password) - 1);
    wifi_config.sta.threshold.authmode =
        std::strlen(CONFIG_AILAMP_CAMERA_NODE_WIFI_PASSWORD) == 0 ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK;
    wifi_config.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    const EventBits_t bits = xEventGroupWaitBits(
        s_wifi_event_group, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT, pdFALSE, pdFALSE, portMAX_DELAY);
    return (bits & WIFI_CONNECTED_BIT) ? ESP_OK : ESP_FAIL;
}

esp_err_t camera_start()
{
    camera_config_t camera_config = {
        .pin_pwdn = -1,
        .pin_reset = -1,
        .pin_xclk = -1,
        .pin_sccb_sda = 4,
        .pin_sccb_scl = 5,
        .pin_d7 = 16,
        .pin_d6 = 17,
        .pin_d5 = 18,
        .pin_d4 = 12,
        .pin_d3 = 13,
        .pin_d2 = 14,
        .pin_d1 = 15,
        .pin_d0 = 2,
        .pin_vsync = 6,
        .pin_href = 7,
        .pin_pclk = 11,
        .xclk_freq_hz = 10000000,
        .ledc_timer = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_JPEG,
        .frame_size = FRAMESIZE_QQVGA,
        .jpeg_quality = 14,
        .fb_count = 1,
#if CONFIG_SPIRAM
        .fb_location = CAMERA_FB_IN_PSRAM,
#else
        .fb_location = CAMERA_FB_IN_DRAM,
#endif
        .grab_mode = CAMERA_GRAB_WHEN_EMPTY,
        .sccb_i2c_port = 0,
    };

    ESP_LOGI(TAG,
             "camera_config: pin_xclk=-1 pin_pwdn=-1 pin_reset=-1 xclk_freq_hz=10000000");
    ESP_LOGI(TAG,
             "camera_config: SDA=GPIO4 SCL=GPIO5 D0=GPIO2 D1=GPIO15 D2=GPIO14 D3=GPIO13 D4=GPIO12 D5=GPIO18 D6=GPIO17 D7=GPIO16");
    ESP_LOGI(TAG,
             "camera_config: VSYNC=GPIO6 HREF=GPIO7 PCLK=GPIO11 pixformat=JPEG frame_size=QQVGA fb_count=1 jpeg_quality=14 grab_mode=WHEN_EMPTY");

    esp_err_t err = esp_camera_init(&camera_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "camera init failed: %s", esp_err_to_name(err));
        return err;
    }
#if CONFIG_SPIRAM
    ESP_ERROR_CHECK(esp_camera_set_psram_mode(true));
#endif

    sensor_t *sensor = esp_camera_sensor_get();
    if (sensor != nullptr) {
        sensor->set_pixformat(sensor, PIXFORMAT_JPEG);
        sensor->set_framesize(sensor, FRAMESIZE_QQVGA);
        sensor->set_quality(sensor, 14);
        sensor->set_gain_ctrl(sensor, 1);
        sensor->set_exposure_ctrl(sensor, 1);
        sensor->set_whitebal(sensor, 1);
    }

    ESP_LOGI(TAG, "OV2640 ready: external module clock, JPEG QQVGA quality=14");
    return ESP_OK;
}

#if CONFIG_AILAMP_CAMERA_NODE_AUTO_POSE_ENABLE
bool copy_camera_jpeg(uint8_t **out_buf, size_t *out_len, int *out_width, int *out_height)
{
    if (out_buf == nullptr || out_len == nullptr || out_width == nullptr || out_height == nullptr) {
        return false;
    }
    *out_buf = nullptr;
    *out_len = 0;
    *out_width = 0;
    *out_height = 0;

    if (xSemaphoreTake(s_camera_mutex, pdMS_TO_TICKS(200)) != pdTRUE) {
        ESP_LOGW(TAG, "pose detect skipped: camera busy");
        return false;
    }
    camera_fb_t *fb = esp_camera_fb_get();
    if (fb == nullptr) {
        xSemaphoreGive(s_camera_mutex);
        ESP_LOGW(TAG, "pose detect skipped: camera frame capture failed");
        return false;
    }
    if (fb->format != PIXFORMAT_JPEG || fb->len == 0) {
        ESP_LOGW(TAG, "pose detect skipped: unsupported frame format=%d len=%u", fb->format, static_cast<unsigned>(fb->len));
        esp_camera_fb_return(fb);
        xSemaphoreGive(s_camera_mutex);
        return false;
    }

    auto *copy = static_cast<uint8_t *>(heap_caps_malloc(fb->len, MALLOC_CAP_8BIT));
    if (copy != nullptr) {
        std::memcpy(copy, fb->buf, fb->len);
        *out_len = fb->len;
        *out_width = fb->width;
        *out_height = fb->height;
    }
    esp_camera_fb_return(fb);
    xSemaphoreGive(s_camera_mutex);

    if (copy == nullptr) {
        ESP_LOGW(TAG, "pose detect skipped: jpeg copy alloc failed");
        return false;
    }
    *out_buf = copy;
    return true;
}

FaceBox detect_largest_face(HumanFaceDetect *model)
{
    FaceBox face = {};
    uint8_t *jpeg = nullptr;
    size_t jpeg_len = 0;
    int frame_w = 0;
    int frame_h = 0;
    if (!copy_camera_jpeg(&jpeg, &jpeg_len, &frame_w, &frame_h)) {
        return face;
    }

#if CONFIG_IDF_TARGET_ESP32P4
    uint32_t caps = 0;
#else
    uint32_t caps = dl::image::DL_IMAGE_CAP_RGB565_BIG_ENDIAN;
#endif
#if CONFIG_SOC_JPEG_CODEC_SUPPORTED
    dl::image::img_t img = dl::image::hw_decode_jpeg({jpeg, jpeg_len}, dl::image::DL_IMAGE_PIX_TYPE_RGB565, caps);
#else
    dl::image::img_t img = dl::image::sw_decode_jpeg({jpeg, jpeg_len}, dl::image::DL_IMAGE_PIX_TYPE_RGB565, caps);
#endif
    heap_caps_free(jpeg);

    if (img.data == nullptr) {
        ESP_LOGW(TAG, "pose detect: jpeg decode failed");
        return face;
    }

    auto &detections = model->run(img);
    const float min_score = static_cast<float>(CONFIG_AILAMP_CAMERA_NODE_MIN_FACE_SCORE) / 100.0f;
    int best_area = 0;
    for (const auto &det : detections) {
        if (det.box.size() < 4 || det.score < min_score) {
            continue;
        }
        const int x1 = det.box[0] < 0 ? 0 : det.box[0];
        const int y1 = det.box[1] < 0 ? 0 : det.box[1];
        const int x2 = det.box[2] >= static_cast<int>(img.width) ? static_cast<int>(img.width) - 1 : det.box[2];
        const int y2 = det.box[3] >= static_cast<int>(img.height) ? static_cast<int>(img.height) - 1 : det.box[3];
        const int w = x2 - x1;
        const int h = y2 - y1;
        const int area = w * h;
        if (w > 0 && h > 0 && area > best_area) {
            best_area = area;
            face = {
                .valid = true,
                .x = x1,
                .y = y1,
                .w = w,
                .h = h,
                .score = det.score,
                .frame_w = static_cast<int>(img.width),
                .frame_h = static_cast<int>(img.height),
            };
        }
    }
    heap_caps_free(img.data);
    return face;
}

bool send_pose_to_controller(PoseState state)
{
    state = pose_state_to_controller_state(state);
    if (state == PoseState::UNKNOWN || std::strlen(CONFIG_AILAMP_CAMERA_NODE_CONTROLLER_IP) == 0) {
        return false;
    }

    char url[160];
    const int len = std::snprintf(url,
                                  sizeof(url),
                                  "http://%s/set_pose?state=%s&source=vision",
                                  CONFIG_AILAMP_CAMERA_NODE_CONTROLLER_IP,
                                  pose_state_to_text(state));
    if (len <= 0 || static_cast<size_t>(len) >= sizeof(url)) {
        ESP_LOGE(TAG, "send pose failed: controller url too long");
        return false;
    }

    esp_http_client_config_t config = {};
    config.url = url;
    config.method = HTTP_METHOD_GET;
    config.timeout_ms = 1200;
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (client == nullptr) {
        ESP_LOGE(TAG, "send pose failed: http client init failed");
        return false;
    }

    esp_err_t err = esp_http_client_perform(client);
    const int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);

    if (err == ESP_OK && status >= 200 && status < 300) {
        ESP_LOGI(TAG, "send result to A board success: state=%s status=%d", pose_state_to_text(state), status);
        return true;
    }
    ESP_LOGW(TAG,
             "send result to A board fail: state=%s err=%s status=%d url=%s",
             pose_state_to_text(state),
             esp_err_to_name(err),
             status,
             url);
    return false;
}

void auto_pose_task(void *)
{
    ESP_LOGI(TAG,
             "auto pose task start: controller_ip=%s interval_ms=%d",
             CONFIG_AILAMP_CAMERA_NODE_CONTROLLER_IP,
             CONFIG_AILAMP_CAMERA_NODE_POSE_INTERVAL_MS);

    auto *model = new (std::nothrow) HumanFaceDetect();
    if (model == nullptr) {
        ESP_LOGE(TAG, "auto pose disabled: HumanFaceDetect alloc failed");
        vTaskDelete(nullptr);
        return;
    }
    model->set_score_thr(static_cast<float>(CONFIG_AILAMP_CAMERA_NODE_MIN_FACE_SCORE) / 100.0f, 0);

    PoseStabilityTracker tracker;

    while (true) {
        if (s_reset_baseline_requested) {
            tracker.reset();
            s_reset_baseline_requested = false;
            ESP_LOGW(TAG, "baseline reset requested, waiting for 3 face samples");
        }

        const int64_t start_us = esp_timer_get_time();
        const FaceBox face = detect_largest_face(model);
        const PoseStepResult step = tracker.step(face);

        if (face.valid) {
            ESP_LOGI(TAG,
                     "face detected: bbox x=%d y=%d w=%d h=%d score=%.2f frame=%dx%d",
                     face.x,
                     face.y,
                     face.w,
                     face.h,
                     static_cast<double>(face.score),
                     face.frame_w,
                     face.frame_h);
            if (step.baseline_sample_reset) {
                ESP_LOGI(TAG, "baseline sample reset: face moved too much during calibration");
            }
            if (step.baseline_just_calibrated) {
                const auto &b = tracker.baseline();
                ESP_LOGI(TAG,
                         "baseline calibrated: cx=%.3f cy=%.3f w=%.3f h=%.3f",
                         static_cast<double>(b.center_x),
                         static_cast<double>(b.center_y),
                         static_cast<double>(b.width),
                         static_cast<double>(b.height));
            } else if (tracker.baseline().calibrated) {
                ESP_LOGI(TAG,
                         "pose calc: dx=%.3f dy=%.3f size_ratio=%.3f raw=%s stable=%s count=%d",
                         static_cast<double>(step.calc.dx),
                         static_cast<double>(step.calc.dy),
                         static_cast<double>(step.calc.size_ratio),
                         pose_state_to_text(step.detected),
                         pose_state_to_text(step.stable),
                         step.candidate_count);
            }
        } else if (step.no_face_count >= 5) {
            ESP_LOGW(TAG,
                     "face missing for %d samples, keep stable_pose=%s",
                     step.no_face_count,
                     pose_state_to_text(step.stable));
        }

        if (step.should_report && send_pose_to_controller(step.state_to_report)) {
            tracker.mark_reported(step.state_to_report);
        }

        const int elapsed_ms = static_cast<int>((esp_timer_get_time() - start_us) / 1000);
        const int delay_ms = CONFIG_AILAMP_CAMERA_NODE_POSE_INTERVAL_MS - elapsed_ms;
        vTaskDelay(pdMS_TO_TICKS(delay_ms > 0 ? delay_ms : CONFIG_AILAMP_CAMERA_NODE_POSE_INTERVAL_MS));
    }
}
#endif

esp_err_t index_handler(httpd_req_t *req)
{
    static constexpr const char *html =
        "<!doctype html><html><head><meta charset=\"utf-8\"><title>VisionLamp Camera Node</title></head>"
        "<body><h1>VisionLamp Camera Node</h1><p><a href=\"/stream\">/stream</a> · <a href=\"/reset_baseline\">/reset_baseline</a></p>"
        "<img src=\"/stream\" style=\"max-width:100%;height:auto;background:#000\"></body></html>";
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, html);
}

esp_err_t reset_baseline_handler(httpd_req_t *req)
{
    s_reset_baseline_requested = true;
    static constexpr const char *json = "{\"ok\":true,\"baseline\":\"reset_requested\"}";
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    ESP_LOGW(TAG, "HTTP reset_baseline requested");
    return httpd_resp_sendstr(req, json);
}

esp_err_t stream_handler(httpd_req_t *req)
{
    ESP_LOGI(TAG, "stream client connected");
    httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    const int frame_delay_ms = 1000 / CONFIG_AILAMP_CAMERA_NODE_STREAM_TARGET_FPS;
    char part_header[64];
    esp_err_t res = ESP_OK;

    while (res == ESP_OK) {
        if (xSemaphoreTake(s_camera_mutex, pdMS_TO_TICKS(1000)) != pdTRUE) {
            ESP_LOGW(TAG, "stream frame capture skipped: camera busy");
            vTaskDelay(pdMS_TO_TICKS(frame_delay_ms > 0 ? frame_delay_ms : 1));
            continue;
        }
        camera_fb_t *fb = esp_camera_fb_get();
        if (fb == nullptr) {
            xSemaphoreGive(s_camera_mutex);
            ESP_LOGW(TAG, "camera frame capture failed");
            res = ESP_FAIL;
            break;
        }

        if (fb->format != PIXFORMAT_JPEG) {
            ESP_LOGE(TAG, "camera frame is not JPEG");
            esp_camera_fb_return(fb);
            xSemaphoreGive(s_camera_mutex);
            res = ESP_FAIL;
            break;
        }

        res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, std::strlen(STREAM_BOUNDARY));
        if (res == ESP_OK) {
            const int header_len =
                std::snprintf(part_header, sizeof(part_header), STREAM_PART, static_cast<unsigned>(fb->len));
            res = header_len > 0 && header_len < static_cast<int>(sizeof(part_header))
                      ? httpd_resp_send_chunk(req, part_header, header_len)
                      : ESP_FAIL;
        }
        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(req, reinterpret_cast<const char *>(fb->buf), fb->len);
        }

        esp_camera_fb_return(fb);
        xSemaphoreGive(s_camera_mutex);
        if (frame_delay_ms > 0) {
            vTaskDelay(pdMS_TO_TICKS(frame_delay_ms));
        }
    }

    httpd_resp_send_chunk(req, nullptr, 0);
    ESP_LOGI(TAG, "stream client disconnected");
    return res;
}

esp_err_t stream_server_start()
{
    httpd_config_t index_config = HTTPD_DEFAULT_CONFIG();
    index_config.server_port = 80;
    index_config.ctrl_port = 32768;
    index_config.max_uri_handlers = 3;

    httpd_handle_t index_server = nullptr;
    esp_err_t err = httpd_start(&index_server, &index_config);
    if (err != ESP_OK) {
        return err;
    }

    const httpd_uri_t index_uri = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = index_handler,
        .user_ctx = nullptr,
    };
    ESP_ERROR_CHECK(httpd_register_uri_handler(index_server, &index_uri));

    const httpd_uri_t reset_baseline_uri = {
        .uri = "/reset_baseline",
        .method = HTTP_GET,
        .handler = reset_baseline_handler,
        .user_ctx = nullptr,
    };
    ESP_ERROR_CHECK(httpd_register_uri_handler(index_server, &reset_baseline_uri));

    httpd_config_t stream_config = HTTPD_DEFAULT_CONFIG();
    stream_config.server_port = 81;
    stream_config.ctrl_port = 32769;
    stream_config.max_uri_handlers = 2;
    stream_config.max_open_sockets = 4;
    stream_config.lru_purge_enable = true;
    stream_config.recv_wait_timeout = 5;
    stream_config.send_wait_timeout = 5;
    stream_config.stack_size = 8192;

    httpd_handle_t stream_server = nullptr;
    err = httpd_start(&stream_server, &stream_config);
    if (err != ESP_OK) {
        httpd_stop(index_server);
        return err;
    }

    const httpd_uri_t stream_uri = {
        .uri = "/stream",
        .method = HTTP_GET,
        .handler = stream_handler,
        .user_ctx = nullptr,
    };
    ESP_ERROR_CHECK(httpd_register_uri_handler(stream_server, &stream_uri));
    ESP_LOGI(TAG, "HTTP index: http://%s/", s_ip_addr);
    ESP_LOGI(TAG, "HTTP stream: http://%s:81/stream", s_ip_addr);
    return ESP_OK;
}

} // namespace

extern "C" void app_main(void)
{
    ESP_ERROR_CHECK(init_nvs());
    ESP_ERROR_CHECK(wifi_start());
    s_camera_mutex = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(s_camera_mutex == nullptr ? ESP_ERR_NO_MEM : ESP_OK);
    esp_err_t err = camera_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "camera init failed: %s", esp_err_to_name(err));
        ESP_LOGE(TAG, "stream server not started because camera init failed");
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
    err = stream_server_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "stream server start failed: %s", esp_err_to_name(err));
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
    ESP_LOGI(TAG, "MJPEG stream: http://%s:81/stream", s_ip_addr);

#if CONFIG_AILAMP_CAMERA_NODE_AUTO_POSE_ENABLE
    BaseType_t pose_ok = xTaskCreatePinnedToCore(auto_pose_task, "auto_pose_task", 12 * 1024, nullptr, 2, nullptr, 1);
    if (pose_ok != pdPASS) {
        ESP_LOGE(TAG, "auto pose task start failed");
    }
#else
    ESP_LOGW(TAG, "auto pose task disabled by menuconfig");
#endif

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
