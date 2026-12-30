#include "esp_camera.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "control_policy.hpp"
#include "demo_status_led.hpp"
#include "face_http_result.hpp"
#include "fusion_state.hpp"
#include "http_stream_server.hpp"
#include "led_output.hpp"
#include "nvs_flash.h"
#include "range_sensor.hpp"
#include "wifi_app.hpp"

#ifndef CONFIG_AILAMP_STAGE2B_HTTP_PREVIEW
#define CONFIG_AILAMP_STAGE2B_HTTP_PREVIEW 1
#endif

#ifndef CONFIG_AILAMP_STAGE2C_FACE_HTTP_RESULT
#define CONFIG_AILAMP_STAGE2C_FACE_HTTP_RESULT 1
#endif

#ifndef CONFIG_AILAMP_POSE_DEMO_CAROUSEL
#define CONFIG_AILAMP_POSE_DEMO_CAROUSEL 0
#endif

#ifndef AILAMP_CAMERA_HTTP_ISOLATION_TEST
#define AILAMP_CAMERA_HTTP_ISOLATION_TEST 1
#endif

#ifndef AILAMP_LOCAL_CAMERA_ENABLE
#define AILAMP_LOCAL_CAMERA_ENABLE 0
#endif

#ifndef AILAMP_FACE_DETECT_ENABLE
#define AILAMP_FACE_DETECT_ENABLE 0
#endif

#ifndef AILAMP_POSE_RECOGNITION_MODE
#define AILAMP_POSE_RECOGNITION_MODE 0
#endif

static const char *TAG = "visionlamp_main";

static void hold_forever()
{
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

static esp_err_t init_nvs()
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    return err;
}

#if AILAMP_LOCAL_CAMERA_ENABLE
static constexpr int CAMERA_INIT_MAX_RETRY = 3;
static constexpr int CAMERA_INIT_RETRY_DELAY_MS = 200;

static esp_err_t init_local_camera()
{
    ESP_LOGI(TAG, "local camera init start");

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
        .jpeg_quality = 15,
        .fb_count = 1,
#if CONFIG_SPIRAM
        .fb_location = CAMERA_FB_IN_PSRAM,
#else
        .fb_location = CAMERA_FB_IN_DRAM,
#endif
        .grab_mode = CAMERA_GRAB_WHEN_EMPTY,
        .sccb_i2c_port = 0,
    };

    esp_err_t err = ESP_FAIL;
    for (int attempt = 1; attempt <= CAMERA_INIT_MAX_RETRY; ++attempt) {
        err = esp_camera_init(&camera_config);
        if (err == ESP_OK) {
            break;
        }
        ESP_LOGW(TAG,
                 "local camera init attempt %d/%d failed: %s",
                 attempt,
                 CAMERA_INIT_MAX_RETRY,
                 esp_err_to_name(err));
        esp_camera_deinit();
        vTaskDelay(pdMS_TO_TICKS(CAMERA_INIT_RETRY_DELAY_MS));
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "local camera init failed: %s", esp_err_to_name(err));
        return err;
    }
#if CONFIG_SPIRAM
    err = esp_camera_set_psram_mode(true);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "local camera psram mode failed: %s", esp_err_to_name(err));
        esp_camera_deinit();
        return err;
    }
#endif

    sensor_t *sensor = esp_camera_sensor_get();
    if (sensor != nullptr) {
        sensor->set_pixformat(sensor, PIXFORMAT_JPEG);
        sensor->set_framesize(sensor, FRAMESIZE_QQVGA);
        sensor->set_quality(sensor, 15);
        sensor->set_gain_ctrl(sensor, 1);
        sensor->set_exposure_ctrl(sensor, 1);
        sensor->set_whitebal(sensor, 1);
    }

    ESP_LOGI(TAG, "local camera init ok");
    return ESP_OK;
}
#endif

extern "C" void app_main(void)
{
    vTaskPrioritySet(xTaskGetCurrentTaskHandle(), 5);
    ESP_LOGI(TAG,
             "VisionLamp controller node boot (pose_mode=%s)",
#if CONFIG_AILAMP_POSE_DEMO_CAROUSEL
             "DEMO_CAROUSEL"
#else
             "DUAL_NODE_VISION"
#endif
    );

    esp_err_t err = init_nvs();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs init failed: %s", esp_err_to_name(err));
        hold_forever();
    }

#if !AILAMP_LOCAL_CAMERA_ENABLE
    ESP_LOGI(TAG, "local camera disabled; using external B-board camera node for vision and MJPEG preview");
#elif AILAMP_CAMERA_HTTP_ISOLATION_TEST
    err = init_local_camera();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "local camera init failed (%s); HTTP and distance light control continue", esp_err_to_name(err));
    }
#else
    err = init_local_camera();
    if (err != ESP_OK) {
        hold_forever();
    }
#endif

    err = led_output_init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "LED PWM output init failed, controller continues: %s", esp_err_to_name(err));
    }
    led_output_task_start();

#if CONFIG_AILAMP_POSE_DEMO_CAROUSEL
    err = demo_status_led_init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "demo status LED init failed, controller continues: %s", esp_err_to_name(err));
    }
#endif

    err = wifi_app_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "wifi init/connect failed");
        ESP_LOGE(TAG, "run: idf.py menuconfig -> VisionLamp Controller Node -> set Wi-Fi SSID/password");
        hold_forever();
    }

    if (!fusion_state_init()) {
        ESP_LOGW(TAG, "fusion state init failed, controller continues without fusion task");
    }

    if (!control_policy_init()) {
        ESP_LOGW(TAG, "control policy init failed, controller continues without control task");
    }

    err = http_stream_server_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "http server start failed");
        hold_forever();
    }

#if CONFIG_AILAMP_STAGE2C_FACE_HTTP_RESULT && AILAMP_FACE_DETECT_ENABLE && AILAMP_POSE_RECOGNITION_MODE
    err = face_http_result_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "local face detect task start failed: %s", esp_err_to_name(err));
    }
#endif

    const bool range_init_ok = range_sensor_init();
    if (range_init_ok) {
        ESP_LOGI(TAG, "VL53L1X range sensor init ok");
    } else {
        ESP_LOGW(TAG, "VL53L1X range sensor init failed, distance task will keep retrying");
    }
    range_sensor_start_task();

    hold_forever();
}
