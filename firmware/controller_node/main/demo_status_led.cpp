#include "demo_status_led.hpp"

#include "driver/ledc.h"
#include "esp_log.h"
#include "hal/gpio_types.h"

#ifndef AILAMP_DEMO_STATUS_LED_ENABLE
#define AILAMP_DEMO_STATUS_LED_ENABLE 1
#endif

#ifndef AILAMP_DEMO_STATUS_LED_GPIO
#define AILAMP_DEMO_STATUS_LED_GPIO GPIO_NUM_3
#endif

#ifndef AILAMP_DEMO_STATUS_LED_DUTY_PERCENT
#define AILAMP_DEMO_STATUS_LED_DUTY_PERCENT 8
#endif

namespace {

constexpr const char *TAG = "demo_status_led";
constexpr ledc_mode_t kLedcMode = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t kLedcTimer = LEDC_TIMER_2;
constexpr ledc_channel_t kLedcChannel = LEDC_CHANNEL_2;
constexpr ledc_timer_bit_t kLedcResolution = LEDC_TIMER_10_BIT;
constexpr uint32_t kLedcMaxDuty = (1U << 10) - 1U;
constexpr uint32_t kLedcFreqHz = 1000;
constexpr uint32_t kLowPowerDuty =
    (kLedcMaxDuty * AILAMP_DEMO_STATUS_LED_DUTY_PERCENT) / 100U;

bool s_initialized = false;
bool s_active = false;

esp_err_t write_duty(uint32_t duty)
{
    esp_err_t err = ledc_set_duty(kLedcMode, kLedcChannel, duty);
    if (err != ESP_OK) {
        return err;
    }
    return ledc_update_duty(kLedcMode, kLedcChannel);
}

} // namespace

esp_err_t demo_status_led_init()
{
#if AILAMP_DEMO_STATUS_LED_ENABLE
    if (s_initialized) {
        return ESP_OK;
    }

    ledc_timer_config_t timer = {};
    timer.speed_mode = kLedcMode;
    timer.duty_resolution = kLedcResolution;
    timer.timer_num = kLedcTimer;
    timer.freq_hz = kLedcFreqHz;
    timer.clk_cfg = LEDC_AUTO_CLK;
    esp_err_t err = ledc_timer_config(&timer);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "status green LED timer init failed: %s", esp_err_to_name(err));
        return err;
    }

    ledc_channel_config_t channel = {};
    channel.gpio_num = static_cast<int>(AILAMP_DEMO_STATUS_LED_GPIO);
    channel.speed_mode = kLedcMode;
    channel.channel = kLedcChannel;
    channel.intr_type = LEDC_INTR_DISABLE;
    channel.timer_sel = kLedcTimer;
    channel.duty = 0;
    channel.hpoint = 0;
    err = ledc_channel_config(&channel);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "status green LED channel init failed: %s", esp_err_to_name(err));
        return err;
    }

    s_initialized = true;
    s_active = false;
    ESP_LOGI(TAG,
             "demo pre-change green LED enabled on GPIO%d duty=%lu/%lu",
             static_cast<int>(AILAMP_DEMO_STATUS_LED_GPIO),
             static_cast<unsigned long>(kLowPowerDuty),
             static_cast<unsigned long>(kLedcMaxDuty));
    return ESP_OK;
#else
    return ESP_OK;
#endif
}

void demo_status_led_set_prechange(bool active)
{
#if AILAMP_DEMO_STATUS_LED_ENABLE
    if (!s_initialized && demo_status_led_init() != ESP_OK) {
        return;
    }

    if (active == s_active) {
        return;
    }

    const esp_err_t err = write_duty(active ? kLowPowerDuty : 0);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "status green LED duty update failed: %s", esp_err_to_name(err));
        return;
    }
    s_active = active;
#else
    (void)active;
#endif
}

void demo_status_led_update_prechange(uint32_t phase_ms, uint32_t slot_ms, uint32_t lead_ms)
{
    const bool active = slot_ms > lead_ms && phase_ms >= (slot_ms - lead_ms);
    demo_status_led_set_prechange(active);
}
