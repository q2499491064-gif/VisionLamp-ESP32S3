#pragma once

#include <cstdint>

#include "led_mixer.hpp"

enum class control_mode_t {
    NORMAL,
    FUZZY_ADJUST,
    ALERT,
    SENSOR_INVALID,
};

enum class distance_light_state_t {
    UNKNOWN,
    VERY_NEAR,
    NEAR,
    NORMAL,
    FAR,
};

enum class pose_debug_state_t {
    NORMAL,
    HEAD_DOWN,
    HEAD_UP,
    DEVIATION,
    YAW_LEFT,
    YAW_RIGHT,
    TILT_LEFT,
    TILT_RIGHT,
};

enum class pose_input_source_t {
    MANUAL_DEBUG,
    AUTO_VISION,
    DEMO_CAROUSEL,
};

struct PostureScoreInput {
    bool range_valid;
    bool face_valid;
    bool target_present_by_range;
    uint16_t filtered_distance_mm;
    float filtered_pitch;
    float filtered_yaw;
    float filtered_roll;
    float face_center_x_norm;
    float face_center_y_norm;
    uint32_t face_lost_ms;
    uint32_t bad_posture_ms;
};

struct PostureScoreBreakdown {
    float total;
    float pitch;
    float distance;
    float yaw;
    float roll;
    float center;
    float face_lost;
    float duration;
};

struct DistancePoseLightOutput {
    float warm_pwm;
    float cool_pwm;
    float warm_ratio;
    float cool_ratio;
    float target_brightness;
    float target_cct_k;
    const char *reason;
};

class DistanceDebounceFilter {
public:
    static constexpr uint8_t kRequiredCount = 3;

    DistanceDebounceFilter() = default;
    void reset();
    distance_light_state_t update(distance_light_state_t raw_state, bool valid);
    distance_light_state_t stable_state() const { return stable_; }
    uint8_t debounce_count() const { return count_; }

private:
    distance_light_state_t stable_ = distance_light_state_t::UNKNOWN;
    distance_light_state_t candidate_ = distance_light_state_t::UNKNOWN;
    uint8_t count_ = 0;
};

class DistanceEmaFilter {
public:
    static constexpr float kBaseAlpha = 0.3f;
    static constexpr uint16_t kJumpRejectMm = 300;

    DistanceEmaFilter() = default;
    void reset();
    uint16_t update(uint16_t distance_mm, bool usable);
    bool initialized() const { return initialized_; }

private:
    bool initialized_ = false;
    float filtered_ = 0.0f;
};

float control_clampf(float value, float low, float high);
float control_linear_range(float value, float low, float high, float out_low, float out_high);
float control_rate_limit(float current, float target, float max_step);

PostureScoreBreakdown compute_posture_score_pure(const PostureScoreInput &input);
float compute_fuzzy_level(float posture_score);

distance_light_state_t classify_distance_light_state(uint16_t distance_mm);
void distance_light_target_for_state(distance_light_state_t state, float *warm, float *cool);
void apply_pose_debug_adjustment(pose_debug_state_t pose_state,
                                 distance_light_state_t distance_state,
                                 float *warm,
                                 float *cool,
                                 const char **reason);
void apply_distance_light_limits(float *warm, float *cool);
DistancePoseLightOutput compute_distance_pose_light(bool distance_valid,
                                                    distance_light_state_t stable_state,
                                                    pose_debug_state_t pose_state);

const char *control_mode_to_text(control_mode_t mode);
const char *distance_light_state_to_text(distance_light_state_t state);
const char *pose_debug_state_to_text(pose_debug_state_t state);
const char *pose_input_source_to_text(pose_input_source_t source);
bool pose_debug_state_from_text(const char *text, pose_debug_state_t *out);
