#include "control_logic.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace {

constexpr float kBaselinePitchDeg = 5.0f;
constexpr uint32_t kPostureHoldMs = 1000;
constexpr float kDistanceLightMaxWarmPwm = AILAMP_LED_SAFE_TEST_PWM_LIMIT;
constexpr float kDistanceLightMaxCoolPwm = AILAMP_LED_SAFE_TEST_PWM_LIMIT;
constexpr float kDistanceLightTotalPwmLimit = AILAMP_LED_TOTAL_PWM_LIMIT;

} // namespace

float control_clampf(float value, float low, float high)
{
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

float control_linear_range(float value, float low, float high, float out_low, float out_high)
{
    if (value <= low) {
        return out_low;
    }
    if (value >= high) {
        return out_high;
    }
    const float ratio = (value - low) / (high - low);
    return out_low + (out_high - out_low) * ratio;
}

float control_rate_limit(float current, float target, float max_step)
{
    if (target > current + max_step) {
        return current + max_step;
    }
    if (target < current - max_step) {
        return current - max_step;
    }
    return target;
}

void DistanceDebounceFilter::reset()
{
    stable_ = distance_light_state_t::UNKNOWN;
    candidate_ = distance_light_state_t::UNKNOWN;
    count_ = 0;
}

distance_light_state_t DistanceDebounceFilter::update(distance_light_state_t raw_state, bool valid)
{
    if (!valid) {
        reset();
        return stable_;
    }

    if (stable_ == distance_light_state_t::UNKNOWN) {
        stable_ = raw_state;
        candidate_ = raw_state;
        count_ = 0;
        return stable_;
    }

    if (raw_state == stable_) {
        candidate_ = raw_state;
        count_ = 0;
        return stable_;
    }

    if (raw_state != candidate_) {
        candidate_ = raw_state;
        count_ = 1;
    } else if (count_ < kRequiredCount) {
        count_++;
    }

    if (count_ >= kRequiredCount) {
        stable_ = raw_state;
        count_ = 0;
    }

    return stable_;
}

void DistanceEmaFilter::reset()
{
    initialized_ = false;
    filtered_ = 0.0f;
}

uint16_t DistanceEmaFilter::update(uint16_t distance_mm, bool usable)
{
    if (!usable || distance_mm == 0) {
        return initialized_ ? static_cast<uint16_t>(std::lround(filtered_)) : 0;
    }

    if (!initialized_) {
        filtered_ = static_cast<float>(distance_mm);
        initialized_ = true;
        return distance_mm;
    }

    const float delta = std::fabs(static_cast<float>(distance_mm) - filtered_);
    const float alpha = delta > kJumpRejectMm ? kBaseAlpha * 0.25f : kBaseAlpha;
    filtered_ = alpha * static_cast<float>(distance_mm) + (1.0f - alpha) * filtered_;
    return static_cast<uint16_t>(std::lround(filtered_));
}

PostureScoreBreakdown compute_posture_score_pure(const PostureScoreInput &input)
{
    PostureScoreBreakdown score = {};

    const float distance = static_cast<float>(input.filtered_distance_mm);
    if (input.range_valid && input.filtered_distance_mm > 0) {
        if (distance < 300.0f) {
            score.distance = 35.0f;
        } else if (distance < 400.0f) {
            score.distance = control_linear_range(distance, 300.0f, 400.0f, 35.0f, 0.0f);
        } else if (distance <= 650.0f) {
            score.distance = 0.0f;
        } else if (distance <= 900.0f) {
            score.distance = control_linear_range(distance, 650.0f, 900.0f, 0.0f, 10.0f);
        }
    }

    const float abs_pitch = std::fabs(input.filtered_pitch - kBaselinePitchDeg);
    if (abs_pitch > 30.0f) {
        score.pitch = 35.0f;
    } else {
        score.pitch = control_linear_range(abs_pitch, 12.0f, 30.0f, 0.0f, 35.0f);
    }

    const float abs_yaw = std::fabs(input.filtered_yaw);
    score.yaw = abs_yaw > 35.0f ? 10.0f : control_linear_range(abs_yaw, 15.0f, 35.0f, 0.0f, 10.0f);

    const float abs_roll = std::fabs(input.filtered_roll);
    score.roll = abs_roll > 25.0f ? 10.0f : control_linear_range(abs_roll, 10.0f, 25.0f, 0.0f, 10.0f);

    const float center_x = control_clampf(input.face_center_x_norm, 0.0f, 1.0f);
    const float center_y = control_clampf(input.face_center_y_norm, 0.0f, 1.0f);
    const float center_offset = std::sqrt((center_x - 0.5f) * (center_x - 0.5f) +
                                          (center_y - 0.5f) * (center_y - 0.5f));
    score.center = center_offset > 0.60f ? 10.0f : control_linear_range(center_offset, 0.25f, 0.60f, 0.0f, 10.0f);

    if (!input.face_valid && input.target_present_by_range) {
        if (input.face_lost_ms >= 1500) {
            score.face_lost = 40.0f;
        } else if (input.face_lost_ms >= 800) {
            score.face_lost = control_linear_range(static_cast<float>(input.face_lost_ms), 800.0f, 1500.0f, 10.0f, 25.0f);
        }
    }

    score.duration = input.bad_posture_ms >= kPostureHoldMs ? 10.0f : 0.0f;
    score.total = control_clampf(score.pitch + score.distance + score.yaw + score.roll +
                                     score.center + score.face_lost + score.duration,
                                 0.0f,
                                 100.0f);
    return score;
}

float compute_fuzzy_level(float posture_score)
{
    return control_clampf((posture_score - 30.0f) / 40.0f, 0.0f, 1.0f);
}

distance_light_state_t classify_distance_light_state(uint16_t distance_mm)
{
    if (distance_mm <= 300) {
        return distance_light_state_t::VERY_NEAR;
    }
    if (distance_mm <= 450) {
        return distance_light_state_t::NEAR;
    }
    if (distance_mm <= 650) {
        return distance_light_state_t::NORMAL;
    }
    return distance_light_state_t::FAR;
}

void distance_light_target_for_state(distance_light_state_t state, float *warm, float *cool)
{
    if (warm == nullptr || cool == nullptr) {
        return;
    }

    switch (state) {
    case distance_light_state_t::VERY_NEAR:
        *warm = 0.005f;
        *cool = 0.0002f;
        break;
    case distance_light_state_t::NEAR:
        *warm = 0.0038f;
        *cool = 0.0008f;
        break;
    case distance_light_state_t::NORMAL:
        *warm = 0.0026f;
        *cool = 0.0026f;
        break;
    case distance_light_state_t::FAR:
        *warm = 0.0015f;
        *cool = 0.0035f;
        break;
    case distance_light_state_t::UNKNOWN:
    default:
        *warm = 0.0f;
        *cool = 0.0f;
        break;
    }
}

void apply_pose_debug_adjustment(pose_debug_state_t pose_state,
                                 distance_light_state_t distance_state,
                                 float *warm,
                                 float *cool,
                                 const char **reason)
{
    if (warm == nullptr || cool == nullptr || reason == nullptr) {
        return;
    }

    switch (pose_state) {
    case pose_debug_state_t::NORMAL:
        *reason = "pose_normal";
        break;
    case pose_debug_state_t::HEAD_DOWN:
        if (distance_state == distance_light_state_t::VERY_NEAR) {
            *warm = 0.005f;
            *cool = 0.0002f;
            *reason = "pose_head_down_warm_boost";
        } else {
            *warm = std::max(*warm, 0.0045f);
            *cool = std::min(*cool, 0.0005f);
            *reason = "pose_head_down_warm_boost";
        }
        break;
    case pose_debug_state_t::DEVIATION:
    case pose_debug_state_t::HEAD_UP:
    case pose_debug_state_t::YAW_LEFT:
    case pose_debug_state_t::YAW_RIGHT:
    case pose_debug_state_t::TILT_LEFT:
    case pose_debug_state_t::TILT_RIGHT:
        if (distance_state != distance_light_state_t::VERY_NEAR) {
            *warm = std::max(*warm, 0.0038f);
            *cool = std::min(*cool, 0.0008f);
        }
        *reason = "pose_deviation_warm_hint";
        break;
    }
}

void apply_distance_light_limits(float *warm, float *cool)
{
    if (warm == nullptr || cool == nullptr) {
        return;
    }

    *warm = control_clampf(*warm, 0.0f, kDistanceLightMaxWarmPwm);
    *cool = control_clampf(*cool, 0.0f, kDistanceLightMaxCoolPwm);

    const float total = *warm + *cool;
    if (total > kDistanceLightTotalPwmLimit && total > 0.0f) {
        const float scale = kDistanceLightTotalPwmLimit / total;
        *warm *= scale;
        *cool *= scale;
    }
}

DistancePoseLightOutput compute_distance_pose_light(bool distance_valid,
                                                    distance_light_state_t stable_state,
                                                    pose_debug_state_t pose_state)
{
    DistancePoseLightOutput out = {};
    float warm = 0.0f;
    float cool = 0.0f;
    const char *reason = "distance_invalid";

    if (distance_valid) {
        distance_light_target_for_state(stable_state, &warm, &cool);
        apply_pose_debug_adjustment(pose_state, stable_state, &warm, &cool, &reason);
    }
    apply_distance_light_limits(&warm, &cool);

    const float total = warm + cool;
    out.warm_pwm = warm;
    out.cool_pwm = cool;
    out.warm_ratio = total > 0.0f ? warm / total : 0.0f;
    out.cool_ratio = total > 0.0f ? cool / total : 0.0f;
    out.target_brightness = total;
    out.target_cct_k = total > 0.0f
                           ? static_cast<float>(std::lround(out.warm_ratio * AILAMP_COB_WARM_CCT_K +
                                                            out.cool_ratio * AILAMP_COB_COOL_CCT_K))
                           : 0.0f;
    out.reason = reason;
    return out;
}

const char *control_mode_to_text(control_mode_t mode)
{
    switch (mode) {
    case control_mode_t::NORMAL:
        return "NORMAL";
    case control_mode_t::FUZZY_ADJUST:
        return "FUZZY_ADJUST";
    case control_mode_t::ALERT:
        return "ALERT";
    case control_mode_t::SENSOR_INVALID:
    default:
        return "SENSOR_INVALID";
    }
}

const char *distance_light_state_to_text(distance_light_state_t state)
{
    switch (state) {
    case distance_light_state_t::VERY_NEAR:
        return "VERY_NEAR";
    case distance_light_state_t::NEAR:
        return "NEAR";
    case distance_light_state_t::NORMAL:
        return "NORMAL";
    case distance_light_state_t::FAR:
        return "FAR";
    case distance_light_state_t::UNKNOWN:
    default:
        return "UNKNOWN";
    }
}

const char *pose_debug_state_to_text(pose_debug_state_t state)
{
    switch (state) {
    case pose_debug_state_t::NORMAL:
        return "NORMAL";
    case pose_debug_state_t::HEAD_DOWN:
        return "HEAD_DOWN";
    case pose_debug_state_t::HEAD_UP:
    case pose_debug_state_t::DEVIATION:
    case pose_debug_state_t::YAW_LEFT:
    case pose_debug_state_t::YAW_RIGHT:
    case pose_debug_state_t::TILT_LEFT:
    case pose_debug_state_t::TILT_RIGHT:
        return "DEVIATION";
    }
    return "NORMAL";
}

const char *pose_input_source_to_text(pose_input_source_t source)
{
    switch (source) {
    case pose_input_source_t::DEMO_CAROUSEL:
        return "DEMO_CAROUSEL";
    case pose_input_source_t::AUTO_VISION:
        return "AUTO_VISION";
    case pose_input_source_t::MANUAL_DEBUG:
    default:
        return "MANUAL_DEBUG";
    }
}

bool pose_debug_state_from_text(const char *text, pose_debug_state_t *out)
{
    if (text == nullptr || out == nullptr) {
        return false;
    }
    if (std::strcmp(text, "NORMAL") == 0) {
        *out = pose_debug_state_t::NORMAL;
    } else if (std::strcmp(text, "HEAD_DOWN") == 0) {
        *out = pose_debug_state_t::HEAD_DOWN;
    } else if (std::strcmp(text, "HEAD_UP") == 0 ||
               std::strcmp(text, "DEVIATION") == 0 ||
               std::strcmp(text, "YAW_LEFT") == 0 ||
               std::strcmp(text, "YAW_RIGHT") == 0 ||
               std::strcmp(text, "TILT_LEFT") == 0 ||
               std::strcmp(text, "TILT_RIGHT") == 0) {
        *out = pose_debug_state_t::DEVIATION;
    } else {
        return false;
    }
    return true;
}
