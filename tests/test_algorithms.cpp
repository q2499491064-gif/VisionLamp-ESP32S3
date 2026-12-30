#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "control_logic.hpp"
#include "face_pose.hpp"
#include "led_mixer.hpp"
#include "pose_classifier.hpp"
#include "pose_filter.hpp"

namespace {

int g_passed = 0;
int g_failed = 0;

void expect_true(bool cond, const char *expr, int line)
{
    if (cond) {
        g_passed++;
    } else {
        g_failed++;
        std::fprintf(stderr, "FAIL [line %d]: %s\n", line, expr);
    }
}

void expect_near(float actual, float expected, float eps, const char *label, int line)
{
    const bool ok = std::isfinite(actual) && std::fabs(actual - expected) <= eps;
    if (ok) {
        g_passed++;
    } else {
        g_failed++;
        std::fprintf(stderr,
                     "FAIL [line %d]: %s expected=%.6f actual=%.6f (eps=%.6f)\n",
                     line,
                     label,
                     static_cast<double>(expected),
                     static_cast<double>(actual),
                     static_cast<double>(eps));
    }
}

#define EXPECT_TRUE(cond) expect_true((cond), #cond, __LINE__)
#define EXPECT_NEAR(actual, expected, eps) expect_near((actual), (expected), (eps), #actual, __LINE__)

void test_led_mixer()
{
    LedMixOutput out = {};
    EXPECT_TRUE(!led_mixer_calculate(nullptr, &out));
    LedMixInput in = {0.5f, 4600};
    EXPECT_TRUE(!led_mixer_calculate(&in, nullptr));

    // Midpoint CCT: (2700 + 6500) / 2 = 4600K -> 50% warm / 50% cool, clipped to 0.006 total -> 0.003 / 0.003
    EXPECT_TRUE(led_mixer_calculate(&in, &out));
    EXPECT_TRUE(out.valid);
    EXPECT_TRUE(out.clipped);
    EXPECT_TRUE(out.safe_test_limited);
    EXPECT_NEAR(out.warm_ratio, 0.5f, 1e-4f);
    EXPECT_NEAR(out.cool_ratio, 0.5f, 1e-4f);
    EXPECT_NEAR(out.warm_pwm, 0.003f, 1e-5f);
    EXPECT_NEAR(out.cool_pwm, 0.003f, 1e-5f);

    // Pure warm boundary (below 2700K clamped to 2700K), capped by per-channel safe limit 0.005
    LedMixInput warm_in = {1.0f, 1800};
    EXPECT_TRUE(led_mixer_calculate(&warm_in, &out));
    EXPECT_TRUE(out.cct_limited == AILAMP_COB_WARM_CCT_K);
    EXPECT_NEAR(out.warm_ratio, 1.0f, 1e-4f);
    EXPECT_NEAR(out.cool_ratio, 0.0f, 1e-4f);
    EXPECT_NEAR(out.warm_pwm, AILAMP_LED_SAFE_TEST_PWM_LIMIT, 1e-5f);
    EXPECT_NEAR(out.cool_pwm, 0.0f, 1e-5f);

    // Pure cool boundary (above 6500K clamped to 6500K)
    LedMixInput cool_in = {0.004f, 9000};
    EXPECT_TRUE(led_mixer_calculate(&cool_in, &out));
    EXPECT_TRUE(out.cct_limited == AILAMP_COB_COOL_CCT_K);
    EXPECT_TRUE(!out.clipped);
    EXPECT_NEAR(out.warm_pwm, 0.0f, 1e-5f);
    EXPECT_NEAR(out.cool_pwm, 0.004f, 1e-5f);

    // NaN / negative brightness sanitized cleanly
    LedMixInput nan_in = {std::nanf(""), 5000};
    EXPECT_TRUE(led_mixer_calculate(&nan_in, &out));
    EXPECT_NEAR(out.warm_pwm, 0.0f, 1e-6f);
    EXPECT_NEAR(out.cool_pwm, 0.0f, 1e-6f);
}

void test_distance_classification_debounce_and_ema()
{
    EXPECT_TRUE(classify_distance_light_state(180) == distance_light_state_t::VERY_NEAR);
    EXPECT_TRUE(classify_distance_light_state(300) == distance_light_state_t::VERY_NEAR);
    EXPECT_TRUE(classify_distance_light_state(301) == distance_light_state_t::NEAR);
    EXPECT_TRUE(classify_distance_light_state(450) == distance_light_state_t::NEAR);
    EXPECT_TRUE(classify_distance_light_state(451) == distance_light_state_t::NORMAL);
    EXPECT_TRUE(classify_distance_light_state(650) == distance_light_state_t::NORMAL);
    EXPECT_TRUE(classify_distance_light_state(651) == distance_light_state_t::FAR);

    // Debounce requires 3 consecutive samples to switch, ignores transient glitches
    DistanceDebounceFilter debounce;
    EXPECT_TRUE(debounce.update(distance_light_state_t::NORMAL, true) == distance_light_state_t::NORMAL);
    EXPECT_TRUE(debounce.update(distance_light_state_t::VERY_NEAR, true) == distance_light_state_t::NORMAL);
    EXPECT_TRUE(debounce.debounce_count() == 1);
    EXPECT_TRUE(debounce.update(distance_light_state_t::VERY_NEAR, true) == distance_light_state_t::NORMAL);
    EXPECT_TRUE(debounce.debounce_count() == 2);
    // Transient glitch back to NORMAL resets counter
    EXPECT_TRUE(debounce.update(distance_light_state_t::NORMAL, true) == distance_light_state_t::NORMAL);
    EXPECT_TRUE(debounce.debounce_count() == 0);
    // 3 consecutive NEAR samples commit transition
    EXPECT_TRUE(debounce.update(distance_light_state_t::NEAR, true) == distance_light_state_t::NORMAL);
    EXPECT_TRUE(debounce.update(distance_light_state_t::NEAR, true) == distance_light_state_t::NORMAL);
    EXPECT_TRUE(debounce.update(distance_light_state_t::NEAR, true) == distance_light_state_t::NEAR);
    EXPECT_TRUE(debounce.debounce_count() == 0);
    // Invalid reading resets immediately to UNKNOWN
    EXPECT_TRUE(debounce.update(distance_light_state_t::NEAR, false) == distance_light_state_t::UNKNOWN);

    // Distance EMA filter with >300mm jump rejection
    DistanceEmaFilter ema;
    EXPECT_TRUE(ema.update(0, false) == 0);
    EXPECT_TRUE(ema.update(500, true) == 500);
    // Small delta (100mm <= 300mm): alpha = 0.3 -> 0.3*400 + 0.7*500 = 470
    EXPECT_TRUE(ema.update(400, true) == 470);
    // Large jump (530mm > 300mm): alpha = 0.075 -> 0.075*1000 + 0.925*470 = 509.75 -> 510
    EXPECT_TRUE(ema.update(1000, true) == 510);
    // Invalid reading holds last filtered value
    EXPECT_TRUE(ema.update(0, false) == 510);
}

void test_fusion_light_and_posture_score()
{
    // Invalid distance -> off
    const auto invalid = compute_distance_pose_light(false, distance_light_state_t::NORMAL, pose_debug_state_t::HEAD_DOWN);
    EXPECT_NEAR(invalid.warm_pwm, 0.0f, 1e-6f);
    EXPECT_NEAR(invalid.cool_pwm, 0.0f, 1e-6f);
    EXPECT_TRUE(std::strcmp(invalid.reason, "distance_invalid") == 0);

    // NORMAL distance + NORMAL pose -> balanced white
    const auto normal = compute_distance_pose_light(true, distance_light_state_t::NORMAL, pose_debug_state_t::NORMAL);
    EXPECT_NEAR(normal.warm_pwm, 0.0026f, 1e-5f);
    EXPECT_NEAR(normal.cool_pwm, 0.0026f, 1e-5f);
    EXPECT_NEAR(normal.warm_ratio, 0.5f, 1e-4f);
    EXPECT_TRUE(std::strcmp(normal.reason, "pose_normal") == 0);

    // NORMAL distance + HEAD_DOWN -> strong warm boost
    const auto head_down = compute_distance_pose_light(true, distance_light_state_t::NORMAL, pose_debug_state_t::HEAD_DOWN);
    EXPECT_NEAR(head_down.warm_pwm, 0.0045f, 1e-5f);
    EXPECT_NEAR(head_down.cool_pwm, 0.0005f, 1e-5f);
    EXPECT_TRUE(head_down.warm_ratio > 0.85f);
    EXPECT_TRUE(std::strcmp(head_down.reason, "pose_head_down_warm_boost") == 0);

    // NORMAL distance + DEVIATION -> warm hint
    const auto deviation = compute_distance_pose_light(true, distance_light_state_t::NORMAL, pose_debug_state_t::DEVIATION);
    EXPECT_NEAR(deviation.warm_pwm, 0.0038f, 1e-5f);
    EXPECT_NEAR(deviation.cool_pwm, 0.0008f, 1e-5f);
    EXPECT_TRUE(std::strcmp(deviation.reason, "pose_deviation_warm_hint") == 0);

    // VERY_NEAR distance + DEVIATION preserves VERY_NEAR strong warm alert
    const auto very_near = compute_distance_pose_light(true, distance_light_state_t::VERY_NEAR, pose_debug_state_t::DEVIATION);
    EXPECT_NEAR(very_near.warm_pwm, 0.0050f, 1e-5f);
    EXPECT_NEAR(very_near.cool_pwm, 0.0002f, 1e-5f);

    // FAR distance + NORMAL pose -> cooler white
    const auto far = compute_distance_pose_light(true, distance_light_state_t::FAR, pose_debug_state_t::NORMAL);
    EXPECT_TRUE(far.cool_pwm > far.warm_pwm);

    // Safety invariant across all distance x pose combinations
    const distance_light_state_t dists[] = {
        distance_light_state_t::VERY_NEAR,
        distance_light_state_t::NEAR,
        distance_light_state_t::NORMAL,
        distance_light_state_t::FAR,
    };
    const pose_debug_state_t poses[] = {
        pose_debug_state_t::NORMAL,
        pose_debug_state_t::HEAD_DOWN,
        pose_debug_state_t::HEAD_UP,
        pose_debug_state_t::DEVIATION,
    };
    for (auto d : dists) {
        for (auto p : poses) {
            const auto out = compute_distance_pose_light(true, d, p);
            EXPECT_TRUE(out.warm_pwm >= 0.0f && out.warm_pwm <= AILAMP_LED_SAFE_TEST_PWM_LIMIT + 1e-6f);
            EXPECT_TRUE(out.cool_pwm >= 0.0f && out.cool_pwm <= AILAMP_LED_SAFE_TEST_PWM_LIMIT + 1e-6f);
            EXPECT_TRUE(out.warm_pwm + out.cool_pwm <= AILAMP_LED_TOTAL_PWM_LIMIT + 1e-6f);
        }
    }

    // Text parser checks (including legacy aliases mapped to DEVIATION)
    pose_debug_state_t parsed = pose_debug_state_t::NORMAL;
    EXPECT_TRUE(pose_debug_state_from_text("NORMAL", &parsed) && parsed == pose_debug_state_t::NORMAL);
    EXPECT_TRUE(pose_debug_state_from_text("HEAD_DOWN", &parsed) && parsed == pose_debug_state_t::HEAD_DOWN);
    EXPECT_TRUE(pose_debug_state_from_text("DEVIATION", &parsed) && parsed == pose_debug_state_t::DEVIATION);
    EXPECT_TRUE(pose_debug_state_from_text("HEAD_UP", &parsed) && parsed == pose_debug_state_t::DEVIATION);
    EXPECT_TRUE(pose_debug_state_from_text("YAW_LEFT", &parsed) && parsed == pose_debug_state_t::DEVIATION);
    EXPECT_TRUE(!pose_debug_state_from_text("INVALID_STATE", &parsed));
    EXPECT_TRUE(!pose_debug_state_from_text(nullptr, &parsed));

    // 7-dimensional posture score & fuzzy level
    PostureScoreInput ideal = {true, true, true, 520, 5.0f, 0.0f, 0.0f, 0.5f, 0.5f, 0, 0};
    const auto ideal_score = compute_posture_score_pure(ideal);
    EXPECT_NEAR(ideal_score.total, 0.0f, 1e-5f);
    EXPECT_NEAR(compute_fuzzy_level(ideal_score.total), 0.0f, 1e-5f);

    PostureScoreInput near_pitch = {true, true, true, 260, 26.0f, 0.0f, 0.0f, 0.5f, 0.5f, 0, 1200};
    const auto bad_score = compute_posture_score_pure(near_pitch);
    EXPECT_NEAR(bad_score.distance, 35.0f, 1e-4f);
    EXPECT_NEAR(bad_score.pitch, 17.5f, 1e-4f); // |26-5|=21 -> midpoint of [12,30] -> 17.5
    EXPECT_NEAR(bad_score.duration, 10.0f, 1e-4f);
    EXPECT_NEAR(bad_score.total, 62.5f, 1e-4f);
    EXPECT_NEAR(compute_fuzzy_level(bad_score.total), (62.5f - 30.0f) / 40.0f, 1e-4f);

    PostureScoreInput head_down_lost = {true, false, true, 280, 5.0f, 0.0f, 0.0f, 0.5f, 0.5f, 1600, 1500};
    const auto lost_score = compute_posture_score_pure(head_down_lost);
    EXPECT_NEAR(lost_score.face_lost, 40.0f, 1e-4f);
    EXPECT_NEAR(lost_score.total, 85.0f, 1e-4f);
    EXPECT_NEAR(compute_fuzzy_level(lost_score.total), 1.0f, 1e-5f);

    EXPECT_NEAR(control_rate_limit(10.0f, 20.0f, 2.5f), 12.5f, 1e-5f);
    EXPECT_NEAR(control_rate_limit(10.0f, 2.0f, 2.5f), 7.5f, 1e-5f);
    EXPECT_NEAR(control_rate_limit(10.0f, 11.0f, 2.5f), 11.0f, 1e-5f);
}

void test_face_pose_and_ema_filter()
{
    // Symmetric neutral face in 160x120 QQVGA frame
    FaceLandmarks5 neutral = {true, 60.0f, 40.0f, 100.0f, 40.0f, 80.0f, 60.0f, 66.0f, 80.0f, 94.0f, 80.0f};
    const HeadPose p0 = estimate_head_pose_from_5pts(neutral, 160, 120);
    EXPECT_TRUE(p0.valid);
    EXPECT_NEAR(p0.pitch_deg, 0.0f, 1e-3f);
    EXPECT_NEAR(p0.yaw_deg, 0.0f, 1e-3f);
    EXPECT_NEAR(p0.roll_deg, 0.0f, 1e-3f);

    // Lowered nose -> positive pitch; shifted nose right -> positive yaw
    FaceLandmarks5 down_right = neutral;
    down_right.nose_x = 90.0f;
    down_right.nose_y = 70.0f;
    const HeadPose p1 = estimate_head_pose_from_5pts(down_right, 160, 120);
    EXPECT_TRUE(p1.valid);
    EXPECT_NEAR(p1.pitch_deg, 15.0f, 1e-3f);
    EXPECT_NEAR(p1.yaw_deg, 13.75f, 1e-3f);

    // Out-of-bounds or tiny face rejected
    FaceLandmarks5 oob = neutral;
    oob.left_eye_x = -1.0f;
    EXPECT_TRUE(!estimate_head_pose_from_5pts(oob, 160, 120).valid);

    FaceLandmarks5 tiny = {true, 78.0f, 50.0f, 82.0f, 50.0f, 80.0f, 60.0f, 78.0f, 70.0f, 82.0f, 70.0f};
    EXPECT_TRUE(!estimate_head_pose_from_5pts(tiny, 160, 120).valid);

    // Adaptive EMA filter
    PoseEmaFilter filter;
    auto s = filter.update({true, 0.0f, 0.0f, 0.0f}, true);
    EXPECT_TRUE(s.valid);
    EXPECT_TRUE(std::strcmp(filter.debug().last_reset_reason, "first_valid") == 0);

    // Small change (4 deg <= 12 deg) -> base alpha 0.25
    s = filter.update({true, 4.0f, 0.0f, 0.0f}, true);
    EXPECT_NEAR(s.pitch, 1.0f, 1e-4f);
    EXPECT_NEAR(filter.debug().alpha, 0.25f, 1e-4f);

    // Fast change (21 deg > 12 deg, delta=20 deg <= 30 deg) -> fast alpha 0.65
    s = filter.update({true, 21.0f, 0.0f, 0.0f}, true);
    EXPECT_NEAR(s.pitch, 0.65f * 21.0f + 0.35f * 1.0f, 1e-4f);
    EXPECT_NEAR(filter.debug().alpha, 0.65f, 1e-4f);

    // Yaw jump (>35 deg) -> hard reset
    s = filter.update({true, 21.0f, 45.0f, 0.0f}, true);
    EXPECT_NEAR(s.yaw, 45.0f, 1e-4f);
    EXPECT_TRUE(std::strcmp(filter.debug().last_reset_reason, "yaw_jump") == 0);

    // Hold for 5 lost frames, invalidate on 6th
    for (int i = 0; i < 5; ++i) {
        s = filter.update({}, false);
        EXPECT_TRUE(s.valid);
    }
    s = filter.update({}, false);
    EXPECT_TRUE(!s.valid);
    EXPECT_TRUE(std::strcmp(filter.debug().last_reset_reason, "face_lost") == 0);

    // Neutral calibration offset
    pose_calibration_set_neutral(5.0f, -2.0f, 1.0f);
    const PoseRaw cal = pose_calibration_apply({true, 15.0f, 3.0f, -1.0f, 0});
    EXPECT_TRUE(cal.valid);
    EXPECT_NEAR(cal.pitch, 10.0f, 1e-4f);
    EXPECT_NEAR(cal.yaw, 5.0f, 1e-4f);
    EXPECT_NEAR(cal.roll, -2.0f, 1e-4f);
    pose_calibration_reset();
}

void test_camera_node_pose_classifier()
{
    using namespace vision_pose;

    PoseStabilityTracker tracker;
    const FaceBox normal_face = {true, 55, 35, 50, 50, 0.90f, 160, 120};
    const FaceBox jumped_face = {true, 10, 5, 50, 50, 0.90f, 160, 120};

    // Sample 1 starts calibration
    auto r = tracker.step(normal_face);
    EXPECT_TRUE(!r.baseline_just_calibrated);
    EXPECT_TRUE(!r.should_report);

    // Sudden large jump resets calibration count back to 1
    r = tracker.step(jumped_face);
    EXPECT_TRUE(r.baseline_sample_reset);
    EXPECT_TRUE(tracker.baseline().stable_samples == 1);

    // Reset and feed 3 stable samples -> calibrated + reports initial NORMAL
    tracker.reset();
    EXPECT_TRUE(!tracker.step(normal_face).baseline_just_calibrated);
    EXPECT_TRUE(!tracker.step(normal_face).baseline_just_calibrated);
    r = tracker.step(normal_face);
    EXPECT_TRUE(r.baseline_just_calibrated);
    EXPECT_TRUE(r.should_report);
    EXPECT_TRUE(r.state_to_report == PoseState::NORMAL);
    tracker.mark_reported(r.state_to_report);

    // Lower face by 15px (dy = 15/50 = 0.30 > 0.22): requires 2 consecutive frames to switch
    const FaceBox head_down_face = {true, 55, 50, 50, 50, 0.88f, 160, 120};
    r = tracker.step(head_down_face);
    EXPECT_TRUE(r.detected == PoseState::HEAD_DOWN);
    EXPECT_TRUE(r.stable == PoseState::NORMAL);
    EXPECT_TRUE(!r.should_report);

    r = tracker.step(head_down_face);
    EXPECT_TRUE(r.state_changed);
    EXPECT_TRUE(r.stable == PoseState::HEAD_DOWN);
    EXPECT_TRUE(r.should_report);
    EXPECT_TRUE(r.state_to_report == PoseState::HEAD_DOWN);
    tracker.mark_reported(r.state_to_report);

    // Missing face for 6 samples holds HEAD_DOWN without false DEVIATION
    const FaceBox no_face = {};
    for (int i = 0; i < 6; ++i) {
        r = tracker.step(no_face);
        EXPECT_TRUE(r.stable == PoseState::HEAD_DOWN);
        EXPECT_TRUE(!r.should_report);
    }

    // Shift face right by 25px (dx = 25/50 = 0.50 > 0.38): 2 frames -> DEVIATION
    const FaceBox dev_face = {true, 80, 35, 50, 50, 0.89f, 160, 120};
    r = tracker.step(dev_face);
    EXPECT_TRUE(r.detected == PoseState::DEVIATION);
    EXPECT_TRUE(!r.should_report);
    r = tracker.step(dev_face);
    EXPECT_TRUE(r.stable == PoseState::DEVIATION);
    EXPECT_TRUE(r.should_report);
    EXPECT_TRUE(r.state_to_report == PoseState::DEVIATION);

    // HEAD_UP maps to controller DEVIATION
    EXPECT_TRUE(pose_state_to_controller_state(PoseState::HEAD_UP) == PoseState::DEVIATION);
    EXPECT_TRUE(std::strcmp(pose_state_to_text(PoseState::HEAD_DOWN), "HEAD_DOWN") == 0);
}

} // namespace

int main()
{
    test_led_mixer();
    test_distance_classification_debounce_and_ema();
    test_fusion_light_and_posture_score();
    test_face_pose_and_ema_filter();
    test_camera_node_pose_classifier();

    std::printf("VisionLamp host unit tests: %d passed, %d failed\n", g_passed, g_failed);
    return g_failed == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
