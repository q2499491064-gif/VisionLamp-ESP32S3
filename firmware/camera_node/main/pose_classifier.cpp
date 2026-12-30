#include "pose_classifier.hpp"

#include <cmath>

namespace vision_pose {

namespace {

constexpr float kBaselineMaxCenterDelta = 0.18f;
constexpr float kBaselineMaxSizeDelta = 0.25f;
constexpr float kHeadDownDyThreshold = 0.22f;
constexpr float kDeviationDxThreshold = 0.38f;

} // namespace

const char *pose_state_to_text(PoseState state)
{
    switch (state) {
    case PoseState::NORMAL:
        return "NORMAL";
    case PoseState::HEAD_DOWN:
        return "HEAD_DOWN";
    case PoseState::HEAD_UP:
        return "HEAD_UP";
    case PoseState::DEVIATION:
        return "DEVIATION";
    case PoseState::UNKNOWN:
    default:
        return "UNKNOWN";
    }
}

PoseState pose_state_to_controller_state(PoseState state)
{
    return state == PoseState::HEAD_UP ? PoseState::DEVIATION : state;
}

FaceMetrics compute_face_metrics(const FaceBox &face)
{
    FaceMetrics metrics = {};
    if (face.valid && face.frame_w > 0 && face.frame_h > 0) {
        metrics.center_x = (static_cast<float>(face.x) + static_cast<float>(face.w) * 0.5f) /
                           static_cast<float>(face.frame_w);
        metrics.center_y = (static_cast<float>(face.y) + static_cast<float>(face.h) * 0.5f) /
                           static_cast<float>(face.frame_h);
        metrics.width = static_cast<float>(face.w) / static_cast<float>(face.frame_w);
        metrics.height = static_cast<float>(face.h) / static_cast<float>(face.frame_h);
    }
    return metrics;
}

bool update_pose_baseline(PoseBaseline *baseline, const FaceBox &face, bool *sample_reset)
{
    if (sample_reset != nullptr) {
        *sample_reset = false;
    }
    if (baseline == nullptr || !face.valid || face.frame_w <= 0 || face.frame_h <= 0 || face.w <= 0 || face.h <= 0) {
        return false;
    }

    const FaceMetrics metrics = compute_face_metrics(face);
    if (baseline->stable_samples == 0) {
        baseline->pending_center_x = metrics.center_x;
        baseline->pending_center_y = metrics.center_y;
        baseline->pending_width = metrics.width;
        baseline->pending_height = metrics.height;
        baseline->stable_samples = 1;
    } else {
        const bool stable_enough =
            std::fabs(metrics.center_x - baseline->pending_center_x) <= kBaselineMaxCenterDelta &&
            std::fabs(metrics.center_y - baseline->pending_center_y) <= kBaselineMaxCenterDelta &&
            std::fabs(metrics.width - baseline->pending_width) <= kBaselineMaxSizeDelta &&
            std::fabs(metrics.height - baseline->pending_height) <= kBaselineMaxSizeDelta;
        if (!stable_enough) {
            baseline->pending_center_x = metrics.center_x;
            baseline->pending_center_y = metrics.center_y;
            baseline->pending_width = metrics.width;
            baseline->pending_height = metrics.height;
            baseline->stable_samples = 1;
            if (sample_reset != nullptr) {
                *sample_reset = true;
            }
            return false;
        }
        baseline->stable_samples++;
        const float alpha = 1.0f / static_cast<float>(baseline->stable_samples);
        baseline->pending_center_x += (metrics.center_x - baseline->pending_center_x) * alpha;
        baseline->pending_center_y += (metrics.center_y - baseline->pending_center_y) * alpha;
        baseline->pending_width += (metrics.width - baseline->pending_width) * alpha;
        baseline->pending_height += (metrics.height - baseline->pending_height) * alpha;
    }

    if (baseline->stable_samples >= PoseStabilityTracker::kBaselineRequiredSamples) {
        baseline->center_x = baseline->pending_center_x;
        baseline->center_y = baseline->pending_center_y;
        baseline->width = baseline->pending_width;
        baseline->height = baseline->pending_height;
        baseline->calibrated = baseline->width > 0.0f && baseline->height > 0.0f;
        return baseline->calibrated;
    }
    return false;
}

PoseState classify_pose_from_box(const PoseBaseline &baseline, const FaceBox &face, PoseCalcDebug *debug)
{
    if (!baseline.calibrated || !face.valid || face.frame_w <= 0 || face.frame_h <= 0 ||
        baseline.width <= 0.0f || baseline.height <= 0.0f) {
        if (debug != nullptr) {
            *debug = {0.0f, 0.0f, 0.0f, PoseState::UNKNOWN, PoseState::UNKNOWN};
        }
        return PoseState::UNKNOWN;
    }

    const FaceMetrics metrics = compute_face_metrics(face);
    const float dx = (metrics.center_x - baseline.center_x) / baseline.width;
    const float dy = (metrics.center_y - baseline.center_y) / baseline.height;
    const float size_ratio = metrics.height / baseline.height;
    PoseState raw_pose = PoseState::NORMAL;

    if (dy > kHeadDownDyThreshold) {
        raw_pose = PoseState::HEAD_DOWN;
    } else if (std::fabs(dx) > kDeviationDxThreshold) {
        raw_pose = PoseState::DEVIATION;
    }

    const PoseState mapped_pose = pose_state_to_controller_state(raw_pose);
    if (debug != nullptr) {
        *debug = {dx, dy, size_ratio, raw_pose, mapped_pose};
    }
    return mapped_pose;
}

void PoseStabilityTracker::reset()
{
    baseline_ = {};
    candidate_ = PoseState::UNKNOWN;
    stable_ = PoseState::UNKNOWN;
    last_reported_ = PoseState::UNKNOWN;
    candidate_count_ = 0;
    no_face_count_ = 0;
}

PoseStepResult PoseStabilityTracker::step(const FaceBox &face)
{
    PoseStepResult res = {};
    res.detected = PoseState::UNKNOWN;
    res.stable = stable_;
    res.state_to_report = PoseState::UNKNOWN;

    if (face.valid) {
        no_face_count_ = 0;
        if (!baseline_.calibrated) {
            const bool baseline_ready = update_pose_baseline(&baseline_, face, &res.baseline_sample_reset);
            res.detected = PoseState::NORMAL;
            if (baseline_ready) {
                stable_ = PoseState::NORMAL;
                candidate_ = PoseState::NORMAL;
                candidate_count_ = kDebounceRequiredSamples;
                res.baseline_just_calibrated = true;
                res.should_report = true;
                res.state_to_report = PoseState::NORMAL;
            }
        } else {
            res.detected = classify_pose_from_box(baseline_, face, &res.calc);
        }
    } else {
        no_face_count_++;
        // Keep last stable pose on missing face to avoid false DEVIATION triggers.
        res.detected = stable_;
    }

    if (res.detected != PoseState::UNKNOWN) {
        if (res.detected == candidate_) {
            candidate_count_++;
        } else {
            candidate_ = res.detected;
            candidate_count_ = 1;
        }

        if (candidate_count_ >= kDebounceRequiredSamples && stable_ != candidate_) {
            stable_ = candidate_;
            res.state_changed = true;
            if (stable_ != last_reported_) {
                res.should_report = true;
                res.state_to_report = stable_;
            }
        }
    }

    res.stable = stable_;
    res.candidate_count = candidate_count_;
    res.no_face_count = no_face_count_;
    return res;
}

void PoseStabilityTracker::mark_reported(PoseState state)
{
    last_reported_ = pose_state_to_controller_state(state);
}

} // namespace vision_pose
