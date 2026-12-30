#pragma once

namespace vision_pose {

enum class PoseState {
    NORMAL,
    HEAD_DOWN,
    HEAD_UP,
    DEVIATION,
    UNKNOWN,
};

struct FaceBox {
    bool valid;
    int x;
    int y;
    int w;
    int h;
    float score;
    int frame_w;
    int frame_h;
};

struct PoseBaseline {
    bool calibrated;
    float center_x;
    float center_y;
    float width;
    float height;
    float pending_center_x;
    float pending_center_y;
    float pending_width;
    float pending_height;
    int stable_samples;
};

struct FaceMetrics {
    float center_x;
    float center_y;
    float width;
    float height;
};

struct PoseCalcDebug {
    float dx;
    float dy;
    float size_ratio;
    PoseState raw_pose;
    PoseState mapped_pose;
};

struct PoseStepResult {
    bool baseline_just_calibrated;
    bool baseline_sample_reset;
    bool state_changed;
    bool should_report;
    PoseState detected;
    PoseState stable;
    PoseState state_to_report;
    int candidate_count;
    int no_face_count;
    PoseCalcDebug calc;
};

const char *pose_state_to_text(PoseState state);
PoseState pose_state_to_controller_state(PoseState state);
FaceMetrics compute_face_metrics(const FaceBox &face);
bool update_pose_baseline(PoseBaseline *baseline, const FaceBox &face, bool *sample_reset = nullptr);
PoseState classify_pose_from_box(const PoseBaseline &baseline, const FaceBox &face, PoseCalcDebug *debug = nullptr);

class PoseStabilityTracker {
public:
    static constexpr int kBaselineRequiredSamples = 3;
    static constexpr int kDebounceRequiredSamples = 2;

    PoseStabilityTracker() = default;
    void reset();
    PoseStepResult step(const FaceBox &face);
    void mark_reported(PoseState state);

    const PoseBaseline &baseline() const { return baseline_; }
    PoseState stable_state() const { return stable_; }
    PoseState candidate_state() const { return candidate_; }

private:
    PoseBaseline baseline_ = {};
    PoseState candidate_ = PoseState::UNKNOWN;
    PoseState stable_ = PoseState::UNKNOWN;
    PoseState last_reported_ = PoseState::UNKNOWN;
    int candidate_count_ = 0;
    int no_face_count_ = 0;
};

} // namespace vision_pose
