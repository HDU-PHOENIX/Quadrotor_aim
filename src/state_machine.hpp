#pragma once

#include "communicate.hpp"
#include "aim_armor.hpp"
#include "light_detector.hpp"

#include <chrono>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <deque>
#include <optional>
#include <string>
#include <utility>

namespace flight_detail {
inline constexpr unsigned int kSingleBarConfirmations = 3;
inline bool positive(float value) { return std::isfinite(value) && value > 0.0f; }
inline bool nonnegative(float value) { return std::isfinite(value) && value >= 0.0f; }
}

// 状态机只负责把飞控状态和视觉结果转换成速度设定值，
// 不直接操作串口，也不负责切换飞控模式或解锁。
enum class FlightState {
    Takeoff,
    Search,
    Track,
    ArmorAlign,
    FlyForward,
    FlyBackward,
    Land,
    Finished,
    Failsafe,
};

struct VisionTarget {
    bool valid = false;
    // 相机坐标系：x 向右、y 向下、z 向前，单位米。
    float x_m = 0.0f;
    float y_m = 0.0f;
    float z_m = 0.0f;
    float ellipse_axis_ratio = 1.0f;

    // 引导灯低于框中心，消除俯视分量后再判断水平方向的斜视程度。
    float horizontalAxisRatio() const {
        return valid ? ellipse_axis_ratio * std::hypot(1.0f, y_m / std::hypot(x_m, z_m)) : 0.0f;
    }
};

class AxisRatioProbe {
public:
    using Clock = std::chrono::steady_clock;

    AxisRatioProbe(float interval_seconds, float min_ratio_drop, float max_sample_gap_seconds);
    void reset();
    void pause();
    int direction() const { return direction_; }
    int singleBarHint(Clock::time_point now) const;
    bool hasSingleBarDirection(Clock::time_point now) const;
    int update(float ratio, Clock::time_point now, bool active, int suggested_direction = 0,
               bool single_bar = true);

private:
    void clearTrend();
    void observeHint(int hint, bool single_bar, Clock::time_point now);
    float interval_seconds_;
    float min_ratio_drop_;
    float max_sample_gap_seconds_;
    Clock::time_point window_started_{};
    Clock::time_point last_sample_{};
    Clock::time_point last_single_observation_{};
    Clock::time_point last_confirmed_single_{};
    double ratio_sum_ = 0.0;
    std::size_t sample_count_ = 0;
    float best_average_ = 0.0f;
    bool baseline_valid_ = false;
    bool declining_ = false;
    int direction_ = 1;
    int pending_hint_direction_ = 0;
    bool pending_single_bar_ = false;
    unsigned int hint_confirmations_ = 0;
};

struct StateMachineConfig {
    // 飞行控制和圆周运动预览共用的位置增益。
    static constexpr float kTrackPositionGain = 0.55f;

    // 起飞与搜索共同使用的目标高度，单位米。
    float flight_height_m = 1.0f;
    // 起飞与搜索共用的高度容差，单位米。
    float height_tolerance_m = 0.03f;
    float target_distance_m = 0.50f;
    float distance_tolerance_m = 0.03f;
    std::optional<float> target_heading_rad;
    // 目标像素经相机模型换算后的射线，由配置读取函数计算。
    float guide_ray_x = 0.0f;
    float guide_ray_y = 0.0f;
    float guide_tolerance_x = 0.027f;
    float guide_tolerance_y = 0.027f;
    float search_timeout_seconds = 30.0f;
    float target_loss_hold_seconds = 1.5f;
    // 光流测距不超过 10 cm 时停止下降并请求停桨。
    float landing_height_m = 0.10f;
    // 进入 Land 后先保持高度一段时间，再开始依赖光流距离判断停桨高度。
    float landing_guard_seconds = 2.0f;
    // 引导灯跟踪与居中接近的前后速度上限，与穿框速度独立。
    float max_forward_speed_mps = 0.12f;
    float max_lateral_speed_mps = 0.10f;
    // 对应 vertical_speed_mps：搜索高度超出容差时的修正速度，
    // 同时作为跟踪阶段视觉垂直对齐的速度上限。
    float max_vertical_speed_mps = 0.08f;
    // 起飞阶段的垂直速度；搜索阶段高度修正不使用此参数。
    float takeoff_speed_mps = 0.08f;
    float landing_speed_mps = 0.04f;
    float max_search_yaw_radps = 0.15f;
    float max_track_yaw_radps = 0.25f;
    float preferred_ellipse_axis_ratio = 0.85f;
    float front_observe_far_ellipse_ratio = 0.65f;
    float front_observe_forward_speed_mps = 0.08f;
    float front_observe_distance_m = 1.5f;
    // 轴比连续满足要求的时间，单位秒。
    float front_stable_seconds = 0.15f;
    // 圆周观察的设定角速度，单位弧度/秒。
    float shape_probe_angular_speed_radps = 0.04f;
    // 主程序与预览共用的轴比趋势窗口时长和均值下降阈值。
    float shape_probe_interval_seconds = 0.20f;
    float shape_probe_min_improvement = 0.02f;
    // 穿框前飞与后退共用的速度，与引导灯接近速度独立，零值停止对应运动。
    // 面积确认后按 advance_duration_seconds 前飞；
    // 未触发面积确认时以 advance_timeout_seconds 为总时长兜底。
    float advance_speed_mps = 0.10f;
    float advance_duration_seconds = 1.0f;
    float advance_timeout_seconds = 3.0f;
    float retreat_distance_m = 0.40f;
    float armor_pass_area_ratio = 0.18f;

    ArmorAimConfig armor;
    // 去畸变图像上的像素焦距，供前飞期间的姿态补偿使用。
    cv::Point2f focal_px{};
    ArmorAimConfig armorAimConfig() const;
    float guideYawRate(const VisionTarget& target) const;
    int singleBarDirection(const VisionTarget& guide, const ArmorTarget& armor) const;
    bool inApproachRange(const VisionTarget& guide) const {
        return guide.valid && guide.z_m >= target_distance_m - distance_tolerance_m &&
               guide.z_m <= target_distance_m + distance_tolerance_m;
    }
};

struct ShapeProbeMotion {
    FcCommand command;
    float radius_m = 0.0f;
    float angular_speed_radps = 0.0f;
};

ShapeProbeMotion makeShapeProbeMotion(const StateMachineConfig& config,
                                     const VisionTarget& target, int direction,
                                     float depth_speed_mps, float centering_yaw_radps);

struct RuntimeConfig {
    CommunicateConfig communication;
    StateMachineConfig flight;
    LightDetectorParams light;
    ArmorParams armor;
    cv::Mat camera_matrix;
    cv::Mat dist_coeffs;
    int preflight_stable_seconds = 1;
    float light_diameter_m = 0.055f;
    float light_target_y_offset_ratio = 0.30f;
    float armor_target_y_offset_ratio = 0.0f;  // Armor 中心目标向下偏移比例，正值向下
    float focal_x_px = 0.0f;
    float log_interval_seconds = 2.0f;
    bool record_video = false;
    bool record_overlay = false;
};

bool loadRuntimeConfig(const std::string& fly_path, const std::string& camera_path,
                       const std::string& armor_path, RuntimeConfig& config);
VisionTarget makeVisionTarget(const LightResult& light, const RuntimeConfig& config);

struct StateMachineDiagnostics {
    float average_shape_ratio = 0.0f;
    float required_shape_ratio = 0.0f;
    float front_stable_elapsed_seconds = 0.0f;
    float armor_switch_distance_m = 0.0f;
    bool front_alignment_active = false;
    bool front_alignment_complete = false;
    bool shape_probe_active = false;
    bool armor_switch_distance_reached = false;
    int shape_probe_direction = 1;
    float shape_probe_radius_m = 0.0f;
    float shape_probe_angular_speed_radps = 0.0f;
    float shape_probe_speed_mps = 0.0f;
    float shape_probe_yaw_radps = 0.0f;
    float motion_elapsed_seconds = 0.0f;
    float retreat_travelled_m = 0.0f;
    float retreat_remaining_m = 0.0f;
    bool retreat_timed_out = false;
    ArmorAimDiagnostics armor;
};

class FlightStateMachine {
public:
    explicit FlightStateMachine(StateMachineConfig config = {});

    void reset();
    FlightState state() const { return state_; }
    const char* stateName() const;
    bool terminal() const;
    bool needsGuideObservation() const;
    bool needsArmorObservation() const;
    bool passageCommitted() const { return forward_handoff_complete_; }
    std::optional<float> selectedHeadingRad() const;
    const StateMachineDiagnostics& diagnostics() const { return diagnostics_; }

    // 当前高度优先使用估计器相对高度；搜索时必须额外使用有效的
    // OPTICAL_FLOW_RAD.distance 进行高度保护。
    FcCommand update(const FcState& fc,
                     const VisionTarget& target,
                     std::chrono::steady_clock::time_point now,
                     const ArmorTarget& armor = {},
                     const FcState* frame_state = nullptr);

private:
    static constexpr float kMinRetainedArea = 0.97f;

    // 状态切换、观测时序和异常处理。
    void resetTrackingHistory(bool reset_probe_direction = true);
    void changeState(FlightState next, std::chrono::steady_clock::time_point now);
    bool freshAndUsable(const FcState& fc) const;
    FcCommand zeroCommand() const;
    FcCommand updateTracking(const VisionTarget& target, const ArmorTarget& armor,
                             std::chrono::steady_clock::time_point now, bool correct_oblique = false);
    FcCommand updateAlignment(const FcState& fc, const VisionTarget& guide, const ArmorTarget& armor,
                              std::chrono::steady_clock::time_point now);
    bool updateMotionPosition(const FcState& fc, std::chrono::steady_clock::time_point now);
    FcCommand updateMotion(const FcState& fc, std::chrono::steady_clock::time_point now,
                           const ArmorTarget& armor);

    // 视觉反馈和运动计算由 flight_control.cpp 实现。
    float clamp(float value, float limit) const;
    std::optional<cv::Point2f> visualHoldRay(const VisionTarget& guide, const ArmorTarget& armor,
                                            const FcCommand& command) const;
    void applyHorizontalHold(const FcState& fc, FcCommand& command,
                             std::optional<cv::Point2f> ray = std::nullopt);
    float approachSpeed(const VisionTarget& guide, const ArmorTarget& armor, float forward,
                        float right, float down, bool visual_ready) const;
    bool headingReady() const;
    void selectHeading(const FcState& pose, const VisionTarget& guide, const ArmorTarget& armor,
                       std::chrono::steady_clock::time_point now);
    float headingRate() const;
    float turnWeight() const;
    struct GateFeedback {
        float slip;
        float gain;
    };
    float applyHeadingTurn(FcCommand& command, const VisionTarget& guide, float ray_x,
                           float bearing_error, float right_speed = 0.0f,
                           std::optional<GateFeedback> gate = std::nullopt) const;
    FcCommand steerGate(FcCommand command, const VisionTarget& guide, cv::Point2f ray,
                        float bearing, float forward, float right, bool full_gate) const;
    FcCommand bridgeArmorLoss(const FcState& fc, const VisionTarget& guide,
                              std::chrono::steady_clock::time_point now, FcCommand tracking);
    void captureMotionReference(const FcState& fc);
    struct GuideFrame;
    struct GuideAlignment;
    void filterGuideMotion(const GuideFrame& frame);
    GuideAlignment evaluateGuideAlignment(const GuideFrame& frame);
    void updateFrontStability(const GuideFrame& frame, const GuideAlignment& alignment);
    FcCommand guideFeedback(const GuideFrame& frame, const GuideAlignment& alignment);
    float applyShapeProbe(const GuideFrame& frame, float vertical_feedback, FcCommand& command);
    FcCommand trackGuide(const VisionTarget& target, const ArmorTarget& armor,
                         std::chrono::steady_clock::time_point now, float dt, bool correct_oblique);
    FcCommand alignArmor(const FcState& fc, const VisionTarget& guide, const ArmorTarget& armor,
                         bool front, FcCommand command);
    bool compensateTilt(ArmorTarget& target) const;
    FcCommand flyWithVision(const FcState& fc, const ArmorTarget& armor, const FcCommand& correction) const;
    FcCommand moveAlongHeading(const FcState& fc, cv::Point2f heading, float speed) const;
    bool passageAreaReady(const FcState& fc, const ArmorTarget& armor,
                          std::chrono::steady_clock::time_point now);

    StateMachineConfig config_;
    ArmorAiming armor_aiming_;
    // 原始观测负责穿框确认，姿态补偿后的观测独立计算控制速度。
    ArmorAiming passage_aiming_;
    std::optional<cv::Vec2f> frame_tilt_;
    std::optional<cv::Vec2f> entry_tilt_;
    bool tilt_compensated_ = false;
    AxisRatioProbe shape_probe_;
    double configured_motion_speed_mps_;
    float retreat_tolerance_m_;
    double retreat_timeout_seconds_;
    FlightState state_ = FlightState::Takeoff;
    std::chrono::steady_clock::time_point state_started_{};
    // 本段定点期间的北向、东向坐标，独立于穿框和后退的轨迹参考。
    struct HorizontalHold {
        cv::Point2f origin_m;
        cv::Point2f previous_m;
    };
    std::optional<HorizontalHold> horizontal_hold_;
    std::chrono::steady_clock::time_point last_target_seen_{};
    std::chrono::steady_clock::time_point front_stable_started_{};
    std::deque<std::pair<std::chrono::steady_clock::time_point, float>> ellipse_ratio_samples_;
    float filtered_lateral_error_m_ = 0.0f;
    float filtered_lateral_rate_mps_ = 0.0f;
    float filtered_distance_rate_mps_ = 0.0f;
    float hold_integral_forward_ = 0.0f;
    float hold_integral_lateral_ = 0.0f;
    int lateral_control_side_ = 0;
    bool front_alignment_complete_ = false;
    unsigned int single_bar_samples_ = 0;
    std::chrono::steady_clock::time_point last_single_bar_{};
    std::chrono::steady_clock::time_point last_pair_at_{};
    std::chrono::steady_clock::time_point pair_front_since_{};
    // 仅用于定向时短暂漏检的速度修正，独立于真实框口的稳定确认。
    struct GateReference {
        cv::Point2f offset_m;
        cv::Point2f target_angles;
        float depth_m;
        std::chrono::steady_clock::time_point observed_at;
    };
    std::optional<GateReference> gate_reference_;
    bool close_tracking_ = false;
    // 候选值统一表示相对于配置航向的最短角差，跨越零度时仍可直接比较。
    struct HeadingSelection {
        std::chrono::steady_clock::time_point last_frame{};
        std::array<float, 3> offsets{};
        std::array<float, 3> headings{};
        std::size_t count = 0;
        int single_count = 0;
        float offset_rad = 0.0f;
        bool locked = false;
        bool pending() const {
            return !locked && (offset_rad != 0.0f || (count > 0 && count < offsets.size()));
        }
    } heading_selection_;
    float previous_heading_rad_ = 0.0f;
    // 进入测距范围后记录当前航向相对目标的最短角差，重新搜索时清除。
    std::optional<float> heading_error_rad_;
    std::chrono::steady_clock::time_point heading_at_{};
    std::optional<float> measured_yaw_radps_;
    bool correcting_oblique_ = false;
    bool forward_handoff_complete_ = false;
    bool passage_visual_finished_ = false;
    std::chrono::steady_clock::time_point passage_last_visible_{};
    struct PassageSample {
        std::chrono::steady_clock::time_point time;
        float area;
        float x_m;
        float y_m;
        float heading_rad;

        float progress(const FcState& fc) const;
    };
    std::deque<PassageSample> passage_samples_;
    float passage_peak_area_ = 0.0f;
    std::chrono::steady_clock::time_point passage_started_{};
    VisionTarget last_target_{};
    float motion_heading_rad_ = 0.0f;
    float motion_origin_x_m_ = 0.0f;
    float motion_origin_y_m_ = 0.0f;
    float motion_origin_z_m_ = 0.0f;
    float retreat_origin_x_m_ = 0.0f;
    float retreat_origin_y_m_ = 0.0f;
    std::chrono::steady_clock::time_point motion_last_update_{};
    std::chrono::steady_clock::time_point motion_last_position_at_{};
    float motion_last_x_m_ = 0.0f;
    float motion_last_y_m_ = 0.0f;
    float motion_last_z_m_ = 0.0f;
    double motion_last_speed_mps_ = 0.0;
    StateMachineDiagnostics diagnostics_{};
};

struct FrameObservation {
    LightResult light;
    VisionTarget guide;
    ArmorResult armor;
    ArmorTarget armor_target;
};

// 每路相机独立保存跟踪历史，主程序与测试程序共用同一套观测流程。
class FlightVision {
public:
    FlightVision(const RuntimeConfig& config, cv::Size image_size);
    FrameObservation observe(const cv::Mat& frame, const FlightStateMachine& machine,
                             std::chrono::steady_clock::time_point observed_at);

private:
    const RuntimeConfig config_;
    cv::Size image_size_;
    ArmorProjection projection_;
    LightTracker light_;
    ArmorTracker armor_;
    cv::Mat hsv_;
};
