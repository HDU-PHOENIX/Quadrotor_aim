#pragma once

#include "communicate.hpp"
#include "aim_armor.hpp"

#include <chrono>
#include <deque>
#include <string>
#include <utility>

// 状态机只负责把飞控状态和视觉结果转换成速度设定值，
// 不直接操作串口，也不负责切换飞控模式或解锁。
enum class FlightState {
    Takeoff,
    Search,
    Track,
    ArmorAlign,
    ArmorReady,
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
};

struct StateMachineConfig {
    // 起飞与搜索共同使用的目标高度，单位米。
    float flight_height_m = 1.0f;
    // 搜索阶段目标高度的上下允许误差，单位米。
    float height_tolerance_m = 0.06f;
    float target_distance_m = 0.50f;
    float search_timeout_seconds = 30.0f;
    float target_loss_hold_seconds = 1.5f;
    // 光流/测距高度低于 10 cm 时停止下降并请求停桨。
    float landing_height_m = 0.10f;
    // 进入 Land 后先保持高度一段时间，再开始依赖光流距离判断停桨高度。
    float landing_guard_seconds = 2.0f;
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
    float front_stable_seconds = 1.0f;
    float shape_probe_speed_mps = 0.04f;
    float shape_probe_yaw_radps = 0.08f;
    float shape_probe_interval_seconds = 1.0f;
    float shape_probe_min_improvement = 0.02f;

    ArmorAimConfig armor;
};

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
    ArmorAimDiagnostics armor;
};

class FlightStateMachine {
public:
    explicit FlightStateMachine(StateMachineConfig config = {});

    void reset();
    FlightState state() const { return state_; }
    const char* stateName() const;
    bool terminal() const;
    const StateMachineDiagnostics& diagnostics() const { return diagnostics_; }

    // 当前高度优先使用估计器相对高度；搜索时必须额外使用有效的
    // OPTICAL_FLOW_RAD.distance 进行高度保护。
    FcCommand update(const FcState& fc,
                     const VisionTarget& target,
                     std::chrono::steady_clock::time_point now,
                     const ArmorTarget& armor = {});

private:
    void changeState(FlightState next, std::chrono::steady_clock::time_point now);
    float clamp(float value, float limit) const;
    bool freshAndUsable(const FcState& fc) const;
    FcCommand zeroCommand() const;

    StateMachineConfig config_;
    ArmorAiming armor_aiming_;
    FlightState state_ = FlightState::Takeoff;
    std::chrono::steady_clock::time_point state_started_{};
    std::chrono::steady_clock::time_point last_target_seen_{};
    std::chrono::steady_clock::time_point front_stable_started_{};
    std::chrono::steady_clock::time_point shape_degradation_started_{};
    std::chrono::steady_clock::time_point ratio_window_evaluated_{};
    std::deque<std::pair<std::chrono::steady_clock::time_point, float>> ellipse_ratio_samples_;
    float previous_ratio_window_average_ = 0.0f;
    float filtered_lateral_error_m_ = 0.0f;
    float filtered_lateral_rate_mps_ = 0.0f;
    float filtered_distance_rate_mps_ = 0.0f;
    float hold_integral_forward_ = 0.0f;
    float hold_integral_lateral_ = 0.0f;
    int shape_probe_direction_ = 1;
    int ratio_decline_window_count_ = 0;
    int lateral_control_side_ = 0;
    bool front_alignment_complete_ = false;
    bool lateral_filter_initialized_ = false;
    bool distance_filter_initialized_ = false;
    VisionTarget last_target_{};
    StateMachineDiagnostics diagnostics_{};
};
