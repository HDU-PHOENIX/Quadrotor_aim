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
    ArmorPrepare,
    ArmorAscent,
    ArmorAttack,
    ArmorRetreat,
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
    float takeoff_height_m = 1.0f;
    float search_height_m = 1.0f;
    // 搜索阶段目标高度的上下允许误差，单位米。
    float height_tolerance_m = 0.06f;
    float target_distance_m = 0.50f;
    float target_distance_tolerance_m = 0.06f;
    float lateral_tolerance_m = 0.06f;
    float vertical_tolerance_m = 0.06f;
    float landing_vertical_tolerance_m = 0.15f;
    float hold_seconds = 5.0f;
    float search_timeout_seconds = 30.0f;
    float target_loss_hold_seconds = 1.5f;
    // 光流/测距高度低于 10 cm 时停止下降并请求停桨。
    float landing_height_m = 0.10f;
    // 进入 Land 后先保持高度一段时间，避免撞击后装甲板被误判为地面。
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
    float track_yaw_gain = 0.8f;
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
    float track_lateral_deadband_m = 0.025f;
    float track_lateral_reverse_threshold_m = 0.05f;
    float track_lateral_damping_seconds = 0.15f;
    // 跟踪阶段距离变化阻尼时间，以及到位后的低速积分补偿参数。
    float track_forward_damping_seconds = 0.35f;
    float track_hold_integral_gain = 0.08f;
    float track_hold_integral_limit_mps = 0.04f;
    float position_gain = 0.25f;
    float vertical_gain = 0.25f;

    // Armor 攻击流程参数。速度和距离使用正值，状态机根据坐标约定设置方向。
    bool armor_enabled = false;
    bool armor_vision_mode = false;
    // Armor 相对引导灯的前后距离，Armor 位于引导灯后方时填写正值。
    float armor_forward_offset_m = 0.10f;
    // Armor 相对引导灯的向上距离，Armor 位于引导灯上方时填写正值。
    float armor_upward_offset_m = 0.07f;
    // 攻击前保持稳定的时间。
    float armor_prepare_hold_seconds = 0.50f;
    // 攻击前从引导灯中心高度上升的高度和速度。
    float armor_ascent_height_m = 0.25f;
    float armor_ascent_speed_mps = 0.12f;
    float armor_ascent_timeout_seconds = 4.5f;
    // 俯冲撞击时的前进速度，下降速度根据起始高度和Armor高度偏移计算。
    float armor_attack_speed_mps = 0.15f;
    float armor_attack_duration_seconds = 0.30f;
    float armor_attack_timeout_seconds = 4.5f;
    float armor_retreat_distance_m = 0.40f;
    float armor_retreat_speed_mps = 0.20f;
    float armor_max_lateral_speed_mps = 0.03f;
    float armor_max_yaw_radps = 0.10f;
    float armor_vision_acquire_timeout_seconds = 2.0f;
    // 视觉修正参数
    float armor_vision_lateral_gain = 1.0f;      // 横向修正增益
    float armor_vision_vertical_gain = 0.5f;     // 纵向修正增益
    float armor_vision_max_vertical_correction_mps = 0.10f; // 纵向修正速度上限
    int armor_vision_max_loss_frames = 3;        // 允许丢失的帧数
    float armor_vision_error_threshold_m = 0.01f; // 误差阈值
    float armor_vision_near_area_px2 = 4500.0f;
    float armor_vision_near_confirm_seconds = 0.10f;
    float armor_vision_impact_loss_seconds = 0.15f;
};

struct StateMachineDiagnostics {
    float average_shape_ratio = 0.0f;
    float required_shape_ratio = 0.0f;
    float front_stable_elapsed_seconds = 0.0f;
    float target_stable_elapsed_seconds = 0.0f;
    bool front_alignment_active = false;
    bool front_alignment_complete = false;
    bool shape_probe_active = false;
    bool landing_conditions_met = false;
    int shape_probe_direction = 1;
    bool armor_active = false;
    bool armor_ascent_active = false;
    bool armor_retreat_active = false;
    float armor_target_y_m = 0.0f;
    float armor_ascent_elapsed_seconds = 0.0f;
    float armor_ascent_progress_m = 0.0f;
    float armor_attack_elapsed_seconds = 0.0f;
    bool armor_near_confirmed = false;
    float armor_near_elapsed_seconds = 0.0f;
    float armor_attack_lost_elapsed_seconds = 0.0f;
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
                     const AimArmorStatus& armor_status = {});

private:
    void changeState(FlightState next, std::chrono::steady_clock::time_point now);
    float clamp(float value, float limit) const;
    bool freshAndUsable(const FcState& fc) const;
    FcCommand zeroCommand() const;

    StateMachineConfig config_;
    FlightState state_ = FlightState::Takeoff;
    std::chrono::steady_clock::time_point state_started_{};
    std::chrono::steady_clock::time_point target_hold_started_{};
    std::chrono::steady_clock::time_point last_target_seen_{};
    std::chrono::steady_clock::time_point front_stable_started_{};
    std::chrono::steady_clock::time_point armor_prepare_started_{};
    std::chrono::steady_clock::time_point armor_vision_wait_started_{};
    std::chrono::steady_clock::time_point armor_near_started_{};
    std::chrono::steady_clock::time_point armor_attack_lost_started_{};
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
    float armor_target_y_m_ = 0.0f;
    float armor_ascent_start_height_m_ = 0.0f;
    bool armor_ascent_start_height_valid_ = false;
    bool armor_near_confirmed_ = false;
    VisionTarget last_target_{};
    StateMachineDiagnostics diagnostics_{};
};
