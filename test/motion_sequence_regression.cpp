#include "state_machine.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {
using Clock = std::chrono::steady_clock;
const auto start = Clock::now();

void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

bool stopped(const FcCommand& command) {
    return command.vx == 0.0f && command.vy == 0.0f && command.vz == 0.0f &&
           command.vyaw == 0.0f;
}

Clock::time_point timeAt(double seconds) {
    return start + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seconds));
}

struct Scenario {
    StateMachineConfig config;
    FlightStateMachine machine;
    FcState fc;
    FcCommand command;
    double seconds = 0.0;
    double forward_started = 0.0;
    double approach_started = 0.0;
    double align_started = 0.0;
    float gate_depth_m = 0.40f;
    float gate_area_scale = 0.0f;
    float approach_x_m = 0.0f;
    float approach_y_m = 0.0f;

    explicit Scenario(StateMachineConfig parameters, float heading = 0.0f, bool commit = true)
        : config(parameters), machine(config) {
        fc.heartbeat_valid = fc.optical_flow_distance_valid = fc.height_valid = true;
        fc.local_position_valid = fc.heading_valid = true;
        fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
        fc.local_x_m = -5.0f;
        fc.local_y_m = 3.0f;
        fc.local_z_m = -config.flight_height_m;
        fc.heading_rad = heading;

        // 给定中心和正面条件成立的数学初始观测，通过正式状态转换进入运动阶段。
        const float depth = config.target_distance_m;
        const VisionTarget guide{true, config.guide_ray_x * depth,
                                  config.guide_ray_y * depth, depth, 1.0f};
        command = machine.update(fc, guide, timeAt(seconds));
        for (int i = 0; i < 100 && machine.state() == FlightState::Track; ++i) {
            seconds += 0.05;
            command = machine.update(fc, guide, timeAt(seconds));
        }
        check(machine.state() == FlightState::Track, "Armor 尚不可见时保持引导灯跟踪");
        ArmorTarget armor;
        armor.valid = true;
        gate_depth_m = std::max(config.target_distance_m, 0.20f);
        gate_area_scale = std::max(config.armor_pass_area_ratio * 0.5f, 0.01f) *
                          gate_depth_m * gate_depth_m;
        armor.area_ratio = gate_area_scale / (gate_depth_m * gate_depth_m);
        armor.error_x_px = config.armor.center_tolerance_px + 10.0f;
        armor.bearing_error_rad = 0.10f;
        for (int i = 0; i < 100 && machine.state() == FlightState::Track; ++i) {
            seconds += 0.05;
            command = machine.update(fc, guide, timeAt(seconds), armor);
        }
        check(machine.state() == FlightState::ArmorAlign,
              "引导灯距离和正面观察满足且 Armor 可见时进入调整");
        align_started = seconds;
        armor.error_x_px = 0.0f;
        armor.bearing_error_rad = 0.0f;
        for (int frame = 0; frame < 20 && machine.state() == FlightState::ArmorAlign; ++frame) {
            seconds += 0.05;
            command = machine.update(fc, guide, timeAt(seconds), armor);
            if (frame == 0)
                check(machine.state() == FlightState::ArmorAlign, "单次中心观测保留运动确认过程");
        }
        check(machine.state() == FlightState::FlyForward && !machine.passageCommitted(),
              "居中后进入持续视觉接近，尚未达到面积条件时不开始穿越计时");
        approach_started = seconds;
        approach_x_m = fc.local_x_m;
        approach_y_m = fc.local_y_m;
        const float expected_speed = config.armor.response_seconds == 0.0f
            ? -std::min(config.advance_speed_mps, config.max_forward_speed_mps) : 0.0f;
        check(std::abs(command.vx - expected_speed) < 1e-6f,
              "视觉接近的起步速度遵守响应时间和全局速度上限");
        if (commit) commitPassage();
    }

    FcCommand update(double at, const ArmorTarget& armor = {}, const VisionTarget& guide = {}) {
        seconds = at;
        command = machine.update(fc, guide, timeAt(at), armor);
        return command;
    }

    ArmorTarget projectedGate() const {
        const float travelled = (fc.local_x_m - approach_x_m) * std::cos(fc.heading_rad) +
                                 (fc.local_y_m - approach_y_m) * std::sin(fc.heading_rad);
        const float depth = gate_depth_m - travelled;
        check(depth > 0.0f, "面积观测使用相机前方的固定平面");
        ArmorTarget armor;
        armor.valid = true;
        // 固定矩形的正面针孔投影面积与深度平方成反比。
        armor.area_ratio = gate_area_scale / (depth * depth);
        return armor;
    }

    void commitPassage() {
        const float step_m = std::min(0.01f, config.max_forward_speed_mps * 0.05f);
        for (int frame = 0; frame < 100 && !machine.passageCommitted(); ++frame) {
            check(machine.state() == FlightState::FlyForward,
                  "固定平面接近过程中保持前飞状态");
            fc.local_x_m += step_m * std::cos(fc.heading_rad);
            fc.local_y_m += step_m * std::sin(fc.heading_rad);
            fc.local_vx_mps = step_m / 0.05f * std::cos(fc.heading_rad);
            fc.local_vy_mps = step_m / 0.05f * std::sin(fc.heading_rad);
            update(seconds + 0.05, projectedGate());
        }
        check(machine.passageCommitted(), "实际前进与连续扩大的框面积共同启动穿越计时");
        forward_started = seconds;
        const FlightState expected = config.advance_duration_seconds == 0.0f
            ? (config.retreat_distance_m == 0.0f ? FlightState::Land : FlightState::FlyBackward)
            : FlightState::FlyForward;
        check(machine.state() == expected, "面积确认后的计时按配置结束并进入后续状态");
    }

    void enterBackward() {
        update(forward_started + config.advance_duration_seconds);
        check(machine.state() == FlightState::FlyBackward && command.vx > 0.0f,
              "前飞到期后当帧进入后退");
    }
};

void checkStateBoundaries(const StateMachineConfig& config) {
    Scenario ramped(config, 0.0f, false);
    const float ramp_interval = config.armor.response_seconds;
    ramped.update(ramped.approach_started + ramp_interval * 0.5, ramped.projectedGate());
    check(ramped.command.vx < 0.0f &&
              std::abs(ramped.command.vx) < config.advance_speed_mps,
          "前飞起步过程中速度平滑增加且保持配置上限");
    ramped.update(ramped.approach_started + config.armor.response_seconds, ramped.projectedGate());
    check(std::abs(ramped.command.vx + std::min(config.advance_speed_mps,
                                               config.max_forward_speed_mps)) < 1e-6f,
          "起步结束后达到全局速度上限允许的前飞速度");

    Scenario visual(config, 0.0f, false);
    ArmorTarget drifting;
    drifting.valid = true;
    drifting.error_x_px = config.armor.center_tolerance_px * 0.5f;
    drifting.error_y_px = -config.armor.center_tolerance_px * 0.5f;
    drifting.bearing_error_rad = std::atan(drifting.error_x_px / 185.0f);
    drifting.elevation_error_rad = std::atan(drifting.error_y_px / 185.0f);
    drifting.area_ratio = visual.projectedGate().area_ratio;
    visual.update(visual.approach_started + ramp_interval * 0.25, drifting);
    check(visual.machine.state() == FlightState::FlyForward &&
              visual.machine.needsArmorObservation() && visual.command.vz < 0.0f &&
              (visual.command.vyaw < 0.0f || visual.command.vy < 0.0f),
          "面积条件满足前持续使用当前视觉中心修正方向与高度");
    visual.update(visual.approach_started + ramp_interval * 0.5);
    check(visual.machine.state() == FlightState::ArmorAlign && stopped(visual.command),
          "未开始穿越计时前丢失框口时停止前进并恢复识别");

    Scenario constant_area(config, 0.0f, false);
    for (int sample = 1; sample <= 20; ++sample)
        constant_area.update(constant_area.approach_started + sample * 0.05,
                             constant_area.projectedGate());
    check(constant_area.machine.state() == FlightState::FlyForward &&
              !constant_area.machine.passageCommitted() && constant_area.machine.needsArmorObservation(),
          "面积没有增长时，超过前飞持续时间仍等待穿越条件");
    auto large = constant_area.projectedGate();
    large.area_ratio = config.armor_pass_area_ratio * 2.0f;
    constant_area.update(constant_area.seconds + 0.05, large);
    check(!constant_area.machine.passageCommitted(), "单次大面积且没有实际前进不能触发穿越计时");

    auto continued_parameters = config;
    continued_parameters.advance_duration_seconds = 1.0f;
    Scenario continued(continued_parameters);
    check(continued.machine.needsArmorObservation(),
          "面积触发计时后继续获取框口观测");
    auto visible_drift = continued.projectedGate();
    visible_drift.error_x_px = config.armor.center_tolerance_px * 1.5f;
    visible_drift.error_y_px = -config.armor.center_tolerance_px * 1.5f;
    visible_drift.bearing_error_rad = std::atan(visible_drift.error_x_px / 185.0f);
    visible_drift.elevation_error_rad = std::atan(visible_drift.error_y_px / 185.0f);
    const double committed_at = continued.forward_started;
    continued.update(committed_at + 0.05, visible_drift);
    check(continued.machine.state() == FlightState::FlyForward && continued.command.vx < 0.0f &&
              continued.command.vyaw < 0.0f && continued.command.vz < 0.0f &&
              continued.machine.needsArmorObservation(),
          "穿越计时中框口仍可见时，继续精确修正朝向和高度");
    continued.update(committed_at + 0.10, visible_drift);
    continued.update(committed_at + 0.15);
    check(continued.machine.state() == FlightState::FlyForward && continued.command.vx < 0.0f &&
              continued.machine.needsArmorObservation(),
          "短暂漏检时使用导航保持且继续允许重新识别");
    auto recovered_drift = visible_drift;
    recovered_drift.error_x_px = -visible_drift.error_x_px;
    recovered_drift.error_y_px = -visible_drift.error_y_px;
    recovered_drift.bearing_error_rad = -visible_drift.bearing_error_rad;
    recovered_drift.elevation_error_rad = -visible_drift.elevation_error_rad;
    continued.update(committed_at + 0.20, recovered_drift);
    check(continued.command.vyaw > 0.0f && continued.command.vz > 0.0f &&
              continued.machine.needsArmorObservation(),
          "有效间隔内重获框口后恢复当前方向的视觉修正");
    continued.update(committed_at + 0.25);
    continued.update(committed_at + 0.20 + config.armor.max_sample_gap_seconds + 0.01,
                     visible_drift);
    check(continued.machine.state() == FlightState::FlyForward &&
              !continued.machine.needsArmorObservation() &&
              std::abs(continued.command.vyaw) < 1e-6f && std::abs(continued.command.vz) < 1e-6f,
          "正常出画超过有效间隔后锁定导航，并忽略随后出现的背景候选");
    continued.enterBackward();
    check(continued.machine.state() == FlightState::FlyBackward,
          "短暂漏检、重获和出画均不重新开始穿越计时");

    Scenario delayed(continued_parameters);
    const double delayed_start = delayed.forward_started;
    delayed.update(delayed_start + 0.05, delayed.projectedGate());
    delayed.fc.heading_rad += 0.03f;
    delayed.fc.local_z_m += 0.01f;
    delayed.update(delayed_start + 0.05 + config.armor.max_sample_gap_seconds + 0.01,
                   visible_drift);
    check(delayed.machine.state() == FlightState::FlyForward &&
              !delayed.machine.needsArmorObservation() &&
              std::abs(delayed.command.vyaw) < 1e-6f && std::abs(delayed.command.vz) < 1e-6f,
          "整个控制循环停顿超过观测间隔后，新候选不能重新开启视觉修正");

    Scenario fixed_navigation(continued_parameters);
    fixed_navigation.update(fixed_navigation.forward_started + 0.05);
    fixed_navigation.update(fixed_navigation.forward_started + config.armor.max_sample_gap_seconds + 0.06);
    check(!fixed_navigation.machine.needsArmorObservation(), "框口出画后已经固定导航参考");
    fixed_navigation.fc.heading_rad += 0.04f;
    fixed_navigation.fc.local_z_m += 0.01f;
    fixed_navigation.enterBackward();
    check(fixed_navigation.command.vz != 0.0f && fixed_navigation.command.vyaw != 0.0f,
          "已经固定导航时，进入后退继续恢复原有航向和高度");

    auto recovery_config = config;
    recovery_config.armor.timeout_seconds = 2.0f;
    Scenario intermittent(recovery_config, 0.0f, false);
    const double deadline = intermittent.align_started + recovery_config.armor.timeout_seconds;
    const float guide_depth = recovery_config.target_distance_m;
    const VisionTarget recovery_guide{true, recovery_config.guide_ray_x * guide_depth,
        recovery_config.guide_ray_y * guide_depth, guide_depth, 1.0f};
    int recoveries = 0;
    bool guide_recovery = false;
    while (intermittent.seconds < deadline + 0.5 &&
           intermittent.machine.state() != FlightState::Land) {
        if (intermittent.machine.state() == FlightState::FlyForward) {
            intermittent.update(intermittent.seconds + 0.05);
            ++recoveries;
            guide_recovery = true;
        } else {
            intermittent.update(intermittent.seconds + 0.05,
                guide_recovery ? ArmorTarget{} : intermittent.projectedGate(), recovery_guide);
            guide_recovery = false;
        }
    }
    check(recoveries >= 2 && intermittent.machine.state() == FlightState::Land &&
              stopped(intermittent.command) && intermittent.seconds <= deadline + 0.051,
          "未提交穿越前反复丢失和恢复识别仍遵守首次调整开始的总超时");

    Scenario timed(config);
    auto short_config = config;
    short_config.advance_duration_seconds = config.armor.response_seconds * 0.5f;
    Scenario short_handoff(short_config);
    short_handoff.fc.heading_rad += 0.04f;
    short_handoff.fc.local_z_m += 0.01f;
    short_handoff.enterBackward();
    check(std::abs(short_handoff.command.vz) < 1e-6f && std::abs(short_handoff.command.vyaw) < 1e-6f &&
              !short_handoff.machine.needsArmorObservation(),
          "视觉仍有效的计时结束当帧，以当前航向和高度进入后退");
    timed.update(timed.forward_started + config.advance_duration_seconds - 0.001);
    check(timed.machine.state() == FlightState::FlyForward && timed.command.vx < 0.0f,
          "前飞时间未到时持续前飞");
    const auto before_repeat = timed.command;
    const auto repeated = timed.update(timed.seconds);
    check(repeated.vx == before_repeat.vx && repeated.vy == before_repeat.vy &&
          repeated.vz == before_repeat.vz && repeated.vyaw == before_repeat.vyaw &&
          timed.machine.state() == FlightState::FlyForward,
          "重复时间输入保持前飞状态");
    timed.enterBackward();
    const double backward_started = timed.seconds;
    timed.update(backward_started + 1.0);
    check(timed.machine.state() == FlightState::FlyBackward &&
          timed.machine.diagnostics().retreat_travelled_m == 0.0f,
          "本地位置没有变化时不能凭发送指令累计后退距离");
    timed.update(backward_started + 60.0);
    check(timed.machine.state() == FlightState::Land && stopped(timed.command) &&
          timed.machine.diagnostics().retreat_timed_out,
          "位置持续没有变化时按后退超时进入降落");

    for (int invalid = 0; invalid < 5; ++invalid) {
        Scenario failure(config);
        if (invalid % 2) failure.enterBackward();
        if (invalid == 0) failure.fc.local_position_valid = false;
        if (invalid == 1) failure.fc.heading_valid = false;
        if (invalid == 2) failure.fc.local_x_m = std::numeric_limits<float>::quiet_NaN();
        if (invalid == 3) failure.fc.heading_rad = std::numeric_limits<float>::infinity();
        if (invalid == 4) failure.fc.optical_flow_distance_valid = false;
        failure.update(failure.seconds + 0.05);
        check(failure.machine.state() == FlightState::Failsafe && stopped(failure.command),
              "前飞与后退拒绝无效位置、航向及光流数据");
    }

    Scenario reversed_time(config);
    reversed_time.update(reversed_time.forward_started - 0.01);
    check(reversed_time.machine.state() == FlightState::Failsafe && stopped(reversed_time.command),
          "运动状态拒绝早于状态起始时间的更新");

    Scenario reset_position(config);
    reset_position.enterBackward();
    reset_position.fc.local_x_m -= 2.0f;
    reset_position.update(reset_position.seconds + 0.05);
    check(reset_position.machine.state() == FlightState::Failsafe && stopped(reset_position.command),
          "本地坐标突然跳变时停止，防止将坐标重置计为后退距离");

    Scenario stationary_reset(config);
    stationary_reset.enterBackward();
    const double stationary_started = stationary_reset.seconds;
    for (int sample = 1; sample <= 40; ++sample)
        stationary_reset.update(stationary_started + sample * 0.05);
    check(stationary_reset.machine.state() == FlightState::FlyBackward &&
          stationary_reset.machine.diagnostics().retreat_travelled_m == 0.0f,
          "静止两秒后仍等待实测后退位移");
    stationary_reset.fc.local_x_m -= 0.50f;
    stationary_reset.update(stationary_reset.seconds + 0.05);
    check(stationary_reset.machine.state() == FlightState::Failsafe && stopped(stationary_reset.command),
          "静止后半米坐标重置不得被计为后退完成距离");
}

// 使用 NED 刚体平移与航向运动方程，并加入 0.15 秒速度响应延迟。
void checkMotionModel(StateMachineConfig config, float heading, bool disturb) {
    Scenario scenario(config, heading);
    const double cosine = std::cos(heading), sine = std::sin(heading);
    const double original_x = scenario.fc.local_x_m;
    const double original_y = scenario.fc.local_y_m;
    const double original_z = scenario.fc.local_z_m;
    double north_speed = 0.0, east_speed = 0.0, down_speed = 0.0, yaw_speed = 0.0;
    double backward_x = 0.0, backward_y = 0.0;
    bool backward_seen = false, disturbance_applied = false;
    double maximum_cross_error = 0.0;
    for (int step = 0; step < 2000 && scenario.machine.state() != FlightState::Land; ++step) {
        const double intervals[]{0.04, 0.07, 0.05, 0.03};
        const double dt = intervals[step % 4];
        if (disturb && !disturbance_applied && scenario.seconds - scenario.forward_started > 0.25) {
            scenario.fc.local_x_m -= static_cast<float>(0.04 * sine);
            scenario.fc.local_y_m += static_cast<float>(0.04 * cosine);
            scenario.fc.local_z_m += 0.05f;
            scenario.fc.heading_rad += 0.12f;
            scenario.fc.heading_rad = std::fmod(scenario.fc.heading_rad, 6.283185307f);
            disturbance_applied = true;
        }
        const double current_cosine = std::cos(scenario.fc.heading_rad);
        const double current_sine = std::sin(scenario.fc.heading_rad);
        const double requested_north = -scenario.command.vx * current_cosine +
                                       scenario.command.vy * current_sine;
        const double requested_east = -scenario.command.vx * current_sine -
                                      scenario.command.vy * current_cosine;
        const double alpha = 1.0 - std::exp(-dt / 0.15);
        north_speed += alpha * (requested_north - north_speed);
        east_speed += alpha * (requested_east - east_speed);
        down_speed += alpha * (scenario.command.vz - down_speed);
        yaw_speed += alpha * (-scenario.command.vyaw - yaw_speed);
        scenario.fc.local_x_m += static_cast<float>(north_speed * dt);
        scenario.fc.local_y_m += static_cast<float>(east_speed * dt);
        scenario.fc.local_z_m += static_cast<float>(down_speed * dt);
        scenario.fc.heading_rad += static_cast<float>(yaw_speed * dt);
        scenario.fc.heading_rad = std::fmod(scenario.fc.heading_rad + 6.283185307f, 6.283185307f);
        scenario.fc.local_vx_mps = static_cast<float>(north_speed);
        scenario.fc.local_vy_mps = static_cast<float>(east_speed);
        scenario.fc.local_vz_mps = static_cast<float>(down_speed);
        const auto previous = scenario.machine.state();
        scenario.update(scenario.seconds + dt);
        check(scenario.machine.state() != FlightState::Failsafe,
              "连续运动学反馈保持位置有效");
        check(std::abs(scenario.command.vx) <= config.max_forward_speed_mps + 1e-6f &&
              std::abs(scenario.command.vy) <= config.max_lateral_speed_mps + 1e-6f &&
              std::abs(scenario.command.vz) <= config.max_vertical_speed_mps + 1e-6f &&
              std::abs(scenario.command.vyaw) <= config.max_track_yaw_radps + 1e-6f,
              "航向变化和位置扰动期间各分量保持限速");
        if (previous == FlightState::FlyForward && scenario.machine.state() == FlightState::FlyBackward) {
            check(scenario.seconds - scenario.forward_started >= config.advance_duration_seconds,
                  "运动模型中的前飞持续时间达到配置值");
            backward_x = scenario.fc.local_x_m;
            backward_y = scenario.fc.local_y_m;
            backward_seen = true;
        }
        const double cross = -(scenario.fc.local_x_m - original_x) * sine +
                              (scenario.fc.local_y_m - original_y) * cosine;
        maximum_cross_error = std::max(maximum_cross_error, std::abs(cross));
    }
    check(backward_seen && scenario.machine.state() == FlightState::Land && stopped(scenario.command),
          "前飞、按距离后退和降落构成完整运动流程");
    check(!scenario.machine.diagnostics().retreat_timed_out, "运动模型通过实际位移完成后退");
    const double distance = -((scenario.fc.local_x_m - backward_x) * cosine +
                              (scenario.fc.local_y_m - backward_y) * sine);
    const double tolerance = std::min(config.distance_tolerance_m, config.retreat_distance_m * 0.10f);
    check(std::abs(distance - config.retreat_distance_m) <= tolerance + 0.002,
          "NED 实际后退位移满足目标距离容差");
    check(maximum_cross_error < 0.045 && std::abs(scenario.fc.local_z_m - original_z) < 0.012,
          "航向与位置控制消除横向和高度扰动");
    const double final_cross = -(scenario.fc.local_x_m - original_x) * sine +
                               (scenario.fc.local_y_m - original_y) * cosine;
    const double final_heading = std::remainder(scenario.fc.heading_rad - heading, 6.283185307);
    check(std::abs(final_cross) < 0.01 && std::abs(final_heading) < 0.01,
          "后退完成时恢复原航向及直线路径");
    const double land_started = scenario.seconds;
    scenario.update(land_started + config.landing_guard_seconds * 0.5);
    check(stopped(scenario.command), "降落保持时间内停止平移与下降");
    scenario.update(land_started + config.landing_guard_seconds + 0.01);
    check(scenario.command.vz > 0.0f, "降落保持结束后下降");
    scenario.fc.optical_flow_distance_m = config.landing_height_m * 0.5f;
    scenario.update(scenario.seconds + 0.05);
    check(scenario.machine.state() == FlightState::Finished && scenario.command.land_done &&
          stopped(scenario.command), "达到停桨高度后完成降落");
}

void checkConfiguration(const StateMachineConfig& parameters) {
    for (int invalid = 0; invalid < 6; ++invalid) {
        auto config = parameters;
        if (invalid == 0) config.advance_speed_mps = 0.0f;
        if (invalid == 1) config.advance_speed_mps = -0.1f;
        if (invalid == 2) config.advance_duration_seconds = -1.0f;
        if (invalid == 3) config.advance_duration_seconds = std::numeric_limits<float>::infinity();
        if (invalid == 4) config.retreat_distance_m = -0.1f;
        if (invalid == 5) config.retreat_distance_m = std::numeric_limits<float>::quiet_NaN();
        bool rejected = false;
        try {
            FlightStateMachine machine(config);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        check(rejected, "构造状态机时拒绝无效运动参数");
    }

    auto limited = parameters;
    limited.advance_speed_mps = parameters.max_forward_speed_mps + 1.0f;
    limited.armor.response_seconds = 0.0f;
    Scenario direct(limited);
    direct.update(direct.forward_started + 0.01);
    check(direct.machine.needsArmorObservation() &&
              std::abs(direct.command.vx + limited.max_forward_speed_mps) < 1e-6f,
          "零响应时间直接前飞且高于全局上限的运动速度按全局配置限制");

    limited.max_lateral_speed_mps = 0.0f;
    Scenario no_lateral(limited);
    no_lateral.update(no_lateral.forward_started + 0.01);
    check(no_lateral.command.vx < 0.0f && no_lateral.command.vy == 0.0f,
          "横向速度上限为零时仍保留直线前进");

    auto disabled_forward = parameters;
    disabled_forward.max_forward_speed_mps = 0.0f;
    Scenario no_forward_axis(disabled_forward, 0.0f, false);
    no_forward_axis.update(no_forward_axis.approach_started + disabled_forward.armor.timeout_seconds,
                           no_forward_axis.projectedGate());
    check(no_forward_axis.machine.state() == FlightState::Land && stopped(no_forward_axis.command),
          "前后轴关闭且无法达到穿越条件时，接近超时进入降落");

    auto slow_parameters = parameters;
    slow_parameters.max_forward_speed_mps = 0.001f;
    slow_parameters.advance_speed_mps = 1.0f;
    Scenario slow(slow_parameters, 0.0f, false);
    for (int sample = 0; sample < 20; ++sample) {
        slow.fc.local_x_m += 0.00005f;
        slow.update(slow.seconds + 0.05, slow.projectedGate());
    }
    check(slow.machine.state() == FlightState::FlyForward && !slow.machine.passageCommitted() &&
              slow.command.vx < 0.0f &&
              std::abs(slow.command.vx) <= slow_parameters.max_forward_speed_mps,
          "低速下实际接近位移不足时继续等待面积确认并遵守配置限速");

    auto gradual_parameters = parameters;
    gradual_parameters.max_forward_speed_mps = 0.01f;
    gradual_parameters.advance_speed_mps = 0.01f;
    gradual_parameters.armor.timeout_seconds = 30.0f;
    Scenario gradual(gradual_parameters, 0.0f, false);
    const double gradual_started = gradual.seconds;
    const float gradual_origin_x = gradual.fc.local_x_m;
    for (int sample = 0; sample < 500 && !gradual.machine.passageCommitted(); ++sample) {
        gradual.fc.local_x_m += 0.0005f;
        gradual.fc.local_vx_mps = 0.01f;
        gradual.update(gradual.seconds + 0.05, gradual.projectedGate());
        check(gradual.machine.state() == FlightState::FlyForward,
              "慢速连续接近在合法超时内保持前飞");
    }
    check(gradual.machine.passageCommitted() &&
              gradual.fc.local_x_m - gradual_origin_x > 0.005f &&
              gradual.seconds - gradual_started > 1.0 &&
              gradual.projectedGate().area_ratio >= gradual_parameters.armor_pass_area_ratio,
          "每四帧位移不足五毫米的慢速接近能通过连续段累计面积与位移启动计时");

    auto skipped = parameters;
    skipped.advance_duration_seconds = 0.0f;
    Scenario backward_only(skipped);
    check(backward_only.command.vx > 0.0f &&
              backward_only.machine.state() == FlightState::FlyBackward,
          "零前飞时长直接进入后退");
    skipped.retreat_distance_m = 0.0f;
    Scenario no_motion(skipped);
    check(no_motion.machine.state() == FlightState::Land && stopped(no_motion.command),
          "零前飞时长和零后退距离直接进入降落");
    skipped.advance_duration_seconds = parameters.advance_duration_seconds;
    Scenario no_retreat(skipped);
    no_retreat.update(no_retreat.forward_started + skipped.advance_duration_seconds);
    check(no_retreat.machine.state() == FlightState::Land && stopped(no_retreat.command),
          "前飞完成后零后退距离直接进入降落");
}

void checkRuntimeConfiguration() {
    const auto write = [](const std::string& source_path, const std::string& path,
                          const std::vector<std::pair<std::string, double>>& overrides) {
        cv::FileStorage source(source_path, cv::FileStorage::READ);
        check(source.isOpened(), "读取完整配置用于参数边界回归");
        std::filesystem::create_directories("build-nano");
        cv::FileStorage output(path, cv::FileStorage::WRITE);
        check(output.isOpened(), "创建完整配置边界夹具");
        for (const auto& node : source.root()) {
            const std::string name = node.name();
            const auto replacement = std::find_if(overrides.begin(), overrides.end(),
                [&](const auto& field) { return field.first == name; });
            output << name;
            if (replacement != overrides.end()) {
                if (node.isInt()) output << static_cast<int>(replacement->second);
                else output << replacement->second;
            } else if (node.isString()) output << static_cast<std::string>(node);
            else if (node.isInt()) output << static_cast<int>(node);
            else if (node.isReal()) output << static_cast<double>(node);
            else if (node.isMap()) {
                cv::Mat matrix;
                node >> matrix;
                output << matrix;
            } else throw std::runtime_error("配置字段应为标量或OpenCV矩阵");
        }
    };
    const auto load = [&](const std::vector<std::pair<std::string, double>>& overrides) {
        const std::string path = "build-nano/config_limits_regression.yaml";
        write("config/fly_config.yaml", path, overrides);
        RuntimeConfig runtime;
        const bool accepted = loadRuntimeConfig(path, "config/camera_config.yaml",
                                                "config/armor_config.yaml", runtime);
        check(std::filesystem::remove(path), "清理完整飞行配置边界夹具");
        check(accepted, "完整配置允许零参数、独立超时和取消的人为上下限");
        return runtime;
    };
    const auto zero = load({
        {"send_rate_hz", 200}, {"message_timeout_ms", 6000}, {"preflight_stable_seconds", 0},
        {"height_tolerance_m", 0}, {"takeoff_speed_mps", 0}, {"search_timeout_seconds", 0},
        {"forward_speed_mps", 0}, {"lateral_speed_mps", 0}, {"vertical_speed_mps", 0},
        {"search_yaw_speed_deg_s", 0}, {"yaw_max_radps", 0},
        {"track_min_ellipse_ratio", 0}, {"front_observe_far_ellipse_ratio", 1.2},
        {"front_observe_distance_m", 0}, {"front_stable_seconds", 0},
        {"shape_probe_angular_speed_radps", 0}, {"shape_probe_interval_seconds", 0},
        {"shape_probe_min_improvement", 2}, {"center_tolerance_px", 0},
        {"armor_align_timeout_seconds", 0}, {"armor_loss_timeout_seconds", 0},
        {"armor_center_filter_seconds", 0}, {"armor_response_seconds", 0},
        {"armor_pass_area_ratio", 0},
        {"advance_duration_seconds", 0}, {"retreat_distance_m", 0},
        {"landing_speed_mps", 0}, {"landing_stop_height_m", 0},
        {"landing_guard_seconds", 0}, {"log_interval_seconds", 0},
        {"light_target_y_offset_ratio", 0.75}});
    check(zero.communication.send_rate_hz == 200 &&
              zero.communication.command_timeout_ms == 6000 &&
              zero.flight.max_forward_speed_mps == 0.0f && zero.flight.retreat_distance_m == 0.0f &&
              zero.flight.armor_pass_area_ratio == 0.0f &&
              std::isfinite(zero.flight.guide_ray_y),
          "真实加载保留零参数与放宽后的通信和目标偏移配置");
    const auto independent = load({
        {"send_rate_hz", 1}, {"message_timeout_ms", 1}, {"target_loss_hold_seconds", 20},
        {"distance_tolerance_m", 2}, {"light_target_y_offset_ratio", -0.75},
        {"front_observe_forward_speed_mps", 3}, {"advance_speed_mps", 4},
        {"armor_align_timeout_seconds", 1}, {"armor_loss_timeout_seconds", 20},
        {"armor_response_seconds", 50}, {"armor_pass_area_ratio", 2}});
    check(independent.communication.send_rate_hz == 1 &&
              independent.flight.armor.loss_timeout_seconds == 20.0f &&
              independent.flight.armor.response_seconds == 50.0f &&
              independent.flight.armor_pass_area_ratio == 2.0f &&
              independent.flight.advance_speed_mps == 4.0f &&
              std::isfinite(independent.flight.guide_ray_y),
          "独立参数超过旧范围时保持用户配置值");

    const std::string camera_path = "build-nano/camera_limits_regression.yaml";
    const std::string armor_path = "build-nano/armor_limits_regression.yaml";
    write("config/camera_config.yaml", camera_path, {
        {"light_threshold", -1}, {"light_min_area", 0}, {"light_max_area", 1000000},
        {"light_min_circularity", 2}, {"light_max_aspect_ratio_diff", 2},
        {"green_hue_min", -20}, {"green_hue_max", 400},
        {"green_saturation_min", -1}, {"green_value_min", 500}, {"min_green_ratio", 2}});
    write("config/armor_config.yaml", armor_path, {
        {"blue_h_min", -20}, {"blue_h_max", 400}, {"saturation_min", -1}, {"value_min", 500},
        {"min_area", 0}, {"min_aspect_ratio", 0}, {"max_aspect_ratio", 100},
        {"max_bar_angle_deg", 180}, {"max_pair_angle_diff_deg", 180},
        {"max_length_ratio_diff", 4}, {"max_vertical_offset_ratio", 0},
        {"min_center_spacing_ratio", 0}, {"max_center_spacing_ratio", 0}});
    RuntimeConfig detectors;
    const bool detector_accepted = loadRuntimeConfig("config/fly_config.yaml", camera_path,
                                                    armor_path, detectors);
    const bool camera_removed = std::filesystem::remove(camera_path);
    const bool armor_removed = std::filesystem::remove(armor_path);
    check(camera_removed && armor_removed,
          "清理识别阈值完整配置夹具");
    check(detector_accepted && detectors.light.green_hue_min == -20 &&
              detectors.light.green_value_min == 500 && detectors.light.min_green_ratio == 2.0f &&
              detectors.armor.max_bar_angle_deg == 180.0f &&
              detectors.armor.min_center_spacing_ratio == 0.0f &&
              detectors.armor.max_center_spacing_ratio == 0.0f,
          "真实配置解析保留超出颜色值域的阈值及零几何下限");

    const std::string invalid_path = "build-nano/config_limits_regression.yaml";
    write("config/fly_config.yaml", invalid_path,
          {{"light_target_y_offset_ratio", std::numeric_limits<float>::max()}});
    RuntimeConfig overflowing;
    const bool overflow_accepted = loadRuntimeConfig(invalid_path, "config/camera_config.yaml",
                                                    "config/armor_config.yaml", overflowing);
    check(std::filesystem::remove(invalid_path), "清理派生投影溢出配置夹具");
    check(!overflow_accepted, "有限偏移导致派生投影溢出时拒绝配置");
}
}  // namespace

int main() {
    RuntimeConfig runtime;
    check(loadRuntimeConfig("config/fly_config.yaml", "config/camera_config.yaml",
                            "config/armor_config.yaml", runtime), "加载正式运动配置");
    checkStateBoundaries(runtime.flight);
    checkConfiguration(runtime.flight);
    checkRuntimeConfiguration();
    for (float heading : {0.0f, 1.5707963f, 3.10f, 6.25f})
        checkMotionModel(runtime.flight, heading, true);
    for (float distance : {0.50f, 0.90f}) {
        auto maximum_speed = runtime.flight;
        maximum_speed.advance_speed_mps = maximum_speed.max_forward_speed_mps;
        maximum_speed.retreat_distance_m = distance;
        checkMotionModel(maximum_speed, 1.5707963f, true);
    }
    auto small = runtime.flight;
    small.retreat_distance_m = 0.01f;
    small.advance_duration_seconds = 0.01f;
    checkMotionModel(small, 0.0f, false);
    std::cout << "通过：位置反馈后退、前飞计时、航向与路径保持、运动学闭环及异常保护\n";
}
