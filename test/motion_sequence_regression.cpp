#include "state_machine.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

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

    explicit Scenario(StateMachineConfig parameters, float heading = 0.0f)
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
        armor.error_x_px = config.armor.center_tolerance_px + 10.0f;
        armor.bearing_error_rad = 0.10f;
        for (int i = 0; i < 100 && machine.state() == FlightState::Track; ++i) {
            seconds += 0.05;
            command = machine.update(fc, guide, timeAt(seconds), armor);
        }
        check(machine.state() == FlightState::ArmorAlign,
              "引导灯距离和正面观察满足且 Armor 可见时进入调整");
        armor.error_x_px = 0.0f;
        armor.bearing_error_rad = 0.0f;
        seconds += 0.05;
        command = machine.update(fc, guide, timeAt(seconds), armor);
        check(machine.state() == FlightState::FlyForward && command.vx < 0.0f,
              "首个有效 Armor 中心帧当帧开始前飞");
        forward_started = seconds;
    }

    FcCommand update(double at) {
        seconds = at;
        command = machine.update(fc, {}, timeAt(at));
        return command;
    }

    void enterBackward() {
        update(forward_started + config.advance_duration_seconds);
        check(machine.state() == FlightState::FlyBackward && command.vx > 0.0f,
              "前飞到期后当帧进入后退");
    }
};

void checkStateBoundaries(const StateMachineConfig& config) {
    Scenario timed(config);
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
        if (invalid == 1) config.advance_speed_mps = config.max_forward_speed_mps + 0.1f;
        if (invalid == 2) config.advance_duration_seconds = -1.0f;
        if (invalid == 3) config.advance_duration_seconds = std::numeric_limits<float>::infinity();
        if (invalid == 4) config.retreat_distance_m = 0.0f;
        if (invalid == 5) config.retreat_distance_m = std::numeric_limits<float>::quiet_NaN();
        bool rejected = false;
        try {
            FlightStateMachine machine(config);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        check(rejected, "构造状态机时拒绝无效运动参数");
    }
}
}  // namespace

int main() {
    RuntimeConfig runtime;
    check(loadRuntimeConfig("config/fly_config.yaml", "config/camera_config.yaml",
                            "config/armor_config.yaml", runtime), "加载正式运动配置");
    checkStateBoundaries(runtime.flight);
    checkConfiguration(runtime.flight);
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
