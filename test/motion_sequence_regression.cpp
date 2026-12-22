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

// 使用 NED 刚体平移与航向运动方程，并加入 0.15 秒速度响应延迟。
void integrateMotion(FcState& fc, const FcCommand& command, double& yaw_speed, double dt) {
    const double cosine = std::cos(fc.heading_rad);
    const double sine = std::sin(fc.heading_rad);
    const double north = -command.vx * cosine + command.vy * sine;
    const double east = -command.vx * sine - command.vy * cosine;
    const double alpha = 1.0 - std::exp(-dt / 0.15);
    fc.local_vx_mps += static_cast<float>(alpha * (north - fc.local_vx_mps));
    fc.local_vy_mps += static_cast<float>(alpha * (east - fc.local_vy_mps));
    fc.local_vz_mps += static_cast<float>(alpha * (command.vz - fc.local_vz_mps));
    yaw_speed += alpha * (-command.vyaw - yaw_speed);
    fc.local_x_m += static_cast<float>(fc.local_vx_mps * dt);
    fc.local_y_m += static_cast<float>(fc.local_vy_mps * dt);
    fc.local_z_m += static_cast<float>(fc.local_vz_mps * dt);
    fc.heading_rad += static_cast<float>(yaw_speed * dt);
    fc.heading_rad = std::fmod(fc.heading_rad + 6.283185307f, 6.283185307f);
}

void checkRotatingSearch() {
    StateMachineConfig config;
    config.target_heading_rad = static_cast<float>(CV_PI);
    config.max_search_yaw_radps = static_cast<float>(CV_PI / 3);
    for (int hz : {10, 20}) {
        FlightStateMachine machine(config);
        FcState fc;
        fc.heartbeat_valid = fc.optical_flow_distance_valid = fc.height_valid = true;
        fc.local_position_valid = fc.heading_valid = true;
        fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
        const double dt = 1.0 / hz;
        double yaw_speed = 0;
        machine.update(fc, {}, timeAt(0));
        machine.update(fc, {}, timeAt(dt));
        fc.local_x_m = 0.12f;
        fc.local_y_m = -0.09f;
        for (int step = 0; step < 6 * hz; ++step) {
            const auto command = machine.update(fc, {}, timeAt((step + 2) * dt));
            check(machine.state() == FlightState::Search && command.vyaw == config.max_search_yaw_radps &&
                      command.vz == 0, "完整旋转期间保持搜索航向角速度和高度控制");
            integrateMotion(fc, command, yaw_speed, dt);
        }
        const float remaining = std::hypot(fc.local_x_m, fc.local_y_m);
        check(remaining < 0.05f, "持续旋转六秒后将十五厘米位置扰动减小至五厘米以内");
        std::cout << hz << " Hz 旋转搜索运动学测试，六秒后水平偏差 " << remaining << " 米\n";
    }
}

void checkHorizontalHold() {
    StateMachineConfig config;
    config.target_heading_rad = 0.0f;
    config.search_timeout_seconds = 1.0f;
    config.takeoff_speed_mps = 0.8f;
    config.landing_speed_mps = 0.1f;
    FcState fc;
    fc.heartbeat_valid = fc.optical_flow_distance_valid = fc.height_valid = true;
    fc.local_position_valid = fc.heading_valid = true;
    fc.local_x_m = 4.0f;
    fc.local_y_m = -2.0f;
    fc.optical_flow_distance_m = 0.02f;
    FlightStateMachine machine(config);
    const auto update = [&](double seconds) { return machine.update(fc, {}, timeAt(seconds)); };
    const auto near = [](float a, float b) { return std::abs(a - b) < 1e-6f; };
    auto command = update(0);
    check(command.vx == 0 && command.vy == 0 && command.vz == -config.takeoff_speed_mps,
          "起飞参考点采用当前本地坐标");
    fc.local_x_m += 0.10f;
    fc.local_vy_mps = -0.10f;
    fc.local_z_m = -0.4f;
    command = update(0.5);
    check(near(command.vx, 0.03f) && near(command.vy, -0.035f) &&
              command.vz == -config.takeoff_speed_mps && command.vyaw == 0,
          "起飞时按位置误差和实测速度反向纠偏，保持升高速度");

    fc.local_vy_mps = 0;
    fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
    update(1.0);
    command = update(1.05);
    check(machine.state() == FlightState::Search && command.vx == 0 && command.vy == 0,
          "旋转搜索使用当前水平位置");
    fc.local_x_m += 0.10f;
    fc.heading_rad = static_cast<float>(CV_PI / 2);
    fc.height_m -= 0.1f;
    command = update(1.15);
    check(near(command.vx, 0) && near(command.vy, -0.03f) &&
              command.vyaw == config.max_search_yaw_radps && command.vz == -config.max_vertical_speed_mps,
          "机头朝东时向北漂移需要向机体右侧修正，搜索转速和升降保持原值");
    fc.local_y_m -= 0.3f;
    command = update(1.4);
    check(near(std::hypot(command.vx, command.vy), 0.06f), "斜向定点修正按水平合速度限幅");
    fc.local_position_valid = false;
    command = update(1.45);
    check(command.vx == 0 && command.vy == 0 && command.vyaw == config.max_search_yaw_radps,
          "本地定位失效时保留原搜索控制");
    fc.local_position_valid = true;
    fc.local_x_m += 2.0f;
    command = update(1.50);
    check(command.vx == 0 && command.vy == 0, "定位恢复后按当前位置重新建立参考");
    fc.local_y_m += 1.0f;
    command = update(1.55);
    check(command.vx == 0 && command.vy == 0 && command.vyaw == config.max_search_yaw_radps,
          "本地坐标突然重置时放弃旧参考，保留搜索旋转");
    fc.local_y_m += 0.1f;
    command = update(1.60);
    check(near(command.vx, 0.03f) && near(command.vy, 0), "坐标重置后以新参考点继续定点");
    fc.heading_rad = std::numeric_limits<float>::quiet_NaN();
    command = update(1.65);
    check(command.vx == 0 && command.vy == 0 && command.vyaw == config.max_search_yaw_radps,
          "搜索航向读数无效时暂停水平修正");
    fc.heading_rad = 0;
    fc.local_x_m += 0.1f;
    check(stopped(update(2.0)) && machine.state() == FlightState::Land,
          "搜索超时时清除定点修正并按时进入降落");
    check(stopped(update(2.05)), "降落独立记录当前位置");
    fc.local_y_m += 0.1f;
    command = update(2.1);
    check(near(command.vy, 0.03f) && command.vz == 0 && !command.land_done,
          "降落保护等待期间保持水平位置");
    command = update(4.0);
    check(near(command.vy, 0.03f) && command.vz == config.landing_speed_mps && !command.land_done,
          "下降时沿用保护期间的参考点和配置的下降速度");
    fc.optical_flow_distance_m = config.landing_height_m;
    command = update(4.05);
    check(stopped(command) && command.land_done && machine.state() == FlightState::Finished,
          "光流到达停桨高度的当帧清除全部运动指令");
}

void checkVisualHover() {
    StateMachineConfig config;
    config.target_heading_rad = 0.0f;
    FlightStateMachine machine(config);
    FcState fc;
    fc.heartbeat_valid = fc.optical_flow_distance_valid = fc.height_valid = true;
    fc.local_position_valid = fc.heading_valid = true;
    fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
    const VisionTarget guide{true, 0, 0, config.target_distance_m};
    const ArmorTarget centered{true};
    machine.update(fc, guide, timeAt(0));
    machine.update(fc, guide, timeAt(0.05));
    fc.local_x_m = 0.05f;
    auto command = machine.update(fc, guide, timeAt(0.10));
    check(machine.state() == FlightState::Track && command.vx > 0 && command.vy == 0,
          "引导灯居中等待框口时修正水平漂移");
    fc.heading_rad = 0.3f;
    command = machine.update(fc, guide, timeAt(0.15));
    check(command.vx == 0 && command.vyaw > 0 &&
              std::abs(command.vy + command.vyaw * guide.z_m) < 1e-6f,
          "恢复固定航向转向时释放定点参考，保持转向横移补偿");
    fc.heading_rad = 0;
    fc.local_y_m = 0.08f;
    check(stopped(machine.update(fc, guide, timeAt(0.20), centered)),
          "框口首次居中时使用新位置");
    const FcState origin = fc;
    fc.local_y_m += 0.03f;
    command = machine.update(fc, guide, timeAt(0.25), centered);
    check(machine.state() == FlightState::ArmorAlign && command.vy > 0 && command.vyaw == 0,
          "框口居中等待确认时启用水平保持");
    // 相同视觉、航向和实测速度下，只改变本地位置，检查原控制的四个速度分量。
    const auto checkPriority = [&](FcState observation, const ArmorTarget& frame, const char* message) {
        auto control = machine;
        observation.local_y_m = origin.local_y_m;
        const auto expected = control.update(observation, guide, timeAt(0.30), frame);
        check(!stopped(expected), "优先级验证需要正在执行的修正指令");
        for (float side : {-1.0f, 1.0f}) {
            auto displaced = machine;
            observation.local_x_m = origin.local_x_m + side * 0.04f;
            observation.local_y_m = origin.local_y_m + side * 0.03f;
            const auto actual = displaced.update(observation, guide, timeAt(0.30), frame);
            check(actual.vx == expected.vx && actual.vy == expected.vy &&
                  actual.vz == expected.vz && actual.vyaw == expected.vyaw, message);
        }
    };
    ArmorTarget offset = centered;
    offset.error_x_px = 4.0f;
    offset.center_ray.x = 0.02f;
    offset.bearing_error_rad = std::atan(offset.center_ray.x);
    checkPriority(fc, offset, "框口居中修正不受同向或反向位置偏差影响");
    auto braking = fc;
    braking.local_vy_mps = 0.1f;
    checkPriority(braking, centered, "框口居中后保留原有横向制动");
    auto turning = fc;
    turning.heading_rad = static_cast<float>(CV_PI / 360.0);
    checkPriority(turning, centered, "半度航向微调时保持转向与横移的比例");
    offset.error_x_px = -4.0f;
    offset.center_ray.x = -0.02f;
    offset.bearing_error_rad = std::atan(offset.center_ray.x);
    checkPriority(turning, offset, "转向横移与视觉反馈接近相消时仍优先保持航向控制");
    ArmorTarget lower = centered;
    lower.error_y_px = 4.0f;
    lower.center_ray.y = 0.02f;
    lower.elevation_error_rad = std::atan(lower.center_ray.y);
    checkPriority(fc, lower, "框口升降调整期间保持原有指令");
    auto small_error = machine;
    offset.error_x_px = -0.25f;
    offset.center_ray.x = -0.00125f;
    offset.bearing_error_rad = std::atan(offset.center_ray.x);
    const auto residual = small_error.update(fc, guide, timeAt(0.30), offset);
    check(std::abs(residual.vy - command.vy) < 1e-6f, "同向微小残余不重复增加定点速度");
    auto resumed = machine;
    resumed.update(turning, guide, timeAt(0.30), centered);
    check(stopped(resumed.update(fc, guide, timeAt(0.31), centered)),
          "航向微调结束后重新记录悬停位置");
    auto drifted = fc;
    drifted.local_y_m += 0.01f;
    check(resumed.update(drifted, guide, timeAt(0.32), centered).vy > 0,
          "恢复悬停后继续抑制新参考点附近的漂移");
    check(stopped(machine.update(fc, {}, timeAt(0.30))), "两种观测均丢失时保留原有停止保护");
    fc.local_x_m += 0.1f;
    check(stopped(machine.update(fc, guide, timeAt(0.35), centered)),
          "重新获得视觉参考时清除旧悬停坐标");
    fc.local_x_m += 0.02f;
    for (int i = 1; i <= 4; ++i)
        command = machine.update(fc, guide, timeAt(0.35 + i * 0.05), centered);
    check(machine.state() == FlightState::FlyForward && command.vx == -config.advance_speed_mps,
          "完成稳定确认后当帧解除位置保持并按配置前飞");
}

void checkHoverProjection(const RuntimeConfig& runtime) {
    auto config = runtime.flight;
    FcState fc;
    fc.heartbeat_valid = fc.optical_flow_distance_valid = fc.height_valid = true;
    fc.local_position_valid = fc.heading_valid = true;
    fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
    fc.heading_rad = static_cast<float>(CV_PI);
    config.target_heading_rad = fc.heading_rad;
    const float depth = config.target_distance_m;
    const cv::Point2f guide_ray(config.guide_ray_x, config.guide_ray_y);
    const VisionTarget guide{true, guide_ray.x * depth, guide_ray.y * depth, depth};
    ArmorResult frame;
    frame.found = true;
    frame.pixel_center = {160.0f, 180.0f * (0.5f + runtime.armor_target_y_offset_ratio)};
    const auto centered = makeArmorTarget(frame, {320, 180}, runtime.camera_matrix, runtime.dist_coeffs,
                                          runtime.armor_target_y_offset_ratio);
    check(centered.valid, "使用标定参数计算框口目标射线");
    for (const auto& target : {ArmorTarget{}, centered}) {
        FlightStateMachine machine(config);
        machine.update(fc, guide, timeAt(0));
        machine.update(fc, guide, timeAt(0.05), target);
        auto displaced = fc;
        displaced.local_x_m += 0.05f * std::cos(fc.heading_rad);
        displaced.local_y_m += 0.05f * std::sin(fc.heading_rad);
        const auto command = machine.update(displaced, guide, timeAt(0.10), target);
        const auto ray = target.valid ? target.center_ray : guide_ray;
        check(command.vx > 0 && command.vyaw == 0 &&
              std::abs(command.vy - command.vx * ray.x) < 1e-6f &&
              std::abs(command.vz + command.vx * ray.y) < 1e-6f,
              "前后定点修正按当前引导灯或框口射线同步补偿横移和高度");
    }
}

struct Scenario {
    StateMachineConfig config;
    FlightStateMachine machine;
    FcState fc;
    FcCommand command;
    double seconds = 0.0;
    double forward_started = 0.0;
    double approach_started = 0.0;
    double near_started = 0.0;
    float gate_depth_m = 0.40f;
    float gate_area_scale = 0.0f;
    float approach_x_m = 0.0f;
    float approach_y_m = 0.0f;
    float approach_heading_rad = 0.0f;
    double yaw_speed = 0.0;

    static StateMachineConfig gateAt(StateMachineConfig parameters, float heading) {
        parameters.target_heading_rad = heading;
        return parameters;
    }

    explicit Scenario(StateMachineConfig parameters, float heading = 0.0f, bool commit = true)
        : config(gateAt(parameters, heading)), machine(config) {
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
        update(seconds + 0.05, {}, guide);
        near_started = seconds;
        check(machine.state() == FlightState::Track, "Armor 尚不可见时保持引导灯跟踪");
        ArmorTarget armor;
        armor.valid = true;
        gate_depth_m = std::max(config.target_distance_m, 0.20f);
        gate_area_scale = std::max(config.armor_pass_area_ratio * 0.5f, 0.01f) *
                          gate_depth_m * gate_depth_m;
        armor.area_ratio = gate_area_scale / (gate_depth_m * gate_depth_m);
        armor.error_x_px = config.armor.center_tolerance_px + 10.0f;
        armor.bearing_error_rad = 0.10f;
        update(seconds + 0.05, armor, guide);
        check(machine.state() == FlightState::ArmorAlign,
              "引导灯距离和正面观察满足且 Armor 可见时进入调整");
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
        approach_heading_rad = fc.heading_rad;
        check(std::abs(command.vx + config.advance_speed_mps) < 1e-6f,
              "中心稳定时进入前飞当帧即输出独立配置的穿框速度");
        if (commit) commitPassage();
    }

    FcCommand update(double at, const ArmorTarget& armor = {}, const VisionTarget& guide = {}) {
        seconds = at;
        command = machine.update(fc, guide, timeAt(at), armor);
        return command;
    }

    float forwardDistance() const {
        return (fc.local_x_m - approach_x_m) * std::cos(approach_heading_rad) +
               (fc.local_y_m - approach_y_m) * std::sin(approach_heading_rad);
    }

    ArmorTarget projectedGate() const {
        const float depth = gate_depth_m - forwardDistance();
        check(depth > 0.0f, "面积观测使用相机前方的固定平面");
        ArmorTarget armor;
        armor.valid = true;
        // 固定矩形的正面针孔投影面积与深度平方成反比。
        armor.area_ratio = gate_area_scale / (depth * depth);
        return armor;
    }

    void commitPassage() {
        const float step_m = std::min(0.01f, config.advance_speed_mps * 0.05f);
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
        if (config.advance_duration_seconds > 0.0f)
            check(machine.state() == FlightState::FlyForward && command.vx < 0.0f,
                  "面积确认当帧开始计时，持续时间大于零时继续前飞");
    }

    void stepMotion(double dt) {
        integrateMotion(fc, command, yaw_speed, dt);
        update(seconds + dt);
    }

    void finishPassage() {
        update(forward_started + config.advance_duration_seconds);
        if (config.retreat_distance_m > 0.0f)
            check(machine.state() == FlightState::FlyBackward && command.vx > 0.0f,
                  "面积确认后的前飞计时到期当帧立即开始后退");
        else
            check(machine.state() == FlightState::Land && stopped(command),
                  "后退距离为零时计时到期直接降落");
    }
};

void checkFixedHeadingPassage(const StateMachineConfig& config) {
    constexpr float turn = static_cast<float>(2.0 * CV_PI);
    for (bool committed : {false, true}) {
        for (float side : {-1.0f, 1.0f}) {
            // 跨过零度时，框口所在方向与转回目标航向的方向相反。
            const float goal = side > 0 ? turn - 0.01f : 0.01f;
            Scenario flight(config, goal, committed);
            const auto observe = [&](float error, bool visible) {
                flight.fc.heading_rad = goal + error;
                if (flight.fc.heading_rad < 0) flight.fc.heading_rad += turn;
                if (flight.fc.heading_rad >= turn) flight.fc.heading_rad -= turn;
                ArmorTarget gate;
                if (visible) {
                    gate = flight.projectedGate();
                    gate.bearing_error_rad = side * 0.12f - error;
                    gate.center_ray.x = std::tan(gate.bearing_error_rad);
                    gate.error_x_px = 185.0f * gate.center_ray.x;
                }
                flight.update(flight.seconds + 0.05, gate);
                check(flight.machine.state() == FlightState::FlyForward &&
                          flight.machine.passageCommitted() == committed &&
                          flight.command.vx == -config.advance_speed_mps &&
                          !flight.machine.diagnostics().shape_probe_active,
                      "面积确认前后航向调整和框口失配均不改变穿越速度与计时状态");
                check(std::abs(flight.command.vyaw) <= config.max_track_yaw_radps &&
                          (error == 0.0f ? flight.command.vyaw == 0.0f : flight.command.vyaw * error > 0.0f),
                      "前飞时按最新航向误差跨零度回正，框口失配和重获均保持目标航向");
                if (visible)
                    check(flight.command.vy * gate.error_x_px < 0.0f,
                          "固定航向前飞时使用横移修正框口水平偏差");
            };
            observe(side * 0.04f, true);
            observe(side * 0.04f, false);
            observe(-side * 0.008f, false);
            observe(side * 0.008f, true);
            observe(-side * 0.008f, true);
            observe(0.0f, true);
        }
    }
}

void checkStateBoundaries(const StateMachineConfig& config) {
    Scenario centered(config, 0.0f, false);
    const float speed_limit = config.advance_speed_mps;
    for (double elapsed : {0.05, 0.10, 0.20}) {
        centered.update(centered.approach_started + elapsed, centered.projectedGate());
        check(std::abs(centered.command.vx + speed_limit) < 1e-6f,
              "持续居中时各控制周期保持配置的穿框速度");
    }

    Scenario visual(config, 0.0f, false);
    ArmorTarget drifting;
    drifting.valid = true;
    drifting.error_x_px = config.armor.center_tolerance_px * 0.5f;
    drifting.error_y_px = -config.armor.center_tolerance_px * 0.5f;
    drifting.bearing_error_rad = std::atan(drifting.error_x_px / 185.0f);
    drifting.elevation_error_rad = std::atan(drifting.error_y_px / 185.0f);
    drifting.area_ratio = visual.projectedGate().area_ratio;
    visual.update(visual.approach_started + 0.05, drifting);
    check(visual.machine.state() == FlightState::FlyForward &&
              visual.machine.needsArmorObservation() && visual.command.vz < 0.0f &&
              visual.command.vyaw == 0.0f && visual.command.vy < 0.0f,
          "面积条件满足前保持航向并使用当前视觉中心修正横移与高度");
    visual.update(visual.approach_started + 0.10);
    check(visual.machine.state() == FlightState::FlyForward && visual.command.vx < 0.0f &&
              visual.command.vyaw == 0.0f && visual.command.vz == 0.0f &&
              !visual.machine.diagnostics().shape_probe_active && !visual.machine.passageCommitted(),
          "面积尚未确认时丢失框口仍保持前飞状态并采用最后导航参考");

    Scenario single_recovery(config, 0.0f, false);
    const float recovery_depth = config.target_distance_m + 0.80f;
    const VisionTarget single_guide{true, 0.0f, config.guide_ray_y * recovery_depth,
        recovery_depth, config.preferred_ellipse_axis_ratio * 0.70f};
    ArmorTarget right;
    right.single_bar_valid = true;
    right.single_bar_left_ray_x = 0.20f;
    right.single_bar_right_ray_x = 0.24f;
    single_recovery.update(single_recovery.seconds + 0.05, right, single_guide);
    check(single_recovery.machine.state() == FlightState::FlyForward &&
              single_recovery.command.vx < 0.0f && !single_recovery.machine.diagnostics().shape_probe_active,
          "前飞期间仅剩单灯条时保持直线路径并停止圆周修正");
    for (int frame = 0; frame < 3; ++frame) {
        single_recovery.update(single_recovery.seconds + 0.05, right, single_guide);
        check(single_recovery.machine.state() == FlightState::FlyForward &&
                  !single_recovery.machine.diagnostics().shape_probe_active &&
                  single_recovery.command.vx < 0.0f && single_recovery.command.vy == 0.0f &&
                  single_recovery.command.vyaw == 0.0f && !single_recovery.machine.passageCommitted(),
              "前飞期间持续单灯条观测不恢复圆周和引导灯位置控制");
    }
    const float guide_depth = config.target_distance_m;
    const VisionTarget recovery_guide{true, config.guide_ray_x * guide_depth,
        config.guide_ray_y * guide_depth, guide_depth, 1.0f};
    auto recovered_center = single_recovery.projectedGate();
    recovered_center.error_x_px = -config.armor.center_tolerance_px * 0.5f;
    recovered_center.error_y_px = config.armor.center_tolerance_px * 0.5f;
    recovered_center.bearing_error_rad = std::atan(recovered_center.error_x_px / 185.0f);
    recovered_center.elevation_error_rad = std::atan(recovered_center.error_y_px / 185.0f);
    single_recovery.update(single_recovery.seconds + 0.05, recovered_center, recovery_guide);
    check(single_recovery.machine.state() == FlightState::FlyForward &&
              single_recovery.command.vyaw == 0.0f && single_recovery.command.vy > 0.0f &&
              single_recovery.command.vz > 0.0f &&
              !single_recovery.machine.diagnostics().shape_probe_active &&
              !single_recovery.machine.passageCommitted(),
          "完整框口恢复当帧重新进行中心反馈，面积计时条件独立检查");
    single_recovery.update(single_recovery.seconds + 0.05, right, single_guide);
    check(single_recovery.machine.state() == FlightState::FlyForward &&
              single_recovery.command.vx < 0.0f && single_recovery.command.vyaw == 0.0f &&
              single_recovery.command.vz == 0.0f && !single_recovery.machine.diagnostics().shape_probe_active,
          "再次丢失完整框口时继续采用导航参考并停止视觉修正");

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
    visible_drift.error_x_px = config.armor.center_tolerance_px * 3.0f;
    visible_drift.error_y_px = -config.armor.center_tolerance_px * 3.0f;
    visible_drift.bearing_error_rad = std::atan(visible_drift.error_x_px / 185.0f);
    visible_drift.elevation_error_rad = std::atan(visible_drift.error_y_px / 185.0f);
    auto approach_drift = visible_drift;
    approach_drift.area_ratio = centered.projectedGate().area_ratio;
    centered.update(centered.seconds + 0.05, approach_drift);
    check(centered.machine.state() == FlightState::FlyForward && !centered.machine.passageCommitted() &&
              centered.command.vx == -speed_limit && centered.command.vy < 0.0f,
          "面积确认前偏差达到三倍容差时保持前飞速度并继续横移");
    const double committed_at = continued.forward_started;
    continued.update(committed_at + 0.05, visible_drift);
    check(continued.machine.state() == FlightState::FlyForward && continued.machine.passageCommitted() &&
              continued.command.vx == -speed_limit &&
              continued.command.vy < 0.0f && continued.command.vyaw == 0.0f && continued.command.vz < 0.0f &&
              continued.machine.needsArmorObservation(),
          "面积确认后偏差达到三倍容差时保持前飞速度和航向，并修正横移与高度");
    continued.update(committed_at + 0.10, visible_drift);
    continued.update(committed_at + 0.15);
    check(continued.machine.state() == FlightState::FlyForward && continued.command.vx == -speed_limit &&
              continued.machine.needsArmorObservation(),
          "短暂漏检时使用导航保持且继续允许重新识别");
    auto recovered_drift = visible_drift;
    recovered_drift.error_x_px = -visible_drift.error_x_px;
    recovered_drift.error_y_px = -visible_drift.error_y_px;
    recovered_drift.bearing_error_rad = -visible_drift.bearing_error_rad;
    recovered_drift.elevation_error_rad = -visible_drift.elevation_error_rad;
    continued.update(committed_at + 0.20, recovered_drift);
    check(continued.command.vx == -speed_limit && continued.command.vyaw == 0.0f &&
              continued.command.vy > 0.0f && continued.command.vz > 0.0f &&
              continued.machine.needsArmorObservation(),
          "有效间隔内重获框口后恢复当前方向的视觉修正");
    continued.update(committed_at + 0.25);
    continued.update(committed_at + 0.20 + config.armor.max_sample_gap_seconds + 0.01,
                     visible_drift);
    check(continued.machine.state() == FlightState::FlyForward &&
              !continued.machine.needsArmorObservation() &&
              std::abs(continued.command.vyaw) < 1e-6f && std::abs(continued.command.vz) < 1e-6f,
          "正常出画超过有效间隔后锁定导航，并忽略随后出现的背景候选");
    continued.finishPassage();
    check(continued.machine.state() == FlightState::FlyBackward,
          "短暂漏检、重获和出画均不重新开始穿越计时");

    Scenario cropped(config);
    auto partial = visible_drift;
    partial.area_ratio = cropped.projectedGate().area_ratio * 0.75f;
    cropped.update(cropped.seconds + 0.05, partial);
    check(cropped.machine.needsArmorObservation() && cropped.command.vyaw == 0.0f &&
              cropped.command.vz == 0.0f && cropped.command.vy == 0.0f,
          "穿越中面积骤减的残缺灯条不会改变航向和高度");
    cropped.update(cropped.seconds + 0.05, visible_drift);
    check(cropped.command.vyaw == 0.0f && cropped.command.vy < 0.0f && cropped.command.vz < 0.0f,
          "在观测有效期内重新识别完整框口时立即恢复修正");

    Scenario committed_single(continued_parameters);
    committed_single.update(committed_single.forward_started + 0.05, right, single_guide);
    check(committed_single.machine.state() == FlightState::FlyForward &&
              !committed_single.machine.diagnostics().shape_probe_active &&
              committed_single.command.vx < 0.0f && committed_single.machine.needsArmorObservation(),
          "穿越计时开始后单灯条不会重新启动圆周，短暂失配继续导航前飞");
    committed_single.update(committed_single.forward_started + config.armor.max_sample_gap_seconds + 0.06,
                            right, single_guide);
    check(committed_single.machine.state() == FlightState::FlyForward &&
              !committed_single.machine.diagnostics().shape_probe_active &&
              !committed_single.machine.needsArmorObservation(),
          "穿越计时中的单灯条持续出现仍按完整框口失配处理，超时后保持导航");

    Scenario delayed(continued_parameters);
    const double delayed_start = delayed.forward_started;
    delayed.update(delayed_start + 0.05, delayed.projectedGate());
    delayed.fc.heading_rad += 0.03f;
    delayed.fc.local_z_m += 0.01f;
    delayed.update(delayed_start + 0.05 + config.armor.max_sample_gap_seconds + 0.01,
                   visible_drift);
    check(delayed.machine.state() == FlightState::FlyForward &&
              !delayed.machine.needsArmorObservation() &&
              delayed.command.vyaw > 0.0f && std::abs(delayed.command.vz) < 1e-6f,
          "控制循环停顿超过观测间隔后忽略新候选，仍按飞控航向修正偏航");

    Scenario fixed_navigation(continued_parameters);
    fixed_navigation.update(fixed_navigation.forward_started + 0.05);
    fixed_navigation.update(fixed_navigation.forward_started + config.armor.max_sample_gap_seconds + 0.06);
    check(!fixed_navigation.machine.needsArmorObservation(), "框口出画后已经固定导航参考");
    fixed_navigation.fc.heading_rad += 0.04f;
    fixed_navigation.fc.local_z_m += 0.01f;
    fixed_navigation.finishPassage();
    check(fixed_navigation.command.vz != 0.0f && fixed_navigation.command.vyaw != 0.0f,
          "已经固定导航时，进入后退继续恢复原有航向和高度");

    auto recovery_config = config;
    recovery_config.advance_timeout_seconds = 2.0f;
    Scenario intermittent(recovery_config, 0.0f, false);
    const double deadline = intermittent.approach_started + recovery_config.advance_timeout_seconds;
    int recoveries = 0;
    const int intermittent_frames = static_cast<int>(std::ceil(recovery_config.advance_timeout_seconds / 0.05));
    for (int frame = 1; frame < intermittent_frames; ++frame) {
        const bool visible = frame % 2 == 0;
        intermittent.update(intermittent.approach_started + frame * 0.05,
            visible ? intermittent.projectedGate() : ArmorTarget{}, recovery_guide);
        if (visible) ++recoveries;
        check(intermittent.machine.state() == FlightState::FlyForward && intermittent.command.vx == -speed_limit &&
                  !intermittent.machine.passageCommitted() &&
                  !intermittent.machine.diagnostics().shape_probe_active,
              "面积确认前反复丢失和重获框口仍保持前飞且不启动圆周");
    }
    intermittent.update(deadline - 0.001, intermittent.projectedGate());
    check(intermittent.machine.state() == FlightState::FlyForward,
          "未达到最大前飞时长时继续执行前飞");
    intermittent.update(deadline, intermittent.projectedGate());
    check(recoveries >= 2 && intermittent.machine.state() == FlightState::FlyBackward &&
              intermittent.command.vx > 0.0f && !intermittent.machine.passageCommitted() &&
              intermittent.machine.diagnostics().retreat_travelled_m == 0.0f,
          "反复失配不重置最大前飞计时，到期当帧记录起点并后退");

    Scenario timed(config);
    auto short_config = config;
    short_config.advance_duration_seconds = 0.125f;
    Scenario short_handoff(short_config);
    short_handoff.fc.heading_rad += 0.04f;
    short_handoff.fc.local_z_m += 0.01f;
    short_handoff.finishPassage();
    check(std::abs(short_handoff.command.vz) < 1e-6f && std::abs(short_handoff.command.vyaw) < 1e-6f &&
              !short_handoff.machine.needsArmorObservation(),
          "到期当帧失去框口时采用当前航向和高度开始后退");
    timed.update(timed.forward_started + config.advance_duration_seconds - 0.001);
    check(timed.machine.state() == FlightState::FlyForward && timed.command.vx < 0.0f,
          "前飞时间未到时持续前飞");
    const auto before_repeat = timed.command;
    const auto repeated = timed.update(timed.seconds);
    check(repeated.vx == before_repeat.vx && repeated.vy == before_repeat.vy &&
          repeated.vz == before_repeat.vz && repeated.vyaw == before_repeat.vyaw &&
          timed.machine.state() == FlightState::FlyForward,
          "重复时间输入保持前飞状态");
    timed.finishPassage();
    const double backward_started = timed.seconds;
    timed.update(backward_started + 1.0);
    check(timed.machine.state() == FlightState::FlyBackward &&
          timed.machine.diagnostics().retreat_travelled_m == 0.0f,
          "本地位置没有变化时不能凭发送指令累计后退距离");
    timed.update(backward_started + 60.0);
    check(timed.machine.state() == FlightState::Land && stopped(timed.command) &&
          timed.machine.diagnostics().retreat_timed_out,
          "位置持续没有变化时按后退超时进入降落");

    Scenario visible(short_config);
    visible.fc.local_vx_mps = 0.0f;
    const double expires = visible.forward_started + short_config.advance_duration_seconds;
    visible.update(expires - 0.001, visible_drift);
    check(visible.machine.state() == FlightState::FlyForward && visible.command.vx < 0.0f &&
              visible.command.vyaw == 0.0f && visible.command.vy < 0.0f && visible.command.vz < 0.0f,
          "到期前一毫秒仍按偏离中心的框口修正前飞");
    visible.update(expires, visible_drift);
    check(visible.machine.state() == FlightState::FlyBackward && visible.command.vx > 0.0f &&
              visible.command.vy == 0.0f && visible.command.vz == 0.0f && visible.command.vyaw == 0.0f &&
              !visible.machine.needsArmorObservation(),
          "确认后位置未变且框口仍可见时，到期当帧退出视觉修正并发出后退指令");

    Scenario delayed_expiry(config);
    delayed_expiry.update(delayed_expiry.forward_started + config.advance_duration_seconds +
                          config.advance_timeout_seconds + 0.05);
    check(delayed_expiry.machine.state() == FlightState::FlyBackward &&
              delayed_expiry.command.vx > 0.0f && delayed_expiry.machine.diagnostics().retreat_travelled_m == 0.0f,
          "控制循环跨过计时终点时，首次更新直接后退并记录后退起点");

    for (int invalid = 0; invalid < 5; ++invalid) {
        Scenario failure(config);
        if (invalid % 2) failure.finishPassage();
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
    reset_position.finishPassage();
    reset_position.fc.local_x_m -= 2.0f;
    reset_position.update(reset_position.seconds + 0.05);
    check(reset_position.machine.state() == FlightState::Failsafe && stopped(reset_position.command),
          "本地坐标突然跳变时停止，防止将坐标重置计为后退距离");

    Scenario stationary_reset(config);
    stationary_reset.finishPassage();
    const double stationary_started = stationary_reset.seconds;
    for (int sample = 1; sample <= 40; ++sample)
        stationary_reset.update(stationary_started + sample * 0.05);
    check(stationary_reset.machine.state() == FlightState::FlyBackward &&
          stationary_reset.machine.diagnostics().retreat_travelled_m == 0.0f,
          "静止两秒后仍等待实测后退位移");
    const float permitted_change = 2.0f * std::hypot(
        std::hypot(config.advance_speed_mps, config.max_lateral_speed_mps),
        config.max_vertical_speed_mps) * config.armor.max_sample_gap_seconds +
        2.0f * config.distance_tolerance_m;
    stationary_reset.fc.local_x_m -= permitted_change + 0.10f;
    stationary_reset.update(stationary_reset.seconds + 0.05);
    check(stationary_reset.machine.state() == FlightState::Failsafe && stopped(stationary_reset.command),
          "静止后超过穿框速度有效范围的坐标重置不得被计为后退完成距离");
}

void checkMotionModel(StateMachineConfig config, float heading, bool disturb) {
    Scenario scenario(config, heading);
    const double cosine = std::cos(heading), sine = std::sin(heading);
    const double original_x = scenario.fc.local_x_m;
    const double original_y = scenario.fc.local_y_m;
    const double original_z = scenario.fc.local_z_m;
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
        const auto previous = scenario.machine.state();
        scenario.stepMotion(dt);
        check(scenario.machine.state() != FlightState::Failsafe,
              "连续运动学反馈保持位置有效");
        if (scenario.machine.state() == FlightState::FlyForward)
            check(scenario.command.vx == -config.advance_speed_mps,
                  "出画后修正航向和横向位置期间保持前进速度");
        check(std::abs(scenario.command.vx) <= config.advance_speed_mps + 1e-6f &&
              std::abs(scenario.command.vy) <= config.max_lateral_speed_mps + 1e-6f &&
              std::abs(scenario.command.vz) <= config.max_vertical_speed_mps + 1e-6f &&
              std::abs(scenario.command.vyaw) <= config.max_track_yaw_radps + 1e-6f,
              "航向变化和位置扰动期间各分量保持限速");
        if (previous == FlightState::FlyForward && scenario.machine.state() == FlightState::FlyBackward) {
            const double elapsed = scenario.seconds - scenario.forward_started;
            check(elapsed + 1e-6 >= config.advance_duration_seconds &&
                      elapsed - dt < config.advance_duration_seconds && scenario.command.vx > 0.0f,
                  "控制间隔变化时在首次达到前飞时长的周期开始后退");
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
    for (int invalid = 0; invalid < 8; ++invalid) {
        auto config = parameters;
        if (invalid == 0) config.advance_speed_mps = -0.1f;
        if (invalid == 1) config.advance_speed_mps = std::numeric_limits<float>::quiet_NaN();
        if (invalid == 2) config.advance_duration_seconds = -1.0f;
        if (invalid == 3) config.advance_duration_seconds = std::numeric_limits<float>::infinity();
        if (invalid == 4) config.retreat_distance_m = -0.1f;
        if (invalid == 5) config.retreat_distance_m = std::numeric_limits<float>::quiet_NaN();
        if (invalid == 6) config.advance_speed_mps = std::numeric_limits<float>::infinity();
        if (invalid == 7) config.target_heading_rad = std::numeric_limits<float>::quiet_NaN();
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
              std::abs(direct.command.vx + limited.advance_speed_mps) < 1e-6f,
          "零响应时间直接使用穿框速度，接近速度较小也不裁减前飞指令");

    limited.max_lateral_speed_mps = 0.0f;
    Scenario no_lateral(limited);
    no_lateral.update(no_lateral.forward_started + 0.01);
    check(no_lateral.command.vx == -limited.advance_speed_mps && no_lateral.command.vy == 0.0f,
          "横向速度上限为零时仍保留直线前进");
    no_lateral.fc.heading_rad += 0.10f;
    no_lateral.update(no_lateral.forward_started + 0.06);
    check(no_lateral.command.vx == -limited.advance_speed_mps && no_lateral.command.vy == 0.0f &&
              no_lateral.command.vyaw > 0.0f,
          "出画后横移受限仍保持前飞并通过偏航恢复参考方向");
    for (float side : {-1.0f, 1.0f}) {
        Scenario navigation(parameters);
        navigation.update(navigation.seconds + 0.05);
        navigation.fc.heading_rad += side * 0.1f;
        navigation.update(navigation.seconds + 0.05);
        const float lateral = std::min(parameters.max_lateral_speed_mps,
                                       parameters.advance_speed_mps * std::tan(0.1f));
        check(navigation.command.vx == -parameters.advance_speed_mps &&
                  std::abs(navigation.command.vy - side * lateral) < 1e-6f,
              "航向偏移时横移补偿机体前进速度在路径侧向的分量");
        navigation.fc.heading_rad = side * 1.57f;
        navigation.update(navigation.seconds + 0.05);
        check(navigation.command.vx == -parameters.advance_speed_mps &&
                  std::abs(navigation.command.vy - side * parameters.max_lateral_speed_mps) < 1e-6f,
              "接近直角时横向补偿受限且保持有限值");
        navigation.fc.heading_rad = side * 3.14f;
        navigation.update(navigation.seconds + 0.05);
        check(navigation.command.vx > 0.0f && navigation.command.vyaw * side > 0.0f,
              "机头朝向路径反方向时维持参考路径和偏航恢复方向");
    }

    auto disabled_forward = parameters;
    disabled_forward.max_forward_speed_mps = 0.0f;
    Scenario no_forward_axis(disabled_forward, 0.0f, false);
    no_forward_axis.update(no_forward_axis.approach_started + 0.05,
                           no_forward_axis.projectedGate());
    check(no_forward_axis.machine.state() == FlightState::FlyForward &&
          std::abs(no_forward_axis.command.vx + disabled_forward.advance_speed_mps) < 1e-6f,
          "引导灯接近速度设为零仍可按独立穿框速度前进");
    no_forward_axis.update(no_forward_axis.approach_started + disabled_forward.advance_timeout_seconds,
                           no_forward_axis.projectedGate());
    check(no_forward_axis.machine.state() == FlightState::FlyBackward && no_forward_axis.command.vx > 0.0f,
          "引导灯接近速度为零不影响最大前飞时长后的后退");

    auto zero_advance = parameters;
    zero_advance.advance_speed_mps = 0.0f;
    Scenario stationary(zero_advance, 0.0f, false);
    stationary.update(stationary.approach_started + 0.05,
                      stationary.projectedGate());
    check(stationary.machine.state() == FlightState::FlyForward && stopped(stationary.command),
          "穿框速度设为零时停止平移，接近速度不会重新提供前飞速度");
    stationary.update(stationary.approach_started + zero_advance.advance_timeout_seconds,
                      stationary.projectedGate());
    check(stationary.machine.state() == FlightState::Land && stopped(stationary.command),
          "零穿框速度在最大前飞时长到达后跳过后退并进入降落");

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
              std::abs(slow.command.vx + slow_parameters.advance_speed_mps) < 1e-6f,
          "实际位移不足时继续等待面积确认，穿框指令不受很小的接近速度限制");

    for (float guide_speed : {0.0f, 0.001f, 0.60f}) {
        for (float passage_speed : {0.0f, 1.0f, 4.0f}) {
            auto independent = parameters;
            independent.max_forward_speed_mps = guide_speed;
            independent.advance_speed_mps = passage_speed;
            independent.armor.response_seconds = 0.0f;
            Scenario crossing(independent, 0.0f, false);
            crossing.update(crossing.approach_started + 0.05, crossing.projectedGate());
            check(crossing.machine.state() == FlightState::FlyForward &&
                  std::abs(crossing.command.vx + passage_speed) < 1e-6f,
                  "接近与穿框速度的交叉组合保持独立");
        }
    }
    auto fast = parameters;
    fast.max_forward_speed_mps = 0.001f;
    fast.advance_speed_mps = 4.0f;
    fast.armor.response_seconds = 0.0f;
    fast.distance_tolerance_m = 0.01f;
    Scenario fast_position(fast, 0.0f, false);
    fast_position.fc.local_x_m += fast.advance_speed_mps * 0.05f;
    fast_position.fc.local_vx_mps = fast.advance_speed_mps;
    fast_position.update(fast_position.seconds + 0.05, fast_position.projectedGate());
    check(fast_position.machine.state() == FlightState::FlyForward &&
          std::abs(fast_position.command.vx + fast.advance_speed_mps) < 1e-6f,
          "位置异常保护接受独立穿框速度对应的真实周期位移");
    fast_position.fc.local_x_m += fast.advance_speed_mps * 0.15f;
    fast_position.update(fast_position.seconds + 0.05);
    check(fast_position.machine.state() == FlightState::Failsafe && stopped(fast_position.command),
          "超过穿框速度对应范围的位置跳变继续触发保护");

    auto large = parameters;
    large.max_forward_speed_mps = 0.001f;
    large.advance_speed_mps = 1000.0f;
    large.armor.response_seconds = 0.0f;
    Scenario unrestricted(large, 0.0f, false);
    check(std::abs(unrestricted.command.vx + large.advance_speed_mps) < 1e-6f,
          "有限非负穿框速度不受固定经验上限裁减");

    auto gradual_parameters = parameters;
    gradual_parameters.max_forward_speed_mps = 0.01f;
    gradual_parameters.advance_speed_mps = 0.01f;
    gradual_parameters.advance_timeout_seconds = 30.0f;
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
    Scenario no_wait(skipped);
    check(no_wait.machine.state() == FlightState::FlyBackward && no_wait.command.vx > 0.0f,
          "前飞时间为零时在面积确认当帧立即后退");
    skipped.retreat_distance_m = 0.0f;
    Scenario direct_landing(skipped);
    check(direct_landing.machine.state() == FlightState::Land && stopped(direct_landing.command),
          "前飞时间和后退距离都为零时在面积确认当帧直接降落");
    skipped.advance_duration_seconds = 1.5f;
    Scenario no_retreat(skipped);
    no_retreat.finishPassage();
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
                if (node.isInt() && name != "target_heading_deg") output << static_cast<int>(replacement->second);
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
    for (double angle : {0.0, -57.0, 303.0, 663.0, 359.5}) {
        const auto runtime = load({{"target_heading_deg", angle}});
        const double expected = std::fmod(angle + 360.0, 360.0) * CV_PI / 180.0;
        check(runtime.flight.target_heading_rad &&
                  std::abs(*runtime.flight.target_heading_rad - expected) < 1e-6,
              "目标航向按度读取，保留小数和零度并归一化跨周角度");
    }
    const auto zero = load({
        {"send_rate_hz", 200}, {"takeoff_speed_mps", 0}, {"search_timeout_seconds", 0},
        {"forward_speed_mps", 0}, {"advance_speed_mps", 0},
        {"lateral_speed_mps", 0}, {"vertical_speed_mps", 0},
        {"search_yaw_speed_deg_s", 0}, {"yaw_max_radps", 0},
        {"track_min_ellipse_ratio", 0}, {"front_observe_far_ellipse_ratio", 1.2},
        {"front_observe_distance_m", 0}, {"shape_probe_angular_speed_radps", 0},
        {"center_tolerance_px", 0},
        {"armor_loss_timeout_seconds", 0},
        {"armor_center_filter_seconds", 0}, {"armor_response_seconds", 0},
        {"armor_pass_area_ratio", 0},
        {"advance_duration_seconds", 0}, {"advance_timeout_seconds", 0}, {"retreat_distance_m", 0},
        {"landing_speed_mps", 0}, {"log_interval_seconds", 0},
        {"light_target_y_offset_ratio", 0.75}});
    check(zero.communication.command_timeout_ms == 5000 && zero.preflight_stable_seconds == 1 &&
              zero.flight.height_tolerance_m == 0.03f && zero.flight.landing_guard_seconds == 2.0f &&
              zero.flight.landing_height_m == 0.10f,
          "精简配置保留通信、预检、起飞搜索和降落的固定值");
    check(zero.flight.front_stable_seconds == 0.15f &&
              zero.flight.shape_probe_interval_seconds == 0.20f &&
              zero.flight.shape_probe_min_improvement == 0.02f,
          "精简配置保留正面观察时间和轴比趋势判定参数");
    check(zero.communication.send_rate_hz == 200 &&
              zero.flight.max_forward_speed_mps == 0.0f && zero.flight.retreat_distance_m == 0.0f &&
              zero.flight.advance_speed_mps == 0.0f &&
              zero.flight.armor_pass_area_ratio == 0.0f && zero.flight.advance_duration_seconds == 0.0f &&
              zero.flight.advance_timeout_seconds == 0.0f &&
              std::isfinite(zero.flight.guide_ray_y),
          "真实加载保留零参数与放宽后的通信和目标偏移配置");
    const auto independent = load({
        {"send_rate_hz", 1}, {"target_loss_hold_seconds", 20},
        {"distance_tolerance_m", 2}, {"light_target_y_offset_ratio", -0.75},
        {"forward_speed_mps", 0.001}, {"front_observe_forward_speed_mps", 3}, {"advance_speed_mps", 4},
        {"armor_loss_timeout_seconds", 20}, {"advance_timeout_seconds", 30},
        {"armor_response_seconds", 50}, {"armor_pass_area_ratio", 2}});
    check(independent.communication.send_rate_hz == 1 &&
              independent.flight.armor.loss_timeout_seconds == 20.0f &&
              independent.flight.armor.response_seconds == 50.0f &&
              independent.flight.armor_pass_area_ratio == 2.0f &&
              independent.flight.advance_speed_mps == 4.0f &&
              std::abs(independent.flight.max_forward_speed_mps - 0.001f) < 1e-8f &&
              independent.flight.advance_timeout_seconds == 30.0f &&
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
    checkRotatingSearch();
    checkHorizontalHold();
    checkVisualHover();
    RuntimeConfig runtime;
    check(loadRuntimeConfig("config/fly_config.yaml", "config/camera_config.yaml",
                            "config/armor_config.yaml", runtime), "加载正式运动配置");
    checkHoverProjection(runtime);
    checkRuntimeConfiguration();
    // 固定平面每 50 毫秒接近 1 厘米，面积确认后还要覆盖延迟和扰动恢复。
    auto motion = runtime.flight;
    motion.target_distance_m = 0.40f;
    motion.advance_speed_mps = 1.20f;
    motion.advance_duration_seconds = 1.0f;
    motion.advance_timeout_seconds = 2.0f;
    checkFixedHeadingPassage(motion);
    checkStateBoundaries(motion);
    checkConfiguration(motion);
    for (float heading : {0.0f, 1.5707963f, 3.10f, 6.25f})
        checkMotionModel(motion, heading, true);
    for (float distance : {0.50f, 0.90f}) {
        auto longer_retreat = motion;
        longer_retreat.retreat_distance_m = distance;
        checkMotionModel(longer_retreat, 1.5707963f, true);
    }
    auto small = motion;
    small.retreat_distance_m = 0.01f;
    small.advance_duration_seconds = 0.01f;
    checkMotionModel(small, 0.0f, false);
    std::cout << "通过：位置反馈后退、前飞计时、航向与路径保持、运动学闭环及异常保护\n";
}
