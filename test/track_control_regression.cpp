#include "state_machine.hpp"

#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}
}

int main() {
    StateMachineConfig config;
    config.takeoff_height_m = 0.1f;
    config.target_distance_m = 0.5f;
    config.target_distance_tolerance_m = 0.1f;
    config.lateral_tolerance_m = 0.1f;
    config.vertical_tolerance_m = 0.1f;

    FcState fc;
    fc.heartbeat_valid = true;
    fc.optical_flow_distance_valid = true;
    fc.height_valid = true;
    fc.height_m = 1.0f;
    fc.optical_flow_distance_m = 1.0f;

    const auto start = std::chrono::steady_clock::now();
    const auto time = [&](double seconds) {
        return start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(seconds));
    };

    FlightStateMachine braking(config);
    VisionTarget target{true, 0.0f, 0.0f, 0.8f};
    braking.update(fc, target, time(0.0));
    const FcCommand approach = braking.update(fc, target, time(0.1));
    target.z_m = 0.7f;
    const FcCommand braking_command = braking.update(fc, target, time(0.2));
    check(approach.vx < 0.0f && braking_command.vx > 0.0f,
          "距离仍大于目标时，接近速度应触发提前制动");

    FlightStateMachine holding(config);
    target = VisionTarget{true, 0.02f, 0.0f, config.target_distance_m};
    holding.update(fc, target, time(1.0));
    holding.update(fc, target, time(1.1));
    FcCommand hold_command{};
    for (int i = 0; i < 10; ++i) {
        hold_command = holding.update(fc, target, time(1.2 + 0.1 * i));
    }
    check(hold_command.vy < 0.0f && std::abs(hold_command.vy) > 0.0f,
          "到位范围内的小幅横向偏移应产生回正指令");

    StateMachineConfig shape_config = config;
    shape_config.preferred_ellipse_axis_ratio = 0.9f;
    shape_config.shape_probe_interval_seconds = 0.2f;
    shape_config.shape_probe_min_improvement = 0.01f;
    shape_config.max_track_yaw_radps = 0.25f;
    shape_config.shape_probe_speed_mps = 0.04f;
    shape_config.shape_probe_yaw_radps = 0.08f;
    FlightStateMachine shape_tracking(shape_config);
    target = VisionTarget{true, 0.0f, 0.0f, 1.0f, 0.7f};
    shape_tracking.update(fc, target, time(3.0));
    const FcCommand arc_command = shape_tracking.update(fc, target, time(3.1));
    check(std::abs(arc_command.vy) > 0.0f && std::abs(arc_command.vyaw) > 0.0f,
          "轴比偏低时应同时发送横移和偏航速度形成圆弧");
    check(arc_command.vx < 0.0f,
          "圆弧修正期间应继续向前接近目标");

    target.ellipse_axis_ratio = 0.8f;
    const FcCommand improving_arc = shape_tracking.update(fc, target, time(3.4));
    check(improving_arc.vy * arc_command.vy > 0.0f &&
              improving_arc.vyaw * arc_command.vyaw > 0.0f,
          "轴比持續改善时应保持当前圆弧方向");

    target.ellipse_axis_ratio = 0.2f;
    shape_tracking.update(fc, target, time(3.5));
    const FcCommand reversed_arc = shape_tracking.update(fc, target, time(3.7));
    check(reversed_arc.vy * arc_command.vy < 0.0f &&
              reversed_arc.vyaw * arc_command.vyaw < 0.0f,
          "轴比越过局部峰值后应同时反转横移和偏航方向");

    target.ellipse_axis_ratio = 0.8f;
    for (int i = 0; i < 6; ++i) {
        shape_tracking.update(fc, target, time(3.8 + 0.1 * i));
    }
    target.ellipse_axis_ratio = 0.2f;
    FcCommand stopped_arc{};
    for (int i = 0; i < 5; ++i) {
        stopped_arc = shape_tracking.update(fc, target, time(4.5 + 0.1 * i));
    }
    check(std::abs(stopped_arc.vy) < 1e-5f && std::abs(stopped_arc.vyaw) < 1e-5f,
          "反向圆弧达到轴比峰值后应停止形状修正");

    FlightStateMachine ratio_recovery(shape_config);
    target = VisionTarget{true, 0.0f, 0.0f, 1.0f, 0.7f};
    ratio_recovery.update(fc, target, time(5.0));
    target.ellipse_axis_ratio = 0.91f;
    ratio_recovery.update(fc, target, time(5.1));
    target.ellipse_axis_ratio = 0.85f;
    const FcCommand recovered_arc = ratio_recovery.update(fc, target, time(5.2));
    check(std::abs(recovered_arc.vy) > 0.02f && std::abs(recovered_arc.vyaw) > 0.0f,
          "轴比短暂达到期望值后明显下降时应重新启动圆弧修正");
    check(shape_tracking.state() == FlightState::Track,
          "椭圆轴比不足时不能累计到位稳定时间");

    std::cout << "PASS: 距离制动、视觉位置保持与椭圆轴比圆弧修正\n";
    return 0;
}
