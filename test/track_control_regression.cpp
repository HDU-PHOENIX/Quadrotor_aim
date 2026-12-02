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
    check(std::abs(hold_command.vz) < 1e-5f,
          "引导灯垂直误差处于容差内时应发送零垂直速度");

    StateMachineConfig shape_config = config;
    shape_config.preferred_ellipse_axis_ratio = 0.9f;
    shape_config.front_observe_distance_m = 1.2f;
    shape_config.front_stable_seconds = 0.8f;
    shape_config.shape_probe_interval_seconds = 0.2f;
    shape_config.shape_probe_min_improvement = 0.01f;
    shape_config.max_track_yaw_radps = 0.25f;
    shape_config.shape_probe_speed_mps = 0.04f;
    shape_config.shape_probe_yaw_radps = 0.08f;
    FlightStateMachine shape_tracking(shape_config);
    target = VisionTarget{true, 0.0f, 0.0f, 1.6f, 0.6f};
    shape_tracking.update(fc, target, time(3.0));
    const FcCommand arc_command = shape_tracking.update(fc, target, time(3.1));
    check(std::abs(arc_command.vy) > 0.0f && std::abs(arc_command.vyaw) > 0.0f,
          "轴比偏低时应同时发送横移和偏航速度形成圆弧");

    const float expected_arc_yaw =
        (target.x_m * arc_command.vx - target.z_m * arc_command.vy) /
        (target.x_m * target.x_m + target.z_m * target.z_m);
    check(std::abs(arc_command.vyaw - expected_arc_yaw) < 1e-4f,
          "圆弧偏航速度应按目标相对位置和实际平移速度换算");

    check(arc_command.vy * arc_command.vyaw < 0.0f,
          "目标居中时横移与偏航前馈方向应相反");
    check(arc_command.vx < 0.0f &&
              std::abs(arc_command.vx) <= shape_config.front_observe_forward_speed_mps + 1e-5f,
          "远距离正面观察期间应保持受限的低速前进");

    FlightStateMachine satisfied_probe(shape_config);
    target = VisionTarget{true, 0.0f, 0.0f, 0.7f, 0.90f};
    satisfied_probe.update(fc, target, time(10.5));
    const FcCommand satisfied_command = satisfied_probe.update(fc, target, time(10.6));
    check(std::abs(satisfied_command.vy) < 1e-5f,
          "椭圆轴比达到当前要求时应停止圆弧横移修正");

    FlightStateMachine near_start_probe(shape_config);
    target = VisionTarget{true, 0.0f, 0.0f, 0.55f, 0.60f};
    near_start_probe.update(fc, target, time(10.7));
    const FcCommand near_start_command = near_start_probe.update(fc, target, time(10.8));
    check(std::abs(near_start_command.vy) > 0.0f &&
              near_start_probe.diagnostics().front_alignment_active,
          "近距离首次识别且轴比未达要求时应启动圆弧修正");

    FlightStateMachine near_start_stable(shape_config);
    target = VisionTarget{true, 0.0f, 0.0f, 0.55f, 0.96f};
    near_start_stable.update(fc, target, time(10.9));
    FcCommand stable_near_command{};
    for (int i = 1; i <= 10; ++i) {
        stable_near_command = near_start_stable.update(fc, target, time(10.9 + i * 0.1));
    }
    check(near_start_stable.diagnostics().front_alignment_complete,
          "近距离首次识别且观察质量稳定后应完成正面观察");

    const float probe_direction = arc_command.vy;
    target.ellipse_axis_ratio = 0.2f;
    const FcCommand noisy_sample = shape_tracking.update(fc, target, time(3.2));
    check(noisy_sample.vy * probe_direction > 0.0f,
          "单帧轴比下降不能改变圆弧观察方向");

    target.ellipse_axis_ratio = 0.75f;
    shape_tracking.update(fc, target, time(3.3));
    target.ellipse_axis_ratio = 0.70f;
    shape_tracking.update(fc, target, time(3.4));
    target.ellipse_axis_ratio = 0.65f;
    shape_tracking.update(fc, target, time(3.5));
    target.ellipse_axis_ratio = 0.60f;
    FcCommand reversed_arc{};
    for (int i = 1; i <= 5; ++i) {
        reversed_arc = shape_tracking.update(fc, target, time(3.5 + i * 0.1));
    }
    check(reversed_arc.vy * probe_direction < 0.0f &&
              reversed_arc.vyaw * arc_command.vyaw < 0.0f,
          "轴比连续窗口平均值持续下降后应反转圆弧方向");

    FlightStateMachine front_observation(shape_config);
    target = VisionTarget{true, 0.0f, 0.0f, 1.6f, 0.70f};
    front_observation.update(fc, target, time(5.0));
    FcCommand observe_command{};
    for (int i = 1; i <= 7; ++i) {
        observe_command = front_observation.update(fc, target, time(5.0 + i * 0.1));
    }
    check(observe_command.vx < 0.0f &&
              std::abs(observe_command.vx) <= shape_config.front_observe_forward_speed_mps + 1e-5f,
          "远距离轴比要求降低后应允许受限的低速前进");
    observe_command = front_observation.update(fc, target, time(5.9));
    observe_command = front_observation.update(fc, target, time(6.0));
    check(observe_command.vx < 0.0f,
          "轴比、中心位置连续稳定后应恢复前进");

    FlightStateMachine ratio_recovery(shape_config);
    target = VisionTarget{true, 0.0f, 0.0f, 1.6f, 0.96f};
    ratio_recovery.update(fc, target, time(7.0));
    for (int i = 1; i <= 8; ++i) {
        ratio_recovery.update(fc, target, time(7.0 + i * 0.1));
    }
    target.ellipse_axis_ratio = 0.6f;
    FcCommand recovery_command{};
    for (int i = 1; i <= 12; ++i) {
        recovery_command = ratio_recovery.update(fc, target, time(7.8 + i * 0.1));
    }
    check(recovery_command.vx < 0.0f &&
              std::abs(recovery_command.vx) <= shape_config.front_observe_forward_speed_mps + 1e-5f &&
              (std::abs(recovery_command.vy) > 0.0f ||
               std::abs(recovery_command.vyaw) > 0.0f),
          "轴比持续变差时应限制前进速度并重新调整观察角度");
    check(shape_tracking.state() == FlightState::Track,
          "椭圆轴比不足时不能累计到位稳定时间");

    FlightStateMachine near_recovery(shape_config);
    target = VisionTarget{true, 0.0f, 0.0f, 0.35f, 0.96f};
    near_recovery.update(fc, target, time(9.0));
    for (int i = 1; i <= 8; ++i) {
        near_recovery.update(fc, target, time(9.0 + i * 0.1));
    }
    target.ellipse_axis_ratio = 0.6f;
    FcCommand near_command{};
    for (int i = 1; i <= 12; ++i) {
        near_command = near_recovery.update(fc, target, time(9.8 + i * 0.1));
    }
    check(near_command.vx > 0.0f && std::abs(near_command.vy) > 0.0f &&
              std::abs(near_command.vyaw) > 0.0f,
          "目标距离小于设定距离时仍应通过圆弧运动修正观察角度");

    check(std::abs(near_command.vyaw) <= shape_config.shape_probe_yaw_radps + 1e-5f,
          "近距离圆弧偏航速度应受配置上限约束");

    std::cout << "PASS: 距离制动、视觉位置保持与椭圆轴比圆弧修正\n";
    return 0;
}
