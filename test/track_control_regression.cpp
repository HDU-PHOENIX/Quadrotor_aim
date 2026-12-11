#include "state_machine.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

void checkOrbitKinematics() {
    StateMachineConfig config;
    config.max_forward_speed_mps = 0.60f;
    config.front_observe_forward_speed_mps = 0.50f;
    config.max_lateral_speed_mps = 0.30f;
    config.max_track_yaw_radps = 0.08f;
    for (float omega : {0.02f, 0.04f, 0.20f}) {
        config.shape_probe_angular_speed_radps = omega;
        for (float z : {0.20f, 0.40f, 1.0f, 3.0f, 10.0f}) {
            for (float bearing : {-0.60f, 0.0f, 0.60f}) {
                const VisionTarget target{true, bearing * z, 0.0f, z, 0.60f};
                for (int direction : {-1, 1}) {
                    for (float depth_speed : {-0.50f, 0.0f, 0.50f}) {
                        for (float centering : {-0.08f, -0.03f, 0.0f, 0.03f, 0.08f}) {
                            const auto motion = makeShapeProbeMotion(
                                config, target, direction, depth_speed, centering);
                            const auto& command = motion.command;
                            check(std::abs(command.vx) <= config.front_observe_forward_speed_mps + 1e-6f &&
                                  std::abs(command.vy) <= config.max_lateral_speed_mps + 1e-6f &&
                                  std::abs(command.vyaw) <= config.max_track_yaw_radps + 1e-6f,
                                  "圆周及接近运动的各速度分量均遵守上限");
                            check(motion.angular_speed_radps >= 0.0f &&
                                  motion.angular_speed_radps <= omega + 1e-6f,
                                  "有效圆周角速度受设定值约束");
                            const double x = target.x_m;
                            const double radius = std::hypot(x, static_cast<double>(z));
                            const double angular_translation =
                                (z * command.vy - x * command.vx) / (radius * radius);
                            check(std::abs(angular_translation - direction * motion.angular_speed_radps) < 1e-6,
                                  "偏离中心及限幅时切向速度仍等于距离乘以有效角速度");
                            check(std::abs(angular_translation + command.vyaw - centering) < 1e-6,
                                  "平移角速度和圆周 yaw 相互对应，视线变化仅来自居中反馈");
                        }
                    }
                }
            }
        }
    }
    config.shape_probe_angular_speed_radps = 0.04f;
    const auto near = makeShapeProbeMotion(config, {true, 0.0f, 0.0f, 0.4f, 0.6f}, 1, 0.0f, 0.0f);
    const auto far = makeShapeProbeMotion(config, {true, 0.0f, 0.0f, 0.8f, 0.6f}, 1, 0.0f, 0.0f);
    check(std::abs(near.command.vy - 0.016f) < 1e-6f &&
          std::abs(far.command.vy - 2.0f * near.command.vy) < 1e-6f &&
          std::abs(near.command.vyaw + 0.04f) < 1e-6f,
          "目标居中时横向速度随距离成比例变化并配套反向 yaw");
    config.front_observe_forward_speed_mps = 0.01f;
    const auto limited = makeShapeProbeMotion(config, {true, 0.3f, 0.0f, 0.4f, 0.6f}, 1, 0.0f, 0.0f);
    check(limited.angular_speed_radps < config.shape_probe_angular_speed_radps &&
          std::abs(limited.command.vx + 0.01f) < 1e-6f,
          "前后切向分量达到上限时共同降低圆周角速度");
}

void checkAxisRatioTrend() {
    AxisRatioProbe probe(0.25f, 0.02f, 0.20f);
    const auto start = std::chrono::steady_clock::now();
    int step = 0;
    const auto observe = [&](float ratio, int count) {
        for (int i = 0; i < count; ++i) {
            const auto now = start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(step++ * 0.0625));
            probe.update(ratio, now, true);
        }
    };
    observe(0.60f, 5);
    observe(0.61f, 4);
    check(probe.direction() == 1, "轴比小幅改善时保持圆周方向");
    observe(0.61f, 4);
    check(probe.direction() == 1, "轴比保持不变时保持圆周方向");
    observe(0.60f, 4);
    check(probe.direction() == 1, "下降尚未超过阈值时保持圆周方向");
    observe(0.58f, 4);
    check(probe.direction() == -1, "累计下降超过阈值后在当前窗口结束时反转圆周方向");
    observe(0.58f, 4);
    observe(0.59f, 4);
    check(probe.direction() == -1, "反向后轴比保持或改善时继续当前方向");
    observe(0.55f, 4);
    check(probe.direction() == 1, "反向后再次下降时再次反转圆周方向");
    const auto pause_time = start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(step++ * 0.0625));
    probe.update(0.0f, pause_time, false);
    observe(0.20f, 5);
    check(probe.direction() == 1, "停止圆周修正后重新建立轴比基准");
    step += 8;
    observe(0.05f, 5);
    check(probe.direction() == 1, "观测中断后不使用中断前的轴比基准");
    probe.reset();
    check(probe.direction() == 1, "重新搜索时恢复初始圆周方向");

    AxisRatioProbe noise(0.25f, 0.02f, 0.20f);
    for (int i = 0; i < 13; ++i) {
        const auto now = start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(i * 0.0625));
        noise.update(i == 6 ? 0.68f : 0.70f, now, true);
    }
    check(noise.direction() == 1, "单帧小幅波动不触发圆周反向");
}

void checkConfigurationBoundaries() {
    StateMachineConfig config;
    config.max_lateral_speed_mps = 0.0f;
    config.preferred_ellipse_axis_ratio = 0.0f;
    config.front_observe_far_ellipse_ratio = 1.2f;
    config.front_stable_seconds = 0.0f;
    const auto start = std::chrono::steady_clock::now();
    const auto time = [&](double seconds) {
        return start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(seconds));
    };
    FcState fc;
    fc.heartbeat_valid = fc.optical_flow_distance_valid = fc.height_valid = true;
    fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
    const VisionTarget target{true, 0.0f, 0.0f, config.target_distance_m + 1.0f, 0.3f};
    for (float far_distance : {config.target_distance_m, 0.0f}) {
        config.front_observe_distance_m = far_distance;
        FlightStateMachine machine(config);
        machine.update(fc, target, time(0.0));
        const auto command = machine.update(fc, target, time(0.05));
        check(machine.state() == FlightState::Track && command.vx < 0.0f && command.vy == 0.0f &&
                  std::isfinite(command.vx) && std::isfinite(command.vz) &&
                  std::isfinite(command.vyaw) &&
                  machine.diagnostics().required_shape_ratio == 0.0f &&
                  !machine.diagnostics().shape_probe_active,
              "远距离参考不大于目标距离时使用目标轴比，零轴比和零横向上限仍可前进");
    }
    config.shape_probe_angular_speed_radps = 0.0f;
    const auto no_orbit = makeShapeProbeMotion(config, target, 1, -0.05f, 0.0f);
    check(no_orbit.angular_speed_radps == 0.0f && no_orbit.command.vx < 0.0f &&
              no_orbit.command.vy == 0.0f && no_orbit.command.vyaw == 0.0f,
          "零圆周角速度保留径向接近且没有圆周分量");

    AxisRatioProbe immediate(0.0f, 0.0f, 0.2f);
    immediate.update(0.8f, time(1.0), true);
    immediate.update(0.8f, time(1.05), true);
    immediate.update(0.7f, time(1.10), true);
    immediate.update(0.7f, time(1.15), true);
    check(immediate.direction() == -1, "零观察间隔和零退化阈值仍可通过真实观测反转方向");
}

void checkArmorPriorityAndOrbit() {
    StateMachineConfig config;
    config.max_forward_speed_mps = 0.60f;
    config.front_observe_forward_speed_mps = 0.50f;
    config.max_lateral_speed_mps = 0.30f;
    config.max_track_yaw_radps = 0.50f;
    config.shape_probe_angular_speed_radps = 0.04f;
    config.preferred_ellipse_axis_ratio = 0.90f;
    const auto start = std::chrono::steady_clock::now();
    const auto time = [&](double seconds) {
        return start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(seconds));
    };
    FcState fc;
    fc.heartbeat_valid = fc.optical_flow_distance_valid = fc.height_valid = true;
    fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
    const VisionTarget guide{true, 0.0f, 0.0f, 0.8f, 0.6f};
    const ArmorTarget left_above{true, -40.0f, -25.0f, std::atan(-40.0f / 185.0f),
                                  std::atan(-25.0f / 185.0f), 0.02f};
    const ArmorTarget centered{true, 0.0f, 0.0f, 0.0f, 0.0f, 0.02f};
    FlightStateMachine priority(config);
    priority.update(fc, guide, time(0.0));
    auto command = priority.update(fc, guide, time(0.05));
    check(priority.diagnostics().shape_probe_active && command.vyaw < 0.0f,
          "没有框口观测时按照引导灯轴比执行圆周修正");
    command = priority.update(fc, guide, time(0.10), left_above);
    ArmorAiming expected_center(config.armorAimConfig());
    expected_center.reset(time(0.10));
    const auto center_command = expected_center.trackCenter(left_above, time(0.10));
    const double radius_squared = guide.x_m * guide.x_m + guide.z_m * guide.z_m;
    const double first_translation =
        (guide.z_m * command.vy - guide.x_m * command.vx) / radius_squared;
    check(priority.state() == FlightState::Track && command.vx == 0.0f && command.vy != 0.0f &&
              command.vz < 0.0f && priority.diagnostics().shape_probe_active &&
              std::abs(first_translation + command.vyaw - center_command.vyaw) < 1e-6 &&
              !priority.diagnostics().armor_switch_distance_reached && !priority.passageCommitted(),
          "框口偏离中心但尚未正对时继续圆周修正，中心反馈与切向偏航共同生效");
    command = priority.update(fc, guide, time(0.15), centered);
    check(priority.diagnostics().shape_probe_active && priority.state() == FlightState::Track,
          "框口居中但尚未正对时继续引导灯圆周观察");
    const double angular_translation =
        (guide.z_m * command.vy - guide.x_m * command.vx) / radius_squared;
    check(std::abs(angular_translation + command.vyaw) < 1e-6,
          "恢复圆周时平移角速度与偏航前馈继续对应");

    FlightStateMachine braking(config);
    braking.update(fc, guide, time(1.0));
    braking.update(fc, guide, time(1.05), centered);
    auto moving = centered;
    moving.error_x_px = config.armor.center_tolerance_px * 0.5f;
    moving.bearing_error_rad = std::atan(moving.error_x_px / 185.0f);
    command = braking.update(fc, guide, time(1.10), moving);
    const double observed_velocity = moving.bearing_error_rad / 0.05;
    const double expected_centering = -0.80 * config.armor.response_seconds * observed_velocity;
    const double coupled_translation =
        (guide.z_m * command.vy - guide.x_m * command.vx) / radius_squared;
    check(braking.diagnostics().shape_probe_active &&
              std::abs(coupled_translation + command.vyaw - expected_centering) < 1e-6,
          "容差内框口速度制动作为圆周居中反馈，保留切向速度与偏航对应关系");
}

void checkGuideHistoryAfterArmorOnly() {
    StateMachineConfig config;
    config.front_stable_seconds = 0.10f;
    const auto start = std::chrono::steady_clock::now();
    const auto time = [&](double seconds) {
        return start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(seconds));
    };
    FcState fc;
    fc.heartbeat_valid = fc.optical_flow_distance_valid = fc.height_valid = true;
    fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
    const ArmorTarget centered{true, 0.0f, 0.0f, 0.0f, 0.0f, 0.02f};
    const VisionTarget old_guide{true, 0.20f, 0.0f, config.target_distance_m + 0.30f, 1.0f};
    FlightStateMachine machine(config);
    machine.update(fc, old_guide, time(0.0));
    FcCommand command;
    for (int frame = 1; frame <= 5; ++frame)
        command = machine.update(fc, old_guide, time(frame * 0.05));
    check(command.vy < 0.0f && machine.diagnostics().front_alignment_complete,
          "已有引导灯观测建立横向反馈与正面观察历史");
    const double expired = 0.25 + config.target_loss_hold_seconds + 0.05;
    command = machine.update(fc, {}, time(expired), centered);
    check(machine.state() == FlightState::Track && command.vx == 0.0f && command.vy == 0.0f,
          "引导灯长时间缺失时保持框口中心控制并停止平移");
    const VisionTarget recovered{true, 0.0f, 0.0f, config.target_distance_m, 1.0f};
    command = machine.update(fc, recovered, time(expired + 0.05));
    check(machine.state() == FlightState::Track && command.vx == 0.0f && command.vy == 0.0f &&
              !machine.diagnostics().front_alignment_complete &&
              !machine.diagnostics().armor_switch_distance_reached && !machine.passageCommitted(),
          "新引导灯首帧清除旧横向运动历史，并重新确认正面观察");
}
}

int main() {
    checkOrbitKinematics();
    checkAxisRatioTrend();
    checkConfigurationBoundaries();
    checkArmorPriorityAndOrbit();
    checkGuideHistoryAfterArmorOnly();
    StateMachineConfig config;
    config.flight_height_m = 0.1f;
    config.target_distance_m = 0.5f;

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
    check(approach.vx < 0.0f && braking_command.vx > approach.vx && braking_command.vx < 0.0f,
          "距离仍大于目标时，接近速度应触发提前制动");

    FlightStateMachine holding(config);
    target = VisionTarget{true, 0.02f, 0.0f, config.target_distance_m + 0.20f};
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
    shape_config.target_distance_m = 0.2f;
    shape_config.preferred_ellipse_axis_ratio = 0.9f;
    shape_config.front_observe_distance_m = 1.2f;
    shape_config.front_stable_seconds = 0.8f;
    shape_config.shape_probe_interval_seconds = 0.2f;
    shape_config.shape_probe_min_improvement = 0.01f;
    shape_config.max_track_yaw_radps = 0.25f;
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
          "轴比窗口均值下降后应反转圆周方向");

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
    for (int i = 1; i <= 12; ++i) {
        ratio_recovery.update(fc, target, time(7.0 + i * 0.1));
    }
    check(ratio_recovery.diagnostics().front_alignment_complete,
          "轴比和中心持续满足要求后完成正面观察");
    target.ellipse_axis_ratio = 0.6f;
    FcCommand recovery_command = ratio_recovery.update(fc, target, time(8.3));
    check(ratio_recovery.diagnostics().shape_probe_active &&
          ratio_recovery.diagnostics().front_alignment_active &&
          !ratio_recovery.diagnostics().front_alignment_complete &&
          recovery_command.vy * recovery_command.vyaw < 0.0f,
          "正面观察完成后轴比不足时立即恢复圆周修正");
    for (int i = 2; i <= 12; ++i) {
        recovery_command = ratio_recovery.update(fc, target, time(8.2 + i * 0.1));
    }
    check(recovery_command.vx < 0.0f &&
              std::abs(recovery_command.vx) <= shape_config.front_observe_forward_speed_mps + 1e-5f &&
              (std::abs(recovery_command.vy) > 0.0f ||
               std::abs(recovery_command.vyaw) > 0.0f),
          "轴比持续变差时应限制前进速度并重新调整观察角度");
    check(shape_tracking.state() == FlightState::Track,
          "椭圆轴比不足时不能累计到位稳定时间");

    FlightStateMachine centered_first(shape_config);
    target = VisionTarget{true, 0.5f, 0.0f, 0.8f, 0.60f};
    centered_first.update(fc, target, time(20.0));
    for (int i = 1; i <= 40; ++i) {
        target.ellipse_axis_ratio = 0.60f - i * 0.005f;
        const FcCommand centering = centered_first.update(fc, target, time(20.0 + i * 0.05));
        check(!centered_first.diagnostics().shape_probe_active &&
              centered_first.diagnostics().shape_probe_angular_speed_radps == 0.0f &&
              centered_first.diagnostics().shape_probe_direction == 1 && centering.vyaw < 0.0f,
              "居中反馈用尽偏航余量时暂停圆周与方向比较");
    }

    FlightStateMachine reached_distance(shape_config);
    target = VisionTarget{true, 0.0f, 0.0f, shape_config.target_distance_m - 0.05f, 0.96f};
    reached_distance.update(fc, target, time(9.0));
    const FcCommand reached_command = reached_distance.update(fc, target, time(9.1));
    check(reached_distance.state() == FlightState::Track && reached_command.vx > 0.0f,
          "距离过近时向后恢复设定距离");
    target.z_m = shape_config.target_distance_m;
    FcCommand arrival{};
    const ArmorTarget visible_armor{true, 0.0f, -20.0f, 0.0f, -0.10f};
    for (int i = 0; i <= 30 && reached_distance.state() == FlightState::Track; ++i)
        arrival = reached_distance.update(fc, target, time(9.2 + i * 0.05), visible_armor);
    check(reached_distance.state() == FlightState::ArmorAlign && arrival.vz < 0.0f,
          "正面距离到位且 Armor 可见后立即根据中心偏差上升");

    std::cout << "PASS: 距离制动、视觉位置保持与椭圆轴比圆弧修正\n";
    return 0;
}
