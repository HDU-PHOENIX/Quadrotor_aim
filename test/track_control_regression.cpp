#include "state_machine.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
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
    config.front_observe_forward_speed_mps = config.max_track_yaw_radps = 0.50f;
    config.shape_probe_angular_speed_radps = 0.50f;
    for (float x : {-0.06f, 0.06f}) {
        const int direction = x > 0 ? -1 : 1;
        const auto orbit = makeShapeProbeMotion(config, {true, x, 0.0f, 1.2f, 0.7f}, direction, -0.30f, 0.0f);
        const auto& command = orbit.command;
        const double omega = (1.2 * command.vy - x * command.vx) / (1.44 + x*x);
        check(1.2 * command.vx + x * command.vy < 0.0 &&
                  std::abs(std::abs(command.vy) - config.max_lateral_speed_mps) < 1e-6 &&
                  std::abs(omega + command.vyaw) < 1e-6 && omega * direction > 0.0,
              "远处横向速度饱和时同时保留距离修正和配套的圆周偏航");
    }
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
    check(probe.direction() == 1, "单个窗口显著下降时保持圆周方向");
    observe(0.61f, 4);
    observe(0.58f, 4);
    check(probe.direction() == 1, "中间恢复的两个低轴比窗口不得触发反向");
    observe(0.57f, 4);
    check(probe.direction() == -1, "连续两个窗口下降超过阈值后反转圆周方向");
    observe(0.58f, 4);
    observe(0.59f, 4);
    check(probe.direction() == -1, "反向后轴比保持或改善时继续当前方向");
    observe(0.55f, 4);
    observe(0.54f, 4);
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

void checkSingleBarDirectionHints() {
    const auto start = std::chrono::steady_clock::now();
    const auto time = [&](double seconds) {
        return start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(seconds));
    };
    AxisRatioProbe probe(0.125f, 0.02f, 0.20f);
    probe.update(0.60f, time(0.0), true, -1);
    for (int repeat = 0; repeat < 5; ++repeat)
        probe.update(0.60f, time(0.0), true, -1);
    check(probe.direction() == 1, "同一时间的单灯条重复观测不累计方向确认");
    probe.update(0.60f, time(0.05), true, -1);
    check(probe.direction() == 1, "两帧单灯条观测保持当前圆周方向");
    probe.update(0.60f, time(0.10), true, -1);
    check(probe.direction() == -1, "连续三帧右灯条提示使无人机向右圆周修正");
    for (int frame = 3; frame <= 12; ++frame)
        probe.update(0.60f, time(frame * 0.05), true, -1);
    for (int frame = 13; frame <= 24; ++frame)
        probe.update(0.57f, time(frame * 0.05), true, -1);
    check(probe.direction() == -1, "连续右灯条有效时轴比下降不改变遮挡方向");
    for (int frame = 25; frame <= 36; ++frame)
        probe.update(0.58f, time(frame * 0.05), true, -1);
    check(probe.direction() == -1, "轴比恢复后继续按右灯条向右绕行");
    probe.update(0.58f, time(1.85), true, 0);
    probe.update(0.58f, time(2.10), true, 1);
    probe.update(0.58f, time(2.15), true, 1);
    check(probe.direction() == -1 && !probe.hasSingleBarDirection(time(2.15)),
          "观测中断后需要重新确认单灯条侧别");
    probe.update(0.58f, time(2.20), true, 1);
    check(probe.direction() == 1, "长时间中断后的连续单灯条可以重新提供方向");
    probe.update(0.58f, time(2.25), true, -1);
    probe.update(0.58f, time(2.30), true, 1);
    probe.update(0.58f, time(2.35), true, -1);
    probe.update(0.58f, time(2.40), true, -1);
    check(probe.direction() == 1, "单帧换侧噪声和未完成确认的侧别不会改变方向");
    probe.update(0.58f, time(2.45), true, -1);
    check(probe.direction() == -1, "连续三帧相反侧别可以更新圆周方向");
    for (int frame = 1; frame <= 3; ++frame)
        probe.update(0.50f, time(2.45 + frame * 0.05), true, 1, false);
    check(probe.direction() == -1, "短暂双灯条长度差不能推翻刚确认的单灯条方向");

    AxisRatioProbe paused(0.125f, 0.02f, 0.20f);
    for (int frame = 0; frame < 6; ++frame)
        paused.update(0.60f, time(3.0 + frame * 0.05), false, -1);
    paused.update(0.60f, time(3.30), true, -1);
    paused.update(0.60f, time(3.35), true, -1);
    check(paused.direction() == 1, "圆周暂停期间的灯条提示不参与方向确认");
    paused.pause();
    paused.update(0.60f, time(3.40), true, -1);
    check(paused.direction() == 1, "主动暂停清除尚未完成的灯条确认");
    paused.update(0.60f, time(3.45), true, -1);
    paused.update(0.60f, time(3.50), true, -1);
    check(paused.direction() == -1, "恢复圆周后使用新的连续观测确认方向");
    paused.reset();
    check(paused.direction() == 1, "重新搜索清除单灯条方向历史");

    AxisRatioProbe missing(0.125f, 0.02f, 0.20f);
    missing.update(0.60f, time(4.0), true, -1);
    missing.update(0.60f, time(4.05), true, -1);
    missing.update(0.60f, time(4.10), true, 0);
    missing.update(0.60f, time(4.15), true, -1);
    check(missing.direction() == 1, "缺少单灯条的帧会中断连续确认");
    missing.update(0.60f, time(4.20), true, -1);
    missing.update(0.60f, time(4.25), true, -1);
    check(missing.direction() == -1, "中断后重新取得三帧观测才更新方向");

    AxisRatioProbe alternating(0.125f, 0.02f, 0.20f);
    for (int i = 0; i < 9; ++i) {
        const bool single = i % 2 == 0;
        const auto now = time(5.0 + i * 0.11);
        alternating.update(0.7f, now, true, single ? -1 : 1, single);
        check(alternating.direction() == (i < 4 ? 1 : -1) &&
                  alternating.hasSingleBarDirection(now) == (i >= 4),
              "相邻观测间隔 110 毫秒时，双灯条只保留同侧计数，第三次单灯条确认方向");
    }
    for (int i = 1; i <= 5; ++i) {
        const bool single = i % 2 == 1;
        const auto now = time(5.88 + i * 0.05);
        alternating.update(0.7f, now, true, single ? 1 : 0, single);
        check(alternating.direction() == (i < 5 ? -1 : 1),
              "单双灯条交替时换侧也需要三次同侧观测");
    }

    AxisRatioProbe expired(0.125f, 0.02f, 0.20f);
    expired.update(0.6f, time(7.0), true, -1);
    expired.update(0.6f, time(7.1), true, -1);
    for (int i = 1; i <= 4; ++i)
        expired.update(0.6f, time(7.1 + i * 0.11), true, 0, false);
    expired.update(0.6f, time(7.65), true, -1);
    check(expired.direction() == 1, "持续双灯条不能无限延长未确认的单灯条记录");

    AxisRatioProbe large_drop(0.125f, 0.02f, 0.20f);
    int frame_index = 0;
    unsigned int direction_changes = 0;
    const auto observe = [&](float ratio, int count) {
        for (int frame = 0; frame < count; ++frame) {
            const int before = large_drop.direction();
            large_drop.update(ratio, time(10.0 + frame_index++ * 0.05), true, -1);
            if (large_drop.direction() != before) ++direction_changes;
        }
    };
    observe(0.60f, 15);
    check(large_drop.direction() == -1, "大幅轴比变化测试先确认右灯条圆周方向");
    direction_changes = 0;
    observe(0.45f, 20);
    check(large_drop.direction() == -1 && direction_changes == 0,
          "轴比大幅阶跃下降时连续同侧灯条仍决定方向");
    observe(0.49f, 12);
    observe(0.43f, 20);
    check(large_drop.direction() == -1 && direction_changes == 0, "同侧灯条可见期间反复波动不引发反向");
    for (int frame = 0; frame < 22; ++frame)
        large_drop.update(frame < 11 ? 0.60f : 0.52f, time(10.0 + frame_index++ * 0.05), true);
    check(large_drop.direction() == 1, "单灯条消失后重新建立基准，连续退化允许轴比反向");
}

void checkSingleBarFlightControl() {
    StateMachineConfig config;
    config.target_distance_m = 0.8f;
    config.max_forward_speed_mps = 0.60f;
    config.front_observe_forward_speed_mps = 0.50f;
    config.max_lateral_speed_mps = 0.30f;
    config.max_track_yaw_radps = 0.50f;
    config.preferred_ellipse_axis_ratio = 0.90f;
    config.front_observe_far_ellipse_ratio = 0.90f;
    config.shape_probe_angular_speed_radps = 0.04f;
    config.shape_probe_interval_seconds = 0.125f;
    config.shape_probe_min_improvement = 0.02f;
    const auto start = std::chrono::steady_clock::now();
    const auto time = [&](double seconds) {
        return start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(seconds));
    };
    FcState fc;
    fc.heartbeat_valid = fc.optical_flow_distance_valid = fc.height_valid = true;
    fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
    VisionTarget guide{true, 0.0f, 0.0f, config.target_distance_m, 0.60f};
    ArmorTarget right;
    right.single_bar_valid = true;
    right.single_bar_left_ray_x = 0.20f;
    right.single_bar_right_ray_x = 0.24f;
    ArmorTarget left = right;
    left.single_bar_left_ray_x = -0.24f;
    left.single_bar_right_ray_x = -0.20f;

    for (int direction : {-1, 1}) {
        FlightStateMachine machine(config);
        machine.update(fc, guide, time(0.0));
        FcCommand command;
        for (int frame = 1; frame <= 3; ++frame)
            command = machine.update(fc, guide, time(frame * 0.05), direction < 0 ? right : left);
        const auto& diagnostics = machine.diagnostics();
        check(machine.state() == FlightState::Track && diagnostics.shape_probe_active &&
                  diagnostics.shape_probe_direction == direction && !machine.passageCommitted(),
              "单灯条遮挡关系决定圆周方向并保持引导灯修正状态");
        check(std::abs(command.vy - direction * guide.z_m * config.shape_probe_angular_speed_radps) < 1e-6f &&
                  std::abs(command.vyaw + direction * config.shape_probe_angular_speed_radps) < 1e-6f &&
                  command.vx == 0.0f && command.vz == 0.0f,
              "单灯条方向作用于实际横向速度与配套 yaw，切向速度等于距离乘以角速度");
    }

    FlightStateMachine changing(config);
    changing.update(fc, guide, time(1.0));
    for (int frame = 1; frame <= 12; ++frame)
        changing.update(fc, guide, time(1.0 + frame * 0.05), right);
    check(changing.diagnostics().shape_probe_direction == -1, "右灯条连续可见时建立向右圆周方向");
    guide.ellipse_axis_ratio = 0.57f;
    FcCommand held;
    for (int frame = 13; frame <= 30; ++frame)
        held = changing.update(fc, guide, time(1.0 + frame * 0.05), right);
    check(changing.diagnostics().shape_probe_direction == -1 && held.vy < 0.0f && held.vyaw > 0.0f,
          "引导灯轴比下降期间横向速度和 yaw 保持右灯条确定的绕行方向");

    ArmorTarget ambiguous = right;
    ambiguous.single_bar_left_ray_x = -0.01f;
    ambiguous.single_bar_right_ray_x = 0.04f;
    FlightStateMachine uncertain(config);
    uncertain.update(fc, guide, time(3.0));
    for (int frame = 1; frame <= 8; ++frame)
        uncertain.update(fc, guide, time(3.0 + frame * 0.05), ambiguous);
    check(uncertain.diagnostics().shape_probe_direction == 1,
          "灯条中点位于引导灯容差区域时不提供圆周方向");
    ArmorTarget inclined = ambiguous;
    inclined.single_bar_right_ray_x = 0.16f;
    for (int frame = 9; frame <= 11; ++frame)
        uncertain.update(fc, guide, time(3.0 + frame * 0.05), inclined);
    check(uncertain.diagnostics().shape_probe_direction == -1,
          "倾斜右灯条一端跨过引导灯时仍按其横向中点判断方向");

    auto saturated_config = config;
    saturated_config.shape_probe_angular_speed_radps = 0.0f;
    FlightStateMachine stopped(saturated_config);
    stopped.update(fc, guide, time(4.0));
    for (int frame = 1; frame <= 8; ++frame)
        stopped.update(fc, guide, time(4.0 + frame * 0.05), right);
    check(!stopped.diagnostics().shape_probe_active && stopped.diagnostics().shape_probe_direction == 1,
          "没有有效圆周角速度时不采用单灯条方向提示");

    ArmorTarget full{true, 0.0f, -20.0f, 0.0f, -0.10f, 0.02f};
    FlightStateMachine pending(config);
    pending.update(fc, guide, time(4.50));
    pending.update(fc, guide, time(4.55), right);
    pending.update(fc, guide, time(4.60), full);
    pending.update(fc, guide, time(4.65), right);
    for (bool missing_guide : {false, true}) {
        auto interrupted = pending;
        auto interrupted_frame = full;
        interrupted_frame.partial = !missing_guide;
        interrupted.update(fc, missing_guide ? VisionTarget{} : guide, time(4.70), interrupted_frame);
        const auto command = interrupted.update(fc, guide, time(4.75), right);
        check(!interrupted.diagnostics().shape_probe_active && command.vy == 0.0f &&
                  !interrupted.passageCommitted(),
              "引导灯丢失或框口残缺时清除尚未完成的单灯条确认");
    }
    full.single_bar_valid = true;
    full.single_bar_left_ray_x = right.single_bar_left_ray_x;
    full.single_bar_right_ray_x = right.single_bar_right_ray_x;
    FlightStateMachine paired(config);
    paired.update(fc, guide, time(5.0));
    FcCommand paired_command;
    for (int frame = 1; frame <= 8; ++frame)
        paired_command = paired.update(fc, guide, time(5.0 + frame * 0.05), full);
    check(paired.state() == FlightState::ArmorAlign &&
              !paired.diagnostics().shape_probe_active && paired_command.vx == 0.0f &&
              paired_command.vy == 0.0f && paired_command.vz < 0.0f,
          "未开始圆周时由完整框口提供中心高度控制，忽略附带的单灯条提示");

    guide.ellipse_axis_ratio = 1.0f;
    FlightStateMachine no_frame(config);
    no_frame.update(fc, guide, time(6.0));
    for (int frame = 1; frame <= 8; ++frame)
        no_frame.update(fc, guide, time(6.0 + frame * 0.05), right);
    check(no_frame.state() == FlightState::Track && !no_frame.passageCommitted() &&
              no_frame.diagnostics().shape_probe_active,
          "单灯条持续可见时轴比达标仍保留圆周修正，等待完整 Armor 后才居中或前飞");

    FlightStateMachine recovery(config);
    recovery.update(fc, guide, time(7.0));
    recovery.update(fc, guide, time(7.05), full);
    check(recovery.state() == FlightState::ArmorAlign, "正面可见完整框口进入中心调整");
    guide.ellipse_axis_ratio = 0.60f;
    auto recovered = recovery.update(fc, guide, time(7.10), right);
    check(recovery.state() == FlightState::ArmorAlign && !recovery.diagnostics().shape_probe_active &&
              recovered.vx == 0.0f && recovered.vy == 0.0f && !recovery.diagnostics().armor.complete,
          "完整框口变为右灯条时开始确认方向，不按默认方向左移");
    recovered = recovery.update(fc, guide, time(7.15), right);
    check(!recovery.diagnostics().shape_probe_active && recovered.vy == 0.0f,
          "右灯条第二帧仍在确认期间，不能向左绕行");
    recovered = recovery.update(fc, guide, time(7.20), right);
    check(recovery.state() == FlightState::ArmorAlign && recovery.diagnostics().shape_probe_active &&
              recovery.diagnostics().shape_probe_direction == -1 && recovered.vy < 0.0f && recovered.vyaw > 0.0f,
          "Armor 调整期间失去配对后，单灯条参与引导灯圆周恢复控制");
    recovery.update(fc, {}, time(7.25), right);
    guide.ellipse_axis_ratio = 1.0f;
    recovered = recovery.update(fc, guide, time(7.30), full);
    check(recovery.diagnostics().shape_probe_active && recovered.vy < 0.0f && recovered.vyaw > 0.0f &&
              !recovery.diagnostics().armor.complete,
          "一帧遮挡后重获完整框口仍延续已确认的右绕方向，等待正面稳定");

    FlightStateMachine no_guide(config);
    no_guide.update(fc, {}, time(8.0));
    for (int frame = 1; frame <= 8; ++frame)
        no_guide.update(fc, {}, time(8.0 + frame * 0.05), right);
    check(no_guide.state() == FlightState::Search && !no_guide.diagnostics().shape_probe_active,
          "缺少当前引导灯时不凭单灯条启动圆周或穿越");

    for (int invalid_case : {0, 1, 2}) {
        ArmorTarget invalid = right;
        if (invalid_case == 0) invalid.single_bar_left_ray_x = std::numeric_limits<float>::quiet_NaN();
        else if (invalid_case == 1) invalid.single_bar_left_ray_x = invalid.single_bar_right_ray_x + 0.1f;
        else invalid.single_bar_left_ray_x = invalid.single_bar_right_ray_x;
        FlightStateMachine checked(config);
        checked.update(fc, guide, time(9.0));
        const auto command = checked.update(fc, guide, time(9.05), invalid);
        check(checked.state() == FlightState::Failsafe && command.vx == 0.0f && command.vy == 0.0f &&
                  command.vz == 0.0f && command.vyaw == 0.0f,
              "无效单灯条射线范围停止飞行控制");
    }
}

void checkSingleBarImageControl() {
    RuntimeConfig config;
    check(loadRuntimeConfig("config/fly_config.yaml", "config/camera_config.yaml",
                             "config/armor_config.yaml", config), "图像控制回归加载实际配置和相机标定");
    // 未提供固定航向时，继续验证单灯条和轴比对圆周修正的作用。
    config.flight.target_heading_rad.reset();
    const int bar_hue = config.armor.color == "blue"
        ? (config.armor.blue_h_min + config.armor.blue_h_max) / 2
        : (config.armor.red_h1_min + config.armor.red_h1_max) / 2;
    const auto color = [](int hue) {
        cv::Mat bgr;
        cv::cvtColor(cv::Mat(1, 1, CV_8UC3, cv::Scalar(hue, 255, 255)), bgr, cv::COLOR_HSV2BGR);
        const auto pixel = bgr.at<cv::Vec3b>(0, 0);
        return cv::Scalar(pixel[0], pixel[1], pixel[2]);
    };
    const cv::Scalar guide_color = color((config.light.green_hue_min + config.light.green_hue_max) / 2);
    const cv::Scalar bar_color = color(bar_hue);
    const auto start = std::chrono::steady_clock::now();
    const auto time = [&](double seconds) {
        return start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(seconds));
    };
    FcState fc;
    fc.heartbeat_valid = fc.optical_flow_distance_valid = fc.height_valid = true;
    fc.local_position_valid = fc.heading_valid = true;
    fc.height_m = fc.optical_flow_distance_m = config.flight.flight_height_m;
    for (int bar_x : {100, 220}) {
        cv::Mat image = cv::Mat::zeros(180, 320, CV_8UC3);
        cv::ellipse(image, cv::Point(160, 140), cv::Size(12, 6), 0.0, 0.0, 360.0,
                    guide_color, cv::FILLED);
        cv::rectangle(image, cv::Point(bar_x - 3, 60), cv::Point(bar_x + 3, 112),
                      bar_color, cv::FILLED);
        const cv::Mat single_image = image.clone();
        ArmorTracker tracker;
        FlightStateMachine machine(config.flight);
        for (int frame = 0; frame <= 4; ++frame) {
            if (frame == 4) {
                const int opposite_x = image.cols - bar_x;
                cv::rectangle(image, cv::Point(opposite_x - 3, 60), cv::Point(opposite_x + 3, 112),
                              bar_color, cv::FILLED);
            }
            const auto now = time(frame * 0.05);
            const auto light = detectLight(image, config.light, config.light_diameter_m,
                                            config.focal_x_px);
            const auto guide = makeVisionTarget(light, config);
            const auto detection = tracker.detect(image, config.armor, now,
                                                    config.flight.armor.max_sample_gap_seconds);
            const auto armor = makeArmorTarget(detection, image.size(), config.camera_matrix,
                                                config.dist_coeffs, config.armor_target_y_offset_ratio);
            const auto command = machine.update(fc, guide, now, armor);
            check(light.found && guide.valid && !machine.passageCommitted(),
                  "单灯条与首次完整框口观测均不能启动穿越计时");
            if (frame < 4) {
                check(detection.single_bar_found && !detection.found && armor.single_bar_valid &&
                          !armor.valid && !armor.front_geometry_valid && machine.state() == FlightState::Track,
                      "正式检测器从实际配置绘制图像得到引导灯与独立单灯条");
            } else {
                check(detection.found && armor.valid && !armor.partial &&
                          machine.state() == FlightState::ArmorAlign && command.vz < 0.0f,
                      "首次识别双灯条时开始按框中心调整高度");
            }
            if (frame < 3) continue;
            const int direction = bar_x < 160 ? 1 : -1;
            const auto& diagnostics = machine.diagnostics();
            const double radius_squared = guide.x_m * guide.x_m + guide.z_m * guide.z_m;
            const double angular_translation =
                (guide.z_m * command.vy - guide.x_m * command.vx) / radius_squared;
            check(diagnostics.shape_probe_active && diagnostics.shape_probe_direction == direction &&
                      std::abs(angular_translation - direction * diagnostics.shape_probe_angular_speed_radps) < 1e-6,
                  "左右遮挡决定圆周方向，首次恢复双灯条时仍保持同方向切向速度");
        }

        struct Sampling { double dt; int spacing; };
        for (auto [dt, spacing] : {Sampling{0.05, 2}, Sampling{0.10, 2}, Sampling{0.11, 2},
                                   Sampling{0.10, 3}}) {
            FlightVision vision(config, image.size());
            FlightStateMachine alternating(config.flight);
            const int direction = bar_x < 160 ? 1 : -1;
            for (int frame = 0; frame <= 12; ++frame) {
                const bool single = frame % spacing == 1;
                const auto now = time(4.0 + dt * frame);
                const auto result = vision.observe(single ? single_image : image, alternating, now);
                const auto command = alternating.update(fc, result.guide, now, result.armor_target);
                if (frame == 0) continue;
                check(result.guide.valid && (single ? result.armor_target.single_bar_valid
                                                   : result.armor_target.valid && !result.armor_target.partial),
                      "从首次单灯条开始，正式检测器交替检出单灯条和完整框口");
                check(!alternating.passageCommitted() && !alternating.diagnostics().armor.complete &&
                          (frame == 1 || alternating.state() == FlightState::ArmorAlign),
                      "交替检测不能代替连续正面与中心确认");
                if (!single) check(command.vz < 0.0f, "短暂出现完整框口时仍由框中心控制高度");
                if (frame < 1 + 2 * spacing && direction < 0) {
                    check(command.vx == 0.0f && command.vy == 0.0f && !alternating.diagnostics().shape_probe_active,
                          "方向待确认时，双灯条过渡帧也不能触发反向平移");
                    continue;
                }
                check(alternating.diagnostics().shape_probe_active &&
                          alternating.diagnostics().shape_probe_direction == direction &&
                          command.vy * direction > 0.0f && command.vyaw * direction < 0.0f,
                      "同侧单灯条累计三次后，单双灯条交替时横移和偏航持续回正");
            }
        }
    }

    config.flight.target_loss_hold_seconds = 0.50f;
    config.flight.armor.loss_timeout_seconds = 1.0f;
    for (bool align : {false, true}) {
        for (int x : {100, 220}) {
            cv::Mat full = cv::Mat::zeros(180, 320, CV_8UC3);
            cv::circle(full, {x, 140}, 14, guide_color, cv::FILLED);
            cv::Mat partial = full.clone();
            partial.colRange(0, x + 5).setTo(cv::Scalar::all(0));
            cv::rectangle(partial, {217, 60}, {223, 112}, bar_color, cv::FILLED);
            if (align) {
                for (int bar_x : {100, 220})
                    cv::rectangle(full, {bar_x - 3, 60}, {bar_x + 3, 112}, bar_color, cv::FILLED);
            }
            FlightStateMachine machine(config.flight);
            FlightVision vision(config, full.size());
            const auto observe = [&](const cv::Mat& image, double seconds) {
                const auto now = time(seconds);
                const auto frame = vision.observe(image, machine, now);
                return machine.update(fc, frame.guide, now, frame.armor_target);
            };
            observe(full, 1.0);
            observe(full, 1.05);
            check(machine.state() == (align ? FlightState::ArmorAlign : FlightState::Track),
                  "完整灯与双灯条检测驱动状态切换");
            const auto frame = vision.observe(partial, machine, time(1.10));
            check(!frame.light.found && !frame.guide.valid && frame.armor_target.single_bar_valid,
                  "引导灯形状无效时保留独立的单灯条观测");
            auto missing = machine;
            const auto expected = missing.update(fc, {}, time(1.10), frame.armor_target);
            const auto command = machine.update(fc, frame.guide, time(1.10), frame.armor_target);
            check(command.vyaw == expected.vyaw && command.vx == expected.vx &&
                      command.vy == expected.vy && command.vz == expected.vz &&
                      !machine.diagnostics().shape_probe_active && !machine.diagnostics().armor.complete,
                  "不合格的绿色轮廓与普通丢灯产生相同的控制指令");
            if (align)
                check(command.vx == 0.0f && command.vy == 0.0f && command.vz == 0.0f && command.vyaw == 0.0f,
                      "居中阶段同时丢失引导灯和框口时所有速度归零");
            observe(partial, 1.60);
            check(machine.state() == (align ? FlightState::ArmorAlign : FlightState::Search),
                  "无效轮廓不会延长跟踪时间");
            if (align) {
                observe(partial, 2.10);
                check(machine.state() == FlightState::Land, "单灯条不会延长双重丢失保护时间");
            }
        }
    }

    FlightStateMachine immediate_loss(config.flight);
    const VisionTarget guide{true, 0.10f, 0.0f, 1.0f, 0.80f};
    immediate_loss.update(fc, guide, time(3.0));
    const auto waiting = immediate_loss.update(fc, {}, time(3.10));
    check(immediate_loss.state() == FlightState::Track && waiting.vx == 0.0f && waiting.vy == 0.0f &&
              waiting.vz == 0.0f && waiting.vyaw == 0.0f, "刚进入跟踪即丢灯时等待新的有效位置");
    immediate_loss.update(fc, {}, time(3.55));
    check(immediate_loss.state() == FlightState::Search, "首次跟踪等待超时后恢复搜索");
}

void checkTargetHeading() {
    using namespace std::chrono_literals;
    const auto start = std::chrono::steady_clock::now();
    const auto radians = [](float deg) { return static_cast<float>(deg * CV_PI / 180.0); };
    StateMachineConfig config;
    config.distance_tolerance_m = 0.10f;
    config.max_lateral_speed_mps = 0.12f;
    config.max_track_yaw_radps = 0.50f;
    FcState fc;
    fc.heartbeat_valid = fc.optical_flow_distance_valid = fc.height_valid = true;
    fc.local_position_valid = fc.heading_valid = true;
    fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
    const VisionTarget near{true, 0, 0, config.target_distance_m + config.distance_tolerance_m, 1.0f};
    const VisionTarget far{true, 0, 0, near.z_m + 0.10f, 1.0f};
    ArmorTarget centered;
    centered.valid = true;
    struct Turn { float current, target, sign; };
    for (auto [current, target, sign] : {Turn{350, 303, 1}, Turn{270, 303, -1},
                                        Turn{1, 303, 1}, Turn{359, 1, -1}, Turn{1, 0, 1}}) {
        fc.heading_rad = radians(current);
        config.target_heading_rad = radians(target);
        FlightStateMachine machine(config);
        machine.update(fc, far, start);
        const auto approach = machine.update(fc, far, start + 50ms);
        check(approach.vx < 0 && approach.vyaw == 0 && approach.vy == 0,
              "未到指定距离时仍使用原有接近控制");
        const auto turn = machine.update(fc, near, start + 100ms);
        check(turn.vyaw * sign > 0 && turn.vy * sign < 0 && turn.vx == 0 &&
                  std::abs(turn.vy) <= config.max_lateral_speed_mps + 1e-6f &&
                  std::abs(turn.vyaw) <= config.max_track_yaw_radps &&
                  std::abs(turn.vy + turn.vyaw * near.z_m) < 1e-6f,
              "按最短方向跨越零度，横移受限时仍抵消偏航引起的水平位移");
        const auto drift = machine.update(fc, far, start + 150ms);
        check(drift.vyaw * sign > 0 && !machine.diagnostics().shape_probe_active,
              "短暂漂出测距范围后保留航向控制");
    }

    fc.heading_rad = radians(350);
    config.target_heading_rad = radians(303);
    FlightStateMachine machine(config);
    machine.update(fc, far, start);
    for (int i = 1; i <= 10; ++i) {
        const auto command = machine.update(fc, far, start + i * 50ms, centered);
        check(command.vyaw == 0 && machine.state() == FlightState::ArmorAlign,
              "提前看到完整框口时仍等待实际测距");
    }
    for (int i = 11; i <= 20; ++i) {
        const auto command = machine.update(fc, near, start + i * 50ms, centered);
        check(command.vyaw > 0 && command.vy < 0 && machine.state() == FlightState::ArmorAlign &&
                  !machine.diagnostics().armor.complete,
              "框口居中且轴比达标时航向未到位仍应继续转向");
    }
    // 正面和中心均稳定时，航向越过目标后应立即反向修正，超过一度须重新累计稳定时间。
    for (float side : {-1.0f, 1.0f}) {
        auto flight = machine;
        auto telemetry = fc;
        auto time = start + 1000ms;
        for (float error : {0.8f, 0.4f, -0.2f, -1.01f, -1.0f, -0.9f, -0.8f}) {
            time += 50ms;
            telemetry.heading_rad = radians(303.0f + side * error);
            const auto move = flight.update(telemetry, near, time, centered);
            check(flight.state() == FlightState::ArmorAlign && !flight.diagnostics().front_alignment_complete,
                  "航向偏差达到 1.01 度后必须重新连续稳定 0.15 秒");
            check(move.vyaw * side * error > 0 && move.vy * move.vyaw < 0,
                  "一度以内仍按最新航向修正，跨过目标时偏航与横移同步反向");
        }
        telemetry.heading_rad = radians(303.0f - side);
        flight.update(telemetry, near, time + 50ms, centered);
        check(flight.state() == FlightState::FlyForward,
              "正负一度均属于允许范围，其他条件满足后按原有稳定时间进入前飞");
    }
    const auto guide_only = machine.update(fc, near, start + 1050ms);
    const auto gate_only = machine.update(fc, {}, start + 1100ms, centered);
    check(guide_only.vyaw > 0 && guide_only.vy < 0 && gate_only.vyaw > 0 && gate_only.vy < 0 &&
              gate_only.vx == 0 && machine.state() == FlightState::ArmorAlign,
          "两种视觉参考切换当帧仍补偿横移，缺少测距禁止前飞");
    const auto lost = machine.update(fc, {}, start + 1150ms);
    check(lost.vx == 0 && lost.vy == 0 && lost.vz == 0 && lost.vyaw == 0,
          "两种视觉参考同时丢失时停止转向与平移");
    for (bool stale : {true, false}) {
        auto invalid = fc;
        invalid.heading_valid = !stale;
        if (!stale) invalid.heading_rad = std::numeric_limits<float>::quiet_NaN();
        auto flight = machine;
        const auto stop = flight.update(invalid, near, start + 1200ms, centered);
        check(flight.state() == FlightState::Failsafe && stop.vx == 0 && stop.vy == 0 &&
                  stop.vz == 0 && stop.vyaw == 0, "航向过期或无效时进入保护状态并停止运动");
    }
    fc.heading_rad = *config.target_heading_rad;
    auto offset = centered;
    offset.error_x_px = 15;
    offset.center_ray.x = 0.08f;
    offset.bearing_error_rad = std::atan(offset.center_ray.x);
    const auto correction = machine.update(fc, near, start + 1200ms, offset);
    check(correction.vy < 0 && correction.vyaw == 0,
          "到达目标航向后用横移修正框口水平偏差，机头保持当前方向");
    for (float side : {-1.0f, 1.0f}) {
        auto turning = machine;
        fc.heading_rad = radians(350);
        auto displaced = offset;
        displaced.error_x_px *= side;
        displaced.center_ray.x *= side;
        displaced.bearing_error_rad *= side;
        const auto move = turning.update(fc, near, start + 1250ms, displaced);
        const float x = near.z_m * displaced.center_ray.x;
        const float depth_rate = move.vx - move.vyaw * x;
        const float image_motion = move.vy + move.vyaw * near.z_m - displaced.center_ray.x * depth_rate;
        check(move.vyaw > 0 && image_motion * side < 0 && std::abs(depth_rate) < 1e-6f &&
                  std::abs(move.vy) <= config.max_lateral_speed_mps + 1e-6f,
              "转向与横移限速同时生效时，两侧的框口偏差都向中心收敛");
    }

    // 固定框在远处时，即使单灯条提示换侧或双灯条给出斜视评分，仍按测距接近。
    auto oblique = centered;
    oblique.front_geometry_valid = true;
    oblique.front_axis_ratio = 0.55f;
    oblique.front_axis_ratio_upper = 0.60f;
    auto distant = far;
    distant.ellipse_axis_ratio = 0.55f;
    FlightStateMachine approach(config);
    approach.update(fc, distant, start);
    for (int i = 1; i <= 6; ++i) {
        ArmorTarget single;
        single.single_bar_valid = true;
        single.single_bar_left_ray_x = (i <= 3 ? 0.20f : -0.24f);
        single.single_bar_right_ray_x = single.single_bar_left_ray_x + 0.04f;
        const auto move = approach.update(fc, distant, start + i * 50ms, single);
        check(!approach.diagnostics().shape_probe_active && move.vyaw == 0 && move.vy == 0,
              "远处低轴比与单灯条换侧均不启动绕行");
    }
    const auto early = approach.update(fc, distant, start + 350ms, offset);
    check(early.vy < 0 && early.vyaw == 0, "提前看到偏离中心的完整框时横移纠偏并保持航向");
    for (int i = 8; i <= 18; ++i) {
        oblique.orbit_hint = i % 2 ? 1 : -1;
        const auto move = approach.update(fc, distant, start + i * 50ms, oblique);
        check(move.vyaw == 0 && !approach.diagnostics().shape_probe_active &&
                  approach.state() == FlightState::ArmorAlign,
              "远处框口斜视提示不改变偏航，也不能提前开始穿框");
        if (i == 18) check(move.vx < 0, "框中心稳定后继续低速接近目标距离");
    }
    fc.heading_rad = *config.target_heading_rad;
    auto close = near;
    close.ellipse_axis_ratio = 0.55f;
    for (int i = 19; i <= 29 && approach.state() != FlightState::FlyForward; ++i)
        approach.update(fc, close, start + i * 50ms, oblique);
    check(approach.state() == FlightState::FlyForward,
          "航向、测距和中心稳定时低轴比及灯条斜视评分不阻止前飞");

    // 覆盖第 31 段录像中横向偏差约 0.39 米、深度 0.54 米的视线及其镜像。
    config.max_lateral_speed_mps = 0.30f;
    config.max_forward_speed_mps = config.front_observe_forward_speed_mps = 0.50f;
    for (float side : {-1.0f, 1.0f}) {
        // 在真实航向所在的 NED 方向上给定横移速度，核对径向补偿的方向和适用范围。
        const auto turnWithMotion = [&](float degrees, float right_speed, float depth, float response) {
            auto parameters = config;
            parameters.armor.response_seconds = response;
            FlightStateMachine control(parameters);
            auto telemetry = fc;
            telemetry.heading_rad += side * radians(degrees);
            telemetry.local_vx_mps = -std::sin(telemetry.heading_rad) * right_speed;
            telemetry.local_vy_mps = std::cos(telemetry.heading_rad) * right_speed;
            const VisionTarget guide{true, 0, 0, depth, 0.70f};
            control.update(telemetry, guide, start);
            return control.update(telemetry, guide, start + 50ms, centered);
        };
        const float speed = side * 0.20f;
        const auto moving = turnWithMotion(8.0f, speed, near.z_m, 0.20f);
        check(moving.vyaw * side > 2.0f * radians(8.0f) && moving.vyaw * side <= config.max_track_yaw_radps &&
                  std::abs(moving.vx + moving.vyaw * speed * 0.20f) < 1e-6f,
              "固定航向回正加快中等角度修正，并补偿旋转期间的向外漂移");
        check(turnWithMotion(8.0f, -speed, near.z_m, 0.20f).vx == 0.0f &&
                  turnWithMotion(8.0f, speed, near.z_m, 0.0f).vx == 0.0f &&
                  turnWithMotion(8.0f, speed, config.target_distance_m, 0.20f).vx == 0.0f,
              "横移反向、关闭预测或距离已到目标时不叠加向前补偿");
        const auto settled = turnWithMotion(0.5f, speed, near.z_m, 0.20f);
        check(settled.vx == 0.0f && std::abs(settled.vyaw - side * 2.0f * radians(0.5f)) < 1e-6f,
              "进入一度范围后按原增益微调航向并停止径向补偿");
        const VisionTarget edge_guide{true, side * 1.05f, 0.0f, 1.50f, 0.56f};
        for (bool activated : {false, true}) {
            FlightStateMachine control(config);
            auto telemetry = fc;
            telemetry.heading_rad += side * radians(40);
            control.update(telemetry, edge_guide, start);
            if (activated) control.update(telemetry, near, start + 50ms);
            const auto move = control.update(telemetry, edge_guide, start + 350ms);
            const float projected_motion = move.vy - move.vx * edge_guide.x_m / edge_guide.z_m;
            check(move.vyaw == 0.0f && std::abs(move.vy) <= config.max_lateral_speed_mps &&
                      projected_motion * side < 0.0f,
                  "远处接近和回正后漂远时，横移受限仍能使边缘引导灯向中心移动");
        }
        for (bool use_gate : {false, true}) {
            const auto turnAt = [&](float x, float error) {
                FlightStateMachine control(config);
                auto telemetry = fc;
                telemetry.heading_rad += error;
                const VisionTarget guide{true, x, 0, 0.54f, 0.56f};
                ArmorTarget gate;
                if (use_gate) {
                    gate.valid = true;
                    gate.center_ray.x = x / guide.z_m;
                    gate.bearing_error_rad = std::atan(gate.center_ray.x);
                    gate.error_x_px = 185.0f * gate.center_ray.x;
                }
                control.update(telemetry, guide, start);
                return control.update(telemetry, guide, start + 50ms, gate);
            };
            const float error = side * radians(40);
            const auto middle = turnAt(0.0f, error);
            const auto between = turnAt(side * 0.25f, error);
            const auto edge = turnAt(side * 0.39f, error);
            check(middle.vyaw * side > between.vyaw * side && between.vyaw * side > 0.0f &&
                      edge.vyaw == 0 && edge.vy * side < 0 &&
                      std::abs(edge.vy) <= config.max_lateral_speed_mps,
                  "转向会使引导灯或框口靠近边缘时逐渐减小偏航，边缘优先横移");
            const auto inward = turnAt(side * 0.39f, -error);
            check(inward.vyaw * side < 0 && inward.vy * side <= 0,
                  "转向能恢复目标位置时保留偏航，横移不能把目标推回边缘");
            const auto aligned = turnAt(0.0f, 0.0f);
            check(aligned.vy == 0 && aligned.vyaw == 0, "航向和中心均到位时停止横移和偏航");
        }
    }
}

void checkCenteringFeedback() {
    using namespace std::chrono_literals;
    const auto start = std::chrono::steady_clock::now();
    StateMachineConfig config;
    config.target_heading_rad = 0.0f;
    config.max_lateral_speed_mps = 0.30f;
    config.max_vertical_speed_mps = 0.25f;
    config.armor.response_seconds = 0.20f;
    const VisionTarget guide{true, 0.0f, 0.0f, config.target_distance_m};
    FcState fc;
    fc.heartbeat_valid = fc.optical_flow_distance_valid = fc.height_valid = true;
    fc.local_position_valid = fc.heading_valid = true;
    fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
    const auto measure = [&](float heading, float right, float forward = 0.0f) {
        auto state = fc;
        state.heading_rad = heading;
        state.local_vx_mps = forward * std::cos(heading) - right * std::sin(heading);
        state.local_vy_mps = forward * std::sin(heading) + right * std::cos(heading);
        return state;
    };
    for (float side : {-1.0f, 1.0f}) {
        auto light = guide;
        light.x_m = side * 0.05f;
        light.y_m = 0.03f;
        ArmorTarget gate{true, side * 20, 12, std::atan(side * 0.10f), std::atan(0.06f)};
        gate.center_ray = {side * 0.10f, 0.06f};
        FlightStateMachine tracking(config);
        tracking.update(fc, light, start);
        for (const auto& frame : {gate, ArmorTarget{}}) {
            auto at = [&](float degrees) {
                auto flight = tracking;
                return flight.update(measure(side * degrees * CV_PI / 180, side * 0.07f),
                                     light, start + 50ms, frame);
            };
            for (float boundary : {1.0f, 5.0f}) {
                const auto below = at(boundary - 0.01f);
                const auto above = at(boundary + 0.01f);
                check(std::abs(above.vy - below.vy) < 0.002f && std::abs(above.vz - below.vz) < 0.001f &&
                      std::abs(above.vyaw - below.vyaw) < 0.002f && std::abs(above.vx - below.vx) < 0.001f,
                      "固定航向跨过精细居中和完整回正边界时各轴速度连续变化");
            }
        }

        // 首帧没有图像速度，飞控测得的余速已足以越过框中心。
        ArmorTarget closing{true, side * 15, 0, std::atan(side * 0.08f)};
        closing.center_ray.x = side * 0.08f;
        const auto lateral = [&](float speed, float response) {
            auto parameters = config;
            parameters.target_distance_m = 0.40f;
            parameters.armor.response_seconds = response;
            const VisionTarget light{true, 0, 0, parameters.target_distance_m};
            FlightStateMachine flight(parameters);
            flight.update(fc, light, start);
            return flight.update(measure(0, side * speed), light, start + 50ms, closing).vy * side;
        };
        const float stationary = lateral(0.0f, 0.20f);
        const float slowing = lateral(0.10f, 0.20f);
        check(stationary < slowing && slowing < 0.0f && lateral(0.18f, 0.20f) > 0.0f,
              "框口偏离中心时根据横移余速提前减速，预计越过中心时立即制动");
        check(lateral(0.18f, 0.0f) == stationary, "响应时间为零时保留横向位置修正并关闭余速制动");

        const auto crossing = [&](float bearing) {
            auto flight = tracking;
            ArmorTarget frame{true, 185.0f * std::tan(bearing), 0, bearing};
            frame.center_ray.x = std::tan(bearing);
            return flight.update(measure(-side * 0.11f, side * 0.15f), guide, start + 50ms, frame).vy;
        };
        const float at_center = crossing(0.0f);
        check(std::abs(crossing(-1e-5f) - at_center) < 0.001f &&
                  std::abs(crossing(1e-5f) - at_center) < 0.001f,
              "航向尚在回正时框中心越过水平目标像素，横移制动保持连续");

        ArmorTarget near{true, side * 4, 0, std::atan(side * 0.02f)};
        near.center_ray.x = side * 0.02f;
        const auto approaching = tracking.update(measure(0, side * 0.12f), guide, start + 50ms, near);
        check(approaching.vy * side > 0 && tracking.state() == FlightState::ArmorAlign,
              "进入容差时有足够横向余速越过中心，提前反向制动");
        const auto still = tracking.update(fc, guide, start + 100ms, near);
        const auto radial = tracking.update(measure(0, 0.2f * near.center_ray.x, 0.2f),
                                             guide, start + 150ms, near);
        check(still.vy * side < 0 && std::abs(radial.vy - still.vy) < 1e-6f,
              "沿框口射线的前进分量不产生侧滑制动");

        // 机头跨过零度时，实测转速和当前请求的转速方向相反。
        FlightStateMachine turning(config);
        turning.update(fc, guide, start + 150ms);
        const auto angle = [](float a) { return a < 0.0f ? a + static_cast<float>(2 * CV_PI) : a; };
        const ArmorTarget centered{true};
        auto previous = measure(angle(side * 0.005f), 0);
        previous.heading_received_at = start + 190ms;
        turning.update(previous, guide, start + 200ms, centered);
        auto current = measure(angle(-side * 0.005f), side * 0.10f);
        current.heading_received_at = start + 240ms;
        const auto turn = turning.update(current, guide, start + 270ms, centered);
        check(turning.state() == FlightState::ArmorAlign && std::abs(turn.vy + turn.vyaw * guide.z_m) < 1e-5f,
              "跨零度时扣除本周期实际转向所需的横移，不重复制动");
        const auto repeated = turning.update(current, guide, start + 320ms, centered);
        check(repeated.vy == turn.vy && repeated.vyaw == turn.vyaw,
              "重复读取同一条航向消息时保持转向补偿");
        const auto expired = turning.update(current, guide, start + 450ms, centered);
        check((expired.vy - turn.vy) * side > 0, "过期转速不再抵消当前横移制动");
    }
}

void checkDistanceRecovery() {
    using namespace std::chrono_literals;
    const auto start = std::chrono::steady_clock::now();
    StateMachineConfig config;
    config.target_heading_rad = 0.0f;
    config.distance_tolerance_m = 0.10f;
    config.max_forward_speed_mps = 0.60f;
    config.front_observe_forward_speed_mps = 0.50f;
    config.max_lateral_speed_mps = 0.30f;
    config.armor.response_seconds = 0.20f;
    const VisionTarget near{true, 0, 0, config.target_distance_m};
    const VisionTarget far{true, 0, 0, 0.66f};
    const ArmorTarget centered{true};
    FcState fc;
    fc.heartbeat_valid = fc.optical_flow_distance_valid = fc.height_valid = true;
    fc.local_position_valid = fc.heading_valid = true;
    fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
    FlightStateMachine tracking(config);
    tracking.update(fc, far, start);
    auto drifting = fc;
    drifting.local_vy_mps = 0.06f;
    drifting.local_vz_mps = 0.05f;
    auto early = tracking;
    drifting.heading_rad = 0.15f;
    const auto approach = early.update(drifting, far, start + 50ms, centered);
    check(early.state() == FlightState::ArmorAlign && approach.vx < 0 && approach.vyaw == 0,
          "较远处首次看见完整框口时允许低速接近，仍等待测距到位再定向");
    drifting.heading_rad = 0.0f;
    tracking.update(fc, near, start + 50ms);
    const auto sample = [&](const FcState& state, const VisionTarget& guide, const ArmorTarget& gate) {
        auto flight = tracking;
        const auto command = flight.update(state, guide, start + 100ms, gate);
        check(flight.state() == FlightState::ArmorAlign, "低速接近不能代替穿框确认");
        return command;
    };
    const auto offset = [](float pixels) {
        ArmorTarget gate{true, pixels};
        gate.center_ray.x = pixels / 200.0f;
        gate.bearing_error_rad = std::atan(gate.center_ray.x);
        return gate;
    };
    const auto straight = sample(fc, far, centered);
    check(std::abs(straight.vx + 0.40f) < 1e-5f &&
          sample(fc, {true, 0, 0, 0.75f}, centered).vx == -config.front_observe_forward_speed_mps,
          "按剩余距离和响应时间恢复距离，接近速度受观察上限约束");
    auto moving = fc;
    moving.local_vx_mps = 0.4f;
    check(std::abs(sample(moving, far, centered).vx + 0.2f) < 1e-5f,
          "恢复距离时为现有前向速度预留制动行程");
    moving.local_vx_mps = 0.9f;
    check(sample(moving, far, centered).vx == 0, "当前前向余速足以到达目标时暂停接近");
    for (float side : {-1.0f, 1.0f}) {
        const float edge_depth = config.target_distance_m + side * config.distance_tolerance_m;
        const auto recovery = [&](float outside, float closing_speed) {
            auto state = fc;
            state.local_vx_mps = side * closing_speed;
            const VisionTarget light{true, 0, 0, edge_depth + side * outside};
            return -side * sample(state, light, centered).vx;
        };
        const float slow = recovery(0.01f, 0.0f);
        const float almost = recovery(0.001f, 0.0f);
        check(recovery(0.0f, 0.0f) == 0.0f && almost > 0.0f && almost < 0.5f * slow &&
                  slow < 0.5f * recovery(0.05f, 0.0f),
              "距离从过近和过远两侧接近容差边界时连续减速，边界外仍能恢复距离");
        check(recovery(0.01f, 0.10f) < slow && recovery(0.01f, 0.60f) == 0.0f &&
                  recovery(0.01f, -0.30f) == slow,
              "仅扣除朝向距离范围的余速，余速足够时停止同向驱动");
        const auto mid = sample(fc, far, offset(side * 15));
        const auto edge = sample(fc, far, offset(side * 20));
        check(std::abs(mid.vx - 0.5f * straight.vx) < 1e-5f && edge.vx == 0 &&
              mid.vy * side < 0 && edge.vy * side < 0,
              "中心偏差从三倍增至四倍容差时接近速度从一半减至零，横移继续居中");
        auto escaping = tracking;
        escaping.update(fc, far, start + 100ms, centered);
        const auto pause = escaping.update(fc, far, start + 150ms, offset(side * 5));
        check(pause.vx == 0 && pause.vy * side < 0,
              "中心虽在容差内但预测偏差过大时暂停接近并继续横移");
        auto closing = tracking;
        closing.update(fc, far, start + 100ms, offset(side * 19));
        const auto braking = closing.update(fc, far, start + 150ms, offset(side * 15));
        check(braking.vx == mid.vx && std::abs(braking.vy) < std::abs(mid.vy),
              "当前偏差相同但预测即将越过中心时提前降低横移增益");
        auto turning = fc;
        turning.heading_rad = side * static_cast<float>(2 * CV_PI / 180);
        const auto small = sample(turning, far, centered);
        turning.heading_rad *= 3;
        const auto large = sample(turning, far, centered);
        check(small.vx > straight.vx && small.vx < 0 && large.vx == 0 && large.vyaw * side > 0,
              "小角度回正时同步恢复距离，大角度回正时暂停径向接近");
    }
    auto partial = centered;
    partial.partial = true;
    auto invalid = fc;
    invalid.local_position_valid = false;
    auto sliding = fc;
    sliding.local_vy_mps = 0.45f;
    check(sample(fc, far, partial).vx == 0 && sample(fc, {}, centered).vx == 0 &&
          sample(invalid, far, centered).vx == 0 && sample(sliding, far, centered).vx == 0,
          "残缺框口、缺少测距、速度无效或侧滑过大时暂停接近");
    for (int i = 0; i < 4; ++i) {
        const auto move = tracking.update(drifting, far, start + 100ms + i * 50ms, offset(3 - i));
        check(move.vx < 0 && !tracking.diagnostics().armor.motion_settled &&
              tracking.state() == FlightState::ArmorAlign, "中心仍在移动时同步修正距离");
    }
    auto sliding_near = drifting;
    sliding_near.local_vy_mps = 0.07f;
    for (int i = 0; i < 8; ++i) {
        const auto hold = tracking.update(sliding_near, near, start + 300ms + i * 50ms, centered);
        check(hold.vx == 0 && tracking.state() == FlightState::ArmorAlign,
              "距离达标后即使中心已稳定，机体余速过大仍禁止穿框");
    }
    check(tracking.diagnostics().armor.confirmation_count >= 3, "机体制动期间继续进行视觉确认");
    tracking.update(drifting, near, start + 700ms, centered);
    check(tracking.state() == FlightState::FlyForward, "两轴余速降到一个容差以内后当帧进入前飞");

    config.armor.response_seconds = 0.0f;
    for (float limit : {0.0f, 0.60f}) {
        config.max_forward_speed_mps = limit;
        FlightStateMachine flight(config);
        flight.update(fc, far, start);
        const auto move = flight.update(fc, far, start + 50ms, centered);
        const float speed = StateMachineConfig::kTrackPositionGain * (far.z_m - config.target_distance_m);
        check(std::abs(move.vx + std::min(limit, speed)) < 1e-6f,
              "关闭预测时使用距离比例反馈，接近速度上限为零时禁止接近");
    }
}

void checkShortGateLoss() {
    using namespace std::chrono_literals;
    const auto start = std::chrono::steady_clock::now();
    StateMachineConfig config;
    config.target_heading_rad = 0.0f;
    config.guide_ray_y = 0.25f;
    const VisionTarget guide{true, 0, config.target_distance_m * config.guide_ray_y, config.target_distance_m};
    FcState fc;
    fc.heartbeat_valid = fc.height_valid = fc.optical_flow_distance_valid = true;
    fc.local_position_valid = fc.heading_valid = true;
    fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
    ArmorTarget gate{true, 12, -12, std::atan(0.06f), std::atan(-0.06f)};
    gate.center_ray = {0.06f, -0.06f};
    FlightStateMachine machine(config);
    machine.update(fc, guide, start);
    machine.update(fc, guide, start + 50ms, gate);
    auto lost = machine;
    const auto first = lost.update(fc, guide, start + 100ms);
    const auto fading = lost.update(fc, guide, start + 150ms);
    check(first.vy < fading.vy && fading.vy < 0 && first.vz < fading.vz && fading.vz < 0 &&
          first.vx == 0 && !lost.diagnostics().armor.target_valid &&
          lost.diagnostics().armor.confirmation_count == 0 && lost.state() == FlightState::ArmorAlign,
          "漏检期间依据框灯相对位置平滑调整，不累计真实观测");
    const auto expired = lost.update(fc, guide, start + 250ms);
    check(expired.vy == 0 && expired.vz == 0, "漏检不会刷新相对位置有效期");
    auto disabled = config;
    disabled.target_loss_hold_seconds = 0.0f;
    FlightStateMachine no_hold(disabled);
    no_hold.update(fc, guide, start);
    no_hold.update(fc, guide, start + 50ms, gate);
    const auto direct = no_hold.update(fc, guide, start + 100ms);
    check(direct.vy == 0 && direct.vz == 0, "关闭短时保持时立即按当前引导灯控制");
    auto moved = guide;
    moved.x_m -= 0.05f;
    moved.y_m += 0.05f;
    auto moving = machine;
    const auto updated = moving.update(fc, moved, start + 100ms);
    check(updated.vy > 0 && updated.vz > 0, "引导灯位置改变时按当前观测重新估算框中心");
    auto far = guide;
    far.z_m += 2.0f * config.distance_tolerance_m;
    for (auto missing : {VisionTarget{}, far}) {
        auto flight = machine;
        flight.update(fc, missing, start + 100ms);
        const auto recovered = flight.update(fc, guide, start + 150ms);
        check(recovered.vy == 0 && recovered.vz == 0, "引导灯丢失或距离突变后不再使用原框灯位置");
    }
    const ArmorTarget centered{true};
    for (int i = 2; i <= 9; ++i) {
        machine.update(fc, guide, start + i * 50ms, i % 2 == 0 ? ArmorTarget{} : centered);
        check(machine.state() == FlightState::ArmorAlign && !machine.diagnostics().armor.complete &&
              machine.diagnostics().armor.confirmation_count == 0, "交替漏检无法通过前飞确认");
    }
    for (int i = 10; i <= 12; ++i) {
        machine.update(fc, guide, start + i * 50ms, centered);
        check(machine.state() == (i < 12 ? FlightState::ArmorAlign : FlightState::FlyForward),
              "第九帧开始恢复完整观测，连续满足正面条件 0.15 秒后当帧进入前飞");
    }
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
    immediate.update(0.7f, time(1.20), true);
    immediate.update(0.7f, time(1.25), true);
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
    const auto direction = priority.diagnostics().shape_probe_direction;
    command = priority.update(fc, guide, time(0.10), left_above);
    ArmorAiming expected_center(config.armorAimConfig());
    expected_center.reset(time(0.10));
    const auto center_command = expected_center.trackCenter(left_above, time(0.10));
    check(priority.state() == FlightState::ArmorAlign && command.vx < 0.0f &&
              priority.diagnostics().shape_probe_active && priority.diagnostics().shape_probe_direction == direction &&
              command.vy > 0.0f && command.vyaw < 0.0f && command.vz < 0.0f &&
              std::abs(command.vz - center_command.vz) < 1e-6 && !priority.passageCommitted(),
          "引导灯圆周期间出现完整框口，当帧延续绕行方向与距离修正并采用框中心高度");
    command = priority.update(fc, guide, time(0.15), centered);
    check(priority.diagnostics().shape_probe_active && priority.state() == FlightState::ArmorAlign &&
              command.vy > 0.0f && command.vyaw < 0.0f && !priority.passageCommitted(),
          "斜视时框中心短暂进入容差范围也继续圆周修正");

    FlightStateMachine braking(config);
    braking.update(fc, guide, time(1.0));
    braking.update(fc, guide, time(1.05), centered);
    auto moving = centered;
    moving.error_x_px = config.armor.center_tolerance_px * 0.5f;
    moving.bearing_error_rad = std::atan(moving.error_x_px / 185.0f);
    command = braking.update(fc, guide, time(1.10), moving);
    const double observed_velocity = moving.bearing_error_rad / 0.05;
    const double expected_centering = -0.80 * config.armor.response_seconds * observed_velocity;
    check(braking.state() == FlightState::ArmorAlign && !braking.diagnostics().shape_probe_active &&
              command.vx == 0.0f && command.vy == 0.0f &&
              std::abs(command.vyaw - expected_centering) < 1e-6,
          "居中阶段保留框口速度制动，圆周前馈不参与 yaw 输出");

    fc.local_position_valid = fc.heading_valid = true;
    FlightStateMachine oblique(config);
    oblique.update(fc, guide, time(2.0));
    bool corrected = false;
    for (int frame = 1; frame <= 12; ++frame) {
        command = oblique.update(fc, guide, time(2.0 + frame * 0.05), centered);
        check(oblique.state() == FlightState::ArmorAlign && !oblique.passageCommitted() &&
                  std::abs(command.vx) <= config.front_observe_forward_speed_mps,
              "引导灯轴比持续偏低时框口居中也只能执行限速修正");
        if (oblique.diagnostics().shape_probe_active && command.vy * command.vyaw < 0.0f)
            corrected = true;
    }
    check(corrected, "双灯条稳定居中但仍明显斜视时通过引导灯继续圆周修正");
    auto front = guide;
    front.ellipse_axis_ratio = 0.92f;
    for (int frame = 1; frame <= 8; ++frame) {
        command = oblique.update(fc, front, time(2.60 + frame * 0.05), centered);
        check(oblique.state() == FlightState::ArmorAlign && oblique.diagnostics().shape_probe_active &&
                  command.vy * command.vyaw < 0.0f,
              "刚超过粗略正面门槛且双灯条可见时继续回正");
    }
    front.ellipse_axis_ratio = 1.0f;
    oblique.update(fc, front, time(3.05), centered);
    auto marginal = front;
    marginal.ellipse_axis_ratio = 0.92f;
    for (int frame = 1; frame <= 4; ++frame) {
        oblique.update(fc, marginal, time(3.05 + frame * 0.05), centered);
        check(oblique.diagnostics().shape_probe_active, "单帧高评分不能提前放宽正面要求");
    }
    oblique.update(fc, front, time(3.30), centered);
    oblique.update(fc, front, time(3.35), centered);
    command = oblique.update(fc, front, time(3.40));
    check(oblique.diagnostics().shape_probe_active && command.vy * command.vyaw < 0.0f,
          "正面确认期间双灯条短暂失配仍保持绕行");
    for (int frame = 1; frame <= 20; ++frame) {
        command = oblique.update(fc, front, time(3.40 + frame * 0.05), centered);
        check(oblique.state() == FlightState::ArmorAlign && !oblique.passageCommitted(),
              "恢复正面观测后距离仍然过远时禁止进入穿越");
        if (frame <= 3)
            check(oblique.diagnostics().shape_probe_active, "双灯条正面观测未持续足够时间时保持圆周");
    }
    check(!oblique.diagnostics().shape_probe_active && command.vx < 0.0f && command.vy == 0.0f,
          "正面稳定且距离过远时停止圆周，继续接近框口");
    front.z_m = config.target_distance_m;
    for (int frame = 1; frame <= 20 && oblique.state() == FlightState::ArmorAlign; ++frame)
        command = oblique.update(fc, front, time(4.40 + frame * 0.05), centered);
    check(oblique.state() == FlightState::FlyForward && !oblique.diagnostics().shape_probe_active &&
              command.vy == 0.0f,
          "引导灯恢复正面观测且框口保持居中后停止圆周并进入前飞");
}

void checkApproachPhasesAndObservationSwitches() {
    StateMachineConfig config;
    config.target_distance_m = 0.4f;
    config.distance_tolerance_m = 0.1f;
    config.max_forward_speed_mps = 0.60f;
    config.front_observe_forward_speed_mps = 0.50f;
    config.max_lateral_speed_mps = 0.30f;
    config.max_track_yaw_radps = 0.50f;
    config.preferred_ellipse_axis_ratio = 0.87f;
    config.front_observe_far_ellipse_ratio = 0.50f;
    config.front_observe_distance_m = 1.8f;
    config.shape_probe_angular_speed_radps = 0.04f;
    config.guide_ray_y = 0.25f;
    const auto start = std::chrono::steady_clock::now();
    const auto time = [&](double seconds) {
        return start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(seconds));
    };
    FcState fc;
    fc.heartbeat_valid = fc.optical_flow_distance_valid = fc.height_valid = true;
    fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
    const auto guideAt = [&](float distance, float ratio) {
        return VisionTarget{true, 0.0f, config.guide_ray_y * distance, distance, ratio};
    };
    ArmorTarget right;
    right.single_bar_valid = true;
    right.single_bar_left_ray_x = 0.20f;
    right.single_bar_right_ray_x = 0.24f;
    const ArmorTarget full{true, -25.0f, -20.0f, -0.12f, -0.10f, 0.02f};
    const auto far = guideAt(1.2f, 0.60f);
    FlightStateMachine approaching(config);
    approaching.update(fc, far, time(0.0));
    auto command = approaching.update(fc, far, time(0.05));
    check(approaching.state() == FlightState::Track && command.vx < 0.0f &&
              approaching.diagnostics().shape_probe_active,
          "远处仅见引导灯时同时前进与轴比圆周修正");
    const float depth_speed = command.vx - command.vyaw * far.x_m;
    check(std::abs(command.vz + config.guide_ray_y * depth_speed) < 1e-6f,
          "远处接近时补偿深度变化，使引导灯保持画面中心下移目标射线");

    const auto moderate = guideAt(1.2f, 0.75f);
    for (int count : {1, 2}) {
        FlightStateMachine intermittent(config);
        intermittent.update(fc, moderate, time(0.0));
        for (int frame = 1; frame <= count; ++frame) {
            command = intermittent.update(fc, moderate, time(frame * 0.05), right);
            check(intermittent.state() == FlightState::Track && command.vx == 0.0f,
                  "远处出现单灯条时立即停止径向接近");
        }
        command = intermittent.update(fc, moderate, time((count + 1) * 0.05));
        check(command.vx < 0.0f, "远处单灯条连续不足三帧后消失时恢复接近");
        command = intermittent.update(fc, moderate, time(30.0));
        check(intermittent.state() == FlightState::Track && command.vx < 0.0f,
              "短暂单灯条观测后仍可持续接近");
    }
    FlightStateMachine seen_bar(config);
    seen_bar.update(fc, moderate, time(1.0));
    for (int frame = 1; frame <= 3; ++frame)
        command = seen_bar.update(fc, moderate, time(1.0 + frame * 0.05), right);
    check(seen_bar.state() == FlightState::Track && seen_bar.diagnostics().shape_probe_active &&
              seen_bar.diagnostics().shape_probe_direction == -1 && command.vx < 0.0f &&
              std::abs(command.vx) <= config.front_observe_forward_speed_mps &&
              std::abs(seen_bar.diagnostics().required_shape_ratio - config.preferred_ellipse_axis_ratio) < 1e-6f,
          "确认单灯条后使用最终轴比要求，按遮挡关系绕行并修正偏远的距离");
    command = seen_bar.update(fc, moderate, time(1.20));
    check(command.vx < 0.0f && seen_bar.diagnostics().shape_probe_direction == -1 &&
              seen_bar.diagnostics().shape_probe_active,
          "单灯条短暂消失时引导灯继续控制距离并保持已确认的圆周方向");

    for (int cycle = 0; cycle < 5; ++cycle) {
        const double at = 1.25 + cycle * 0.10;
        command = seen_bar.update(fc, moderate, time(at), full);
        check(seen_bar.state() == FlightState::ArmorAlign && command.vx < 0.0f &&
                  command.vy < 0.0f && command.vz < 0.0f && command.vyaw > 0.0f &&
                  seen_bar.diagnostics().shape_probe_active && seen_bar.diagnostics().shape_probe_direction == -1,
              "双灯条重获时保持圆周和引导灯距离控制，垂直速度由框中心控制");
        command = seen_bar.update(fc, moderate, time(at + 0.05), right);
        check(seen_bar.state() == FlightState::ArmorAlign && command.vx < 0.0f &&
                  command.vy < 0.0f && command.vyaw > 0.0f && !seen_bar.passageCommitted() &&
                  seen_bar.diagnostics().shape_probe_active &&
                  seen_bar.diagnostics().shape_probe_direction == -1,
              "单双灯条反复交替时保持同向圆周及测距控制，不进入穿越");
    }
    command = seen_bar.update(fc, moderate, time(1.75), right);
    check(seen_bar.diagnostics().shape_probe_active && command.vx < 0.0f &&
              command.vy < 0.0f && command.vyaw > 0.0f,
          "交替观测结束后连续两帧只剩右灯条时按原方向继续圆周");

    FlightStateMachine distance_stop(config);
    distance_stop.update(fc, far, time(3.0));
    command = distance_stop.update(fc, guideAt(config.target_distance_m + config.distance_tolerance_m, 1.0f),
                                    time(3.05));
    check(command.vx >= 0.0f, "距离达到接近容差边界后停止向前接近");
    for (int frame = 1; frame <= 10; ++frame)
        command = distance_stop.update(fc, guideAt(1.2f, 1.0f), time(3.05 + frame * 0.05));
    check(command.vx < 0.0f && std::abs(command.vx) <= config.front_observe_forward_speed_mps &&
              !distance_stop.diagnostics().shape_probe_active,
          "近处测距再次偏远时恢复限速接近，正面观测保持稳定");
    command = distance_stop.update(fc, {}, time(3.60));
    check(distance_stop.state() == FlightState::Track && command.vx == 0.0f,
          "近处修正期间丢失引导灯时不再使用历史距离继续接近");

    for (bool by_distance : {true, false}) {
        auto limited = config;
        FlightStateMachine waiting(limited);
        waiting.update(fc, far, time(0.0));
        const auto guide = by_distance ? guideAt(limited.target_distance_m, 1.0f) : moderate;
        const int confirmed_frame = by_distance ? 1 : 3;
        for (int frame = 1; frame < confirmed_frame + 10; ++frame) {
            command = waiting.update(fc, guide, time(frame * 0.05), by_distance ? ArmorTarget{} : right);
            const bool hold = by_distance || frame < confirmed_frame;
            check(waiting.state() == FlightState::Track && (hold ? command.vx == 0.0f : command.vx < 0.0f),
                  "距离合适或单灯条尚未确认时保持径向停止，确认后根据距离接近");
        }
        command = waiting.update(fc, guide, time(confirmed_frame * 0.05 + 30.0),
                                 by_distance ? ArmorTarget{} : right);
        check(waiting.state() == FlightState::Track && !waiting.diagnostics().armor.timed_out &&
                  (by_distance ? command.vx == 0.0f : command.vx < 0.0f) &&
                  (by_distance || waiting.diagnostics().shape_probe_active),
              "长时间等待完整框口时依据当前测距调整径向速度并继续识别");
    }

    for (float depth : {0.20f, config.target_distance_m - config.distance_tolerance_m,
                        config.target_distance_m, config.target_distance_m + config.distance_tolerance_m, 1.2f}) {
        FlightStateMachine off_axis(config);
        const VisionTarget oblique{true, depth / 6.0f, config.guide_ray_y * depth, depth, 0.60f};
        off_axis.update(fc, oblique, time(4.0));
        for (int frame = 1; frame <= 3; ++frame)
            command = off_axis.update(fc, oblique, time(4.0 + frame * 0.05), right);
        const auto& diagnostics = off_axis.diagnostics();
        const double radius_squared = oblique.x_m * oblique.x_m + oblique.z_m * oblique.z_m;
        const double translation =
            (oblique.z_m * command.vy - oblique.x_m * command.vx) / radius_squared;
        const double radial = oblique.z_m * command.vx + oblique.x_m * command.vy;
        check(diagnostics.shape_probe_active && diagnostics.shape_probe_direction == -1 &&
                  std::abs(translation + diagnostics.shape_probe_angular_speed_radps) < 1e-6 &&
                  std::abs(command.vx) <= config.front_observe_forward_speed_mps &&
                  std::abs(command.vy) <= config.max_lateral_speed_mps,
              "离轴圆周保持切向速度与角速度的对应关系并遵守各轴上限");
        if (depth > config.target_distance_m + config.distance_tolerance_m)
            check(radial < 0.0, "离轴圆周距离偏远时径向接近");
        else if (depth < config.target_distance_m - config.distance_tolerance_m)
            check(radial > 0.0, "离轴圆周距离偏近时径向后退");
        else
            check(std::abs(radial) < 1e-6, "离轴圆周达到距离容差时仅保留切向速度");
    }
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
    check(machine.state() == FlightState::ArmorAlign && command.vx == 0.0f && command.vy == 0.0f &&
              !machine.diagnostics().shape_probe_active,
          "引导灯长时间缺失但完整框口可见时直接进入居中并停止平移");
    const VisionTarget recovered{true, 0.0f, 0.0f, config.target_distance_m, 1.0f};
    command = machine.update(fc, recovered, time(expired + 0.05));
    check(command.vx == 0.0f && command.vy == 0.0f && !machine.diagnostics().shape_probe_active,
          "第一次丢失完整框口时不恢复历史横向反馈");
    command = machine.update(fc, recovered, time(expired + 0.10));
    check(machine.state() == FlightState::ArmorAlign && command.vx == 0.0f && command.vy == 0.0f &&
              !machine.diagnostics().shape_probe_active && !machine.passageCommitted(),
          "完整框口丢失后使用当前引导灯恢复位置控制，保留近处停止前进阶段");
}

void checkAlignApproach() {
    StateMachineConfig config;
    config.armor.center_tolerance_px = 10.0f;
    config.front_observe_forward_speed_mps = 0.12f;
    config.max_forward_speed_mps = 0.60f;
    config.advance_speed_mps = 0.30f;
    const auto start = std::chrono::steady_clock::now();
    const auto time = [&](double seconds) {
        return start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(seconds));
    };
    FcState fc;
    fc.heartbeat_valid = fc.optical_flow_distance_valid = fc.height_valid = true;
    fc.local_position_valid = fc.heading_valid = true;
    fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
    fc.local_z_m = -config.flight_height_m;
    const VisionTarget far{true, 0.0f, 0.0f, 1.2f, 1.0f};
    ArmorTarget armor{true, 15.0f, 0.0f, 0.08f, 0.0f, 0.02f};
    armor.front_geometry_valid = true;
    armor.front_axis_ratio = 0.99f;
    armor.front_axis_ratio_upper = 1.0f;
    armor.center_ray = {0.08f, 0.0f};
    for (float advance : {0.0f, 0.001f, 4.0f}) {
        auto independent = config;
        independent.advance_speed_mps = advance;
        FlightStateMachine tracking(independent);
        tracking.update(fc, far, time(0.0));
        const auto guide_command = tracking.update(fc, far, time(0.05));
        check(std::abs(guide_command.vx + config.front_observe_forward_speed_mps) < 1e-6f,
              "穿框速度的零值、小值和大值都不改变引导灯接近速度");
        FlightStateMachine aligning(independent);
        aligning.update(fc, far, time(0.0));
        FcCommand approach;
        for (int sample = 1; sample <= 3; ++sample)
            approach = aligning.update(fc, far, time(sample * 0.05), armor);
        check(aligning.state() == FlightState::ArmorAlign &&
              std::abs(approach.vx + config.front_observe_forward_speed_mps) < 1e-6f,
              "居中阶段的低速接近独立于穿框速度");
    }
    FlightStateMachine machine(config);
    machine.update(fc, far, time(0.0));
    auto command = machine.update(fc, far, time(0.05), armor);
    check(command.vx == 0.0f && command.vy < 0.0f, "单次中心观测立即横移修正且不启动接近");
    machine.update(fc, far, time(0.10), armor);
    command = machine.update(fc, far, time(0.15), armor);
    check(machine.state() == FlightState::ArmorAlign && !machine.diagnostics().armor.complete &&
          std::abs(command.vx + config.front_observe_forward_speed_mps) < 1e-6f && command.vyaw < 0.0f &&
          command.vy < 0.0f && std::abs(command.vy) <= config.max_lateral_speed_mps,
          "大致正对且中心运动趋稳时按观察速度上限接近，同时修正 yaw 和射线偏移");

    auto near = far;
    near.z_m = config.target_distance_m + config.distance_tolerance_m;
    command = machine.update(fc, near, time(0.20), armor);
    check(command.vx == 0.0f && command.vy < 0.0f, "引导灯已到近处时暂停前进并继续横移");
    fc.local_vy_mps = 0.5f;
    command = machine.update(fc, far, time(0.25), armor);
    check(command.vx == 0.0f && command.vy > 0.0f, "机体向右余速过大时暂停接近并向左制动");
    fc.local_vy_mps = 0.0f;
    command = machine.update(fc, {}, time(0.30), armor);
    check(command.vx == 0.0f && command.vy < 0.0f, "缺少可靠距离时暂停接近并继续横移");
    armor.partial = true;
    command = machine.update(fc, far, time(0.35), armor);
    check(command.vx == 0.0f && command.vy < 0.0f && command.vyaw < 0.0f && !machine.diagnostics().armor.complete,
          "残缺端点观测仅继续中心修正，不启动居中接近");
    armor.partial = false;
    armor.error_x_px = 21.0f;
    command = machine.update(fc, far, time(0.40), armor);
    check(command.vx == 0.0f, "中心偏差超过两倍容差时停止居中接近");
    armor.error_x_px = 15.0f;
    armor.front_axis_ratio = 0.40f;
    armor.front_axis_ratio_upper = 0.60f;
    auto oblique = far;
    oblique.ellipse_axis_ratio = 0.60f;
    FlightStateMachine direction_check(config);
    direction_check.update(fc, oblique, time(1.0));
    for (int frame = 1; frame <= 4; ++frame)
        command = direction_check.update(fc, oblique, time(1.0 + frame * 0.05), armor);
    check(direction_check.state() == FlightState::ArmorAlign && command.vx == 0.0f,
          "中心接近目标区域但方向明显斜视时禁止低速接近");
    armor.front_axis_ratio = 0.99f;
    armor.front_axis_ratio_upper = 1.0f;
    fc.heading_valid = false;
    command = machine.update(fc, far, time(0.45), armor);
    check(command.vx == 0.0f && command.vy == 0.0f, "航向无效时禁止居中阶段叠加水平平移");
    fc.heading_valid = true;
    fc.local_vy_mps = std::numeric_limits<float>::quiet_NaN();
    command = machine.update(fc, far, time(0.50), armor);
    check(command.vx == 0.0f && command.vy == 0.0f && command.vyaw < 0.0f,
          "无效横向速度不参与平移，仍根据框中心调整偏航");
    fc.local_vy_mps = 0.0f;
    ArmorTarget centered{true, 0.0f, 0.0f, 0.0f, 0.0f, 0.02f};
    centered.front_geometry_valid = true;
    centered.front_axis_ratio = 0.99f;
    centered.front_axis_ratio_upper = 1.0f;
    for (float distance : {0.2f, far.z_m}) {
        auto guide = far;
        guide.z_m = distance;
        FlightStateMachine adjusting(config);
        adjusting.update(fc, guide, time(1.0));
        for (int frame = 1; frame <= 12; ++frame) {
            command = adjusting.update(fc, guide, time(1.0 + frame * 0.05), centered);
            check(adjusting.state() == FlightState::ArmorAlign && !adjusting.passageCommitted(),
                  "完整框口已稳定居中但测距超出上下界时禁止开始穿越");
        }
        check(command.vx * (distance - config.target_distance_m) < 0.0f &&
                  std::abs(command.vx) <= config.front_observe_forward_speed_mps,
              "双灯条中心稳定后距离偏远时接近、偏近时后退");
        command = adjusting.update(fc, {}, time(1.65), centered);
        check(adjusting.state() == FlightState::ArmorAlign && command.vx == 0.0f,
              "缺少本帧测距时停止调整距离并保持框口居中");
        guide.z_m = config.target_distance_m;
        for (int frame = 1; frame <= 12 && adjusting.state() == FlightState::ArmorAlign; ++frame)
            command = adjusting.update(fc, guide, time(1.65 + frame * 0.05), centered);
        check(adjusting.state() == FlightState::FlyForward && command.vx == -config.advance_speed_mps,
              "恢复有效测距且距离合适时启用独立穿框速度");
    }
    FlightStateMachine missing(config);
    missing.update(fc, near, time(2.0));
    for (int frame = 1; frame <= 12; ++frame) {
        command = missing.update(fc, frame <= 3 ? near : VisionTarget{}, time(2.0 + frame * 0.05), centered);
        check(missing.state() == FlightState::ArmorAlign && command.vx == 0.0f,
              "曾经满足距离条件后丢失引导灯，清晰正面的框口也不能单独启动穿越");
    }
    for (bool disable_tracking : {true, false}) {
        auto stopped = config;
        if (disable_tracking) stopped.max_forward_speed_mps = 0.0f;
        else stopped.front_observe_forward_speed_mps = 0.0f;
        FlightStateMachine waiting(stopped);
        waiting.update(fc, far, time(3.0));
        for (int frame = 1; frame <= 12; ++frame) {
            command = waiting.update(fc, far, time(3.0 + frame * 0.05), centered);
            check(waiting.state() == FlightState::ArmorAlign && command.vx == 0.0f,
                  "接近速度上限为零时不能通过启动穿越绕过距离条件");
        }
    }
    for (float advance : {0.0f, 0.01f}) {
        auto transition = config;
        transition.max_forward_speed_mps = transition.front_observe_forward_speed_mps = 0.50f;
        transition.advance_speed_mps = advance;
        transition.max_lateral_speed_mps = transition.max_vertical_speed_mps = 0.0f;
        transition.distance_tolerance_m = 0.001f;
        FlightStateMachine decelerating(transition);
        FcState moving = fc;
        moving.heading_valid = true;
        moving.local_x_m = 0.0f;
        moving.local_vx_mps = 0.20f;
        constexpr int arrival_frame = 5;
        const float initial_depth = transition.target_distance_m + arrival_frame * 0.05f * moving.local_vx_mps;
        auto moving_frame = centered;
        auto guide = far;
        guide.z_m = initial_depth;
        decelerating.update(moving, guide, time(2.0));
        const float alpha = 1.0f - std::exp(-0.05f / 0.15f);
        for (int sample = 1; sample <= 12; ++sample) {
            if (sample > arrival_frame)
                moving.local_vx_mps += alpha * (-command.vx - moving.local_vx_mps);
            moving.local_x_m += moving.local_vx_mps * 0.05f;
            guide.z_m = initial_depth - moving.local_x_m;
            moving_frame.area_ratio = centered.area_ratio * std::pow(initial_depth / guide.z_m, 2.0f);
            command = decelerating.update(moving, guide, time(2.0 + sample * 0.05), moving_frame);
            if (sample < arrival_frame) {
                check(decelerating.state() == FlightState::ArmorAlign, "达到距离容差前仍由居中阶段控制速度");
                continue;
            }
            check(decelerating.state() == FlightState::FlyForward &&
                  std::abs(command.vx) <= advance + 1e-6f,
                  "距离到位后切换零值或低速穿框，实际减速位移不会误触发定位跳变");
        }
        moving.local_x_m += 0.10f;
        command = decelerating.update(moving, guide, time(2.65), moving_frame);
        check(decelerating.state() == FlightState::Failsafe && command.vx == 0.0f,
              "余速衰减后真实坐标跳变仍触发异常保护");
    }
}
}

int main() {
    checkOrbitKinematics();
    checkAxisRatioTrend();
    checkSingleBarDirectionHints();
    checkSingleBarFlightControl();
    checkSingleBarImageControl();
    checkTargetHeading();
    checkCenteringFeedback();
    checkDistanceRecovery();
    checkShortGateLoss();
    checkConfigurationBoundaries();
    checkArmorPriorityAndOrbit();
    checkApproachPhasesAndObservationSwitches();
    checkGuideHistoryAfterArmorOnly();
    checkAlignApproach();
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

    // 距离容差小于积分窗口时，前向和横向积分都会参与控制。
    FlightStateMachine filtered(config);
    filtered.update(fc, {}, time(0.0));
    const VisionTarget first{true, 0.010f, 0.0f, 0.55f};
    const VisionTarget moved{true, 0.018f, 0.0f, 0.56f};
    const auto checkTracking = [&](double seconds, const VisionTarget& guide,
                                   float vx, float vy, const char* message) {
        const auto command = filtered.update(fc, guide, time(seconds));
        check(filtered.state() == FlightState::Track &&
              std::abs(command.vx - vx) < 1e-6f && std::abs(command.vy - vy) < 1e-6f, message);
    };
    checkTracking(0.10, first, -0.02750f, -0.002750f, "首次识别引导灯时仅使用位置反馈");
    checkTracking(0.20, first, -0.02790f, -0.002830f, "持续偏差累积前向和横向积分");
    checkTracking(0.30, moved, -0.04088f, -0.004276f, "位置变化时分别计算两个方向的速度阻尼");
    checkTracking(0.35, {}, -0.03388f, -0.004026f, "短暂丢失时清除速度反馈并保留位置和积分");
    checkTracking(0.40, moved, -0.03436f, -0.0051465f, "恢复观测后按照有效观测间隔计算速度和积分");
    checkTracking(0.40, moved, -0.03436f, -0.00557775f, "重复时间戳更新位置并清除速度，积分保持不变");
    checkTracking(0.70, first, -0.02750f, -0.002750f, "观测间隔过长时重新建立跟踪历史");
    checkTracking(0.60, moved, -0.03300f, -0.007150f, "时间倒退时重新建立跟踪历史");
    // 固定时间戳以单独检查方向滞回，滤波后的横向误差依次为 -0.010 和 -0.025 米。
    checkTracking(0.60, {true, -0.094f, 0.0f, 0.56f}, -0.033f, 0.0f, "小幅越过中心时保持原修正方向");
    checkTracking(0.60, {true, -0.070f, 0.0f, 0.56f}, -0.033f, 0.011f, "超过反向阈值后恢复横向反馈");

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
