#include "aim_armor.hpp"
#include "state_machine.hpp"
#include "camera_intrinsics.hpp"

#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
using Clock = std::chrono::steady_clock;
const auto start = Clock::now();

Clock::time_point timeAt(double seconds) {
    return start + std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(seconds));
}

void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

bool stopped(const FcCommand& command) {
    return command.vx == 0.0f && command.vy == 0.0f && command.vz == 0.0f &&
           command.vyaw == 0.0f && !command.land_done;
}

ArmorTarget observation(float x, float y) {
    return ArmorTarget{true, x, y, x * 0.005f, y * 0.005f, 1.0f};
}

void enterArmor(FlightStateMachine& machine, const FcState& fc,
                const StateMachineConfig& config, double offset) {
    const VisionTarget light{true, 0.0f, 0.0f, config.target_distance_m, 1.0f};
    machine.update(fc, light, timeAt(offset));
    check(machine.state() == FlightState::Track, "识别引导灯后进入 TRACK");
    for (int i = 1; i <= 20; ++i) {
        const FcCommand command = machine.update(fc, light, timeAt(offset + i * 0.05));
        if (machine.state() == FlightState::ArmorAlign) {
            check(stopped(command), "进入 Armor 调整的当帧必须停止引导灯控制");
            return;
        }
    }
    throw std::runtime_error("引导灯持续到位后未进入 Armor 调整");
}
}  // namespace

int main() {
    ArmorParams params;
    ArmorAimConfig aiming_config;
    cv::FileStorage fly("config/fly_config.yaml", cv::FileStorage::READ);
    check(fly.isOpened() && loadArmorAimConfig(fly, aiming_config), "读取实际飞行配置");
    check(loadArmorParams("config/armor_config.yaml", params), "读取实际灯条配置");
    cv::FileStorage camera("config/camera_config.yaml", cv::FileStorage::READ);
    cv::Mat matrix;
    check(readScaledCameraMatrix(camera, cv::Size(320, 180), matrix), "读取实际相机内参");

    ArmorResult result;
    result.found = result.pose_valid = true;
    result.pixel_center = cv::Point2f(160.0f, 90.0f);
    result.tvec = cv::Vec3d(0.0, 0.0, 0.7);
    check(makeArmorTarget(result, cv::Size(320, 180), matrix).valid, "有效位姿换算");
    auto centered = makeArmorTarget(result, cv::Size(320, 180), matrix);
    check(centered.error_x_px == 0.0f && centered.error_y_px == 0.0f,
          "中心目标使用画面几何中心");
    cv::Mat shifted_matrix = matrix.clone();
    shifted_matrix.at<double>(0, 2) = 123.0;
    shifted_matrix.at<double>(1, 2) = 74.0;
    centered = makeArmorTarget(result, cv::Size(320, 180), shifted_matrix);
    check(centered.error_x_px == 0.0f && centered.error_y_px == 0.0f,
          "标定主点变化不改变中心目标像素");
    result.pixel_center = cv::Point2f(180.0f, 70.0f);
    const auto measured = makeArmorTarget(result, cv::Size(320, 180), matrix);
    check(measured.error_x_px == 20.0f && measured.error_y_px == -20.0f &&
              measured.error_x_m > 0.0f && measured.error_y_m < 0.0f,
          "图像右上方偏差换算方向");
    result.pose_valid = false;
    check(!makeArmorTarget(result, cv::Size(320, 180), matrix).valid, "拒绝无效 PnP");
    result.pose_valid = true;
    result.tvec[2] = std::numeric_limits<double>::quiet_NaN();
    check(!makeArmorTarget(result, cv::Size(320, 180), matrix).valid, "拒绝非有限深度");
    result.tvec[2] = -1.0;
    check(!makeArmorTarget(result, cv::Size(320, 180), matrix).valid, "拒绝负深度");
    std::cout << "通过：实际配置加载、画面中心与 PnP 输入校验\n";

    ArmorAiming aiming(aiming_config);
    aiming.reset(timeAt(0.0));
    auto command = aiming.update(observation(80.0f, -80.0f), timeAt(0.05));
    check(command.vx == 0.0f && command.vyaw == 0.0f && command.vy < 0.0f && command.vz < 0.0f,
          "目标位于右上方时仅向右和上升");
    check(std::abs(command.vy) <= aiming_config.max_lateral_speed_mps &&
              std::abs(command.vz) <= aiming_config.max_vertical_speed_mps,
          "横向和垂直速度受限");
    command = aiming.update(observation(-20.0f, 20.0f), timeAt(0.10));
    check(command.vy > 0.0f && command.vz > 0.0f, "越过中心后立即改变修正方向");
    command = aiming.update(observation(0.0f, 20.0f), timeAt(0.15));
    check(command.vy == 0.0f && command.vz > 0.0f, "水平误差进入容差后立即停止横移");
    command = aiming.update(observation(20.0f, 0.0f), timeAt(0.20));
    check(command.vy < 0.0f && command.vz == 0.0f, "垂直误差进入容差后立即停止升降");
    command = aiming.update({}, timeAt(0.25));
    check(stopped(command) && aiming.diagnostics().stable_seconds == 0.0f,
          "丢失目标立即停止并清空稳定计时");
    auto invalid = observation(0.0f, 0.0f);
    invalid.error_x_m = std::numeric_limits<float>::infinity();
    check(stopped(aiming.update(invalid, timeAt(0.30))) && !aiming.diagnostics().target_valid,
          "无效控制输入不产生速度");
    std::cout << "通过：速度方向、限速、独立容差停止及丢失处理\n";

    aiming.reset(timeAt(1.0));
    for (int i = 0; i <= 8; ++i) {
        check(stopped(aiming.update(observation(0.0f, 0.0f), timeAt(1.0 + i * 0.05))),
              "中心稳定期间发送零速度");
        check(!aiming.diagnostics().complete, "稳定时间不足时保持调整状态");
    }
    aiming.update({}, timeAt(1.45));
    aiming.update(observation(0.0f, 0.0f), timeAt(1.50));
    check(!aiming.diagnostics().complete && aiming.diagnostics().stable_seconds == 0.0f,
          "重新识别不得继承丢失前的计时");
    for (int i = 1; i <= 12; ++i)
        aiming.update(observation(0.0f, 0.0f), timeAt(1.50 + i * 0.05));
    check(aiming.diagnostics().complete, "连续稳定达到配置时间后完成");
    aiming.reset(timeAt(3.0));
    aiming.update(observation(0.0f, 0.0f), timeAt(3.05));
    aiming.update(observation(0.0f, 0.0f), timeAt(3.50));
    check(aiming.diagnostics().stable_seconds == 0.0f, "长采样间隔不得累计稳定时间");
    std::cout << "通过：连续稳定计时及采样中断处理\n";

    StateMachineConfig config;
    config.front_stable_seconds = 0.10f;
    config.hold_seconds = 0.10f;
    config.armor = aiming_config;
    FcState fc;
    fc.heartbeat_valid = fc.optical_flow_distance_valid = fc.height_valid = true;
    fc.height_m = fc.optical_flow_distance_m = 1.0f;
    FlightStateMachine approach(config);
    const VisionTarget far{true, 0.0f, 0.0f, 1.5f, 1.0f};
    approach.update(fc, far, timeAt(5.0));
    for (int i = 1; i <= 20; ++i)
        approach.update(fc, far, timeAt(5.0 + i * 0.05));
    check(approach.state() == FlightState::Track, "距离尚未到位时保持引导灯跟踪");

    FlightStateMachine machine(config);
    enterArmor(machine, fc, config, 10.0);
    command = machine.update(fc, {}, timeAt(11.1), observation(30.0f, -30.0f));
    check(machine.state() == FlightState::ArmorAlign && command.vy < 0.0f && command.vz < 0.0f,
          "调整状态使用 Armor 偏差");
    for (int i = 0; i <= 40 && machine.state() == FlightState::ArmorAlign; ++i)
        command = machine.update(fc, {}, timeAt(11.15 + i * 0.05), observation(0.0f, 0.0f));
    check(machine.state() == FlightState::ArmorReady && stopped(command), "中心稳定后进入预留状态");
    command = machine.update(fc, {}, timeAt(15.0), observation(80.0f, -80.0f));
    check(machine.state() == FlightState::ArmorReady && stopped(command), "预留状态持续零速度");
    fc.heartbeat_valid = false;
    check(stopped(machine.update(fc, {}, timeAt(15.1))) && machine.state() == FlightState::Failsafe,
          "预留状态仍检查飞控心跳");
    fc.heartbeat_valid = true;
    FlightStateMachine lost(config);
    enterArmor(lost, fc, config, 20.0);
    command = lost.update(fc, {}, timeAt(21.0));
    check(lost.state() == FlightState::ArmorAlign && stopped(command), "等待首次识别时保持静止");
    command = lost.update(fc, {}, timeAt(23.0));
    check(lost.state() == FlightState::Land && stopped(command), "持续丢失后进入降落保护");

    FlightStateMachine timeout(config);
    enterArmor(timeout, fc, config, 30.0);
    for (int i = 0; i <= 260 && timeout.state() == FlightState::ArmorAlign; ++i)
        command = timeout.update(fc, {}, timeAt(30.5 + i * 0.05), observation(30.0f, -30.0f));
    check(timeout.state() == FlightState::Land && stopped(command), "调整总超时进入降落保护");
    FlightStateMachine invalid_fc(config);
    enterArmor(invalid_fc, fc, config, 50.0);
    fc.optical_flow_distance_valid = false;
    command = invalid_fc.update(fc, {}, timeAt(51.1), observation(30.0f, -30.0f));
    check(invalid_fc.state() == FlightState::Failsafe && stopped(command), "光流失效立即停止");
    std::cout << "通过：TRACK 到位、Armor 调整、预留状态及超时保护\n";
}
