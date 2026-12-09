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
    return start + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seconds));
}

void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

bool stopped(const FcCommand& command) {
    return command.vx == 0.0f && command.vy == 0.0f && command.vz == 0.0f &&
           command.vyaw == 0.0f && !command.land_done;
}

// 像素与视线角误差的数学输入，控制回归不依赖实体尺寸。
ArmorTarget observation(float x, float y) {
    return ArmorTarget{true, x, y, std::atan(x / 185.0f), std::atan(y / 185.0f)};
}

void enterArmor(FlightStateMachine& machine, const FcState& fc,
                const StateMachineConfig& config, double offset) {
    const VisionTarget light{true, 0.15f, 0.10f, config.target_distance_m, 1.0f};
    machine.update(fc, light, timeAt(offset));
    check(machine.state() == FlightState::Track, "识别引导灯后进入 TRACK");
    const auto armor = observation(30.0f, -30.0f);
    for (int i = 1; i <= 80; ++i) {
        const auto command = machine.update(fc, light, timeAt(offset + i * 0.05), armor);
        if (machine.state() == FlightState::ArmorAlign) {
            check(command.vx == 0.0f && command.vy == 0.0f && command.vz < 0.0f &&
                      command.vyaw < 0.0f,
                  "Armor 调整当帧只通过 yaw 和升降修正二维中心");
            return;
        }
    }
    throw std::runtime_error("可见 Armor 且引导灯距离与轴比到位后未进入调整");
}

void checkSingleFrameCompletion(const ArmorAimConfig& config) {
    ArmorAiming aiming(config);
    const float tolerance = config.center_tolerance_px;
    for (float x : {-tolerance, 0.0f, tolerance}) {
        for (float y : {-tolerance, 0.0f, tolerance}) {
            aiming.reset(timeAt(1.0));
            const auto command = aiming.update(observation(x, y), timeAt(1.05));
            check(stopped(command) && aiming.diagnostics().target_valid &&
                      aiming.diagnostics().centered && aiming.diagnostics().complete,
                  "单帧中心及容差边界立即完成");
        }
    }
    const float outside = tolerance + 0.01f;
    for (const auto& pixel : {cv::Point2f(outside, 0.0f), cv::Point2f(-outside, 0.0f),
                              cv::Point2f(0.0f, outside), cv::Point2f(0.0f, -outside)}) {
        aiming.reset(timeAt(1.0));
        aiming.update(observation(pixel.x, pixel.y), timeAt(1.05));
        check(aiming.diagnostics().target_valid && !aiming.diagnostics().centered &&
                  !aiming.diagnostics().complete,
              "任何一个方向超出中心区域时继续调整");
    }
    aiming.reset(timeAt(2.0));
    aiming.update(observation(80.0f, -80.0f), timeAt(2.05));
    auto command = aiming.update(observation(0.0f, 0.0f), timeAt(2.10));
    check(stopped(command) && aiming.diagnostics().complete &&
              std::abs(aiming.diagnostics().filtered_x_px) > tolerance &&
              std::abs(aiming.diagnostics().filtered_y_px) > tolerance,
          "当前中心帧直接完成，滤波残留不阻止切换");

    for (int invalid = 0; invalid < 5; ++invalid) {
        aiming.reset(timeAt(3.0));
        auto target = observation(0.0f, 0.0f);
        if (invalid == 0) target.valid = false;
        if (invalid == 1) target.error_x_px = std::numeric_limits<float>::quiet_NaN();
        if (invalid == 2) target.error_y_px = std::numeric_limits<float>::infinity();
        if (invalid == 3) target.bearing_error_rad = std::numeric_limits<float>::infinity();
        if (invalid == 4) target.elevation_error_rad = std::numeric_limits<float>::quiet_NaN();
        command = aiming.update(target, timeAt(3.05));
        check(stopped(command) && !aiming.diagnostics().target_valid && !aiming.diagnostics().complete,
              "无效二维目标不能触发完成或运动");
    }
    aiming.reset(timeAt(3.0));
    command = aiming.update(observation(0.0f, 0.0f),
                            timeAt(3.0 + config.timeout_seconds + 0.01));
    check(stopped(command) && aiming.diagnostics().timed_out && !aiming.diagnostics().complete,
          "调整超时后中心帧不能触发完成");
    aiming.reset(timeAt(3.0));
    command = aiming.update({}, timeAt(3.0 + config.loss_timeout_seconds + 0.01));
    check(stopped(command) && aiming.diagnostics().target_lost && !aiming.diagnostics().complete,
          "持续丢失触发保护");
}

void checkObservation() {
    cv::FileStorage camera("config/camera_config.yaml", cv::FileStorage::READ);
    cv::Mat matrix;
    check(readScaledCameraMatrix(camera, cv::Size(320, 180), matrix), "读取实际相机内参");
    ArmorResult result;
    result.found = true;
    result.pixel_center = cv::Point2f(160.0f, 90.0f);
    const auto centered = makeArmorTarget(result, cv::Size(320, 180), matrix);
    check(centered.valid && centered.error_x_px == 0.0f && centered.error_y_px == 0.0f &&
              std::abs(centered.bearing_error_rad) < 1e-6f &&
              std::abs(centered.elevation_error_rad) < 1e-6f,
          "二维中心观测以画面几何中心为目标");
    cv::Mat shifted = matrix.clone();
    shifted.at<double>(0, 2) = 123.0;
    shifted.at<double>(1, 2) = 74.0;
    const auto shifted_center = makeArmorTarget(result, cv::Size(320, 180), shifted);
    check(shifted_center.valid && std::abs(shifted_center.bearing_error_rad) < 1e-6f &&
              std::abs(shifted_center.elevation_error_rad) < 1e-6f,
          "标定主点偏移时画面中心仍具有零视线角误差");
    result.pixel_center = cv::Point2f(180.0f, 70.0f);
    const auto measured = makeArmorTarget(result, cv::Size(320, 180), matrix);
    check(measured.valid && measured.error_x_px == 20.0f && measured.error_y_px == -20.0f &&
              measured.bearing_error_rad > 0.0f && measured.elevation_error_rad < 0.0f,
          "右上方中心转换为正水平角和负垂直角");
    result.found = false;
    check(!makeArmorTarget(result, cv::Size(320, 180), matrix).valid, "未识别结果无效");
    result.found = true;
    for (const auto& point : {cv::Point2f(-1.0f, 90.0f), cv::Point2f(160.0f, 180.0f),
                              cv::Point2f(std::numeric_limits<float>::quiet_NaN(), 90.0f)}) {
        result.pixel_center = point;
        check(!makeArmorTarget(result, cv::Size(320, 180), matrix).valid,
              "拒绝画面外及非有限中心");
    }
}
}  // namespace

int main() {
    ArmorAimConfig aiming_config;
    cv::FileStorage fly("config/fly_config.yaml", cv::FileStorage::READ);
    check(fly.isOpened() && loadArmorAimConfig(fly, aiming_config), "读取实际飞行配置");
    checkObservation();
    checkSingleFrameCompletion(aiming_config);

    ArmorAiming aiming(aiming_config);
    aiming.reset(timeAt(0.0));
    auto command = aiming.update(observation(80.0f, -80.0f), timeAt(0.05));
    check(command.vx == 0.0f && command.vy == 0.0f && command.vyaw < 0.0f && command.vz < 0.0f,
          "目标位于右上方时旋转向右并上升");
    check(std::abs(command.vyaw) <= aiming_config.max_yaw_radps &&
              std::abs(command.vz) <= aiming_config.max_vertical_speed_mps,
          "偏航及升降速度受限");
    command = aiming.update(observation(-20.0f, 20.0f), timeAt(0.10));
    check(command.vx == 0.0f && command.vy == 0.0f && command.vyaw > 0.0f && command.vz > 0.0f,
          "越过中心后立即改变旋转和升降方向");
    command = aiming.update(observation(0.0f, 20.0f), timeAt(0.15));
    check(command.vyaw == 0.0f && command.vz > 0.0f, "水平进入区域后停止 yaw 修正");
    command = aiming.update(observation(20.0f, 0.0f), timeAt(0.20));
    check(command.vyaw < 0.0f && command.vz == 0.0f, "垂直进入区域后停止升降修正");
    command = aiming.update({}, timeAt(0.25));
    check(stopped(command) && !aiming.diagnostics().complete, "目标丢失立即停止");

    StateMachineConfig config;
    config.front_stable_seconds = 0.10f;
    config.armor = aiming_config;
    FcState fc;
    fc.heartbeat_valid = fc.optical_flow_distance_valid = fc.height_valid = true;
    fc.local_position_valid = fc.heading_valid = true;
    fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
    FlightStateMachine machine(config);
    enterArmor(machine, fc, config, 10.0);
    command = machine.update(fc, {}, timeAt(11.1), observation(30.0f, -30.0f));
    check(machine.state() == FlightState::ArmorAlign && command.vx == 0.0f && command.vy == 0.0f &&
              command.vyaw < 0.0f && command.vz < 0.0f,
          "调整状态只使用 Armor 二维中心");
    command = machine.update(fc, {}, timeAt(11.15), observation(0.0f, 0.0f));
    check(machine.state() == FlightState::FlyForward && command.vx < 0.0f,
          "当前中心帧当帧开始前飞");
    command = machine.update(fc, {}, timeAt(15.0));
    check(machine.state() == FlightState::FlyBackward && command.vx > 0.0f, "前飞到期后进入后退");
    fc.heartbeat_valid = false;
    check(stopped(machine.update(fc, {}, timeAt(15.1))) && machine.state() == FlightState::Failsafe,
          "直线运动持续检查飞控心跳");
    fc.heartbeat_valid = true;

    FlightStateMachine lost(config);
    enterArmor(lost, fc, config, 20.0);
    command = lost.update(fc, VisionTarget{true, 0.0f, 0.0f, config.target_distance_m, 1.0f}, timeAt(21.0));
    check(lost.state() == FlightState::ArmorAlign && stopped(command),
          "Armor 丢失且引导灯有效时仍立即停止");
    command = lost.update(fc, {}, timeAt(23.0));
    check(lost.state() == FlightState::Land && stopped(command), "持续丢失进入降落保护");

    FlightStateMachine timeout(config);
    enterArmor(timeout, fc, config, 30.0);
    for (int i = 0; i <= 260 && timeout.state() == FlightState::ArmorAlign; ++i)
        command = timeout.update(fc, {}, timeAt(30.5 + i * 0.05), observation(30.0f, -30.0f));
    check(timeout.state() == FlightState::Land && stopped(command), "调整总超时进入降落保护");
    FlightStateMachine invalid_fc(config);
    enterArmor(invalid_fc, fc, config, 50.0);
    fc.optical_flow_distance_valid = false;
    command = invalid_fc.update(fc, {}, timeAt(51.1), observation(0.0f, 0.0f));
    check(invalid_fc.state() == FlightState::Failsafe && stopped(command), "光流失效时中心帧立即停止");
    std::cout << "通过：二维中心观测、偏航升降、单帧完成、目标丢失与运动保护\n";
}
