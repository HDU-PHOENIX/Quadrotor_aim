#include "aim_armor.hpp"
#include "state_machine.hpp"
#include "camera_intrinsics.hpp"

#include <opencv2/imgproc.hpp>
#if CV_VERSION_MAJOR >= 5
#include <opencv2/geometry.hpp>
#include <opencv2/geometry/2d.hpp>
#else
#include <opencv2/calib3d.hpp>
#endif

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
    ArmorTarget target{true, x, y, std::atan(x / 185.0f), std::atan(y / 185.0f)};
    target.area_ratio = 0.10f;
    return target;
}

double enterArmor(FlightStateMachine& machine, const FcState& fc,
                  const StateMachineConfig& config, double offset) {
    const VisionTarget light{true, 0.15f, 0.10f, config.target_distance_m, 1.0f};
    machine.update(fc, light, timeAt(offset));
    check(machine.state() == FlightState::Track, "识别引导灯后进入 TRACK");
    const auto armor = observation(30.0f, -30.0f);
    for (int i = 1; i <= 80; ++i) {
        const auto command = machine.update(fc, light, timeAt(offset + i * 0.05), armor);
        if (machine.state() == FlightState::ArmorAlign) {
            check(command.vx == 0.0f && command.vy < 0.0f && command.vz < 0.0f &&
                      command.vyaw < 0.0f,
                  "框口调整当帧同时向右平移、向右偏航并上升");
            return offset + i * 0.05;
        }
    }
    throw std::runtime_error("可见 Armor 且引导灯距离与轴比到位后未进入调整");
}

double confirmCenter(FlightStateMachine& machine, const FcState& fc,
                     const VisionTarget& guide, const ArmorTarget& target, double offset,
                     float advance_speed_mps) {
    for (int frame = 1; frame <= 20; ++frame) {
        const double seconds = offset + frame * 0.05;
        const auto command = machine.update(fc, guide, timeAt(seconds), target);
        if (machine.state() == FlightState::FlyForward) {
            check(std::abs(command.vx + advance_speed_mps) < 1e-6f,
                  "中心稳定确认完成当帧使用配置的前飞速度");
            if (target.error_x_px == 0.0f)
                check(command.vy == 0.0f, "水平误差和射线偏移均为零时无横移指令");
            else
                check(command.vy * target.error_x_px < 0.0f, "容差边界启程时保留横向纠偏");
            return seconds;
        }
        check(machine.state() == FlightState::ArmorAlign,
              "连续居中确认期间保持中心调整状态");
    }
    throw std::runtime_error("低速居中未能在短时窗口内进入前飞");
}

void checkResidualVelocity(const StateMachineConfig& config, FcState fc, const VisionTarget& guide) {
    const auto centered = observation(0.0f, 0.0f);
    // 机头朝东时，NED 北向速度对应机体的横向速度。
    fc.heading_rad = static_cast<float>(CV_PI * 0.5);
    for (bool vertical : {false, true}) {
        FlightStateMachine machine(config);
        machine.update(fc, guide, timeAt(90.0));
        float& speed = vertical ? fc.local_vz_mps : fc.local_vx_mps;
        speed = vertical ? -0.25f : 0.25f;
        for (int frame = 1; frame <= 8; ++frame) {
            const auto command = machine.update(fc, guide, timeAt(90.0 + frame * 0.05), centered);
            check(machine.state() == FlightState::ArmorAlign && command.vx == 0.0f,
                  "框口中心稳定时，机体仍然快速横移或升降则禁止前飞");
            check(vertical ? command.vy == 0.0f : command.vy < 0.0f,
                  "机头朝东向北漂移时向右制动，纯升降余速不引起横移");
        }
        check(machine.diagnostics().armor.centered && machine.diagnostics().armor.motion_settled,
              "静止框口已经满足图像中心和像素速度要求");
        speed = 0.0f;
        confirmCenter(machine, fc, guide, centered, 90.40, config.advance_speed_mps);
    }
}

void checkEntryPrediction() {
    StateMachineConfig config;
    config.target_heading_rad = 0.0f;
    config.target_distance_m = 0.40f;
    config.distance_tolerance_m = 0.10f;
    config.armor.response_seconds = 0.20f;
    config.armor.center_tolerance_px = 5.0f;
    config.guide_tolerance_x = config.guide_tolerance_y = 5.0f / 185.0f;
    const VisionTarget guide{true, 0, 0, config.target_distance_m};
    FcState fc;
    fc.heartbeat_valid = fc.optical_flow_distance_valid = fc.height_valid = true;
    fc.local_position_valid = fc.heading_valid = true;
    fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
    for (bool vertical : {false, true}) {
        for (float sign : {-1.0f, 1.0f}) {
            const auto sample = [&](float error) {
                auto target = vertical ? observation(0, sign * error) : observation(sign * error, 0);
                target.center_ray = {target.error_x_px / 185.0f, target.error_y_px / 185.0f};
                return target;
            };
            const auto enter = [&](float first, float second, float third, float speed, float forward = 0.0f) {
                auto moving = fc;
                moving.local_vx_mps = forward;
                (vertical ? moving.local_vz_mps : moving.local_vy_mps) = sign * speed;
                FlightStateMachine machine(config);
                machine.update(moving, guide, timeAt(0));
                machine.update(moving, guide, timeAt(0.1), sample(first));
                machine.update(moving, guide, timeAt(0.2), sample(second));
                check(machine.state() == FlightState::ArmorAlign, "两帧观测尚不能完成速度估计");
                const auto cmd = machine.update(moving, guide, timeAt(0.3), sample(third));
                if (machine.state() == FlightState::FlyForward) {
                    check(cmd.vx == -config.advance_speed_mps && !machine.passageCommitted(),
                          "通过预测检查后当帧前飞，面积计时保持独立");
                    return true;
                }
                check(machine.state() == FlightState::ArmorAlign, "预测超出容差时继续居中");
                return false;
            };
            check(enter(7, 5, 3, 0.04f), "向中心移动每秒 20 像素，两项预测分别通过即可前飞");
            check(enter(1, 2, 3, 0.04f) && !enter(1, 3, 5, 0.04f),
                  "视觉预测恰好到达边界时允许前飞，超出容差时继续调整");
            check(!enter(9, 5, 3, 0) && !enter(4, 6, 4, 0),
                  "预测位移过大或前一帧超出容差时禁止前飞");
            check(!enter(7, 5, 3, -0.04f) && !enter(7, 5, 3, 0.06f),
                  "向外漂移或机体预计移动超过一个容差时禁止前飞");
            check(enter(3, 3, 3, 0.06f, 0.5f), "沿框中心射线接近的分量不计入余速");
        }
    }

    ArmorAiming aiming(config.armor);
    aiming.reset(timeAt(1));
    auto partial = observation(0, 0);
    partial.partial = true;
    aiming.update(observation(0, 0), timeAt(1.1));
    aiming.update(partial, timeAt(1.2));
    aiming.update(observation(0, 0), timeAt(1.3));
    check(!aiming.diagnostics().entry_ready, "上一帧的残缺框口不参与启程确认");
    aiming.update(observation(0, 0), timeAt(1.4));
    check(aiming.diagnostics().entry_ready && !aiming.diagnostics().complete,
          "启程确认与面积计时的稳定确认相互独立");
    aiming.update(observation(0, 0), timeAt(1.4));
    check(!aiming.diagnostics().entry_ready, "重复的观测时间戳不能触发前飞");
    aiming.update(observation(0, 0), timeAt(1.7));
    check(!aiming.diagnostics().entry_ready, "观测中断后重新估计速度");
}

void checkMotionCompletion(const ArmorAimConfig& config) {
    for (float response : {-0.1f, std::numeric_limits<float>::infinity(),
                            std::numeric_limits<float>::quiet_NaN()}) {
        auto invalid = config;
        invalid.response_seconds = response;
        bool rejected = false;
        try {
            ArmorAiming invalid_aiming(invalid);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        check(rejected, "无效的预测响应时间在初始化时被拒绝");
    }
    ArmorAiming aiming(config);
    const float tolerance = config.center_tolerance_px;
    const float deadband = 0.5f * tolerance;
    for (float x : {-tolerance, -deadband, 0.0f, deadband, tolerance}) {
        for (float y : {-tolerance, -deadband, 0.0f, deadband, tolerance}) {
            aiming.reset(timeAt(1.0));
            for (int frame = 1; frame <= 5; ++frame) {
                const auto command = aiming.update(observation(x, y), timeAt(1.0 + frame * 0.05));
                check(command.vx == 0.0f && command.vy == 0.0f &&
                          (std::abs(x) <= deadband ? command.vyaw == 0.0f : command.vyaw * x < 0.0f) &&
                          (std::abs(y) <= deadband ? command.vz == 0.0f : command.vz * y > 0.0f) &&
                          aiming.diagnostics().target_valid &&
                          aiming.diagnostics().centered,
                      "半容差内静止时停止修正，外侧至容差边界仍居中并保持修正");
                if (frame < 5) check(!aiming.diagnostics().complete, "首次居中需要独立观测确认");
            }
            check(aiming.diagnostics().complete && aiming.diagnostics().motion_settled,
                  "静止中心在零点二秒观测窗口后完成");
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
    check(!aiming.diagnostics().complete,
          "检测中心跳变进入中央后重新建立运动估计");

    aiming.reset(timeAt(2.5));
    for (int frame = 0; frame <= 8; ++frame) {
        const float error = tolerance * (-2.0f + frame * 0.5f);
        aiming.update(observation(error, 0.0f), timeAt(2.5 + frame * 0.05));
        check(!aiming.diagnostics().complete, "快速穿过中心区域时继续制动");
    }

    aiming.reset(timeAt(4.0));
    for (int frame = 0; frame <= 4; ++frame)
        command = aiming.update(observation(tolerance * (2.0f - frame * 0.5f),
                                           tolerance * (2.0f - frame * 0.5f)),
                                timeAt(4.0 + frame * 0.05));
    check(aiming.diagnostics().centered && !aiming.diagnostics().complete &&
              command.vyaw > 0.0f && command.vz < 0.0f,
          "中心仍向左上快速移动时在中央区域内输出反向制动");

    aiming.reset(timeAt(5.0));
    for (int frame = 0; frame < 4; ++frame) {
        const float speed = 0.4f * tolerance / config.response_seconds;
        const float error = 0.85f * tolerance - speed * (3 - frame) * 0.05f;
        aiming.update(observation(error, 0.0f), timeAt(5.0 + frame * 0.05));
    }
    check(aiming.diagnostics().centered &&
              std::abs(aiming.diagnostics().predicted_x_px) > tolerance &&
              !aiming.diagnostics().complete,
          "当前位置居中但预测位置出界时拒绝切换");

    aiming.reset(timeAt(6.0));
    bool slow_complete = false;
    for (int frame = 0; frame <= 10; ++frame) {
        aiming.update(observation(tolerance * (-0.20f + frame * 0.02f), 0.0f),
                      timeAt(6.0 + frame * 0.05));
        if (aiming.diagnostics().complete) {
            slow_complete = true;
            break;
        }
    }
    check(slow_complete, "中心缓慢漂移时仍能在半秒内完成短窗口确认");

    aiming.reset(timeAt(7.0));
    for (int frame = 0; frame < 3; ++frame)
        aiming.update(observation(0.0f, 0.0f), timeAt(7.0 + frame * 0.05));
    const auto count_before_repeat = aiming.diagnostics().confirmation_count;
    for (int repeat = 0; repeat < 20; ++repeat)
        aiming.update(observation(0.0f, 0.0f), timeAt(7.10));
    check(!aiming.diagnostics().complete &&
              aiming.diagnostics().confirmation_count == count_before_repeat,
          "相同时间戳的重复观测不能累积确认票");
    aiming.update({}, timeAt(7.15));
    aiming.update(observation(0.0f, 0.0f), timeAt(7.20));
    check(!aiming.diagnostics().complete && aiming.diagnostics().confirmation_count == 0,
          "框口丢失后首次重获需要重新确认");
    for (int frame = 1; frame <= 4; ++frame)
        aiming.update(observation(0.0f, 0.0f), timeAt(7.20 + frame * 0.05));
    check(aiming.diagnostics().complete, "重新建立连续低速观测后可再次完成");
    aiming.update(observation(0.0f, 0.0f),
                  timeAt(7.40 + config.max_sample_gap_seconds + 0.01));
    check(!aiming.diagnostics().complete && aiming.diagnostics().confirmation_count == 0,
          "观测间隔过长后清空已完成的确认历史");

    aiming.reset(timeAt(8.0));
    for (int frame = 0; frame < 6; ++frame) {
        const float error = frame == 3 ? tolerance * 0.9f : 0.0f;
        aiming.update(observation(error, 0.0f), timeAt(8.0 + frame * 0.05));
        if (frame == 3) check(!aiming.diagnostics().complete, "短时检测偏移保留最新帧约束");
    }
    check(aiming.diagnostics().complete,
          "最近四帧允许一次短时检测扰动并在最新帧稳定时完成");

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
    const double later = 1000010.0;
    command = aiming.update(observation(30.0f, -30.0f), timeAt(later));
    check(command.vyaw < 0.0f && command.vz < 0.0f && !aiming.diagnostics().timed_out &&
              aiming.diagnostics().target_valid && !aiming.diagnostics().complete,
          "长时间等待后仍按当前框中心修正朝向和高度");
    for (int frame = 1; frame <= 8; ++frame)
        command = aiming.update(observation(0.0f, 0.0f), timeAt(later + frame * 0.05));
    check(aiming.diagnostics().complete && !aiming.diagnostics().timed_out,
          "长时间等待后的居中观测仍可通过稳定确认");
    aiming.reset(timeAt(3.0));
    command = aiming.update({}, timeAt(3.0 + config.loss_timeout_seconds + 0.01));
    check(stopped(command) && aiming.diagnostics().target_lost && !aiming.diagnostics().complete,
          "持续丢失触发保护");
}

void checkConfigurationBoundaries(const ArmorAimConfig& config) {
    cv::FileStorage output("", cv::FileStorage::WRITE | cv::FileStorage::MEMORY);
    output << "center_tolerance_px" << 0.0f
           << "armor_loss_timeout_seconds" << 20.0f
           << "armor_center_filter_seconds" << 0.0f
           << "armor_response_seconds" << 50.0f;
    cv::FileStorage input(output.releaseAndGetString(),
                          cv::FileStorage::READ | cv::FileStorage::MEMORY);
    ArmorAimConfig loaded = config;
    check(loadArmorAimConfig(input, loaded) && loaded.center_tolerance_px == 0.0f &&
              loaded.filter_seconds == 0.0f && loaded.loss_timeout_seconds == 20.0f &&
              loaded.response_seconds == 50.0f,
          "配置解析允许零容差、零滤波及独立的丢失超时和响应时间");

    auto direct = config;
    direct.filter_seconds = 0.0f;
    direct.response_seconds = 0.0f;
    ArmorAiming current(direct);
    current.reset(timeAt(120.0));
    for (int frame = 0; frame < 5; ++frame) {
        const float error = config.center_tolerance_px * (-0.4f + frame * 0.2f);
        current.update(observation(error, -error), timeAt(120.0 + frame * 0.05));
        const auto& diagnostics = current.diagnostics();
        check(diagnostics.filtered_x_px == error && diagnostics.filtered_y_px == -error &&
                  diagnostics.predicted_x_px == error && diagnostics.predicted_y_px == -error,
              "零滤波和零响应时间直接使用当前中心");
    }
    check(current.diagnostics().complete && current.diagnostics().motion_settled,
          "零响应时间关闭中心速度约束并保留短窗口确认");

    direct.center_tolerance_px = 0.0f;
    ArmorAiming exact(direct);
    exact.reset(timeAt(121.0));
    for (int frame = 0; frame < 5; ++frame)
        exact.update(observation(0.0f, 0.0f), timeAt(121.0 + frame * 0.05));
    check(exact.diagnostics().complete, "零容差允许精确中心完成确认");
    exact.update(observation(0.01f, 0.0f), timeAt(121.25));
    check(!exact.diagnostics().centered && !exact.diagnostics().complete,
          "零容差拒绝任何非零中心偏差");

    direct.max_vertical_speed_mps = 0.0f;
    direct.max_yaw_radps = 0.0f;
    ArmorAiming disabled(direct);
    disabled.reset(timeAt(122.0));
    const auto command = disabled.update(observation(30.0f, -30.0f), timeAt(122.05));
    check(stopped(command) && !disabled.diagnostics().complete,
          "零轴速度上限关闭旋转和高度修正");

    direct.loss_timeout_seconds = 0.0f;
    ArmorAiming lost(direct);
    lost.reset(timeAt(124.0));
    check(stopped(lost.update({}, timeAt(124.0))) && lost.diagnostics().target_lost,
          "零丢失超时时间立即处理当前丢失");
}

void checkObservation() {
    cv::FileStorage camera("config/camera_config.yaml", cv::FileStorage::READ);
    cv::Mat matrix;
    check(readScaledCameraMatrix(camera, cv::Size(320, 180), matrix), "读取实际相机内参");
    ArmorResult result;
    result.found = true;
    result.corners = {{130.0f, 70.0f}, {190.0f, 70.0f}, {190.0f, 110.0f}, {130.0f, 110.0f}};
    result.pixel_center = cv::Point2f(160.0f, 90.0f);
    const auto centered = makeArmorTarget(result, cv::Size(320, 180), matrix);
    check(centered.valid && std::abs(centered.error_x_px) < 1e-4f &&
              std::abs(centered.error_y_px) < 1e-4f &&
              std::abs(centered.bearing_error_rad) < 1e-6f &&
              std::abs(centered.elevation_error_rad) < 1e-6f &&
              std::abs(centered.area_ratio - 2400.0f / (320.0f * 180.0f)) < 1e-6f,
          "二维中心观测以画面几何中心为目标");
    cv::Mat shifted = matrix.clone();
    shifted.at<double>(0, 2) = 123.0;
    shifted.at<double>(1, 2) = 74.0;
    const auto shifted_center = makeArmorTarget(result, cv::Size(320, 180), shifted);
    check(shifted_center.valid && std::abs(shifted_center.bearing_error_rad) < 1e-6f &&
              std::abs(shifted_center.elevation_error_rad) < 1e-6f,
          "标定主点偏移时画面中心仍具有零视线角误差");
    result.pixel_center = cv::Point2f(180.0f, 70.0f);
    result.corners = {{150.0f, 50.0f}, {210.0f, 50.0f}, {210.0f, 90.0f}, {150.0f, 90.0f}};
    const auto measured = makeArmorTarget(result, cv::Size(320, 180), matrix);
    check(measured.valid && std::abs(measured.error_x_px - 20.0f) < 1e-4f &&
              std::abs(measured.error_y_px + 20.0f) < 1e-4f &&
              measured.bearing_error_rad > 0.0f && measured.elevation_error_rad < 0.0f,
          "右上方中心转换为正水平角和负垂直角");
    result.found = false;
    check(!makeArmorTarget(result, cv::Size(320, 180), matrix).valid, "未识别结果无效");
    result.found = true;
    const auto valid_corners = result.corners;
    for (const auto& point : {cv::Point2f(-1.0f, 90.0f), cv::Point2f(160.0f, 180.0f),
                              cv::Point2f(std::numeric_limits<float>::quiet_NaN(), 90.0f)}) {
        result.corners = valid_corners;
        result.corners[0] = point;
        check(!makeArmorTarget(result, cv::Size(320, 180), matrix).valid,
              "拒绝画面外及非有限框口端点");
    }
}

cv::Matx33d frameRotation(double yaw, double pitch, double roll) {
    const cv::Matx33d around_y(std::cos(yaw), 0.0, std::sin(yaw),
                              0.0, 1.0, 0.0,
                              -std::sin(yaw), 0.0, std::cos(yaw));
    const cv::Matx33d around_x(1.0, 0.0, 0.0,
                              0.0, std::cos(pitch), -std::sin(pitch),
                              0.0, std::sin(pitch), std::cos(pitch));
    const cv::Matx33d around_z(std::cos(roll), -std::sin(roll), 0.0,
                              std::sin(roll), std::cos(roll), 0.0,
                              0.0, 0.0, 1.0);
    return around_z * around_y * around_x;
}

ArmorResult projectedFrame(const cv::Mat& matrix, const cv::Mat& distortion,
                           const cv::Matx33d& rotation, const cv::Vec3d& center,
                           double half_width, double half_height, bool reliable = true) {
    std::vector<cv::Point3d> camera_points;
    for (const cv::Vec3d& point : {cv::Vec3d(-half_width, -half_height, 0.0),
                                  cv::Vec3d(half_width, -half_height, 0.0),
                                  cv::Vec3d(half_width, half_height, 0.0),
                                  cv::Vec3d(-half_width, half_height, 0.0)}) {
        const cv::Vec3d camera_point = rotation * point + center;
        check(camera_point[2] > 0.0, "投影框的四个端点位于相机前方");
        camera_points.emplace_back(camera_point);
    }
    ArmorResult result;
    std::vector<cv::Point2d> projected;
    cv::projectPoints(camera_points, cv::Vec3d::all(0.0), cv::Vec3d::all(0.0),
                      matrix, distortion, projected);
    for (const auto& pixel : projected) result.corners.emplace_back(pixel);
    check(armorQuadrilateralCenter(result.corners, result.pixel_center),
          "已知矩形的真实投影产生有效四边形");
    result.found = true;
    result.bar_axes_reliable = reliable;
    return result;
}

void checkFrontGeometry() {
    cv::FileStorage camera("config/camera_config.yaml", cv::FileStorage::READ);
    cv::Mat matrix, distortion;
    check(readScaledCameraMatrix(camera, cv::Size(320, 180), matrix) &&
              readDistortionCoefficients(camera, distortion), "正面几何使用实际相机标定");
    const auto observe = [&](const cv::Matx33d& rotation, const cv::Vec3d& center,
                              double half_width = 0.25, double half_height = 0.20,
                              bool reliable = true) {
        const auto result = projectedFrame(matrix, distortion, rotation, center,
                                            half_width, half_height, reliable);
        const auto target = makeArmorTarget(result, cv::Size(320, 180), matrix, distortion);
        check(target.valid && std::isfinite(target.front_axis_ratio) &&
                  std::isfinite(target.front_axis_ratio_upper) &&
                  target.front_axis_ratio >= 0.0f &&
                  target.front_axis_ratio <= target.front_axis_ratio_upper &&
                  target.front_axis_ratio_upper <= 1.0f,
              "中心观测和方向评分保持有限有效数值");
        return target;
    };
    const auto front = observe(cv::Matx33d::eye(), {0.0, 0.0, 1.0});
    check(front.front_geometry_valid && front.front_axis_ratio >= 0.87f,
          "清晰正面矩形经像素误差检验后提供正面证据");
    const auto oblique = observe(frameRotation(50.0 * CV_PI / 180.0, 0.0, 0.0), {0.0, 0.0, 1.0});
    check(oblique.front_geometry_valid && oblique.front_axis_ratio_upper < 0.85f &&
              oblique.front_axis_ratio <= std::cos(50.0 * CV_PI / 180.0) + 1e-4,
          "可靠斜视保留有效方向和较低评分");
    const auto rolled = observe(frameRotation(0.0, 0.0, 30.0 * CV_PI / 180.0), {0.0, 0.0, 1.0});
    check(rolled.front_geometry_valid && rolled.front_axis_ratio >= 0.87f,
          "相机横滚不改变框面正视判定");
    const auto tilted_rotation = frameRotation(20.0 * CV_PI / 180.0,
                                                12.0 * CV_PI / 180.0, 20.0 * CV_PI / 180.0);
    const auto tilted = observe(tilted_rotation, {0.0, 0.0, 1.0});
    check(tilted.front_geometry_valid && tilted.front_axis_ratio > 0.70f &&
              tilted.front_axis_ratio <= std::abs(tilted_rotation(2, 2)) + 1e-4,
          "横滚与俯仰同时存在时保留法向观测及保守评分");

    const cv::Vec3d off_axis_center(0.60, 0.0, 1.0);
    const double looking_angle = std::atan2(off_axis_center[0], off_axis_center[2]);
    const auto off_axis = observe(frameRotation(looking_angle, 0.0, 0.0),
                                   off_axis_center, 0.16, 0.24);
    check(off_axis.front_geometry_valid && off_axis.front_axis_ratio >= 0.87f &&
              std::cos(looking_angle) < 0.87,
          "提前看见光轴外框口时按框中心视线判断正面");
    const auto short_bar = observe(cv::Matx33d::eye(), {0.0, 0.0, 1.0}, 0.20, 0.012, false);
    check(!short_bar.front_geometry_valid && short_bar.front_axis_ratio == 0.0f,
          "短灯条保留中心但不提供方向证据");
    const auto uncertain = observe(cv::Matx33d::eye(), {0.0, 0.0, 1.0}, 0.25, 0.04);
    check(!uncertain.front_geometry_valid && uncertain.front_axis_ratio == 0.0f,
          "一个像素误差足以改变法向的灯条不提供方向证据");
    const auto threshold_crossing = observe(frameRotation(35.0 * CV_PI / 180.0, 0.0, 0.0),
                                             {0.0, 0.0, 1.0});
    check(threshold_crossing.front_geometry_valid && threshold_crossing.front_axis_ratio < 0.87f &&
              threshold_crossing.front_axis_ratio_upper >= 0.87f,
          "评分区间跨越门槛时保留完整区间，避免将不确定观测作为明确方向证据");
    const auto square_axes = observe(cv::Matx33d::eye(), {0.0, 0.0, 1.0}, 0.25, 0.20, false);
    check(!square_axes.front_geometry_valid && square_axes.front_axis_ratio == 0.0f,
          "缺少可靠灯条轴向时正常中心不能自动满足正面条件");
}

cv::Mat gateImage(int left, int right, const cv::Scalar& color, int top = 65, int bottom = 115) {
    cv::Mat image = cv::Mat::zeros(180, 320, CV_8UC3);
    cv::rectangle(image, cv::Point(left - 3, top), cv::Point(left + 3, bottom), color, cv::FILLED);
    cv::rectangle(image, cv::Point(right - 3, top), cv::Point(right + 3, bottom), color, cv::FILLED);
    return image;
}

void checkCornerFiltering(const ArmorParams& params, const cv::Scalar& color) {
    const auto gate = [&](int tilt, int dx = 0, int dy = 0, int top_shift = 0) {
        cv::Mat image = cv::Mat::zeros(180, 320, CV_8UC3);
        cv::line(image, {120 + dx + tilt + top_shift, 70 + dy},
                 {120 + dx - tilt, 110 + dy}, color, 4, cv::LINE_AA);
        cv::line(image, {200 + dx, 70 + dy}, {200 + dx, 110 + dy}, color, 4, cv::LINE_AA);
        return image;
    };
    const auto left_tilt = [](const ArmorResult& result) {
        return result.corners[3].x - result.corners[0].x;
    };
    constexpr float gap = 0.20f;
    for (const int fps : {10, 20}) {
        ArmorTracker tracker;
        double raw_change = 0.0, filtered_change = 0.0;
        float last_raw = 0.0f, last_filtered = 0.0f;
        for (int i = 0; i < 12; ++i) {
            const auto image = gate(i % 2 ? 1 : -1, i * 4, -i * 2);
            const auto raw = detectArmor(image, params);
            const auto result = tracker.detect(image, params, timeAt(i * 1.0 / fps), gap);
            check(raw.found && result.found && !result.partial, "移动中的双灯条保持连续观测");
            for (int j = 0; j < 2; ++j) {
                const auto midpoint = (result.corners[j] + result.corners[3 - j]) * 0.5f;
                const auto measured = (raw.corners[j] + raw.corners[3 - j]) * 0.5f;
                check(cv::norm(midpoint - measured) < 1e-4, "每根灯条中点当帧跟随横移和升降");
            }
            cv::Point2f center;
            check(armorQuadrilateralCenter(result.corners, center) &&
                      cv::norm(center - result.pixel_center) < 1e-4 &&
                      std::abs(cv::contourArea(result.corners) - cv::contourArea(raw.corners)) < 0.01,
                  "滤波后中心与四角一致并保持实测面积");
            if (i > 0) {
                raw_change += std::abs(left_tilt(raw) - last_raw);
                filtered_change += std::abs(left_tilt(result) - last_filtered);
            }
            last_raw = left_tilt(raw);
            last_filtered = left_tilt(result);
        }
        check(raw_change > 0.0 && filtered_change < 0.30 * raw_change,
              "每秒 10 帧和 20 帧时均抑制端点的交替抖动");

        tracker.reset();
        raw_change = filtered_change = 0.0;
        for (int i = 0; i < 12; ++i) {
            const auto image = gate(0, 0, 0, i % 2 ? 2 : -2);
            const auto raw = detectArmor(image, params);
            const auto result = tracker.detect(image, params, timeAt(i * 1.0 / fps), gap);
            check(raw.found && result.found && !result.partial &&
                      cv::norm(result.pixel_center - raw.pixel_center) <= 1.0 &&
                      std::abs(cv::contourArea(result.corners) - cv::contourArea(raw.corners)) < 0.01,
                  "单个端点扰动时限制中心偏差并保留实测面积");
            if (i > 0) {
                raw_change += std::abs(raw.corners[0].x - last_raw);
                filtered_change += std::abs(result.corners[0].x - last_filtered);
            }
            last_raw = raw.corners[0].x;
            last_filtered = result.corners[0].x;
        }
        check(raw_change > 0.0 && filtered_change < 0.70 * raw_change,
              "静止框口单个角点的横向抖动至少减少三成");

        tracker.reset();
        for (int i = 0; i <= 5; ++i) {
            const auto image = gate(i);
            const auto raw = detectArmor(image, params);
            const auto result = tracker.detect(image, params, timeAt(i * 1.0 / fps), gap);
            check(raw.found && result.found && !result.partial &&
                      std::abs(result.corners[0].x - raw.corners[0].x) < 1.5f,
                  "灯条连续朝同一方向倾斜时，角点滞后小于 1.5 像素");
        }
    }

    ArmorTracker tracker;
    const auto first = gate(1);
    const auto second = gate(-1);
    const auto raw = detectArmor(second, params);
    tracker.detect(first, params, timeAt(1.0), gap);
    const auto filtered = tracker.detect(second, params, timeAt(1.1), gap);
    tracker.reset();
    tracker.detect(first, params, timeAt(1.0), gap);
    tracker.detect(second, params, timeAt(1.0), gap);
    check(filtered.found && filtered.corners != raw.corners &&
              tracker.detect(second, params, timeAt(1.1), gap).corners == filtered.corners,
          "重复时间戳不推进角点滤波");
    const auto enlarged = gateImage(120, 240, color, 45, 115);
    const auto scaled = tracker.detect(enlarged, params, timeAt(1.2), gap);
    const auto measured = detectArmor(enlarged, params);
    check(scaled.found && measured.found && cv::norm(scaled.pixel_center - measured.pixel_center) < 0.05 &&
              std::abs(cv::contourArea(scaled.corners) - cv::contourArea(measured.corners)) < 0.01,
          "快速放大的框口当帧更新中心和面积");

    tracker.reset();
    tracker.detect(gate(0), params, timeAt(1.0), gap);
    cv::Mat rotated = cv::Mat::zeros(first.size(), first.type());
    cv::line(rotated, {124, 62}, {116, 102}, color, 4, cv::LINE_AA);
    cv::line(rotated, {204, 78}, {196, 118}, color, 4, cv::LINE_AA);
    const auto rotated_raw = detectArmor(rotated, params);
    const auto rotated_result = tracker.detect(rotated, params, timeAt(1.05), gap);
    check(rotated_raw.found && rotated_result.found && !rotated_result.partial &&
              cv::norm(rotated_result.corners, rotated_raw.corners, cv::NORM_INF) < 1.0,
          "框口整体旋转时四个角点均当帧跟随");

    for (double time : {0.9, 1.3}) {
        tracker.reset();
        tracker.detect(first, params, timeAt(1.0), gap);
        check(tracker.detect(second, params, timeAt(time), gap).corners == raw.corners,
              "时间倒退和观测间隔超时均清除角点历史");
    }
    cv::Mat single = first.clone();
    single.colRange(160, single.cols).setTo(0);
    const cv::Mat blank = cv::Mat::zeros(first.size(), first.type());
    for (const auto& missing : {single, blank}) {
        tracker.reset();
        tracker.detect(first, params, timeAt(1.0), gap);
        check(!tracker.detect(missing, params, timeAt(1.05), gap).found &&
                  tracker.detect(second, params, timeAt(1.1), gap).corners == raw.corners,
              "单灯条或空白画面后首次完整观测直接使用实测角点");
    }
    tracker.reset();
    tracker.detect(first, params, timeAt(1.0), gap);
    const auto changed = gate(-9);
    const auto abrupt = tracker.detect(changed, params, timeAt(1.1), gap);
    check(abrupt.found && abrupt.corners == detectArmor(changed, params).corners,
          "形状大幅变化时当帧采用新角点");

    float previous_correction = std::numeric_limits<float>::infinity();
    for (const int dx : {-75, -80, -83}) {
        tracker.reset();
        tracker.detect(gate(1, dx), params, timeAt(1.0), gap);
        const auto image = gate(-1, dx);
        const auto observation = detectArmor(image, params);
        const auto result = tracker.detect(image, params, timeAt(1.05), gap);
        check(result.found && observation.found && !result.partial, "外围过渡区域可见完整灯条");
        const float correction = std::abs(left_tilt(result) - left_tilt(observation));
        check(correction > 0.0f && correction < previous_correction,
              "越接近外围高畸变区域，角点越接近本帧实测值");
        previous_correction = correction;
    }
    tracker.reset();
    const auto edge = gate(-1, -105);
    tracker.detect(gate(1, -105), params, timeAt(1.0), gap);
    const auto peripheral = tracker.detect(edge, params, timeAt(1.05), gap);
    check(peripheral.found && peripheral.corners == detectArmor(edge, params).corners,
          "外围高畸变区域保留原始角点");

    tracker.reset();
    auto short_bars = gateImage(120, 200, color, 85, 95);
    const auto small = tracker.detect(short_bars, params, timeAt(1.0), gap);
    cv::rectangle(short_bars, {117, 83}, {123, 97}, color, cv::FILLED);
    const auto asymmetric = detectArmor(short_bars, params);
    const auto adjusted = tracker.detect(short_bars, params, timeAt(1.05), gap);
    check(small.found && asymmetric.found && adjusted.found &&
              cv::norm(small.pixel_center - asymmetric.pixel_center) > 3.0 &&
              cv::norm(adjusted.pixel_center - asymmetric.pixel_center) <= 1.0,
          "短灯条长度变化时滤波引起的交点偏移不超过一个像素");
}

void checkGateDetectionAndTracking() {
    ArmorParams params;
    check(loadArmorParams("config/armor_config.yaml", params), "读取真实灯条识别配置");
    const int hue = params.color == "blue" ? (params.blue_h_min + params.blue_h_max) / 2 :
                                             (params.red_h1_min + params.red_h1_max) / 2;
    const cv::Mat hsv(1, 1, CV_8UC3, cv::Scalar(hue, 255, 255));
    cv::Mat bgr;
    cv::cvtColor(hsv, bgr, cv::COLOR_HSV2BGR);
    const auto sample = bgr.at<cv::Vec3b>(0, 0);
    const cv::Scalar color(sample[0], sample[1], sample[2]);
    checkCornerFiltering(params, color);
    const std::vector<cv::Point2f> unit{{-1.0f, -1.0f}, {1.0f, -1.0f},
                                         {1.0f, 1.0f}, {-1.0f, 1.0f}};
    const std::vector<cv::Point2f> quad{{85.0f, 50.0f}, {230.0f, 70.0f},
                                         {200.0f, 150.0f}, {100.0f, 130.0f}};
    const cv::Mat perspective = cv::getPerspectiveTransform(unit, quad);
    std::vector<cv::Point2f> expected;
    cv::perspectiveTransform(std::vector<cv::Point2f>{{0.0f, 0.0f}}, expected, perspective);
    cv::Point2f center;
    check(armorQuadrilateralCenter(quad, center) && cv::norm(center - expected[0]) < 1e-4,
          "斜视矩形对角线交点保持真实中心的透视投影");
    cv::Point2f mean;
    for (const auto& point : quad) mean += point * 0.25f;
    check(cv::norm(center - mean) > 2.0,
          "斜视矩形中心计算覆盖四端点均值产生偏差的场景");
    check(!armorQuadrilateralCenter({quad[0], quad[2], quad[1], quad[3]}, center) &&
              !armorQuadrilateralCenter({quad[0], quad[0], quad[0], quad[0]}, center),
          "交叉和退化四边形不产生有效中心");
    cv::Mat tilted = cv::Mat::zeros(180, 320, CV_8UC3);
    cv::line(tilted, quad[0], quad[3], color, 5, cv::LINE_AA);
    cv::line(tilted, quad[1], quad[2], color, 5, cv::LINE_AA);
    const auto detected = detectArmor(tilted, params);
    check(detected.found && !detected.single_bar_found &&
              cv::norm(detected.pixel_center - expected[0]) < 2.0,
          "真实灯条图像经生产检测得到透视框口中心");

    const auto single_image = [&](int x, int top = 60, int bottom = 120, int half_width = 3) {
        cv::Mat image = cv::Mat::zeros(180, 320, CV_8UC3);
        cv::rectangle(image, cv::Point(x - half_width, top), cv::Point(x + half_width, bottom),
                        color, cv::FILLED);
        return image;
    };
    cv::Mat ray_camera = cv::Mat::eye(3, 3, CV_64F);
    ray_camera.at<double>(0, 0) = 185.0;
    ray_camera.at<double>(1, 1) = 190.0;
    ray_camera.at<double>(0, 2) = 123.0;
    ray_camera.at<double>(1, 2) = 74.0;
    for (int x : {100, 220}) {
        const auto single = detectArmor(single_image(x), params);
        const auto target = makeArmorTarget(single, cv::Size(320, 180), ray_camera);
        check(!single.found && single.single_bar_found && single.corners.empty() &&
                  !target.valid && !target.front_geometry_valid && target.area_ratio == 0.0f &&
                  target.single_bar_valid,
              "左右单灯条只提供遮挡方向线索，完整框口观测保持无效");
        check(std::abs(target.single_bar_left_ray_x - (x - 3.0f - 123.0f) / 185.0f) < 1e-5f &&
                  std::abs(target.single_bar_right_ray_x - (x + 3.0f - 123.0f) / 185.0f) < 1e-5f,
              "单灯条横向范围使用标定主点对应的原始射线");
    }
    cv::FileStorage camera("config/camera_config.yaml", cv::FileStorage::READ);
    cv::Mat calibrated, distortion;
    check(readScaledCameraMatrix(camera, cv::Size(320, 180), calibrated) &&
              readDistortionCoefficients(camera, distortion), "单灯条使用实际相机标定");
    const auto single = detectArmor(single_image(220), params);
    const auto corrected = makeArmorTarget(single, cv::Size(320, 180), calibrated, distortion);
    check(corrected.single_bar_valid &&
              corrected.single_bar_left_ray_x < corrected.single_bar_right_ray_x,
          "实际畸变标定下输出有限且有序的单灯条射线范围");
    cv::Mat collinear;
    cv::bitwise_or(single_image(120, 20, 65), single_image(120, 115, 160), collinear);
    const auto ambiguous = detectArmor(collinear, params);
    check(!ambiguous.found && !ambiguous.single_bar_found,
          "多个未配对灯条不产生唯一灯条方向线索");
    for (const cv::Mat& low_quality : {single_image(100, 80, 88, 2),
                                       single_image(100, 80, 95, 5)}) {
        const auto rejected = detectArmor(low_quality, params);
        check(!rejected.found && !rejected.single_bar_found,
              "短小和接近方块的单灯光不提供遮挡方向线索");
    }
    for (const cv::Mat& invalid_camera : std::vector<cv::Mat>{cv::Mat(), cv::Mat::eye(2, 2, CV_64F),
                                                            cv::Mat::zeros(3, 3, CV_64F)})
        check(!makeArmorTarget(single, cv::Size(320, 180), invalid_camera).single_bar_valid,
              "单灯条拒绝缺失及无效相机内参");
    for (int fault = 0; fault < 6; ++fault) {
        auto invalid = single;
        if (fault == 0) invalid.single_bar.length = std::numeric_limits<float>::quiet_NaN();
        if (fault == 1) invalid.single_bar.width = 0.0f;
        if (fault == 2) invalid.single_bar.top.x = -1.0f;
        if (fault == 3) invalid.single_bar.rect.center.x = 319.0f;
        if (fault == 4) invalid.single_bar.rect.angle = std::numeric_limits<float>::infinity();
        if (fault == 5) invalid.single_bar.rect.size.height = -1.0f;
        check(!makeArmorTarget(invalid, cv::Size(320, 180), ray_camera).single_bar_valid,
              "单灯条拒绝非有限、退化以及超出画面的几何数据");
    }
    auto complete_with_single = detected;
    complete_with_single.single_bar_found = true;
    complete_with_single.single_bar = single.single_bar;
    const auto complete_target = makeArmorTarget(complete_with_single, cv::Size(320, 180), ray_camera);
    check(complete_target.valid && !complete_target.single_bar_valid,
          "完整双灯条结果优先提供框口中心与正面几何");

    ArmorTracker single_tracker;
    check(single_tracker.detect(single_image(220), params, timeAt(149.0), 0.20f).single_bar_found,
          "连续检测器输出当前单灯条");
    const auto no_single = single_tracker.detect(cv::Mat::zeros(180, 320, CV_8UC3), params,
                                                timeAt(149.30), 0.20f);
    check(!no_single.found && !no_single.single_bar_found,
          "单灯条消失及间隔超时后不会输出历史线索");

    const cv::Mat initial = gateImage(75, 135, color);
    cv::Mat scene = gateImage(80, 140, color);
    const cv::Mat background = gateImage(215, 285, color, 35, 145);
    cv::bitwise_or(scene, background, scene);
    const auto untracked = detectArmor(scene, params);
    check(untracked.found && untracked.pixel_center.x > 200.0f,
          "多框图像包含原始评分更高的背景灯条组合");
    ArmorTracker tracker;
    constexpr float gap = 0.20f;
    const auto first = tracker.detect(initial, params, timeAt(150.0), gap);
    const auto continued = tracker.detect(scene, params, timeAt(150.05), gap);
    check(first.found && first.bar_axes_reliable && continued.found &&
              std::abs(continued.pixel_center.x - 110.0f) < 1.0f,
          "连续识别保持原框并拒绝评分更高的背景组合");
    cv::Mat short_blocks = cv::Mat::zeros(180, 320, CV_8UC3);
    cv::rectangle(short_blocks, cv::Point(125, 82), cv::Point(135, 97), color, cv::FILLED);
    cv::rectangle(short_blocks, cv::Point(185, 82), cv::Point(195, 97), color, cv::FILLED);
    const auto square_pair = detectArmor(short_blocks, params);
    check(square_pair.found && !square_pair.bar_axes_reliable,
          "真实近方块灯光可检出中心但不能提供可靠方向");
    const cv::Mat blank = cv::Mat::zeros(180, 320, CV_8UC3);
    check(!tracker.detect(blank, params, timeAt(150.10), gap).found &&
              !tracker.detect(background, params, timeAt(150.15), gap).found,
          "短时丢失输出无效检测并保持原框关联");
    const auto expired = tracker.detect(background, params, timeAt(150.30), gap);
    check(expired.found && expired.pixel_center.x > 200.0f,
          "连续观测间隔超时后允许重新识别当前目标");

    const auto shallow = detectArmor(gateImage(138, 182, color, 85, 95), params);
    check(shallow.found && !shallow.partial, "短灯条组成完整框口");
    for (int dy : {-20, 20}) {
        const auto shifted = detectArmor(gateImage(142, 186, color, 85 + dy, 95 + dy), params, &shallow);
        check(shifted.found && !shifted.partial &&
                  cv::norm(shifted.pixel_center - cv::Point2f(164, 90 + dy)) < 1.0,
              "完整框口上下移动超过灯条长度时仍输出当前中心");
    }
    const auto sideways = detectArmor(gateImage(170, 214, color, 85, 95), params, &shallow);
    check(sideways.found && std::abs(sideways.pixel_center.x - 192.0f) < 1.0f,
          "横移超过原框半宽时仍能跟踪完整框口");
    const auto farther = gateImage(186, 230, color, 85, 95);
    check(!detectArmor(farther, params, &shallow).found && detectArmor(farther, params, &sideways).found,
          "同一位置允许连续漂移到达，单次位移超过框口对角线时拒绝关联");
    const auto enlarged = gateImage(130, 190, color);
    check(detectArmor(enlarged, params).found && !detectArmor(enlarged, params, &shallow).found,
          "中心未变但面积突增超过四倍时拒绝关联");

    tracker.reset();
    check(tracker.detect(initial, params, timeAt(151.0), gap).found,
          "重置后建立新的框口历史");
    const auto reversed = tracker.detect(background, params, timeAt(150.95), gap);
    check(reversed.found && reversed.pixel_center.x > 200.0f,
          "时间倒退时清理历史并按当前图像重新识别");
    tracker.reset();
    tracker.detect(initial, params, timeAt(152.0), gap);
    check(tracker.detect(gateImage(125, 185, color), params, timeAt(152.0), gap).found &&
              tracker.detect(gateImage(25, 85, color), params, timeAt(152.05), gap).found,
          "重复时间戳能够检测但不会覆盖连续观测历史");
}
}  // namespace

int main() {
    ArmorAimConfig aiming_config;
    cv::FileStorage fly("config/fly_config.yaml", cv::FileStorage::READ);
    check(fly.isOpened() && loadArmorAimConfig(fly, aiming_config), "读取实际飞行配置");
    checkObservation();
    checkFrontGeometry();
    checkGateDetectionAndTracking();
    checkEntryPrediction();
    checkMotionCompletion(aiming_config);
    checkConfigurationBoundaries(aiming_config);

    ArmorAiming aiming(aiming_config);
    aiming.reset(timeAt(0.0));
    auto command = aiming.update(observation(80.0f, -80.0f), timeAt(0.05));
    check(command.vx == 0.0f && command.vy == 0.0f && command.vyaw < 0.0f && command.vz < 0.0f,
          "目标位于右上方时旋转向右并上升");
    check(std::abs(command.vyaw) <= aiming_config.max_yaw_radps &&
              std::abs(command.vz) <= aiming_config.max_vertical_speed_mps,
          "偏航及升降速度受限");
    const float step = 2.0f * aiming_config.center_tolerance_px;
    command = aiming.update(observation(-step, step), timeAt(0.10));
    check(command.vx == 0.0f && command.vy == 0.0f && command.vyaw > 0.0f && command.vz > 0.0f,
          "越过中心后立即改变旋转和升降方向");
    command = aiming.update(observation(0.0f, step), timeAt(0.15));
    check(command.vyaw < 0.0f && command.vz > 0.0f, "水平进入区域后保留运动方向的制动");
    command = aiming.update(observation(step, 0.0f), timeAt(0.20));
    check(command.vyaw < 0.0f && command.vz < 0.0f, "垂直进入区域后保留升降制动");
    command = aiming.update({}, timeAt(0.25));
    check(stopped(command) && !aiming.diagnostics().complete, "目标丢失立即停止");

    StateMachineConfig config;
    config.front_stable_seconds = 0.10f;
    config.armor = aiming_config;
    FcState fc;
    fc.heartbeat_valid = fc.optical_flow_distance_valid = fc.height_valid = true;
    fc.local_position_valid = fc.heading_valid = true;
    fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
    const VisionTarget front_guide{true, 0.0f, 0.0f, config.target_distance_m, 1.0f};
    checkResidualVelocity(config, fc, front_guide);
    FlightStateMachine machine(config);
    const double first_alignment = enterArmor(machine, fc, config, 10.0);
    const double first_center_sample = first_alignment + 0.05;
    command = machine.update(fc, {}, timeAt(first_center_sample), observation(30.0f, -30.0f));
    check(machine.state() == FlightState::ArmorAlign && command.vx == 0.0f && command.vy < 0.0f &&
              command.vyaw < 0.0f && command.vz < 0.0f,
          "引导灯不可见时继续根据框口中心控制横移、yaw 和升降");
    const double first_forward = confirmCenter(machine, fc, front_guide, observation(0.0f, 0.0f),
                                                first_center_sample, config.advance_speed_mps);
    check(first_forward <= first_center_sample + 0.5, "低速居中后快速开始前飞");
    command = machine.update(fc, {}, timeAt(first_forward + 0.05), observation(0.0f, 0.0f));
    check(machine.state() == FlightState::FlyForward && command.vx < 0.0f,
          "框口面积尚小时继续接近并等待穿越触发");
    fc.heartbeat_valid = false;
    check(stopped(machine.update(fc, {}, timeAt(first_forward + 0.10))) &&
              machine.state() == FlightState::Failsafe,
          "直线运动持续检查飞控心跳");
    fc.heartbeat_valid = true;

    const VisionTarget recovery_guide{true, 0.08f, -0.08f,
                                      config.target_distance_m + 0.25f, 1.0f};
    const VisionTarget opposite_guide{true, -0.08f, 0.08f,
                                      config.target_distance_m + 0.25f, 1.0f};
    FlightStateMachine lost(config);
    const double recovery_started = enterArmor(lost, fc, config, 20.0);
    double last_guide_time = recovery_started;
    const int recovery_frames = static_cast<int>(
        std::ceil((config.armor.loss_timeout_seconds + 0.20f) / 0.05f));
    for (int frame = 1; frame <= recovery_frames; ++frame) {
        last_guide_time = recovery_started + frame * 0.05;
        command = lost.update(fc, recovery_guide, timeAt(last_guide_time));
        if (frame == 1) {
            check(lost.state() == FlightState::ArmorAlign && stopped(command),
                  "框口单帧丢失时暂停运动，等待下一次观测");
            continue;
        }
        check(lost.state() == FlightState::ArmorAlign && command.vx < 0.0f &&
                  command.vy < 0.0f && command.vz < 0.0f && command.vyaw < 0.0f &&
                  recovery_guide.z_m * command.vx + recovery_guide.x_m * command.vy < 0.0f &&
                  !lost.diagnostics().armor.target_lost,
              "框口丢失期间通过当前引导灯修正横向、高度和航向，距离过远时恢复接近");
    }
    command = lost.update(fc, {}, timeAt(last_guide_time + 0.05));
    check(lost.state() == FlightState::ArmorAlign && stopped(command),
          "两种视觉参考均不可见时当帧停止");
    last_guide_time += 0.10;
    command = lost.update(fc, opposite_guide, timeAt(last_guide_time));
    check(lost.state() == FlightState::ArmorAlign && command.vy > 0.0f &&
              command.vz > 0.0f && command.vyaw > 0.0f,
          "完全丢失后引导灯重新出现时按当前观测重新建立反馈方向");
    command = lost.update(fc, {}, timeAt(last_guide_time + 0.05));
    check(lost.state() == FlightState::ArmorAlign && stopped(command),
          "引导灯再次丢失时当帧停止");
    command = lost.update(fc, {}, timeAt(last_guide_time + config.armor.loss_timeout_seconds - 0.01));
    check(lost.state() == FlightState::ArmorAlign && stopped(command),
          "完全丢失的保护计时从最近一次有效引导灯观测开始");
    command = lost.update(fc, {}, timeAt(last_guide_time + config.armor.loss_timeout_seconds + 0.01));
    check(lost.state() == FlightState::Land && stopped(command),
          "两种视觉参考持续丢失达到上限后降落");

    FlightStateMachine reacquired(config);
    const double reacquire_started = enterArmor(reacquired, fc, config, 40.0);
    for (int frame = 1; frame <= recovery_frames; ++frame)
        command = reacquired.update(fc, recovery_guide, timeAt(reacquire_started + frame * 0.05));
    check(reacquired.state() == FlightState::ArmorAlign &&
              recovery_guide.z_m * command.vx + recovery_guide.x_m * command.vy < 0.0f,
          "重新识别前通过引导灯恢复位置和距离");
    const double reacquire_time = reacquire_started + recovery_frames * 0.05;
    command = reacquired.update(fc, recovery_guide, timeAt(reacquire_time + 0.05),
                                observation(-30.0f, 30.0f));
    check(reacquired.state() == FlightState::ArmorAlign && command.vx == 0.0f &&
              command.vy > 0.0f && command.vyaw > 0.0f && command.vz > 0.0f,
          "框口重新出现当帧优先使用其中心控制横移、yaw 和升降");
    command = reacquired.update(fc, opposite_guide, timeAt(reacquire_time + 0.10));
    check(reacquired.state() == FlightState::ArmorAlign && stopped(command),
          "重新识别框口后再次单帧丢失时暂停运动");
    command = reacquired.update(fc, recovery_guide, timeAt(reacquire_time + 0.15),
                                observation(-30.0f, 30.0f));
    check(reacquired.state() == FlightState::ArmorAlign && command.vx == 0.0f &&
              command.vy > 0.0f && command.vyaw > 0.0f && command.vz > 0.0f,
          "两类观测切换时重新检出的框口接管中心控制");
    const float tolerance = config.armor.center_tolerance_px;
    command = reacquired.update(fc, recovery_guide, timeAt(reacquire_time + 0.20),
                                observation(tolerance + 0.01f, 0.0f));
    check(reacquired.state() == FlightState::ArmorAlign && command.vx == 0.0f &&
              command.vy < 0.0f,
          "重新识别后任一方向仍超出中心区域时继续调整");
    confirmCenter(reacquired, fc, front_guide, observation(tolerance, -tolerance),
                  reacquire_time + 0.20, config.advance_speed_mps);

    FlightStateMachine sustained_guide(config);
    const double sustained_started = enterArmor(sustained_guide, fc, config, 60.0);
    for (double elapsed : {0.05, 0.10, 15.0, 120.0, 1000010.0}) {
        command = sustained_guide.update(fc, recovery_guide, timeAt(sustained_started + elapsed));
        check(sustained_guide.state() == FlightState::ArmorAlign &&
                  !sustained_guide.diagnostics().armor.target_lost &&
                  !sustained_guide.diagnostics().armor.timed_out,
              "引导灯当前有效时长时间等待框口仍维持恢复识别");
    }

    for (bool missing_heading : {false, true}) {
        FlightStateMachine invalid_navigation(config);
        const double navigation_started = enterArmor(invalid_navigation, fc, config, 80.0);
        invalid_navigation.update(fc, recovery_guide, timeAt(navigation_started + 0.05));
        FcState navigation = fc;
        if (missing_heading) navigation.heading_valid = false;
        else navigation.local_position_valid = false;
        for (int frame = 2; frame <= 20 && invalid_navigation.state() == FlightState::ArmorAlign; ++frame)
            command = invalid_navigation.update(navigation, front_guide,
                                                timeAt(navigation_started + frame * 0.05),
                                                observation(0.0f, 0.0f));
        check(invalid_navigation.state() == FlightState::Failsafe && stopped(command),
              "恢复后的中心帧仍要求有效本地位置和航向才能前飞");
    }

    FlightStateMachine invalid_recovery_fc(config);
    const double invalid_recovery_started = enterArmor(invalid_recovery_fc, fc, config, 100.0);
    FcState disconnected = fc;
    disconnected.heartbeat_valid = false;
    command = invalid_recovery_fc.update(disconnected, recovery_guide,
                                        timeAt(invalid_recovery_started + 0.05));
    check(invalid_recovery_fc.state() == FlightState::Failsafe && stopped(command),
          "引导灯恢复控制同样受飞控心跳保护");

    FlightStateMachine waiting(config);
    enterArmor(waiting, fc, config, 30.0);
    for (double elapsed : {0.5, 13.0, 120.0, 1000010.0}) {
        command = waiting.update(fc, recovery_guide, timeAt(30.0 + elapsed),
                                 observation(30.0f, -30.0f));
        check(waiting.state() == FlightState::ArmorAlign && command.vyaw < 0.0f && command.vz < 0.0f &&
                  !waiting.diagnostics().armor.timed_out,
              "框中心尚未到位时持续进行调整");
    }
    FlightStateMachine invalid_fc(config);
    enterArmor(invalid_fc, fc, config, 50.0);
    fc.optical_flow_distance_valid = false;
    command = invalid_fc.update(fc, {}, timeAt(51.1), observation(0.0f, 0.0f));
    check(invalid_fc.state() == FlightState::Failsafe && stopped(command), "光流失效时中心帧立即停止");
    std::cout << "通过：二维中心观测、运动预测与短窗口确认、目标丢失及运动保护\n";
}
