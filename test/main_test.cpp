#include "camera.hpp"
#include "camera_intrinsics.hpp"
#include "communicate.hpp"
#include "light_detector.hpp"
#include "state_machine.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iostream>
#include <string>
#include <thread>

namespace {
std::atomic<bool> g_running{true};
void onSignal(int) { g_running.store(false); }

constexpr int kSensorWidth = 1280;
constexpr int kSensorHeight = 720;
constexpr int kSensorFps = 60;
// 仅使用测试程序内部的视觉处理尺寸，不修改 config 中已有的相机参数。
constexpr int kOutputWidth = 320;
constexpr int kOutputHeight = 180;
struct TestConfig {
    StateMachineConfig flight;
    LightDetectorParams light;
    float light_diameter_m = 0.055f;
    float focal_x_px = 0.0f;
    float focal_y_px = 0.0f;
    float principal_x_px = 0.0f;
    float principal_y_px = 0.0f;
    int preflight_seconds = 5;
    int send_rate_hz = 20;
    int command_timeout_ms = 5000;
    std::string serial_device = "/dev/ttyS1";
    int baud_rate = 230400;
};

bool loadConfig(TestConfig& config, cv::Mat& camera_matrix) {
    cv::FileStorage fly("config/fly_config.yaml", cv::FileStorage::READ);
    if (!fly.isOpened()) return false;
    cv::FileStorage camera("config/camera_config.yaml", cv::FileStorage::READ);
    if (!camera.isOpened()) return false;
    fly["serial_device"] >> config.serial_device;
    fly["baud_rate"] >> config.baud_rate;
    fly["send_rate_hz"] >> config.send_rate_hz;
    fly["message_timeout_ms"] >> config.command_timeout_ms;
    fly["preflight_stable_seconds"] >> config.preflight_seconds;
    fly["takeoff_height_m"] >> config.flight.takeoff_height_m;
    fly["takeoff_speed_mps"] >> config.flight.takeoff_speed_mps;
    fly["search_height_m"] >> config.flight.search_height_m;
    fly["height_tolerance_m"] >> config.flight.height_tolerance_m;
    fly["search_timeout_seconds"] >> config.flight.search_timeout_seconds;
    fly["target_loss_hold_seconds"] >> config.flight.target_loss_hold_seconds;
    float yaw_deg_s = 0.0f;
    fly["search_yaw_speed_deg_s"] >> yaw_deg_s;
    config.flight.max_search_yaw_radps = yaw_deg_s * static_cast<float>(CV_PI / 180.0);
    fly["target_distance_m"] >> config.flight.target_distance_m;
    fly["target_distance_tolerance_m"] >> config.flight.target_distance_tolerance_m;
    fly["lateral_tolerance_m"] >> config.flight.lateral_tolerance_m;
    fly["vertical_tolerance_m"] >> config.flight.vertical_tolerance_m;
    fly["landing_vertical_tolerance_m"] >> config.flight.landing_vertical_tolerance_m;
    fly["target_hold_seconds"] >> config.flight.hold_seconds;
    fly["forward_speed_mps"] >> config.flight.max_forward_speed_mps;
    fly["lateral_speed_mps"] >> config.flight.max_lateral_speed_mps;
    fly["vertical_speed_mps"] >> config.flight.max_vertical_speed_mps;
    fly["landing_speed_mps"] >> config.flight.landing_speed_mps;
    fly["landing_stop_height_m"] >> config.flight.landing_height_m;
    fly["position_gain"] >> config.flight.position_gain;
    fly["track_yaw_gain"] >> config.flight.track_yaw_gain;
    fly["track_yaw_max_radps"] >> config.flight.max_track_yaw_radps;
    fly["track_min_ellipse_ratio"] >> config.flight.preferred_ellipse_axis_ratio;
    if (!fly["front_observe_far_ellipse_ratio"].empty()) {
        fly["front_observe_far_ellipse_ratio"] >>
            config.flight.front_observe_far_ellipse_ratio;
    }
    if (!fly["front_observe_forward_speed_mps"].empty()) {
        fly["front_observe_forward_speed_mps"] >>
            config.flight.front_observe_forward_speed_mps;
    }
    if (!fly["front_observe_distance_m"].empty()) {
        fly["front_observe_distance_m"] >> config.flight.front_observe_distance_m;
    }
    if (!fly["front_stable_seconds"].empty()) {
        fly["front_stable_seconds"] >> config.flight.front_stable_seconds;
    }
    fly["shape_probe_speed_mps"] >> config.flight.shape_probe_speed_mps;
    fly["shape_probe_yaw_radps"] >> config.flight.shape_probe_yaw_radps;
    fly["shape_probe_interval_seconds"] >> config.flight.shape_probe_interval_seconds;
    fly["shape_probe_min_improvement"] >> config.flight.shape_probe_min_improvement;
    fly["track_lateral_deadband_m"] >> config.flight.track_lateral_deadband_m;
    fly["track_lateral_reverse_threshold_m"] >> config.flight.track_lateral_reverse_threshold_m;
    fly["track_lateral_damping_seconds"] >> config.flight.track_lateral_damping_seconds;
    fly["track_forward_damping_seconds"] >> config.flight.track_forward_damping_seconds;
    fly["track_hold_integral_gain"] >> config.flight.track_hold_integral_gain;
    fly["track_hold_integral_limit_mps"] >> config.flight.track_hold_integral_limit_mps;
    fly["vertical_gain"] >> config.flight.vertical_gain;
    float armor_enabled = 0.0f;
    fly["armor_enabled"] >> armor_enabled;
    config.flight.armor_enabled = armor_enabled > 0.5f;
    fly["armor_forward_offset_m"] >> config.flight.armor_forward_offset_m;
    fly["armor_upward_offset_m"] >> config.flight.armor_upward_offset_m;
    fly["armor_prepare_hold_seconds"] >> config.flight.armor_prepare_hold_seconds;
    fly["armor_ascent_height_m"] >> config.flight.armor_ascent_height_m;
    fly["armor_ascent_speed_mps"] >> config.flight.armor_ascent_speed_mps;
    fly["armor_ascent_timeout_seconds"] >> config.flight.armor_ascent_timeout_seconds;
    fly["armor_attack_speed_mps"] >> config.flight.armor_attack_speed_mps;
    fly["armor_attack_duration_seconds"] >> config.flight.armor_attack_duration_seconds;
    fly["armor_attack_timeout_seconds"] >> config.flight.armor_attack_timeout_seconds;
    fly["armor_retreat_distance_m"] >> config.flight.armor_retreat_distance_m;
    fly["armor_retreat_speed_mps"] >> config.flight.armor_retreat_speed_mps;
    fly["armor_max_lateral_speed_mps"] >> config.flight.armor_max_lateral_speed_mps;
    fly["armor_max_yaw_radps"] >> config.flight.armor_max_yaw_radps;
    fly["light_diameter_m"] >> config.light_diameter_m;
    camera["green_hue_min"] >> config.light.green_hue_min;
    camera["green_hue_max"] >> config.light.green_hue_max;
    camera["green_saturation_min"] >> config.light.green_saturation_min;
    camera["green_value_min"] >> config.light.green_value_min;
    camera["min_green_ratio"] >> config.light.min_green_ratio;
    camera["light_min_area"] >> config.light.min_area;
    camera["light_max_area"] >> config.light.max_area;
    camera["light_min_circularity"] >> config.light.min_circularity;
    camera["light_max_aspect_ratio_diff"] >> config.light.max_aspect_ratio_diff;
    cv::Mat dist_coeffs;
    camera["dist_coeffs"] >> dist_coeffs;
    if (dist_coeffs.empty()) return false;
    if (!readScaledCameraMatrix(camera, cv::Size(kOutputWidth, kOutputHeight), camera_matrix)) return false;
    config.focal_x_px = static_cast<float>(camera_matrix.at<double>(0, 0));
    config.focal_y_px = static_cast<float>(camera_matrix.at<double>(1, 1));
    config.principal_x_px = static_cast<float>(camera_matrix.at<double>(0, 2));
    config.principal_y_px = static_cast<float>(camera_matrix.at<double>(1, 2));
    return true;
}

VisionTarget makeTarget(const LightResult& light, const TestConfig& config) {
    VisionTarget target;
    if (!light.found || !std::isfinite(light.estimated_distance) ||
        light.estimated_distance <= 0.05f || light.estimated_distance > 20.0f) return target;
    const float ratio = std::max(0.01f, std::min(1.0f, light.ellipse_axis_ratio));
    const float distance = light.estimated_distance * std::sqrt(ratio);
    target.x_m = (light.center.x - config.principal_x_px) * distance / config.focal_x_px;
    target.y_m = (light.center.y - config.principal_y_px) * distance / config.focal_y_px;
    target.z_m = distance;
    target.ellipse_axis_ratio = ratio;
    target.valid = std::isfinite(target.x_m) && std::isfinite(target.y_m);
    return target;
}

bool waitForPreflight(Communicate& fc, int seconds) {
    const auto stable_duration = std::chrono::seconds(seconds);
    auto valid_since = std::chrono::steady_clock::time_point{};
    while (g_running.load()) {
        const FcState state = fc.readState();
        const auto now = std::chrono::steady_clock::now();
        if (state.heartbeat_valid && state.optical_flow_distance_valid) {
            if (valid_since == std::chrono::steady_clock::time_point{}) valid_since = now;
            if (now - valid_since >= stable_duration) return true;
        } else {
            if (valid_since != std::chrono::steady_clock::time_point{}) {
                std::cout << "[main] 心跳或光流中断，重新累计预检时间。\n";
            }
            valid_since = {};
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    return false;
}

const char* modeName(bool normal) {
    return normal ? "正常模式（切换 Offboard 后解锁）" : "测试模式（不切模式、不解锁，但发送速度设定值）";
}
}  // namespace

int main(int argc, char** argv) {
    bool normal_mode = false;
    if (argc == 2 && std::string(argv[1]) == "--normal") {
        normal_mode = true;
    } else if (argc > 1 && std::string(argv[1]) != "--test") {
        std::cerr << "用法：main_test [--test|--normal]\n";
        return 2;
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    TestConfig config;
    cv::Mat camera_matrix;
    if (!loadConfig(config, camera_matrix)) {
        std::cerr << "[main] 无法读取 config/fly_config.yaml 或 config/camera_config.yaml。\n";
        return 1;
    }
    std::cout << "[main] " << modeName(normal_mode) << '\n'
              << "[main] 引导灯目标距离=" << config.flight.target_distance_m
              << " 米，轴比目标=" << config.flight.preferred_ellipse_axis_ratio
              << "，圆弧横移速度=" << config.flight.shape_probe_speed_mps << " 米/秒。\n"
              << "[main] 注意：速度设定值会影响飞控，必须保留人工接管。\n";

    Camera camera;
    if (!camera.open(0, kSensorWidth, kSensorHeight, kSensorFps,
                     kOutputWidth, kOutputHeight)) {
        std::cerr << "[main] 相机打开失败：" << camera.lastError() << '\n';
        return 1;
    }
    if (!camera.configureExposureFromFile("config/camera_config.yaml")) {
        std::cerr << "[main] 相机曝光配置失败：" << camera.lastError() << '\n';
        camera.close();
        return 1;
    }
    if (!camera.usesHardwareScaledOutput()) {
        std::cerr << "[main] VPSS 硬件缩放不可用，停止测试。\n";
        camera.close();
        return 1;
    }

    Communicate fc;
    CommunicateConfig communication_config;
    // 两种模式都发送设定值：测试模式不主动切换飞控模式或解锁。
    communication_config.enable_motion = true;
    communication_config.device = config.serial_device;
    communication_config.baud = config.baud_rate;
    communication_config.send_rate_hz = config.send_rate_hz;
    if (!fc.init(communication_config)) {
        camera.close();
        return 1;
    }

    if (!fc.requestOpticalFlow(config.send_rate_hz, config.command_timeout_ms)) {
        std::cerr << "[main] 请求 OPTICAL_FLOW_RAD 失败，停止。\n";
        fc.shutdown();
        camera.close();
        return 1;
    }
    if (!waitForPreflight(fc, config.preflight_seconds)) {
        std::cerr << "[main] 心跳或光流未连续有效，停止。\n";
        fc.sendCommand(FcCommand{});
        fc.shutdown();
        camera.close();
        return 1;
    }

    if (normal_mode) {
        // 通信线程已经持续发送零速度设定值，先切 Offboard，再解锁。
        if (!fc.setOffboard(config.command_timeout_ms)) {
            std::cerr << "[main] 切换 Offboard 失败，停止。\n";
            fc.sendCommand(FcCommand{});
            fc.shutdown();
            camera.close();
            return 1;
        }
        if (!fc.arm(config.command_timeout_ms)) {
            std::cerr << "[main] 解锁失败，停止。\n";
            fc.sendCommand(FcCommand{});
            fc.shutdown();
            camera.close();
            return 1;
        }
        std::cout << "[main] Offboard 和解锁成功，开始执行状态机。\n";
    } else {
        std::cout << "[main] 测试模式：跳过 Offboard 和解锁。\n";
    }

    FlightStateMachine state_machine(config.flight);
    cv::Mat frame;
    FlightState last_state = state_machine.state();
    auto last_log = std::chrono::steady_clock::now();
    auto fps_window_start = last_log;
    unsigned int fps_frames = 0;
    bool disarm_attempted = false;

    while (g_running.load() && fc.isOpen()) {
        const auto now = std::chrono::steady_clock::now();
        if (!camera.readBgr(frame, 500)) {
            std::cerr << "[main] 相机取帧失败，进入保护状态。\n";
            fc.sendCommand(FcCommand{});
            break;
        }

        if (frame.cols != kOutputWidth || frame.rows != kOutputHeight) {
            std::cerr << "[main] VPSS 输出尺寸异常：" << frame.cols << "x" << frame.rows << '\n';
            fc.sendCommand(FcCommand{});
            break;
        }
        const LightResult detection = detectLight(frame, config.light, config.light_diameter_m,
                                                  config.focal_x_px);
        const VisionTarget target = makeTarget(detection, config);

        const FcState flight_state = fc.readState();
        if (normal_mode && (!flight_state.heartbeat_valid ||
                            !flight_state.offboard_mode ||
                            !flight_state.armed)) {
            // 正常模式下，飞控离开 Offboard 或失去解锁状态时立即停止
            // 视觉控制；通信线程仍会在超时后继续发送零速度。
            std::cerr << "[main] 飞控状态异常（心跳/Offboard/解锁失效），停止运动控制。\n";
            fc.sendCommand(FcCommand{});
            break;
        }
        const FcCommand command = state_machine.update(flight_state, target, now);
        fc.sendCommand(command);
        ++fps_frames;

        if (command.land_done && normal_mode && !disarm_attempted) {
            // 只有正常模式允许自动停桨；测试模式即使进入 FINISHED 也不
            // 发送解锁/停桨命令，避免误操作实机。此时通信线程仍持续发送零速度。
            disarm_attempted = true;
            std::cout << "[main] 光流高度达到停桨阈值，发送强制停桨命令。\n";
            if (!fc.disarm(config.command_timeout_ms, true)) {
                std::cerr << "[main] 停桨命令未被飞控确认，请立即人工接管。\n";
            }
        }

        if (state_machine.state() != last_state) {
            std::cout << "[main] 状态切换：" << state_machine.stateName() << '\n';
            last_state = state_machine.state();
        }
        if (now - last_log >= std::chrono::seconds(1)) {
            const double fps_elapsed = std::chrono::duration<double>(now - fps_window_start).count();
            const double fps = fps_elapsed > 0.0 ? fps_frames / fps_elapsed : 0.0;
            std::cout << "[诊断] 状态=" << state_machine.stateName()
                      << " 心跳=" << flight_state.heartbeat_valid
                      << " 解锁=" << flight_state.armed
                      << " Offboard=" << flight_state.offboard_mode
                      << " 相对高度=" << (flight_state.height_valid ? flight_state.height_m : -1.0f)
                      << " 光流距离=" << (flight_state.optical_flow_distance_valid ? flight_state.optical_flow_distance_m : -1.0f)
                      << " 横向速度=" << command.vy
                      << " 偏航速度=" << command.vyaw
                      << " 视觉FPS=" << fps
                      << " 灯识别=" << target.valid
                      << " 轴比=" << (target.valid ? target.ellipse_axis_ratio : 0.0f)
                      << " Armor 攻击=" << (state_machine.diagnostics().armor_active ? "进行中" : "未进行")
                      << " 预升=" << (state_machine.diagnostics().armor_ascent_active ? "进行中" : "未进行")
                      << " 预升时间=" << state_machine.diagnostics().armor_ascent_elapsed_seconds
                      << " 秒"
                      << " 已升高度=" << state_machine.diagnostics().armor_ascent_progress_m
                      << " 米"
                      << " 攻击时间=" << state_machine.diagnostics().armor_attack_elapsed_seconds
                      << " 秒"
                      << " 后退保护="
                      << (state_machine.diagnostics().armor_retreat_active ? "进行中" : "未进行")
                      << " 绿色占比=" << detection.green_ratio
                      << " 圆度=" << detection.circularity
                      << " 外接框=" << detection.bounding_box.width << "x" << detection.bounding_box.height
                      << " 灯中心偏差(x/y m)=" << (target.valid ? target.x_m : 0.0f) << "/"
                      << (target.valid ? target.y_m : 0.0f)
                      << " 距离=" << (target.valid ? target.z_m : -1.0f)
                      << " 指令(vx/vy/vz/yaw)=" << command.vx << "/" << command.vy << "/"
                      << command.vz << "/" << command.vyaw << '\n';
            last_log = now;
            fps_window_start = now;
            fps_frames = 0;
        }
        if (state_machine.terminal()) {
            fc.sendCommand(FcCommand{});
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    fc.sendCommand(FcCommand{});
    fc.shutdown();
    camera.close();
    return 0;
}
