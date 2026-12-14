#include "camera.hpp"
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
bool waitForPreflight(Communicate& fc, int seconds, int timeout_ms) {
    const auto stable_duration = std::chrono::seconds(seconds);
    auto valid_since = std::chrono::steady_clock::time_point{};
    const auto deadline = std::chrono::steady_clock::now() + stable_duration +
                          std::chrono::milliseconds(timeout_ms);
    while (g_running.load() && fc.isOpen()) {
        const FcState state = fc.readState();
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) return false;
        if (state.hasPreflightTelemetry()) {
            if (valid_since == std::chrono::steady_clock::time_point{}) valid_since = now;
            if (now - valid_since >= stable_duration) return true;
        } else {
            if (valid_since != std::chrono::steady_clock::time_point{}) {
                std::cout << "[main] 心跳、光流、本地位置或航向中断，重新累计预检时间。\n";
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

    RuntimeConfig config;
    if (!loadRuntimeConfig("config/fly_config.yaml", "config/camera_config.yaml",
                           "config/armor_config.yaml", config)) {
        std::cerr << "[main] 无法读取 config/fly_config.yaml 或 config/camera_config.yaml。\n";
        return 1;
    }
    std::cout << "[main] " << modeName(normal_mode) << '\n'
              << "[main] 引导灯目标距离=" << config.flight.target_distance_m
              << " 米，轴比目标=" << config.flight.preferred_ellipse_axis_ratio
              << "，引导灯下移比例=" << config.light_target_y_offset_ratio << "。\n"
              << "[main] 注意：速度设定值会影响飞控，必须保留人工接管。\n";

    Camera camera;
    if (!camera.open(0, kSensorWidth, kSensorHeight, kSensorFps,
                     kOutputWidth, kOutputHeight)) {
        std::cerr << "[main] 相机打开失败：" << camera.lastError() << '\n';
        return 1;
    }
    // SDK 会在打开相机时安装信号处理函数，飞控通信启动前需重新注册。
    if (std::signal(SIGINT, onSignal) == SIG_ERR ||
        std::signal(SIGTERM, onSignal) == SIG_ERR) {
        std::cerr << "[main] 无法注册退出信号处理函数。\n";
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
    if (!fc.init(config.communication, &g_running)) {
        camera.close();
        return 1;
    }

    if (!fc.requestOpticalFlow(config.communication.send_rate_hz, config.communication.command_timeout_ms)) {
        std::cerr << "[main] 请求 OPTICAL_FLOW_RAD 失败，停止。\n";
        fc.shutdown();
        camera.close();
        return 1;
    }
    if (!fc.requestLocalPosition(config.communication.send_rate_hz,
                                 config.communication.command_timeout_ms)) {
        std::cerr << "[main] 请求本地位置或航向失败，停止。\n";
        fc.shutdown(); camera.close(); return 1;
    }
    if (!waitForPreflight(fc, config.preflight_stable_seconds,
                           config.communication.command_timeout_ms)) {
        std::cerr << "[main] 心跳、光流、本地位置或航向未连续有效，停止。\n";
        fc.sendCommand(FcCommand{});
        fc.shutdown();
        camera.close();
        return 1;
    }

    if (normal_mode) {
        // 通信线程已经持续发送零速度设定值，先切 Offboard，再解锁。
        if (!fc.setOffboard(config.communication.command_timeout_ms)) {
            std::cerr << "[main] 切换 Offboard 失败，停止。\n";
            fc.sendCommand(FcCommand{});
            fc.shutdown();
            camera.close();
            return 1;
        }
        if (!fc.arm(config.communication.command_timeout_ms)) {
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
    LightTracker light_tracker;
    ArmorTracker armor_tracker;
    cv::Mat frame;
    FlightState last_state = state_machine.state();
    auto last_log = std::chrono::steady_clock::now();
    unsigned int fps_frames = 0;
    int exit_code = 1;

    while (g_running.load() && fc.isOpen()) {
        const auto loop_start = std::chrono::steady_clock::now();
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
        LightResult detection;
        const auto observation_at = std::chrono::steady_clock::now();
        if (state_machine.state() == FlightState::Takeoff ||
            state_machine.state() == FlightState::Search ||
            state_machine.state() == FlightState::Track ||
            state_machine.state() == FlightState::ArmorAlign ||
            (state_machine.state() == FlightState::FlyForward && !state_machine.passageCommitted())) {
            detection = light_tracker.detect(frame, config.light, config.light_diameter_m,
                                    config.focal_x_px);
        }
        const VisionTarget target = makeVisionTarget(detection, config);
        ArmorTarget armor_target;
        if (state_machine.needsArmorObservation()) {
            armor_target = makeArmorTarget(
                armor_tracker.detect(frame, config.armor, observation_at,
                                     config.flight.armor.max_sample_gap_seconds),
                frame.size(), config.camera_matrix, config.dist_coeffs,
                config.armor_target_y_offset_ratio);
        }

        const FcState flight_state = fc.readState();
        if (!g_running.load() || !fc.isOpen()) break;
        if (normal_mode && (!flight_state.heartbeat_valid ||
                            !flight_state.offboard_mode ||
                            !flight_state.armed)) {
            // 正常模式下，飞控离开 Offboard 或失去解锁状态时立即停止
            // 视觉控制；通信线程仍会在超时后继续发送零速度。
            std::cerr << "[main] 飞控状态异常（心跳/Offboard/解锁失效），停止运动控制。\n";
            fc.sendCommand(FcCommand{});
            break;
        }
        const auto now = std::chrono::steady_clock::now();
        const FcCommand command = state_machine.update(flight_state, target, now, armor_target);
        fc.sendCommand(command);
        ++fps_frames;

        if (command.land_done && normal_mode) {
            // 只有正常模式允许自动停桨；测试模式即使进入 FINISHED 也不
            // 发送解锁/停桨命令，避免误操作实机。此时通信线程仍持续发送零速度。
            std::cout << "[main] 光流高度达到停桨阈值，发送强制停桨命令。\n";
            if (!fc.disarm(config.communication.command_timeout_ms, true)) {
                std::cerr << "[main] 停桨命令未被飞控确认，请立即人工接管。\n";
                break;
            }
        }

        if (state_machine.state() != last_state) {
            std::cout << "[main] 状态切换：" << state_machine.stateName() << '\n';
            last_state = state_machine.state();
        }
        if (now - last_log >= std::chrono::seconds(1)) {
            const double fps_elapsed = std::chrono::duration<double>(now - last_log).count();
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
                      << " 圆周半径=" << state_machine.diagnostics().shape_probe_radius_m
                      << " 圆周实际角速度=" << state_machine.diagnostics().shape_probe_angular_speed_radps
                      << " 圆周切向速度=" << state_machine.diagnostics().shape_probe_speed_mps
                      << " 圆周yaw前馈=" << state_machine.diagnostics().shape_probe_yaw_radps
                      << " Armor识别=" << armor_target.valid
                      << " Armor水平视线偏差(deg)=" << armor_target.bearing_error_rad * 180.0 / CV_PI
                      << " Armor垂直视线偏差(deg)=" << armor_target.elevation_error_rad * 180.0 / CV_PI
                      << " Armor中心偏差(px)=" << armor_target.error_x_px << "/" << armor_target.error_y_px
                      << " Armor调整时间=" << state_machine.diagnostics().armor.elapsed_seconds
                      << " Armor丢失时间=" << state_machine.diagnostics().armor.loss_seconds
                      << " 直线运动时间=" << state_machine.diagnostics().motion_elapsed_seconds
                      << " 后退已行距离=" << state_machine.diagnostics().retreat_travelled_m
                      << " 后退剩余距离=" << state_machine.diagnostics().retreat_remaining_m
                      << " 后退超时=" << state_machine.diagnostics().retreat_timed_out
                      << " 绿色占比=" << detection.green_ratio
                      << " 圆度=" << detection.circularity
                      << " 外接框=" << detection.bounding_box.width << "x" << detection.bounding_box.height
                      << " 灯中心偏差(x/y m)=" << (target.valid ? target.x_m : 0.0f) << "/"
                      << (target.valid ? target.y_m : 0.0f)
                      << " 距离=" << (target.valid ? target.z_m : -1.0f)
                      << " 指令(vx/vy/vz/yaw)=" << command.vx << "/" << command.vy << "/"
                      << command.vz << "/" << command.vyaw << '\n';
            last_log = now;
            fps_frames = 0;
        }
        if (state_machine.terminal()) {
            if (state_machine.state() == FlightState::Finished) exit_code = 0;
            break;
        }
        std::this_thread::sleep_until(loop_start +
            std::chrono::duration<double>(1.0 / config.communication.send_rate_hz));
    }

    fc.sendCommand(FcCommand{});
    fc.shutdown();
    camera.close();
    return exit_code;
}
