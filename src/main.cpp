#include "camera.hpp"
#include "communicate.hpp"
#include "light_detector.hpp"
#include "state_machine.hpp"
#include "video_recorder.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iostream>
#include <iomanip>
#include <sstream>
#include <string>
#include <thread>

namespace {
constexpr int kSensorWidth = 1280;
constexpr int kSensorHeight = 720;
constexpr int kSensorFps = 60;
constexpr int kImageWidth = 320;
constexpr int kImageHeight = 180;
std::atomic<bool> g_running{true};

void handleSignal(int) { g_running.store(false); }

bool waitForPreflight(Communicate& fc, int seconds, int timeout_ms) {
    auto valid_since = std::chrono::steady_clock::time_point{};
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(seconds) +
                          std::chrono::milliseconds(timeout_ms);
    while (g_running.load() && fc.isOpen()) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) return false;
        const FcState state = fc.readState();
        if (state.hasPreflightTelemetry()) {
            if (valid_since == std::chrono::steady_clock::time_point{}) valid_since = now;
            if (now - valid_since >= std::chrono::seconds(seconds)) return true;
        } else {
            valid_since = {};
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    return false;
}

void drawRecordingFrame(cv::Mat& annotated,
                        const LightResult& light,
                        const ArmorResult& armor,
                        const VisionTarget& target,
                        const FcState& flight,
                        const FcCommand& command,
                        const FlightStateMachine& state_machine,
                        const RuntimeConfig& config) {
    if (light.found) {
        cv::rectangle(annotated, light.bounding_box, cv::Scalar(0, 255, 0), 2);
        cv::drawMarker(annotated, light.center, cv::Scalar(0, 0, 255),
                       cv::MARKER_CROSS, 13, 2);
        cv::drawMarker(annotated, cv::Point(annotated.cols / 2,
                       cvRound(annotated.rows * (0.5f + config.light_target_y_offset_ratio))),
                       cv::Scalar(255, 255, 255), cv::MARKER_CROSS, 7, 1);
    }
    const bool armor_stage = state_machine.state() == FlightState::ArmorAlign ||
                             state_machine.state() == FlightState::ArmorAttack;
    if (armor.found && armor.corners.size() == 4) {
        for (std::size_t i = 0; i < armor.corners.size(); ++i) {
            cv::line(annotated, armor.corners[i], armor.corners[(i + 1) % 4],
                     cv::Scalar(255, 255, 0), 1, cv::LINE_AA);
        }
        cv::drawMarker(annotated, armor.pixel_center, cv::Scalar(0, 0, 255),
                       cv::MARKER_CROSS, 9, 1);
    }
    if (armor_stage) {
        cv::drawMarker(annotated,
                       cv::Point(annotated.cols / 2,
                                 cvRound(annotated.rows *
                                         (0.5f + config.armor_target_y_offset_ratio))),
                       cv::Scalar(255, 255, 255), cv::MARKER_CROSS, 7, 1);
    }
    if (!config.record_overlay) return;

    const float height = flight.height_valid
                             ? flight.height_m
                             : (flight.optical_flow_distance_valid
                                    ? flight.optical_flow_distance_m
                                    : -1.0f);
    const StateMachineDiagnostics& diagnostics = state_machine.diagnostics();
    std::ostringstream text;
    text << std::fixed << std::setprecision(2);
    const std::string state_line = std::string("State: ") + state_machine.stateName() +
        (armor_stage ? (armor.found ? " ARMOR: FOUND" : " ARMOR: LOST")
                     : (target.valid ? " LIGHT: FOUND" : " LIGHT: LOST"));
    if (armor_stage) {
        text << "Center: " << armor.pixel_center.x << "/" << armor.pixel_center.y << "px";
    } else {
        text << "Distance: " << (target.valid ? target.z_m : -1.0f)
             << "m Axis: " << (target.valid ? target.ellipse_axis_ratio : 0.0f);
    }
    const std::string target_line = text.str();
    text.str("");
    text.clear();
    if (armor_stage) {
        const float target_y = annotated.rows *
            (0.5f + config.armor_target_y_offset_ratio);
        text << "Offset: " << (armor.found ? armor.pixel_center.x - annotated.cols * 0.5f : 0.0f)
             << "/" << (armor.found ? armor.pixel_center.y - target_y : 0.0f)
             << "px Height: " << height << "m";
    } else {
        text << "Offset X/Y: " << (target.valid ? target.x_m : 0.0f) << "/"
             << (target.valid ? target.y_m : 0.0f) << "m Height: " << height << "m";
    }
    const std::string position_line = text.str();
    text.str("");
    text.clear();
    text << std::fixed << std::setprecision(2)
         << "Cmd vx/vy/vz/yaw: " << command.vx << "/" << command.vy << "/"
         << command.vz << "/" << command.vyaw;
    const std::string command_line = text.str();
    text.str("");
    text.clear();
    if (armor_stage) {
        text << "Center: " << (diagnostics.armor.centered ? "IN" : "OUT")
             << " Elapsed: " << diagnostics.armor.elapsed_seconds << "s";
    } else if (diagnostics.shape_probe_active) {
        text << "Orbit R/w/v: " << diagnostics.shape_probe_radius_m << "/"
             << diagnostics.shape_probe_angular_speed_radps << "/"
             << diagnostics.shape_probe_speed_mps;
    } else {
        text << "Shape avg/required: " << diagnostics.average_shape_ratio << "/"
             << diagnostics.required_shape_ratio;
    }
    const std::string shape_line = text.str();

    constexpr int panel_height = 54;
    constexpr int line_height = 12;
    cv::Mat panel = annotated.rowRange(std::max(0, annotated.rows - panel_height), annotated.rows);
    cv::Mat overlay = cv::Mat::zeros(panel.size(), panel.type());
    constexpr int text_y = 10;
    constexpr double font_scale = 0.27;
    const cv::Scalar white(245, 245, 245);
    cv::putText(overlay, state_line + "  " + target_line,
                cv::Point(3, text_y), cv::FONT_HERSHEY_SIMPLEX,
                font_scale, cv::Scalar(0, 255, 255), 1, cv::LINE_AA);
    cv::putText(overlay, position_line, cv::Point(3, text_y + line_height),
                cv::FONT_HERSHEY_SIMPLEX, font_scale, white, 1, cv::LINE_AA);
    cv::putText(overlay, command_line, cv::Point(3, text_y + line_height * 2),
                cv::FONT_HERSHEY_SIMPLEX, font_scale, white, 1, cv::LINE_AA);
    cv::putText(overlay, shape_line, cv::Point(3, text_y + line_height * 3),
                cv::FONT_HERSHEY_SIMPLEX, font_scale, white, 1, cv::LINE_AA);
    cv::addWeighted(overlay, 0.62, panel, 0.38, 0.0, panel);
}
}  // namespace

int main(int argc, char** argv) {
    bool normal_mode = false;
    std::string config_dir = "config";
    std::string config_path;
    for (int i = 1; i < argc; ++i) {
        const std::string arg(argv[i]);
        if (arg == "--normal") normal_mode = true;
        else if (arg == "--test") normal_mode = false;
        else if ((arg == "--config" || arg == "--config-dir") && i + 1 < argc &&
                 argv[i + 1][0] != '\0' && std::string(argv[i + 1]).rfind("--", 0) != 0) {
            if (arg == "--config-dir") config_dir = argv[++i];
            else config_path = argv[++i];
        }
        else {
            std::cerr << "用法：main [--test|--normal] [--config-dir 配置目录] [--config 飞行配置文件]\n";
            return 2;
        }
    }

    // 所有配置文件共用指定目录；--config 可以单独指定飞行配置。
    const std::string config_prefix = config_dir.back() == '/' ? config_dir : config_dir + '/';
    if (config_path.empty()) config_path = config_prefix + "fly_config.yaml";
    const std::string camera_config_path = config_prefix + "camera_config.yaml";
    const std::string armor_config_path = config_prefix + "armor_config.yaml";

    RuntimeConfig config;
    if (!loadRuntimeConfig(config_path, camera_config_path, armor_config_path, config)) return 2;
    std::cout << "[主程序] " << (normal_mode ? "正常模式" : "测试模式（不切模式、不解锁、不停桨）") << '\n'
              << "[主程序] 目标距离=" << config.flight.target_distance_m << " 米，灯外径="
              << config.light_diameter_m << " 米，停桨高度=" << config.flight.landing_height_m << " 米。\n";
    std::cout << "[主程序] 引导灯大致正对且 Armor 可见后调整二维中心，中心容差="
              << config.flight.armor.center_tolerance_px
              << " 像素；当前中心、短时预测中心和机体余速同时满足，并经连续多帧确认后进入 FLY_FORWARD。\n"
              << "[主程序] 引导灯目标像素=(160,"
              << kImageHeight * (0.5f + config.light_target_y_offset_ratio)
              << ")，距离容差=" << config.flight.distance_tolerance_m
              << " 米，Armor 阶段通过 yaw 和升降调整画面中心。\n"
              << "[主程序] 圆周设定角速度=" << config.flight.shape_probe_angular_speed_radps
              << " 弧度/秒。\n"
              << "[配置] 灯条配置=" << armor_config_path << "\n";
    std::cout << "[主程序] 前飞速度=" << config.flight.advance_speed_mps
              << " 米/秒，前飞时间=" << config.flight.advance_duration_seconds
              << " 秒，后退距离=" << config.flight.retreat_distance_m << " 米。\n";

    Camera camera;
    if (!camera.open(0, kSensorWidth, kSensorHeight, kSensorFps, kImageWidth, kImageHeight)) {
        std::cerr << "[相机] 打开失败：" << camera.lastError() << '\n';
        return 1;
    }
    // SDK 会在打开相机时安装信号处理函数，飞控通信启动前需重新注册。
    if (std::signal(SIGINT, handleSignal) == SIG_ERR ||
        std::signal(SIGTERM, handleSignal) == SIG_ERR) {
        std::cerr << "[主程序] 无法注册退出信号处理函数。\n";
        return 1;
    }
    if (!camera.configureExposureFromFile(camera_config_path)) {
        std::cerr << "[相机] 曝光配置失败：" << camera.lastError() << '\n';
        camera.close();
        return 1;
    }
    if (!camera.usesHardwareScaledOutput()) {
        std::cerr << "[相机] VPSS 硬件缩放未启用；为避免静默回退到高负载 CPU 缩放，停止启动。"
                  << "请检查前面的 VPSS 初始化错误并确认上次进程已完整退出。\n";
        camera.close();
        return 1;
    }
    std::cout << "[相机] 使用 VPSS 硬件缩放输出 " << kImageWidth << "x" << kImageHeight << '\n';
    Communicate fc;
    if (!fc.init(config.communication, &g_running)) {
        camera.close();
        return 1;
    }
    if (!fc.requestOpticalFlow(config.communication.send_rate_hz, config.communication.command_timeout_ms)) {
        std::cerr << "[飞控] 请求光流数据失败，停止任务。\n";
        fc.shutdown(); camera.close(); return 1;
    }
    if (!fc.requestLocalPosition(config.communication.send_rate_hz,
                                 config.communication.command_timeout_ms)) {
        std::cerr << "[飞控] 请求本地位置或航向数据失败，停止任务。\n";
        fc.shutdown(); camera.close(); return 1;
    }
    if (!waitForPreflight(fc, config.preflight_stable_seconds,
                           config.communication.command_timeout_ms)) {
        std::cerr << "[飞控] 心跳、光流、本地位置和航向未能连续通过预检。\n";
        fc.sendCommand(FcCommand{}); fc.shutdown(); camera.close(); return 1;
    }
    VideoRecorder recorder;
    if (config.record_video && !recorder.start("armor_flight.h264",
                                               kImageWidth, kImageHeight,
                                               config.communication.send_rate_hz)) {
        std::cerr << "[内录] 初始化失败，停止启动飞行任务。\n";
        fc.sendCommand(FcCommand{}); fc.shutdown(); camera.close(); return 1;
    }
    if (normal_mode) {
        if (!fc.setOffboard(config.communication.command_timeout_ms) ||
            !fc.arm(config.communication.command_timeout_ms)) {
            std::cerr << "[飞控] 切换 Offboard 或解锁失败；保持零速度并退出。\n";
            fc.sendCommand(FcCommand{}); fc.shutdown(); camera.close(); return 1;
        }
    }

    FlightStateMachine state_machine(config.flight);
    LightTracker light_tracker;
    ArmorTracker armor_tracker;
    cv::Mat frame;
    auto last_log = std::chrono::steady_clock::now();
    unsigned int fps_frame_count = 0;
    FlightState last_state = state_machine.state();
    int exit_code = 1;
    const auto loop_period = std::chrono::duration<double>(1.0 / config.communication.send_rate_hz);

    while (g_running.load() && fc.isOpen()) {
        const auto loop_start = std::chrono::steady_clock::now();
        if (!camera.readBgr(frame, 500)) {
            std::cerr << "[相机] 取帧失败，停止非零运动指令。\n";
            fc.sendCommand(FcCommand{});
            break;
        }
        if (frame.cols != kImageWidth || frame.rows != kImageHeight) {
            std::cerr << "[相机] VPSS 输出尺寸异常：" << frame.cols << "x" << frame.rows
                      << "，停止处理以避免错误尺度下的识别和距离估算。\n";
            fc.sendCommand(FcCommand{});
            break;
        }
        LightResult light;
        const auto observation_at = std::chrono::steady_clock::now();
        if (state_machine.needsGuideObservation()) {
            light = light_tracker.detect(frame, config.light, config.light_diameter_m,
                                         config.focal_x_px);
        }
        const VisionTarget target = makeVisionTarget(light, config);
        ArmorResult armor_result;
        ArmorTarget armor_target;
        if (state_machine.needsArmorObservation()) {
            armor_result = armor_tracker.detect(frame, config.armor, observation_at,
                                                config.flight.armor.max_sample_gap_seconds);
            armor_target = makeArmorTarget(armor_result, frame.size(), config.camera_matrix,
                                          config.dist_coeffs, config.armor_target_y_offset_ratio,
                                          state_machine.state() != FlightState::FlyForward &&
                                          state_machine.state() != FlightState::ArmorAttack);
        }
        const FcState flight = fc.readState();
        if (!g_running.load() || !fc.isOpen()) break;
        if (normal_mode && (!flight.heartbeat_valid || !flight.offboard_mode || !flight.armed)) {
            std::cerr << "[飞控] 心跳、Offboard 或解锁状态异常，立即发送零速度。\n";
            fc.sendCommand(FcCommand{});
            break;
        }
        const auto now = std::chrono::steady_clock::now();
        ++fps_frame_count;
        const FcCommand command = state_machine.update(flight, target, now, armor_target);
        fc.sendCommand(command);
        if (config.record_video) {
            // 识别和控制已经完成，录像队列在提交时单独复制这一帧。
            drawRecordingFrame(frame, light, armor_result, target, flight, command, state_machine, config);
            recorder.submit(frame);
        }
        if (command.land_done && normal_mode) {
            std::cout << "[降落] 达到配置停桨高度，发送 PX4 强制解除武装命令。\n";
            if (!fc.disarm(config.communication.command_timeout_ms, true)) {
                std::cerr << "[安全] 停桨未获飞控确认，请立即人工接管。\n";
                break;
            }
        }
        if (state_machine.state() != last_state) {
            std::cout << "[状态] " << state_machine.stateName() << '\n';
            last_state = state_machine.state();
        }
        if (now - last_log >= std::chrono::duration<float>(config.log_interval_seconds)) {
            const double elapsed_seconds = std::chrono::duration<double>(now - last_log).count();
            const double actual_fps = elapsed_seconds > 0.0
                                          ? fps_frame_count / elapsed_seconds
                                          : 0.0;
            const StateMachineDiagnostics& diagnostics = state_machine.diagnostics();
            std::cout << "[遥测] 状态=" << state_machine.stateName()
                      << " 灯=" << (target.valid ? "已识别" : "未识别")
                      << " 距离=" << (target.valid ? target.z_m : -1.0f) << " 米"
                      << " 椭圆轴比=" << (target.valid ? target.ellipse_axis_ratio : 0.0f)
                      << " 平均轴比=" << diagnostics.average_shape_ratio
                      << " 要求轴比=" << diagnostics.required_shape_ratio
                      << " 目标偏差(x/y)="
                      << (target.valid ? target.x_m - config.flight.guide_ray_x * target.z_m : 0.0f)
                      << "/" << (target.valid ? target.y_m - config.flight.guide_ray_y * target.z_m : 0.0f)
                      << " 米"
                      << " 高度=" << (flight.optical_flow_distance_valid ? flight.optical_flow_distance_m : -1.0f)
                      << " 米 帧率=" << actual_fps << " FPS"
                      << " 正面观察=" << (diagnostics.front_alignment_active ? "进行中" : "未进行")
                      << " 正面完成=" << (diagnostics.front_alignment_complete ? "是" : "否")
                      << " 正面稳定=" << diagnostics.front_stable_elapsed_seconds << " 秒"
                      << " Armor切换距离=" << diagnostics.armor_switch_distance_m << " 米"
                      << " Armor切换条件=" << (diagnostics.armor_switch_distance_reached ? "满足" : "未满足")
                      << " 圆弧探测=" << (diagnostics.shape_probe_active ? "进行中" : "未进行")
                      << " 圆弧方向=" << (diagnostics.shape_probe_direction > 0 ? "左" : "右")
                      << " 圆周半径=" << diagnostics.shape_probe_radius_m
                      << " 圆周实际角速度=" << diagnostics.shape_probe_angular_speed_radps
                      << " 圆周切向速度=" << diagnostics.shape_probe_speed_mps
                      << " 圆周yaw前馈=" << diagnostics.shape_probe_yaw_radps
                      << " Armor灯条=" << (armor_result.found ? "已识别" : "未识别")
                      << " Armor观测=" << (armor_target.valid ? "有效" : "无效")
                      << " Armor中心偏差(px)=" << armor_target.error_x_px << "/" << armor_target.error_y_px
                      << " Armor滤波偏差(px)=" << diagnostics.armor.filtered_x_px << "/"
                      << diagnostics.armor.filtered_y_px
                      << " Armor中心满足=" << diagnostics.armor.centered
                      << " Armor水平视线偏差(deg)=" << armor_target.bearing_error_rad * 180.0 / CV_PI
                      << " Armor垂直视线偏差(deg)=" << armor_target.elevation_error_rad * 180.0 / CV_PI
                      << " Armor调整时间=" << diagnostics.armor.elapsed_seconds
                      << " Armor丢失时间=" << diagnostics.armor.loss_seconds
                      << " Armor调整超时=" << diagnostics.armor.timed_out
                      << " Armor丢失超时=" << diagnostics.armor.target_lost
                      << " Armor准备完成=" << diagnostics.armor.complete
                      << " 本地位置有效=" << flight.local_position_valid
                      << " 本地位置(x/y/z)=" << flight.local_x_m << "/" << flight.local_y_m << "/" << flight.local_z_m
                      << " 航向有效=" << flight.heading_valid
                      << " 直线运动时间=" << diagnostics.motion_elapsed_seconds
                      << " 俯冲上升=" << diagnostics.armor_ascent_active
                      << " 上升时间=" << diagnostics.armor_ascent_elapsed_seconds
                      << " 上升进度=" << diagnostics.armor_ascent_progress_m
                      << " 俯冲撞击=" << diagnostics.armor_attack_active
                      << " 撞击时间=" << diagnostics.armor_attack_elapsed_seconds
                      << " 俯冲后退=" << diagnostics.armor_retreat_active
                      << " 后退已行距离=" << diagnostics.retreat_travelled_m
                      << " 后退剩余距离=" << diagnostics.retreat_remaining_m
                      << " 后退超时=" << diagnostics.retreat_timed_out
                      << " 指令(vx/vy/vz/yaw)=" << command.vx << "/" << command.vy << "/"
                      << command.vz << "/" << command.vyaw << '\n';
            fps_frame_count = 0;
            last_log = now;
        }
        if (state_machine.terminal()) {
            if (state_machine.state() == FlightState::Finished) exit_code = 0;
            break;
        }
        std::this_thread::sleep_until(loop_start + loop_period);
    }
    fc.sendCommand(FcCommand{});
    fc.shutdown();
    recorder.close();
    camera.close();
    return exit_code;
}
