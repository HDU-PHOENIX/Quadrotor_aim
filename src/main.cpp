#include "camera.hpp"
#include "camera_intrinsics.hpp"
#include "communicate.hpp"
#include "light_detector.hpp"
#include "state_machine.hpp"
#include "video_recorder.hpp"
#include "armor_detector.hpp"
#include "aim_armor.hpp"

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
constexpr int kTargetLoopHz = 20;
std::atomic<bool> g_running{true};

void handleSignal(int) { g_running.store(false); }

struct RuntimeConfig {
    CommunicateConfig communication;
    StateMachineConfig flight;
    LightDetectorParams light;
    ArmorParams armor;
    int preflight_stable_seconds = 5;
    float light_diameter_m = 0.055f;
    float focal_x_px = 0.0f;
    float focal_y_px = 0.0f;
    float principal_x_px = 0.0f;
    float principal_y_px = 0.0f;
    float log_interval_seconds = 2.0f;
    bool record_video = false;
    bool record_overlay = false;
    bool armor_vision_mode = false;
    float armor_vision_acquire_timeout_seconds = 2.0f;
};

bool readNumber(const cv::FileStorage& file, const char* key, float& value) {
    const cv::FileNode node = file[key];
    if (node.empty()) return false;
    node >> value;
    return std::isfinite(value);
}

bool loadConfig(const std::string& fly_path, const std::string& camera_path,
                const std::string& armor_path, RuntimeConfig& config) {
    cv::FileStorage fly(fly_path, cv::FileStorage::READ);
    if (!fly.isOpened()) {
        std::cerr << "[配置] 无法打开飞行配置文件：" << fly_path << '\n';
        return false;
    }

    std::string device;
    fly["serial_device"] >> device;
    if (!device.empty()) config.communication.device = device;
    fly["baud_rate"] >> config.communication.baud;
    fly["send_rate_hz"] >> config.communication.send_rate_hz;
    fly["message_timeout_ms"] >> config.communication.command_timeout_ms;
    fly["preflight_stable_seconds"] >> config.preflight_stable_seconds;
    float record_video = 0.0f;
    if (!readNumber(fly, "record_video", record_video)) record_video = 0.0f;
    if (record_video != 0.0f && record_video != 1.0f) {
        std::cerr << "[配置] record_video 只能填写 0 或 1。\n";
        return false;
    }
    config.record_video = record_video > 0.5f;
    float record_overlay = 0.0f;
    if (!readNumber(fly, "record_overlay", record_overlay)) record_overlay = 0.0f;
    if (record_overlay != 0.0f && record_overlay != 1.0f) {
        std::cerr << "[配置] record_overlay 只能填写 0 或 1。\n";
        return false;
    }
    config.record_overlay = record_overlay > 0.5f;

    bool ok = true;
    ok &= readNumber(fly, "takeoff_height_m", config.flight.takeoff_height_m);
    ok &= readNumber(fly, "takeoff_speed_mps", config.flight.takeoff_speed_mps);
    ok &= readNumber(fly, "search_height_m", config.flight.search_height_m);
    ok &= readNumber(fly, "height_tolerance_m", config.flight.height_tolerance_m);
    ok &= readNumber(fly, "search_timeout_seconds", config.flight.search_timeout_seconds);
    // 新增参数兼容旧配置：未配置时使用状态机默认值。
    if (!readNumber(fly, "target_loss_hold_seconds", config.flight.target_loss_hold_seconds)) {
        config.flight.target_loss_hold_seconds = StateMachineConfig{}.target_loss_hold_seconds;
    }
    float yaw_deg_s = 0.0f;
    ok &= readNumber(fly, "search_yaw_speed_deg_s", yaw_deg_s);
    config.flight.max_search_yaw_radps = yaw_deg_s * static_cast<float>(CV_PI / 180.0);
    ok &= readNumber(fly, "target_distance_m", config.flight.target_distance_m);
    ok &= readNumber(fly, "target_distance_tolerance_m", config.flight.target_distance_tolerance_m);
    ok &= readNumber(fly, "lateral_tolerance_m", config.flight.lateral_tolerance_m);
    ok &= readNumber(fly, "vertical_tolerance_m", config.flight.vertical_tolerance_m);
    ok &= readNumber(fly, "landing_vertical_tolerance_m",
                     config.flight.landing_vertical_tolerance_m);
    ok &= readNumber(fly, "target_hold_seconds", config.flight.hold_seconds);
    ok &= readNumber(fly, "forward_speed_mps", config.flight.max_forward_speed_mps);
    ok &= readNumber(fly, "lateral_speed_mps", config.flight.max_lateral_speed_mps);
    ok &= readNumber(fly, "vertical_speed_mps", config.flight.max_vertical_speed_mps);
    ok &= readNumber(fly, "landing_speed_mps", config.flight.landing_speed_mps);
    ok &= readNumber(fly, "landing_stop_height_m", config.flight.landing_height_m);
    if (!readNumber(fly, "landing_guard_seconds", config.flight.landing_guard_seconds)) {
        config.flight.landing_guard_seconds = StateMachineConfig{}.landing_guard_seconds;
    }
    ok &= readNumber(fly, "position_gain", config.flight.position_gain);
    ok &= readNumber(fly, "track_yaw_gain", config.flight.track_yaw_gain);
    ok &= readNumber(fly, "track_yaw_max_radps", config.flight.max_track_yaw_radps);
    ok &= readNumber(fly, "track_min_ellipse_ratio", config.flight.preferred_ellipse_axis_ratio);
    if (!readNumber(fly, "front_observe_far_ellipse_ratio",
                    config.flight.front_observe_far_ellipse_ratio)) {
        config.flight.front_observe_far_ellipse_ratio =
            StateMachineConfig{}.front_observe_far_ellipse_ratio;
    }
    if (!readNumber(fly, "front_observe_forward_speed_mps",
                    config.flight.front_observe_forward_speed_mps)) {
        config.flight.front_observe_forward_speed_mps =
            StateMachineConfig{}.front_observe_forward_speed_mps;
    }
    if (!readNumber(fly, "front_observe_distance_m", config.flight.front_observe_distance_m)) {
        config.flight.front_observe_distance_m = StateMachineConfig{}.front_observe_distance_m;
    }
    if (!readNumber(fly, "front_stable_seconds", config.flight.front_stable_seconds)) {
        config.flight.front_stable_seconds = StateMachineConfig{}.front_stable_seconds;
    }
    ok &= readNumber(fly, "shape_probe_speed_mps", config.flight.shape_probe_speed_mps);
    if (!readNumber(fly, "shape_probe_yaw_radps", config.flight.shape_probe_yaw_radps)) {
        config.flight.shape_probe_yaw_radps = StateMachineConfig{}.shape_probe_yaw_radps;
    }
    ok &= readNumber(fly, "shape_probe_interval_seconds", config.flight.shape_probe_interval_seconds);
    ok &= readNumber(fly, "shape_probe_min_improvement", config.flight.shape_probe_min_improvement);
    ok &= readNumber(fly, "track_lateral_deadband_m", config.flight.track_lateral_deadband_m);
    ok &= readNumber(fly, "track_lateral_reverse_threshold_m", config.flight.track_lateral_reverse_threshold_m);
    ok &= readNumber(fly, "track_lateral_damping_seconds", config.flight.track_lateral_damping_seconds);
    if (!readNumber(fly, "track_forward_damping_seconds", config.flight.track_forward_damping_seconds)) {
        config.flight.track_forward_damping_seconds = StateMachineConfig{}.track_forward_damping_seconds;
    }
    if (!readNumber(fly, "track_hold_integral_gain", config.flight.track_hold_integral_gain)) {
        config.flight.track_hold_integral_gain = StateMachineConfig{}.track_hold_integral_gain;
    }
    if (!readNumber(fly, "track_hold_integral_limit_mps", config.flight.track_hold_integral_limit_mps)) {
        config.flight.track_hold_integral_limit_mps = StateMachineConfig{}.track_hold_integral_limit_mps;
    }
    ok &= readNumber(fly, "vertical_gain", config.flight.vertical_gain);
    float armor_enabled = 0.0f;
    if (!readNumber(fly, "armor_enabled", armor_enabled)) {
        armor_enabled = config.flight.armor_enabled ? 1.0f : 0.0f;
    }
    config.flight.armor_enabled = armor_enabled > 0.5f;
    ok &= readNumber(fly, "armor_forward_offset_m", config.flight.armor_forward_offset_m);
    ok &= readNumber(fly, "armor_upward_offset_m", config.flight.armor_upward_offset_m);
    ok &= readNumber(fly, "armor_prepare_hold_seconds",
                     config.flight.armor_prepare_hold_seconds);
    ok &= readNumber(fly, "armor_ascent_height_m",
                     config.flight.armor_ascent_height_m);
    ok &= readNumber(fly, "armor_ascent_speed_mps",
                     config.flight.armor_ascent_speed_mps);
    ok &= readNumber(fly, "armor_ascent_timeout_seconds",
                     config.flight.armor_ascent_timeout_seconds);
    ok &= readNumber(fly, "armor_attack_speed_mps",
                     config.flight.armor_attack_speed_mps);
    ok &= readNumber(fly, "armor_attack_duration_seconds",
                     config.flight.armor_attack_duration_seconds);
    ok &= readNumber(fly, "armor_attack_timeout_seconds",
                     config.flight.armor_attack_timeout_seconds);
    ok &= readNumber(fly, "armor_retreat_distance_m",
                     config.flight.armor_retreat_distance_m);
    ok &= readNumber(fly, "armor_retreat_speed_mps",
                     config.flight.armor_retreat_speed_mps);
    ok &= readNumber(fly, "armor_max_lateral_speed_mps",
                     config.flight.armor_max_lateral_speed_mps);
    ok &= readNumber(fly, "armor_max_yaw_radps", config.flight.armor_max_yaw_radps);
    ok &= readNumber(fly, "light_diameter_m", config.light_diameter_m);
    ok &= readNumber(fly, "log_interval_seconds", config.log_interval_seconds);
    float armor_vision_mode = 0.0f;
    if (!readNumber(fly, "armor_vision_mode", armor_vision_mode)) {
        armor_vision_mode = 0.0f;
    }
    if (armor_vision_mode != 0.0f && armor_vision_mode != 1.0f) {
        std::cerr << "[配置] armor_vision_mode 只能填写 0 或 1。\n";
        return false;
    }
    config.armor_vision_mode = armor_vision_mode > 0.5f;
    config.flight.armor_vision_mode = config.armor_vision_mode;
    if (!readNumber(fly, "armor_vision_acquire_timeout_seconds",
                   config.armor_vision_acquire_timeout_seconds)) {
        config.armor_vision_acquire_timeout_seconds = 2.0f;
    }
    config.flight.armor_vision_acquire_timeout_seconds = config.armor_vision_acquire_timeout_seconds;
    // 读取视觉修正参数
    if (!readNumber(fly, "armor_vision_lateral_gain",
                   config.flight.armor_vision_lateral_gain)) {
        config.flight.armor_vision_lateral_gain = 1.0f;
    }
    if (!readNumber(fly, "armor_vision_vertical_gain",
                   config.flight.armor_vision_vertical_gain)) {
        config.flight.armor_vision_vertical_gain = 0.5f;
    }
    if (!readNumber(fly, "armor_vision_max_vertical_correction_mps",
                   config.flight.armor_vision_max_vertical_correction_mps)) {
        config.flight.armor_vision_max_vertical_correction_mps = 0.10f;
    }
    float armor_vision_max_loss_frames_f = 3.0f;
    if (!readNumber(fly, "armor_vision_max_loss_frames",
                   armor_vision_max_loss_frames_f)) {
        armor_vision_max_loss_frames_f = 3.0f;
    }
    if (!std::isfinite(armor_vision_max_loss_frames_f) ||
        armor_vision_max_loss_frames_f < 1.0f ||
        std::floor(armor_vision_max_loss_frames_f) != armor_vision_max_loss_frames_f) {
        std::cerr << "[配置] armor_vision_max_loss_frames 必须是正整数。\n";
        return false;
    }
    config.flight.armor_vision_max_loss_frames = static_cast<int>(armor_vision_max_loss_frames_f);
    if (!readNumber(fly, "armor_vision_error_threshold_m",
                   config.flight.armor_vision_error_threshold_m)) {
        config.flight.armor_vision_error_threshold_m = 0.01f;
    }
    if (!readNumber(fly, "armor_vision_near_area_px2",
                   config.flight.armor_vision_near_area_px2)) {
        config.flight.armor_vision_near_area_px2 = 4500.0f;
    }
    if (!readNumber(fly, "armor_vision_near_confirm_seconds",
                   config.flight.armor_vision_near_confirm_seconds)) {
        config.flight.armor_vision_near_confirm_seconds = 0.10f;
    }
    if (!readNumber(fly, "armor_vision_impact_loss_seconds",
                   config.flight.armor_vision_impact_loss_seconds)) {
        config.flight.armor_vision_impact_loss_seconds = 0.15f;
    }

    cv::FileStorage camera(camera_path, cv::FileStorage::READ);
    if (!camera.isOpened()) {
        std::cerr << "[配置] 无法打开相机配置文件：" << camera_path << '\n';
        return false;
    }
    cv::Mat matrix;
    if (!readScaledCameraMatrix(camera, cv::Size(kImageWidth, kImageHeight), matrix)) {
        std::cerr << "[配置] 相机内参或其对应的标定分辨率无效。\n";
        return false;
    }
    config.focal_x_px = static_cast<float>(matrix.at<double>(0, 0));
    config.focal_y_px = static_cast<float>(matrix.at<double>(1, 1));
    config.principal_x_px = static_cast<float>(matrix.at<double>(0, 2));
    config.principal_y_px = static_cast<float>(matrix.at<double>(1, 2));
    if (!std::isfinite(config.focal_x_px) || config.focal_x_px <= 0.0f ||
        !std::isfinite(config.focal_y_px) || config.focal_y_px <= 0.0f ||
        !std::isfinite(config.principal_x_px) || !std::isfinite(config.principal_y_px)) {
        std::cerr << "[配置] 相机内参数值无效。\n";
        return false;
    }
    // 继续使用已有相机配置中的引导灯识别阈值，不改动检测算法本身。
    camera["light_threshold"] >> config.light.binary_threshold;
    camera["light_min_area"] >> config.light.min_area;
    camera["light_max_area"] >> config.light.max_area;
    camera["light_min_circularity"] >> config.light.min_circularity;
    camera["light_max_aspect_ratio_diff"] >> config.light.max_aspect_ratio_diff;
    camera["green_hue_min"] >> config.light.green_hue_min;
    camera["green_hue_max"] >> config.light.green_hue_max;
    camera["green_saturation_min"] >> config.light.green_saturation_min;
    camera["green_value_min"] >> config.light.green_value_min;
    camera["min_green_ratio"] >> config.light.min_green_ratio;

    // 读取灯条装甲板检测配置（仅当启用视觉模式时）
    if (config.armor_vision_mode) {
        cv::FileStorage armor_file(armor_path, cv::FileStorage::READ);
        if (!armor_file.isOpened()) {
            std::cerr << "[配置] 无法打开灯条配置文件：" << armor_path << '\n';
            return false;
        }

        armor_file["color"] >> config.armor.color;
        armor_file["red_h1_min"] >> config.armor.red_h1_min;
        armor_file["red_h1_max"] >> config.armor.red_h1_max;
        armor_file["red_h2_min"] >> config.armor.red_h2_min;
        armor_file["red_h2_max"] >> config.armor.red_h2_max;
        armor_file["blue_h_min"] >> config.armor.blue_h_min;
        armor_file["blue_h_max"] >> config.armor.blue_h_max;
        armor_file["saturation_min"] >> config.armor.saturation_min;
        armor_file["value_min"] >> config.armor.value_min;
        armor_file["min_area"] >> config.armor.min_area;
        armor_file["max_area"] >> config.armor.max_area;
        armor_file["min_aspect_ratio"] >> config.armor.min_aspect_ratio;
        armor_file["max_aspect_ratio"] >> config.armor.max_aspect_ratio;
        armor_file["max_bar_angle_deg"] >> config.armor.max_bar_angle_deg;
        armor_file["max_pair_angle_diff_deg"] >> config.armor.max_pair_angle_diff_deg;
        armor_file["max_length_ratio_diff"] >> config.armor.max_length_ratio_diff;
        armor_file["max_vertical_offset_ratio"] >> config.armor.max_vertical_offset_ratio;
        armor_file["min_center_spacing_ratio"] >> config.armor.min_center_spacing_ratio;
        armor_file["max_center_spacing_ratio"] >> config.armor.max_center_spacing_ratio;
        armor_file["light_length_m"] >> config.armor.light_length_m;
        armor_file["light_width_m"] >> config.armor.light_width_m;
        armor_file["outer_spacing_m"] >> config.armor.outer_spacing_m;
        armor_file["max_reprojection_error_px"] >> config.armor.max_reprojection_error_px;

        armor_file.release();
    }

    const auto positive = [](float v) { return std::isfinite(v) && v > 0.0f; };
    if (!ok || !std::isfinite(armor_enabled) ||
        (armor_enabled != 0.0f && armor_enabled != 1.0f) ||
        !positive(config.flight.takeoff_height_m) ||
        !positive(config.flight.takeoff_speed_mps) || !positive(config.flight.search_height_m) ||
        !positive(config.flight.search_timeout_seconds) ||
        !std::isfinite(config.flight.target_loss_hold_seconds) ||
        config.flight.target_loss_hold_seconds < 0.0f || config.flight.target_loss_hold_seconds > 10.0f ||
        !positive(config.flight.max_search_yaw_radps) ||
        !positive(config.flight.max_track_yaw_radps) ||
        !std::isfinite(config.flight.track_yaw_gain) || config.flight.track_yaw_gain <= 0.0f ||
        !std::isfinite(config.flight.preferred_ellipse_axis_ratio) ||
        config.flight.preferred_ellipse_axis_ratio <= 0.0f ||
        config.flight.preferred_ellipse_axis_ratio > 1.0f ||
        !positive(config.flight.front_observe_far_ellipse_ratio) ||
        config.flight.front_observe_far_ellipse_ratio >
            config.flight.preferred_ellipse_axis_ratio ||
        !positive(config.flight.front_observe_forward_speed_mps) ||
        !positive(config.flight.front_observe_distance_m) ||
        !positive(config.flight.front_stable_seconds) ||
        config.flight.front_observe_distance_m <=
            config.flight.target_distance_m + config.flight.target_distance_tolerance_m ||
        !positive(config.flight.shape_probe_speed_mps) ||
        !positive(config.flight.shape_probe_yaw_radps) ||
        !positive(config.flight.shape_probe_interval_seconds) ||
        !std::isfinite(config.flight.shape_probe_min_improvement) ||
        config.flight.shape_probe_min_improvement <= 0.0f ||
        config.flight.shape_probe_min_improvement > 1.0f ||
        !positive(config.flight.track_lateral_deadband_m) ||
        !positive(config.flight.track_lateral_reverse_threshold_m) ||
        config.flight.track_lateral_reverse_threshold_m <= config.flight.track_lateral_deadband_m ||
        !positive(config.flight.track_lateral_damping_seconds) ||
        !positive(config.flight.track_forward_damping_seconds) ||
        !positive(config.flight.track_hold_integral_gain) ||
        !positive(config.flight.track_hold_integral_limit_mps) ||
        !positive(config.flight.target_distance_m) || !positive(config.flight.hold_seconds) ||
        !positive(config.flight.max_forward_speed_mps) || !positive(config.flight.max_lateral_speed_mps) ||
        config.flight.front_observe_forward_speed_mps > config.flight.max_forward_speed_mps ||
        !positive(config.flight.max_vertical_speed_mps) || !positive(config.flight.landing_speed_mps) ||
        !positive(config.flight.landing_height_m) ||
        !std::isfinite(config.flight.landing_guard_seconds) ||
        config.flight.landing_guard_seconds < 0.0f ||
        !positive(config.light_diameter_m) ||
        !positive(config.focal_x_px) || !positive(config.focal_y_px) || !positive(config.log_interval_seconds) ||
        config.preflight_stable_seconds <= 0 || config.communication.send_rate_hz < 3 ||
        config.communication.send_rate_hz > 100 || config.communication.command_timeout_ms < 100 ||
        config.communication.command_timeout_ms > 5000 ||
        config.flight.target_distance_tolerance_m < 0.0f || config.flight.lateral_tolerance_m < 0.0f ||
        config.flight.height_tolerance_m < 0.0f ||
        config.flight.vertical_tolerance_m < 0.0f ||
        !positive(config.flight.landing_vertical_tolerance_m) ||
        !std::isfinite(config.flight.position_gain) || config.flight.position_gain <= 0.0f ||
        !std::isfinite(config.flight.vertical_gain) || config.flight.vertical_gain <= 0.0f) {
        std::cerr << "[配置] 飞行参数缺失或超出有效范围，请检查 fly_config.yaml。\n";
        return false;
    }
    if (!positive(config.flight.armor_forward_offset_m) ||
        !positive(config.flight.armor_upward_offset_m) ||
        !positive(config.flight.armor_prepare_hold_seconds) ||
        !positive(config.flight.armor_ascent_height_m) ||
        !positive(config.flight.armor_ascent_speed_mps) ||
        !positive(config.flight.armor_ascent_timeout_seconds) ||
        !positive(config.flight.armor_attack_speed_mps) ||
        !positive(config.flight.armor_attack_duration_seconds) ||
        !positive(config.flight.armor_attack_timeout_seconds) ||
        !positive(config.flight.armor_vision_near_area_px2) ||
        !positive(config.flight.armor_vision_near_confirm_seconds) ||
        !positive(config.flight.armor_vision_impact_loss_seconds) ||
        !positive(config.flight.armor_retreat_distance_m) ||
        !positive(config.flight.armor_retreat_speed_mps) ||
        !positive(config.flight.armor_max_lateral_speed_mps) ||
        !positive(config.flight.armor_max_yaw_radps)) {
        std::cerr << "[配置] Armor 攻击参数缺失或超出有效范围，请检查 fly_config.yaml。\n";
        return false;
    }
    if (config.flight.armor_enabled &&
        config.flight.armor_ascent_height_m <= config.flight.armor_upward_offset_m) {
        std::cerr << "[配置] armor_ascent_height_m 必须大于 armor_upward_offset_m，确保撞击轨迹向下。\n";
        return false;
    }
    const float armor_ascent_required_seconds = config.flight.armor_ascent_height_m /
                                                config.flight.armor_ascent_speed_mps;
    if (config.flight.armor_enabled &&
        config.flight.armor_ascent_timeout_seconds < armor_ascent_required_seconds) {
        std::cerr << "[配置] armor_ascent_timeout_seconds 小于按设定上升速度达到目标高度所需的时间："
                  << armor_ascent_required_seconds << " 秒。\n";
        return false;
    }
    if (config.armor_vision_mode &&
        (!config.flight.armor_enabled ||
         !std::isfinite(config.armor_vision_acquire_timeout_seconds) ||
         config.armor_vision_acquire_timeout_seconds <= 0.0f ||
         !std::isfinite(config.flight.armor_vision_lateral_gain) ||
         config.flight.armor_vision_lateral_gain < 0.0f ||
         !std::isfinite(config.flight.armor_vision_vertical_gain) ||
         config.flight.armor_vision_vertical_gain < 0.0f ||
         !std::isfinite(config.flight.armor_vision_max_vertical_correction_mps) ||
         config.flight.armor_vision_max_vertical_correction_mps < 0.0f ||
         config.flight.armor_vision_max_loss_frames < 1 ||
         !std::isfinite(config.flight.armor_vision_error_threshold_m) ||
         config.flight.armor_vision_error_threshold_m < 0.0f)) {
        std::cerr << "[配置] 视觉撞击模式配置无效，请检查 Armor 启用状态及视觉参数。\n";
        return false;
    }
    config.communication.enable_motion = true;
    return true;
}

bool waitForPreflight(Communicate& fc, int seconds) {
    auto valid_since = std::chrono::steady_clock::time_point{};
    while (g_running.load()) {
        const auto now = std::chrono::steady_clock::now();
        const FcState state = fc.readState();
        if (state.heartbeat_valid && state.optical_flow_distance_valid) {
            if (valid_since == std::chrono::steady_clock::time_point{}) valid_since = now;
            if (now - valid_since >= std::chrono::seconds(seconds)) return true;
        } else {
            valid_since = {};
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    return false;
}

VisionTarget makeTarget(const LightResult& light, const RuntimeConfig& config) {
    VisionTarget target;
    if (!light.found || !std::isfinite(light.estimated_distance) ||
        light.estimated_distance <= 0.05f || light.estimated_distance > 20.0f) return target;
    // 用已标定焦距将灯中心像素偏差换算到相机坐标系，并以已知灯直径估距。
    const float axis_ratio = std::max(0.01f, std::min(1.0f, light.ellipse_axis_ratio));
    // 圆形平面斜视后投影面积约按轴比缩小，使用平方根修正面积测距偏差。
    const float distance = light.estimated_distance * std::sqrt(axis_ratio);
    target.x_m = (light.center.x - config.principal_x_px) * distance / config.focal_x_px;
    target.y_m = (light.center.y - config.principal_y_px) * distance / config.focal_y_px;
    target.z_m = distance;
    target.ellipse_axis_ratio = axis_ratio;
    target.valid = std::isfinite(target.x_m) && std::isfinite(target.y_m);
    return target;
}

cv::Mat makeRecordingFrame(const cv::Mat& source,
                           const LightResult& light,
                           const VisionTarget& target,
                           const FcState& flight,
                           const FcCommand& command,
                           const FlightStateMachine& state_machine,
                           bool draw_overlay,
                           const ArmorResult& armor = {},
                           const AimArmorStatus& armor_status = {}) {
    cv::Mat annotated = source.clone();
    if (light.found) {
        cv::rectangle(annotated, light.bounding_box, cv::Scalar(0, 255, 0), 2);
        cv::drawMarker(annotated, light.center, cv::Scalar(0, 0, 255),
                       cv::MARKER_CROSS, 13, 2);
    }
    // 绘制灯条装甲板检测结果
    if (armor.found && armor.corners.size() == 4) {
        std::vector<cv::Point> corners_pt;
        for (const auto& pt : armor.corners) {
            corners_pt.emplace_back(static_cast<int>(pt.x), static_cast<int>(pt.y));
        }
        cv::polylines(annotated, corners_pt, true, cv::Scalar(255, 0, 0), 2);
        if (armor_status.fresh) {
            cv::drawMarker(annotated,
                          cv::Point(static_cast<int>(armor.pixel_center.x),
                                   static_cast<int>(armor.pixel_center.y)),
                          cv::Scalar(0, 165, 255), cv::MARKER_CROSS, 15, 2);
        }
    }
    if (!draw_overlay) return annotated;

    const float height = flight.height_valid
                             ? flight.height_m
                             : (flight.optical_flow_distance_valid
                                    ? flight.optical_flow_distance_m
                                    : -1.0f);
    const StateMachineDiagnostics& diagnostics = state_machine.diagnostics();
    std::ostringstream text;
    text << std::fixed << std::setprecision(2);
    const std::string state_line = std::string("State: ") + state_machine.stateName() +
                                   (target.valid ? "  LIGHT: FOUND" : "  LIGHT: LOST");
    text << "Distance: " << (target.valid ? target.z_m : -1.0f)
         << "m  Axis: " << (target.valid ? target.ellipse_axis_ratio : 0.0f);
    const std::string target_line = text.str();
    text.str("");
    text.clear();
    text << std::fixed << std::setprecision(2)
         << "Offset X/Y: " << (target.valid ? target.x_m : 0.0f) << "/"
         << (target.valid ? target.y_m : 0.0f) << "m  Height: " << height << "m";
    const std::string position_line = text.str();
    text.str("");
    text.clear();
    text << std::fixed << std::setprecision(2)
         << "Cmd vx/vy/vz/yaw: " << command.vx << "/" << command.vy << "/"
         << command.vz << "/" << command.vyaw;
    const std::string command_line = text.str();
    text.str("");
    text.clear();
    text << std::fixed << std::setprecision(2)
         << "Shape avg/required: " << diagnostics.average_shape_ratio << "/"
         << diagnostics.required_shape_ratio;
    const std::string shape_line = text.str();

    cv::Mat overlay = annotated.clone();
    constexpr int panel_height = 54;
    constexpr int line_height = 12;
    const int panel_top = std::max(0, annotated.rows - panel_height);
    cv::rectangle(overlay, cv::Point(0, panel_top),
                  cv::Point(annotated.cols - 1, annotated.rows - 1),
                  cv::Scalar(0, 0, 0), -1);
    const int text_y = panel_top + 10;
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
    cv::addWeighted(overlay, 0.62, annotated, 0.38, 0.0, annotated);
    return annotated;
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

    // 两个配置文件共用指定目录；保留 --config 单独覆盖飞行配置的旧用法。
    const std::string config_prefix = config_dir.back() == '/' ? config_dir : config_dir + '/';
    if (config_path.empty()) config_path = config_prefix + "fly_config.yaml";
    const std::string camera_config_path = config_prefix + "camera_config.yaml";
    const std::string armor_config_path = config_prefix + "armor_config.yaml";

    RuntimeConfig config;
    if (!loadConfig(config_path, camera_config_path, armor_config_path, config)) return 2;
    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);
    std::cout << "[主程序] " << (normal_mode ? "正常模式" : "测试模式（不切模式、不解锁、不停桨）") << '\n'
              << "[主程序] 目标距离=" << config.flight.target_distance_m << " 米，灯外径="
              << config.light_diameter_m << " 米，停桨高度=" << config.flight.landing_height_m << " 米。\n";
    std::cout << "[主程序] Armor 攻击流程=" << (config.flight.armor_enabled ? "启用" : "关闭")
              << "，预升高度=" << config.flight.armor_ascent_height_m
              << " 米，预升速度=" << config.flight.armor_ascent_speed_mps
              << " 米/秒，俯冲速度=" << config.flight.armor_attack_speed_mps
              << " 米/秒，攻击持续时间="
              << config.flight.armor_attack_duration_seconds
              << " 秒，最长保护时间=" << config.flight.armor_attack_timeout_seconds
              << " 秒，计划攻击距离="
              << config.flight.target_distance_m + config.flight.armor_forward_offset_m
              << " 米。\n";
    if (config.armor_vision_mode) {
        std::cout << "[灯条] 视觉诊断模式启用，获取超时时间=" << config.armor_vision_acquire_timeout_seconds
                  << " 秒。\n";
        std::cout << "[灯条] 视觉修正参数：增益=" << config.flight.armor_vision_lateral_gain
                  << ", 最大丢失帧数=" << config.flight.armor_vision_max_loss_frames
                  << ", 误差阈值=" << config.flight.armor_vision_error_threshold_m << " 米。\n";
    }

    Camera camera;
    if (!camera.open(0, kSensorWidth, kSensorHeight, kSensorFps, kImageWidth, kImageHeight)) {
        std::cerr << "[相机] 打开失败：" << camera.lastError() << '\n';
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
    if (!fc.init(config.communication)) {
        camera.close();
        return 1;
    }
    if (!fc.requestOpticalFlow(config.communication.send_rate_hz, config.communication.command_timeout_ms)) {
        std::cerr << "[飞控] 请求光流数据失败，停止任务。\n";
        fc.shutdown(); camera.close(); return 1;
    }
    if (!waitForPreflight(fc, config.preflight_stable_seconds)) {
        std::cerr << "[飞控] 心跳和光流未能连续通过预检。\n";
        fc.sendCommand(FcCommand{}); fc.shutdown(); camera.close(); return 1;
    }
    VideoRecorder recorder;
    if (config.record_video && !recorder.start("armor_flight.h264",
                                               kImageWidth, kImageHeight,
                                               kTargetLoopHz)) {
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
    cv::Mat frame, resized;
    auto last_log = std::chrono::steady_clock::now();
    auto fps_window_start = last_log;
    unsigned int fps_frame_count = 0;
    FlightState last_state = state_machine.state();
    bool disarm_attempted = false;
    const auto loop_period = std::chrono::milliseconds(1000 / kTargetLoopHz);

    // 灯条检测器与控制器
    AimArmorConfig armor_controller_config;
    armor_controller_config.max_loss_frames = config.flight.armor_vision_max_loss_frames;
    AimArmorController armor_controller(armor_controller_config);
    cv::Mat armor_camera_matrix, armor_dist_coeffs;
    if (config.armor_vision_mode) {
        if (!readScaledCameraMatrix(cv::FileStorage(camera_config_path, cv::FileStorage::READ),
                                    cv::Size(kImageWidth, kImageHeight), armor_camera_matrix)) {
            std::cerr << "[灯条] 相机内参读取失败。\n";
            fc.shutdown(); camera.close(); return 1;
        }
        cv::FileStorage camera_file(camera_config_path, cv::FileStorage::READ);
        camera_file["dist_coeffs"] >> armor_dist_coeffs;
        camera_file.release();
        if (armor_dist_coeffs.empty()) {
            armor_dist_coeffs = cv::Mat::zeros(5, 1, CV_64F);
        }
    }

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
        resized = frame;

        const LightResult light = light_tracker.detect(resized, config.light, config.light_diameter_m,
                                                       config.focal_x_px);
        const VisionTarget target = makeTarget(light, config);
        const FcState flight = fc.readState();
        if (normal_mode && (!flight.heartbeat_valid || !flight.offboard_mode || !flight.armed)) {
            std::cerr << "[飞控] 心跳、Offboard 或解锁状态异常，立即发送零速度。\n";
            fc.sendCommand(FcCommand{});
            break;
        }
        const auto now = std::chrono::steady_clock::now();
        ++fps_frame_count;

        // 灯条检测（仅在 Armor 状态运行）
        ArmorResult armor_result{};
        AimArmorStatus armor_status{};
        if (config.armor_vision_mode && config.flight.armor_enabled) {
            const bool in_armor_state = state_machine.state() >= FlightState::ArmorPrepare &&
                                       state_machine.state() <= FlightState::ArmorAttack;
            const bool stable_in_front_of_light =
                state_machine.state() == FlightState::Track &&
                state_machine.diagnostics().landing_conditions_met;
            if (in_armor_state || stable_in_front_of_light) {
                armor_result = detectArmor(resized, config.armor, armor_camera_matrix, armor_dist_coeffs);
                armor_status = armor_controller.update(armor_result);
            }
        }

        const FcCommand command = state_machine.update(flight, target, now, armor_status);
        fc.sendCommand(command);
        if (config.record_video) {
            const cv::Mat annotated = makeRecordingFrame(frame, light, target, flight,
                                                         command, state_machine,
                                                         config.record_overlay,
                                                         armor_result, armor_status);
            recorder.submit(annotated);
        }
        if (command.land_done && normal_mode && !disarm_attempted) {
            disarm_attempted = true;
            std::cout << "[降落] 达到配置停桨高度，发送 PX4 强制解除武装命令。\n";
            if (!fc.disarm(config.communication.command_timeout_ms, true))
                std::cerr << "[安全] 停桨未获飞控确认，请立即人工接管。\n";
        }
        if (state_machine.state() != last_state) {
            std::cout << "[状态] " << state_machine.stateName() << '\n';
            last_state = state_machine.state();
        }
        if (now - last_log >= std::chrono::duration<float>(config.log_interval_seconds)) {
            const double elapsed_seconds = std::chrono::duration<double>(now - fps_window_start).count();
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
                      << " 目标偏差(x/y)=" << (target.valid ? target.x_m : 0.0f) << "/"
                      << (target.valid ? target.y_m : 0.0f) << " 米"
                      << " 高度=" << (flight.optical_flow_distance_valid ? flight.optical_flow_distance_m : -1.0f)
                      << " 米 帧率=" << actual_fps << " FPS"
                      << " 正面观察=" << (diagnostics.front_alignment_active ? "进行中" : "未进行")
                      << " 正面完成=" << (diagnostics.front_alignment_complete ? "是" : "否")
                      << " 正面稳定=" << diagnostics.front_stable_elapsed_seconds << " 秒"
                      << " 降落条件=" << (diagnostics.landing_conditions_met ? "满足" : "不满足")
                      << " 降落稳定=" << diagnostics.target_stable_elapsed_seconds << " 秒"
                      << " 圆弧探测=" << (diagnostics.shape_probe_active ? "进行中" : "未进行")
                      << " 圆弧方向=" << (diagnostics.shape_probe_direction > 0 ? "左" : "右")
                      << " Armor 攻击=" << (diagnostics.armor_active ? "进行中" : "未进行")
                      << " Armor 目标灯高差=" << diagnostics.armor_target_y_m << " 米"
                      << " 攻击时间=" << diagnostics.armor_attack_elapsed_seconds << " 秒"
                      << " 后退保护=" << (diagnostics.armor_retreat_active ? "进行中" : "未进行")
                      << " 灯条检测=" << (config.armor_vision_mode ? (armor_status.fresh ? "新检测" : (armor_status.trackable ? "跟踪中" : "丢失")) : "禁用")
                      << " 灯条跟踪=" << (armor_status.trackable ? "是" : "否")
                      << " 灯条连续确认=" << (armor_status.acquire_ready ? "完成" : "未完成")
                      << " 灯条连续有效帧=" << armor_status.consecutive_valid_frames
                      << " 灯条连续丢失帧=" << armor_status.lost_frames
                      << " 灯条PnP(x/y/z)=" << armor_status.x_m << "/" << armor_status.y_m << "/" << armor_status.z_m << " 米"
                      << " 灯条面积=" << armor_status.pixel_area_px2 << " 像素平方"
                      << " 近距离确认=" << (diagnostics.armor_near_confirmed ? "是" : "否")
                      << " 近距离累计=" << diagnostics.armor_near_elapsed_seconds << " 秒"
                      << " 撞击丢失累计=" << diagnostics.armor_attack_lost_elapsed_seconds << " 秒"
                      << " 灯条误差=" << armor_status.reprojection_error_px << " 像素"
                      << " 指令(vx/vy/vz/yaw)=" << command.vx << "/" << command.vy << "/"
                      << command.vz << "/" << command.vyaw << '\n';
            fps_frame_count = 0;
            fps_window_start = now;
            last_log = now;
        }
        if (state_machine.terminal()) {
            fc.sendCommand(FcCommand{});
            break;
        }
        std::this_thread::sleep_until(loop_start + loop_period);
    }
    recorder.close();
    fc.sendCommand(FcCommand{});
    fc.shutdown();
    camera.close();
    return 0;
}
