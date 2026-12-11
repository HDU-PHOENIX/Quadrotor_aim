#include "state_machine.hpp"
#include "camera_intrinsics.hpp"

#if CV_VERSION_MAJOR >= 5
#include <opencv2/geometry.hpp>
#else
#include <opencv2/calib3d.hpp>
#endif

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <utility>
#include <vector>

namespace {
// TRACK 阶段的位置控制增益、阻尼和误差阈值固定在程序中。
constexpr float kTrackPositionGain = 0.55f;
constexpr float kTrackVerticalGain = 0.35f;
constexpr float kTrackYawGain = 0.15f;
constexpr float kTrackLateralDeadbandM = 0.005f;
constexpr float kTrackLateralReverseThresholdM = 0.02f;
constexpr float kTrackLateralDampingSeconds = 0.05f;
constexpr float kTrackForwardDampingSeconds = 0.35f;
constexpr float kTrackHoldIntegralGain = 0.08f;
constexpr float kTrackHoldIntegralLimitMps = 0.04f;
constexpr float kTrackHoldDistanceWindowM = 0.10f;

bool positive(float value) { return std::isfinite(value) && value > 0.0f; }
bool nonnegative(float value) { return std::isfinite(value) && value >= 0.0f; }

bool readNumber(const cv::FileStorage& file, const char* key, float& value) {
    const cv::FileNode node = file[key];
    if (!node.isInt() && !node.isReal()) {
        std::cerr << "[配置] 参数缺失或类型无效：" << key << '\n';
        return false;
    }
    node >> value;
    if (!std::isfinite(value)) {
        std::cerr << "[配置] 参数必须为有限数值：" << key << '\n';
        return false;
    }
    return true;
}

bool readInteger(const cv::FileStorage& file, const char* key, int& value) {
    const cv::FileNode node = file[key];
    if (!node.isInt()) {
        std::cerr << "[配置] 参数必须为整数：" << key << '\n';
        return false;
    }
    node >> value;
    return true;
}
}

AxisRatioProbe::AxisRatioProbe(float interval_seconds, float min_ratio_drop,
                              float max_sample_gap_seconds)
    : interval_seconds_(interval_seconds), min_ratio_drop_(min_ratio_drop),
      max_sample_gap_seconds_(max_sample_gap_seconds) {
    if (!nonnegative(interval_seconds_) || !nonnegative(min_ratio_drop_) ||
        !std::isfinite(max_sample_gap_seconds_) || max_sample_gap_seconds_ <= 0.0f)
        throw std::invalid_argument("轴比圆周修正参数无效");
}

void AxisRatioProbe::reset() {
    direction_ = 1;
    pause();
}

void AxisRatioProbe::pause() {
    window_started_ = {};
    last_sample_ = {};
    ratio_sum_ = 0.0;
    sample_count_ = 0;
    best_average_ = 0.0f;
    baseline_valid_ = false;
}

int AxisRatioProbe::update(float ratio, Clock::time_point now, bool active) {
    if (!active) {
        pause();
        return direction_;
    }
    if (!std::isfinite(ratio) || ratio <= 0.0f || ratio > 1.0f)
        throw std::invalid_argument("引导灯轴比无效");
    if (last_sample_ != Clock::time_point{}) {
        const float gap = std::chrono::duration<float>(now - last_sample_).count();
        if (gap < 0.0f) throw std::invalid_argument("轴比观测时间顺序无效");
        if (gap > max_sample_gap_seconds_) pause();
    }
    if (window_started_ == Clock::time_point{}) window_started_ = now;
    last_sample_ = now;
    ratio_sum_ += ratio;
    ++sample_count_;
    if (sample_count_ >= 2 &&
        now - window_started_ >= std::chrono::duration<float>(interval_seconds_)) {
        const float average = static_cast<float>(ratio_sum_ / sample_count_);
        // 相对当前方向的最佳窗口判断下降，缓慢累积的退化也会触发反向。
        if (baseline_valid_ && best_average_ - average > min_ratio_drop_) {
            direction_ = -direction_;
            best_average_ = average;
        } else {
            best_average_ = std::max(best_average_, average);
        }
        baseline_valid_ = true;
        window_started_ = now;
        ratio_sum_ = 0.0;
        sample_count_ = 0;
    }
    return direction_;
}

ShapeProbeMotion makeShapeProbeMotion(const StateMachineConfig& config,
                                     const VisionTarget& target, int direction,
                                     float depth_speed_mps, float centering_yaw_radps) {
    if (!target.valid || !std::isfinite(target.x_m) || !positive(target.z_m) ||
        (direction != -1 && direction != 1) || !std::isfinite(depth_speed_mps) ||
        !std::isfinite(centering_yaw_radps) || !nonnegative(config.shape_probe_angular_speed_radps) ||
        !nonnegative(config.max_forward_speed_mps) || !nonnegative(config.front_observe_forward_speed_mps) ||
        !nonnegative(config.max_lateral_speed_mps) || !nonnegative(config.max_track_yaw_radps))
        throw std::invalid_argument("圆周运动输入无效");

    ShapeProbeMotion motion;
    motion.radius_m = std::hypot(target.x_m, target.z_m);
    if (!positive(motion.radius_m)) throw std::invalid_argument("圆周半径无效");
    const double x = target.x_m;
    const double z = target.z_m;
    const double forward_limit = std::min(config.max_forward_speed_mps,
                                           config.front_observe_forward_speed_mps);
    const double lateral_limit = config.max_lateral_speed_mps;
    const double yaw_limit = config.max_track_yaw_radps;
    const double centering_yaw = std::clamp(static_cast<double>(centering_yaw_radps),
                                           -yaw_limit, yaw_limit);
    // 位置反馈使用的偏航余量预先扣除，平移与偏航共用同一个有效圆周角速度。
    double omega = std::min({static_cast<double>(config.shape_probe_angular_speed_radps),
                             std::max(0.0, yaw_limit - std::abs(centering_yaw)),
                             lateral_limit / z});
    if (x != 0.0) omega = std::min(omega, forward_limit / std::abs(x));
    const double signed_omega = direction * omega;
    const double tangent_vx = -signed_omega * x;
    const double tangent_vy = signed_omega * z;

    // 径向接近保持视线角度，补偿用于居中的偏航造成的深度变化。
    const double radial_vx = depth_speed_mps + centering_yaw * x;
    const double radial_vy = radial_vx * x / z;
    const auto radialScale = [](double tangent, double radial, double limit) {
        if (radial > 0.0) return (limit - tangent) / radial;
        if (radial < 0.0) return (-limit - tangent) / radial;
        return 1.0;
    };
    const double scale = std::clamp(std::min({1.0,
        radialScale(tangent_vx, radial_vx, forward_limit),
        radialScale(tangent_vy, radial_vy, lateral_limit)}), 0.0, 1.0);
    motion.command.vx = static_cast<float>(tangent_vx + scale * radial_vx);
    motion.command.vy = static_cast<float>(tangent_vy + scale * radial_vy);
    motion.command.vyaw = static_cast<float>(centering_yaw - signed_omega);
    motion.angular_speed_radps = static_cast<float>(omega);
    return motion;
}

bool loadRuntimeConfig(const std::string& fly_path, const std::string& camera_path,
                       const std::string& armor_path, RuntimeConfig& config) {
    cv::FileStorage fly(fly_path, cv::FileStorage::READ);
    if (!fly.isOpened()) {
        std::cerr << "[配置] 无法打开飞行配置文件：" << fly_path << '\n';
        return false;
    }
    if (!fly["serial_device"].isString()) return false;
    fly["serial_device"] >> config.communication.device;
    const std::pair<const char*, int*> integers[] = {
        {"baud_rate", &config.communication.baud},
        {"send_rate_hz", &config.communication.send_rate_hz},
        {"message_timeout_ms", &config.communication.command_timeout_ms},
        {"preflight_stable_seconds", &config.preflight_stable_seconds},
    };
    for (const auto& field : integers)
        if (!readInteger(fly, field.first, *field.second)) return false;
    int record_video = 0, record_overlay = 0;
    if (!readInteger(fly, "record_video", record_video) ||
        !readInteger(fly, "record_overlay", record_overlay) ||
        (record_video != 0 && record_video != 1) ||
        (record_overlay != 0 && record_overlay != 1)) return false;
    config.record_video = record_video == 1;
    config.record_overlay = record_overlay == 1;

    float search_yaw_deg_s = 0.0f;
    const std::pair<const char*, float*> numbers[] = {
        {"flight_height_m", &config.flight.flight_height_m},
        {"takeoff_speed_mps", &config.flight.takeoff_speed_mps},
        {"height_tolerance_m", &config.flight.height_tolerance_m},
        {"search_timeout_seconds", &config.flight.search_timeout_seconds},
        {"target_loss_hold_seconds", &config.flight.target_loss_hold_seconds},
        {"search_yaw_speed_deg_s", &search_yaw_deg_s},
        {"target_distance_m", &config.flight.target_distance_m},
        {"distance_tolerance_m", &config.flight.distance_tolerance_m},
        {"forward_speed_mps", &config.flight.max_forward_speed_mps},
        {"lateral_speed_mps", &config.flight.max_lateral_speed_mps},
        {"vertical_speed_mps", &config.flight.max_vertical_speed_mps},
        {"landing_speed_mps", &config.flight.landing_speed_mps},
        {"landing_stop_height_m", &config.flight.landing_height_m},
        {"landing_guard_seconds", &config.flight.landing_guard_seconds},
        {"yaw_max_radps", &config.flight.max_track_yaw_radps},
        {"track_min_ellipse_ratio", &config.flight.preferred_ellipse_axis_ratio},
        {"front_observe_far_ellipse_ratio", &config.flight.front_observe_far_ellipse_ratio},
        {"front_observe_forward_speed_mps", &config.flight.front_observe_forward_speed_mps},
        {"front_observe_distance_m", &config.flight.front_observe_distance_m},
        {"front_stable_seconds", &config.flight.front_stable_seconds},
        {"shape_probe_angular_speed_radps", &config.flight.shape_probe_angular_speed_radps},
        {"shape_probe_interval_seconds", &config.flight.shape_probe_interval_seconds},
        {"shape_probe_min_improvement", &config.flight.shape_probe_min_improvement},
        {"advance_speed_mps", &config.flight.advance_speed_mps},
        {"advance_duration_seconds", &config.flight.advance_duration_seconds},
        {"retreat_distance_m", &config.flight.retreat_distance_m},
        {"light_diameter_m", &config.light_diameter_m},
        {"light_target_y_offset_ratio", &config.light_target_y_offset_ratio},
        {"log_interval_seconds", &config.log_interval_seconds},
    };
    for (const auto& field : numbers)
        if (!readNumber(fly, field.first, *field.second)) return false;
    if (!fly["armor_pass_area_ratio"].empty() &&
        !readNumber(fly, "armor_pass_area_ratio", config.flight.armor_pass_area_ratio)) return false;
    config.flight.max_search_yaw_radps = search_yaw_deg_s * static_cast<float>(CV_PI / 180.0);
    config.flight.armor = config.flight.armorAimConfig();
    if (config.communication.send_rate_hz <= 0 ||
        1000000 / config.communication.send_rate_hz == 0)
        return false;
    config.flight.armor.max_sample_gap_seconds = 4.0f / config.communication.send_rate_hz;
    if (!loadArmorAimConfig(fly, config.flight.armor) ||
        !loadArmorParams(armor_path, config.armor)) {
        std::cerr << "[配置] Armor 调整或灯条检测参数无效。\n";
        return false;
    }
    if (config.communication.device.empty() || config.communication.baud <= 0 ||
        config.communication.command_timeout_ms <= 0 || config.preflight_stable_seconds < 0 ||
        !nonnegative(config.flight.flight_height_m) || !nonnegative(config.flight.takeoff_speed_mps) ||
        !nonnegative(config.flight.height_tolerance_m) || !nonnegative(config.flight.search_timeout_seconds) ||
        !nonnegative(config.flight.target_loss_hold_seconds) ||
        !nonnegative(config.flight.target_distance_m) || !positive(config.flight.distance_tolerance_m) ||
        !nonnegative(config.flight.max_search_yaw_radps) || !nonnegative(config.flight.max_track_yaw_radps) ||
        !nonnegative(config.flight.max_forward_speed_mps) || !nonnegative(config.flight.max_lateral_speed_mps) ||
        !nonnegative(config.flight.max_vertical_speed_mps) || !nonnegative(config.flight.landing_speed_mps) ||
        !nonnegative(config.flight.landing_height_m) || !nonnegative(config.flight.landing_guard_seconds) ||
        !nonnegative(config.flight.preferred_ellipse_axis_ratio) ||
        !nonnegative(config.flight.front_observe_far_ellipse_ratio) ||
        !nonnegative(config.flight.front_observe_forward_speed_mps) ||
        !nonnegative(config.flight.front_observe_distance_m) ||
        !nonnegative(config.flight.front_stable_seconds) ||
        !nonnegative(config.flight.shape_probe_angular_speed_radps) ||
        !nonnegative(config.flight.shape_probe_interval_seconds) ||
        !nonnegative(config.flight.shape_probe_min_improvement) || !positive(config.light_diameter_m) ||
        !positive(config.flight.advance_speed_mps) ||
        !nonnegative(config.flight.advance_duration_seconds) ||
        !nonnegative(config.flight.retreat_distance_m) ||
        !nonnegative(config.flight.armor_pass_area_ratio) ||
        !nonnegative(config.log_interval_seconds)) {
        std::cerr << "[配置] 飞行参数超出有效范围。\n";
        return false;
    }

    cv::FileStorage camera(camera_path, cv::FileStorage::READ);
    if (!camera.isOpened()) {
        std::cerr << "[配置] 无法打开相机配置文件：" << camera_path << '\n';
        return false;
    }
    int width = 0, height = 0;
    if (!readInteger(camera, "input_width", width) || !readInteger(camera, "input_height", height) ||
        width != 320 || height != 180 ||
        !readScaledCameraMatrix(camera, cv::Size(width, height), config.camera_matrix) ||
        !readDistortionCoefficients(camera, config.dist_coeffs)) return false;
    config.focal_x_px = static_cast<float>(config.camera_matrix.at<double>(0, 0));
    const float guide_y_px = height * (0.5f + config.light_target_y_offset_ratio);
    if (!std::isfinite(guide_y_px)) {
        std::cerr << "[配置] light_target_y_offset_ratio 换算后的像素坐标无法表示。\n";
        return false;
    }
    std::vector<cv::Point2f> reference;
    cv::undistortPoints(std::vector<cv::Point2f>{{width * 0.5f, guide_y_px}}, reference,
        config.camera_matrix, config.dist_coeffs);
    config.flight.guide_ray_x = reference[0].x;
    config.flight.guide_ray_y = reference[0].y;
    config.flight.guide_tolerance_x = config.flight.armor.center_tolerance_px / config.focal_x_px;
    config.flight.guide_tolerance_y = config.flight.armor.center_tolerance_px /
        static_cast<float>(config.camera_matrix.at<double>(1, 1));
    if (!positive(config.focal_x_px) || !std::isfinite(config.flight.guide_ray_x) ||
        !std::isfinite(config.flight.guide_ray_y) ||
        !nonnegative(config.flight.guide_tolerance_x) ||
        !nonnegative(config.flight.guide_tolerance_y)) {
        std::cerr << "[配置] 引导灯目标射线或像素容差计算无效。\n";
        return false;
    }
    const std::pair<const char*, int*> light_integers[] = {
        {"light_threshold", &config.light.binary_threshold},
        {"light_min_area", &config.light.min_area}, {"light_max_area", &config.light.max_area},
        {"green_hue_min", &config.light.green_hue_min}, {"green_hue_max", &config.light.green_hue_max},
        {"green_saturation_min", &config.light.green_saturation_min},
        {"green_value_min", &config.light.green_value_min},
    };
    for (const auto& field : light_integers)
        if (!readInteger(camera, field.first, *field.second)) return false;
    if (!readNumber(camera, "light_min_circularity", config.light.min_circularity) ||
        !readNumber(camera, "light_max_aspect_ratio_diff", config.light.max_aspect_ratio_diff) ||
        !readNumber(camera, "min_green_ratio", config.light.min_green_ratio) ||
        !validLightDetectorParams(config.light)) return false;
    config.communication.enable_motion = true;
    return true;
}

VisionTarget makeVisionTarget(const LightResult& light, const RuntimeConfig& config) {
    VisionTarget target;
    if (!light.found || !std::isfinite(light.estimated_distance) ||
        light.estimated_distance <= 0.05f || light.estimated_distance > 20.0f ||
        !std::isfinite(light.ellipse_axis_ratio) || light.ellipse_axis_ratio <= 0.0f ||
        light.ellipse_axis_ratio > 1.0f || !std::isfinite(light.center.x) ||
        !std::isfinite(light.center.y)) return target;
    std::vector<cv::Point2f> rays;
    cv::undistortPoints(std::vector<cv::Point2f>{light.center}, rays,
                       config.camera_matrix, config.dist_coeffs);
    const float distance = light.estimated_distance * std::sqrt(light.ellipse_axis_ratio);
    target.x_m = rays[0].x * distance;
    target.y_m = rays[0].y * distance;
    target.z_m = distance;
    target.ellipse_axis_ratio = light.ellipse_axis_ratio;
    target.valid = std::isfinite(target.x_m) && std::isfinite(target.y_m);
    return target;
}

ArmorAimConfig StateMachineConfig::armorAimConfig() const {
    ArmorAimConfig result = armor;
    result.max_vertical_speed_mps = max_vertical_speed_mps;
    result.max_yaw_radps = max_track_yaw_radps;
    return result;
}

FlightStateMachine::FlightStateMachine(StateMachineConfig config)
    : config_(config), armor_aiming_(config.armorAimConfig()),
      shape_probe_(config.shape_probe_interval_seconds, config.shape_probe_min_improvement,
                    config.armor.max_sample_gap_seconds) {
    if (!std::isfinite(config.advance_speed_mps) || config.advance_speed_mps <= 0.0f ||
        !nonnegative(config.advance_duration_seconds) ||
        !nonnegative(config.retreat_distance_m) || !nonnegative(config.armor_pass_area_ratio))
        throw std::invalid_argument("前飞或后退参数无效");
    reset();
}

void FlightStateMachine::reset() {
    state_ = FlightState::Takeoff;
    state_started_ = std::chrono::steady_clock::now();
    armor_aiming_.reset(state_started_);
    guide_recovery_active_ = false;
    forward_handoff_complete_ = false;
    passage_visual_finished_ = false;
    passage_last_visible_ = {};
    frame_front_ready_ = front_proof_valid_ = false;
    front_proof_ratio_ = front_proof_bearing_rad_ = 0.0f;
    last_armor_observed_ = {};
    passage_samples_.clear();
    passage_started_ = {};
    frame_alignment_started_ = {};
    resetTrackingHistory();
    motion_heading_rad_ = 0.0f;
    motion_origin_x_m_ = motion_origin_y_m_ = motion_origin_z_m_ = 0.0f;
    retreat_origin_x_m_ = retreat_origin_y_m_ = 0.0f;
    motion_last_update_ = motion_last_position_at_ = {};
    motion_last_x_m_ = motion_last_y_m_ = motion_last_z_m_ = 0.0f;
    diagnostics_ = {};
}

void FlightStateMachine::resetTrackingHistory() {
    last_target_seen_ = {};
    front_stable_started_ = {};
    shape_probe_.reset();
    ellipse_ratio_samples_.clear();
    filtered_lateral_error_m_ = 0.0f;
    filtered_lateral_rate_mps_ = 0.0f;
    filtered_distance_rate_mps_ = 0.0f;
    hold_integral_forward_ = 0.0f;
    hold_integral_lateral_ = 0.0f;
    lateral_control_side_ = 0;
    front_alignment_complete_ = false;
    lateral_filter_initialized_ = false;
    distance_filter_initialized_ = false;
    last_target_ = {};
}

const char* FlightStateMachine::stateName() const {
    switch (state_) {
        case FlightState::Takeoff: return "TAKEOFF";
        case FlightState::Search: return "SEARCH";
        case FlightState::Track: return "TRACK";
        case FlightState::ArmorAlign: return "ARMOR_ALIGN";
        case FlightState::FlyForward: return "FLY_FORWARD";
        case FlightState::FlyBackward: return "FLY_BACKWARD";
        case FlightState::Land: return "LAND";
        case FlightState::Finished: return "FINISHED";
        case FlightState::Failsafe: return "FAILSAFE";
    }
    return "UNKNOWN";
}

bool FlightStateMachine::terminal() const {
    return state_ == FlightState::Finished || state_ == FlightState::Failsafe;
}

bool FlightStateMachine::needsArmorObservation() const {
    return state_ == FlightState::Search || state_ == FlightState::Track ||
           state_ == FlightState::ArmorAlign ||
           (state_ == FlightState::FlyForward && !passage_visual_finished_);
}

void FlightStateMachine::updateFrameFront(const FcState& fc, const VisionTarget& guide,
                                         const ArmorTarget& armor,
                                         std::chrono::steady_clock::time_point now) {
    frame_front_ready_ = false;
    const bool continuous = last_armor_observed_ != std::chrono::steady_clock::time_point{} &&
        now >= last_armor_observed_ &&
        now - last_armor_observed_ <= std::chrono::duration<double>(config_.armor.max_sample_gap_seconds);
    if (!continuous) front_proof_valid_ = false;
    if (!armor.valid) return;
    last_armor_observed_ = now;
    const float threshold = config_.preferred_ellipse_axis_ratio;
    if (threshold == 0.0f) {
        frame_front_ready_ = true;
        return;
    }
    const bool guide_known = guide.valid;
    const bool bars_known = armor.front_geometry_valid;
    const bool guide_front = guide_known && guide.ellipse_axis_ratio >= threshold;
    const bool bars_front = bars_known && armor.front_axis_ratio >= threshold;
    const bool heading_valid = fc.heading_valid && std::isfinite(fc.heading_rad);
    const float world_bearing = heading_valid ? fc.heading_rad + armor.bearing_error_rad : 0.0f;
    if (guide_front || bars_front) {
        frame_front_ready_ = true;
        front_proof_valid_ = heading_valid;
        front_proof_bearing_rad_ = world_bearing;
        front_proof_ratio_ = guide_front && bars_front
            ? std::min(guide.ellipse_axis_ratio, armor.front_axis_ratio)
            : (guide_front ? guide.ellipse_axis_ratio : armor.front_axis_ratio);
        return;
    }
    // 入口必须达到门槛，已确认方向仅容忍很小的测量回落。
    const float margin = std::min(0.02f, threshold * 0.10f);
    if ((guide_known && guide.ellipse_axis_ratio < threshold - margin) ||
        (bars_known && armor.front_axis_ratio_upper < threshold - margin) ||
        !front_proof_valid_ || !heading_valid) {
        front_proof_valid_ = false;
        return;
    }
    const float bearing_change = std::abs(std::remainder(world_bearing - front_proof_bearing_rad_,
                                                         static_cast<float>(2.0 * CV_PI)));
    const float angle_margin = std::max(0.0f,
        std::acos(std::clamp(threshold, 0.0f, 1.0f)) -
        std::acos(std::clamp(front_proof_ratio_, 0.0f, 1.0f))) + std::atan(config_.guide_tolerance_x);
    frame_front_ready_ = bearing_change <= angle_margin;
    if (!frame_front_ready_) front_proof_valid_ = false;
}

void FlightStateMachine::changeState(FlightState next,
                                     std::chrono::steady_clock::time_point now) {
    if (state_ == next) return;
    state_ = next;
    state_started_ = now;
    diagnostics_.shape_probe_active = false;
    diagnostics_.shape_probe_radius_m = 0.0f;
    diagnostics_.shape_probe_angular_speed_radps = 0.0f;
    diagnostics_.shape_probe_speed_mps = 0.0f;
    diagnostics_.shape_probe_yaw_radps = 0.0f;
    if (next == FlightState::ArmorAlign) {
        if (frame_alignment_started_ == std::chrono::steady_clock::time_point{})
            frame_alignment_started_ = now;
        armor_aiming_.reset(now);
        guide_recovery_active_ = false;
    }
    if (next == FlightState::Search) resetTrackingHistory();
}

float FlightStateMachine::clamp(float value, float limit) const {
    if (!std::isfinite(value)) return 0.0f;
    return std::max(-limit, std::min(limit, value));
}

bool FlightStateMachine::freshAndUsable(const FcState& fc) const {
    return fc.heartbeat_valid && fc.optical_flow_distance_valid &&
           std::isfinite(fc.optical_flow_distance_m) && fc.optical_flow_distance_m >= 0.0f;
}

FcCommand FlightStateMachine::zeroCommand() const {
    return FcCommand{};
}

void FlightStateMachine::captureMotionReference(const FcState& fc) {
    motion_heading_rad_ = fc.heading_rad;
    motion_origin_x_m_ = fc.local_x_m;
    motion_origin_y_m_ = fc.local_y_m;
    motion_origin_z_m_ = fc.local_z_m;
}

FcCommand FlightStateMachine::alignArmor(const FcState& fc, const VisionTarget& guide,
                                        const ArmorTarget& armor,
                                        std::chrono::steady_clock::time_point now) {
    if (armor.valid && !frame_front_ready_) {
        changeState(FlightState::Track, now);
        return trackGuide(guide, armor, now);
    }
    FcCommand command = armor_aiming_.update(armor, now, guide.valid);
    diagnostics_.armor = armor_aiming_.diagnostics();
    if (diagnostics_.armor.timed_out || diagnostics_.armor.target_lost) {
        changeState(FlightState::Land, now);
        return zeroCommand();
    }
    if (diagnostics_.armor.complete) {
        captureMotionReference(fc);
        forward_handoff_complete_ = false;
        passage_visual_finished_ = false;
        passage_last_visible_ = {};
        passage_samples_.clear();
        passage_started_ = {};
        motion_last_update_ = motion_last_position_at_ = {};
        changeState(FlightState::FlyForward, now);
        armor_aiming_.reset(now);
        return moveAlongHeading(fc, now, armor, guide);
    }
    if (!armor.valid && guide.valid) {
        if (!guide_recovery_active_) resetTrackingHistory();
        guide_recovery_active_ = true;
        return trackGuide(guide, armor, now);
    }
    guide_recovery_active_ = false;
    return command;
}

bool FlightStateMachine::passageAreaReady(const FcState& fc, const ArmorTarget& armor,
                                         std::chrono::steady_clock::time_point now) {
    if (!armor.valid || armor.area_ratio <= 0.0f) {
        passage_samples_.clear();
        return false;
    }
    if (!passage_samples_.empty()) {
        const auto& previous = passage_samples_.back();
        const float gap = std::chrono::duration<float>(now - previous.time).count();
        if (gap == 0.0f) return false;
        if (gap < 0.0f || gap > config_.armor.max_sample_gap_seconds ||
            armor.area_ratio > previous.area * 4.0f || armor.area_ratio < previous.area * 0.25f)
            passage_samples_.clear();
    }
    passage_samples_.push_back({now, armor.area_ratio, fc.local_x_m, fc.local_y_m, fc.heading_rad});
    // 保留连续段起点和最近三帧，慢速接近也能累积尺度与实测位移。
    if (passage_samples_.size() > 4) passage_samples_.erase(passage_samples_.begin() + 1);
    if (passage_samples_.size() < 4 || armor.area_ratio < config_.armor_pass_area_ratio)
        return false;
    unsigned int growing = 0;
    for (std::size_t i = 1; i < passage_samples_.size(); ++i) {
        if (passage_samples_[i].area < passage_samples_[i - 1].area * 0.97f) return false;
        if (passage_samples_[i].area > passage_samples_[i - 1].area) ++growing;
    }
    const auto& first = passage_samples_.front();
    const float forward_m = (fc.local_x_m - first.x_m) * std::cos(first.heading_rad) +
                             (fc.local_y_m - first.y_m) * std::sin(first.heading_rad);
    // 面积增长必须伴随实际前进，原地转动或单帧误配不能启动穿越计时。
    return growing >= 2 && armor.area_ratio >= first.area * 1.02f &&
           forward_m > kTrackLateralDeadbandM;
}

FcCommand FlightStateMachine::moveAlongHeading(const FcState& fc,
                                              std::chrono::steady_clock::time_point now,
                                              const ArmorTarget& armor, const VisionTarget& guide) {
    if (!fc.local_position_valid || !fc.heading_valid ||
        !std::isfinite(fc.local_x_m) || !std::isfinite(fc.local_y_m) ||
        !std::isfinite(fc.local_z_m) || !std::isfinite(fc.heading_rad) ||
        !std::isfinite(fc.local_vx_mps) || !std::isfinite(fc.local_vy_mps) ||
        !std::isfinite(fc.local_vz_mps) || now < state_started_ ||
        (motion_last_update_ != std::chrono::steady_clock::time_point{} && now < motion_last_update_)) {
        changeState(FlightState::Failsafe, now);
        return zeroCommand();
    }
    const auto previous_update = motion_last_update_;
    motion_last_update_ = now;
    const float position_change = std::hypot(
        std::hypot(fc.local_x_m - motion_last_x_m_, fc.local_y_m - motion_last_y_m_),
        fc.local_z_m - motion_last_z_m_);
    if (motion_last_position_at_ != std::chrono::steady_clock::time_point{} && position_change > 0.0f) {
        const float dt = std::chrono::duration<float>(now - motion_last_position_at_).count();
        const float bounded_dt = std::min(dt, config_.armor.max_sample_gap_seconds);
        const float speed_bound = std::hypot(std::hypot(config_.max_forward_speed_mps,
            config_.max_lateral_speed_mps), config_.max_vertical_speed_mps);
        // 给位置噪声和响应延迟保留余量，拒绝估计器坐标跳变造成的虚假位移。
        if (dt <= 0.0f || position_change > 2.0f * speed_bound * bounded_dt +
                                                   2.0f * config_.distance_tolerance_m) {
            changeState(FlightState::Failsafe, now);
            return zeroCommand();
        }
    }
    if (motion_last_position_at_ == std::chrono::steady_clock::time_point{} || position_change > 0.0f) {
        motion_last_x_m_ = fc.local_x_m;
        motion_last_y_m_ = fc.local_y_m;
        motion_last_z_m_ = fc.local_z_m;
        motion_last_position_at_ = now;
    }
    float elapsed = std::chrono::duration<float>(now - state_started_).count();
    FcCommand visual_command;
    bool visual_updated = false;
    if (state_ == FlightState::FlyForward && !forward_handoff_complete_) {
        if (!armor.valid) {
            passage_samples_.clear();
            changeState(FlightState::ArmorAlign, now);
            return zeroCommand();
        }
        if (!frame_front_ready_) {
            passage_samples_.clear();
            changeState(FlightState::Track, now);
            return trackGuide(guide, armor, now);
        }
        visual_command = armor_aiming_.update(armor, now);
        visual_updated = true;
        diagnostics_.armor = armor_aiming_.diagnostics();
        if (diagnostics_.armor.timed_out) {
            changeState(FlightState::Land, now);
            return zeroCommand();
        }
        if (passageAreaReady(fc, armor, now) && diagnostics_.armor.complete) {
            // 面积条件只启动穿越计时，框口仍可见时继续视觉修正。
            captureMotionReference(fc);
            passage_started_ = now;
            passage_last_visible_ = now;
            passage_visual_finished_ = false;
            forward_handoff_complete_ = true;
        }
    }
    if (state_ == FlightState::FlyForward && forward_handoff_complete_ &&
        std::chrono::duration<float>(now - passage_started_).count() >= config_.advance_duration_seconds) {
        if (!passage_visual_finished_ &&
            (passage_last_visible_ == previous_update || (armor.valid &&
             now - passage_last_visible_ <=
                 std::chrono::duration<double>(config_.armor.max_sample_gap_seconds))))
            captureMotionReference(fc);
        retreat_origin_x_m_ = fc.local_x_m;
        retreat_origin_y_m_ = fc.local_y_m;
        changeState(FlightState::FlyBackward, now);
        elapsed = 0.0f;
    }
    diagnostics_.motion_elapsed_seconds = elapsed;
    float visual_weight = 0.0f;
    float forward_scale = 1.0f;
    if (state_ == FlightState::FlyForward && !forward_handoff_complete_) {
        forward_scale = config_.armor.response_seconds > 0.0f
            ? std::clamp(elapsed / config_.armor.response_seconds, 0.0f, 1.0f) : 1.0f;
        const float error = std::max(std::abs(armor.error_x_px), std::abs(armor.error_y_px));
        const float centering_scale = config_.armor.center_tolerance_px > 0.0f
            ? std::clamp(2.0f - error / config_.armor.center_tolerance_px, 0.0f, 1.0f)
            : (error == 0.0f ? 1.0f : 0.0f);
        forward_scale *= centering_scale;
        visual_weight = 1.0f;
        captureMotionReference(fc);
    } else if (state_ == FlightState::FlyForward && !passage_visual_finished_) {
        const bool expired = now - passage_last_visible_ >
                std::chrono::duration<double>(config_.armor.max_sample_gap_seconds);
        if (expired) {
            if (passage_last_visible_ == previous_update) captureMotionReference(fc);
            passage_visual_finished_ = true;
            armor_aiming_.trackCenter({}, now);
        } else if (armor.valid) {
            if (!visual_updated) visual_command = armor_aiming_.trackCenter(armor, now);
            visual_weight = 1.0f;
            passage_last_visible_ = now;
            captureMotionReference(fc);
        } else {
            armor_aiming_.trackCenter({}, now);
            if (passage_last_visible_ == previous_update) captureMotionReference(fc);
            if (now - passage_last_visible_ >
                std::chrono::duration<double>(config_.armor.max_sample_gap_seconds))
                passage_visual_finished_ = true;
        }
    }
    const float cosine = std::cos(motion_heading_rad_);
    const float sine = std::sin(motion_heading_rad_);
    float speed = config_.advance_speed_mps * forward_scale;
    if (state_ == FlightState::FlyBackward) {
        const float travelled = -((fc.local_x_m - retreat_origin_x_m_) * cosine +
                                  (fc.local_y_m - retreat_origin_y_m_) * sine);
        const float remaining = config_.retreat_distance_m - travelled;
        diagnostics_.retreat_travelled_m = travelled;
        diagnostics_.retreat_remaining_m = std::max(0.0f, remaining);
        // 小距离任务使用相同比例的容差，避免直接跳过整个后退过程。
        const float tolerance = std::min(config_.distance_tolerance_m,
                                          config_.retreat_distance_m * 0.10f);
        const float effective_speed = std::min(config_.advance_speed_mps,
                                                config_.max_forward_speed_mps);
        if (remaining <= tolerance || effective_speed == 0.0f) {
            changeState(FlightState::Land, now);
            return zeroCommand();
        }
        // 超时同时计入匀速行程与比例减速时间，适用于不同速度和距离。
        const double timeout = std::max(5.0, 2.0 * (config_.retreat_distance_m /
            effective_speed + std::log(config_.retreat_distance_m / tolerance) /
            kTrackPositionGain));
        diagnostics_.retreat_timed_out = elapsed >= timeout;
        if (diagnostics_.retreat_timed_out) {
            changeState(FlightState::Land, now);
            return zeroCommand();
        }
        speed = -std::min(effective_speed, kTrackPositionGain * remaining);
    }
    // 使用当前参考保持航向、高度和直线路径，NED 位置用于计算横向偏差。
    const float cross_error = -(fc.local_x_m - motion_origin_x_m_) * sine +
                               (fc.local_y_m - motion_origin_y_m_) * cosine;
    const float right_speed = clamp(-kTrackPositionGain * cross_error,
                                    config_.max_lateral_speed_mps);
    const float heading_error = std::remainder(motion_heading_rad_ - fc.heading_rad,
                                                static_cast<float>(2.0 * CV_PI));
    const float body_forward = speed * std::cos(heading_error) -
                               right_speed * std::sin(heading_error);
    const float body_right = speed * std::sin(heading_error) +
                             right_speed * std::cos(heading_error);
    const auto componentScale = [](float component, float limit) {
        return std::abs(component) > limit ? limit / std::abs(component) : 1.0f;
    };
    const float scale = std::min(componentScale(body_forward, config_.max_forward_speed_mps),
                                 componentScale(body_right, config_.max_lateral_speed_mps));
    FcCommand command;
    command.vx = -body_forward * scale;
    command.vy = -body_right * scale;
    command.vz = clamp(kTrackVerticalGain * (motion_origin_z_m_ - fc.local_z_m),
                        config_.max_vertical_speed_mps);
    command.vyaw = clamp(-0.8f * heading_error, config_.max_track_yaw_radps);
    command.vz = clamp(visual_weight * visual_command.vz + (1.0f - visual_weight) * command.vz,
                        config_.max_vertical_speed_mps);
    command.vyaw = clamp(visual_weight * visual_command.vyaw + (1.0f - visual_weight) * command.vyaw,
                          config_.max_track_yaw_radps);
    return command;
}

FcCommand FlightStateMachine::trackGuide(const VisionTarget& target, const ArmorTarget& armor,
                                         std::chrono::steady_clock::time_point now) {
    FcCommand command{};
    const FcCommand armor_command = armor_aiming_.trackCenter(armor, now);
    const bool armor_needs_centering = armor.valid &&
        (std::abs(armor.error_x_px) > config_.armor.center_tolerance_px ||
         std::abs(armor.error_y_px) > config_.armor.center_tolerance_px);
    const bool center_only = armor_needs_centering && frame_front_ready_;
    diagnostics_.armor_switch_distance_m = config_.target_distance_m;
    auto previous_target_time = last_target_seen_;
    if (target.valid) {
        const float gap = std::chrono::duration<float>(now - previous_target_time).count();
        if (previous_target_time == std::chrono::steady_clock::time_point{} ||
            gap > config_.armor.max_sample_gap_seconds || gap < 0.0f) {
            resetTrackingHistory();
            previous_target_time = {};
        }
        const float lateral_error = target.x_m - config_.guide_ray_x * target.z_m;
        const float previous_filtered_error = filtered_lateral_error_m_;
        const float previous_distance = last_target_.z_m;
        if (!lateral_filter_initialized_) {
            filtered_lateral_error_m_ = lateral_error;
            filtered_lateral_rate_mps_ = 0.0f;
            lateral_filter_initialized_ = true;
        } else {
            constexpr float kLateralErrorEmaWeight = 0.25f;
            filtered_lateral_error_m_ =
                kLateralErrorEmaWeight * lateral_error +
                (1.0f - kLateralErrorEmaWeight) * filtered_lateral_error_m_;
            const float elapsed = std::chrono::duration<float>(
                now - previous_target_time).count();
            if (elapsed > 0.0f && elapsed <= 0.5f) {
                const float measured_rate =
                    (filtered_lateral_error_m_ - previous_filtered_error) / elapsed;
                filtered_lateral_rate_mps_ =
                    kLateralErrorEmaWeight * measured_rate +
                    (1.0f - kLateralErrorEmaWeight) * filtered_lateral_rate_mps_;
            } else {
                filtered_lateral_rate_mps_ = 0.0f;
            }
        }
        const float elapsed = std::chrono::duration<float>(
            now - previous_target_time).count();
        if (distance_filter_initialized_ && elapsed > 0.0f && elapsed <= 0.5f) {
            constexpr float kDistanceRateEmaWeight = 0.20f;
            const float measured_distance_rate = (target.z_m - previous_distance) / elapsed;
            filtered_distance_rate_mps_ =
                kDistanceRateEmaWeight * measured_distance_rate +
                (1.0f - kDistanceRateEmaWeight) * filtered_distance_rate_mps_;
        } else {
            filtered_distance_rate_mps_ = 0.0f;
        }
        distance_filter_initialized_ = true;
        last_target_ = target;
        last_target_seen_ = now;
    } else {
        filtered_lateral_rate_mps_ = 0.0f;
        filtered_distance_rate_mps_ = 0.0f;
        ellipse_ratio_samples_.clear();
        shape_probe_.pause();
        front_stable_started_ = {};
        if (armor.valid) return armor_command;
        const auto hold_duration = std::chrono::duration<double>(config_.target_loss_hold_seconds);
        if (last_target_seen_ == std::chrono::steady_clock::time_point{} ||
            now - last_target_seen_ > hold_duration) {
            changeState(FlightState::Search, now);
            return command;
        }
    }
    const VisionTarget& active_target = target.valid ? target : last_target_;
    const float distance_error = active_target.z_m - config_.target_distance_m;
    const float lateral_error = active_target.x_m - config_.guide_ray_x * active_target.z_m;
    const float vertical_error = active_target.y_m - config_.guide_ray_y * active_target.z_m;
    const float lateral_tolerance = config_.guide_tolerance_x * active_target.z_m;
    const float vertical_tolerance = config_.guide_tolerance_y * active_target.z_m;

    // 跟踪时三个平移轴独立控制，避免高度未对齐时暂停前后/左右移动。
    // 应用层约定 vx<0 向前、vy<0 向右、vz>0 向下。
    const float shape_ratio = std::isfinite(active_target.ellipse_axis_ratio)
                                   ? std::max(0.0f, std::min(1.0f, active_target.ellipse_axis_ratio))
                                   : 0.0f;
    const auto trend_window = std::chrono::duration<double>(config_.shape_probe_interval_seconds);
    if (target.valid) {
        ellipse_ratio_samples_.emplace_back(now, shape_ratio);
        while (!ellipse_ratio_samples_.empty() &&
               now - ellipse_ratio_samples_.front().first > trend_window * 2) {
            ellipse_ratio_samples_.pop_front();
        }
    }
    float average_shape_ratio = shape_ratio;
    if (!ellipse_ratio_samples_.empty()) {
        float all_sum = 0.0f;
        for (const auto& sample : ellipse_ratio_samples_) all_sum += sample.second;
        average_shape_ratio = all_sum /
            static_cast<float>(ellipse_ratio_samples_.size());
    }

    const float alignment_near_distance = config_.target_distance_m;
    const float alignment_span = config_.front_observe_distance_m -
                                 alignment_near_distance;
    // 没有远近距离跨度时，直接使用目标位置的轴比要求。
    const float alignment_progress = alignment_span > 0.0f ? std::clamp(
        (config_.front_observe_distance_m - active_target.z_m) / alignment_span, 0.0f, 1.0f) : 1.0f;
    const float required_shape_ratio = armor.valid ? config_.preferred_ellipse_axis_ratio :
        config_.front_observe_far_ellipse_ratio +
        alignment_progress * (config_.preferred_ellipse_axis_ratio -
                              config_.front_observe_far_ellipse_ratio);
    const bool shape_is_satisfactory = shape_ratio >= required_shape_ratio &&
                                        average_shape_ratio >= required_shape_ratio;
    if (target.valid && !shape_is_satisfactory) {
        front_alignment_complete_ = false;
        front_stable_started_ = {};
        hold_integral_forward_ = 0.0f;
    }

    const bool front_alignment_active = !front_alignment_complete_;
    diagnostics_.average_shape_ratio = average_shape_ratio;
    diagnostics_.required_shape_ratio = required_shape_ratio;
    diagnostics_.front_alignment_active = front_alignment_active;
    const float shape_scale = required_shape_ratio > 0.0f ? std::clamp(
        average_shape_ratio / required_shape_ratio, 0.25f, 1.0f) : 1.0f;
    command.vx = clamp(-kTrackPositionGain * distance_error * shape_scale -
                           kTrackForwardDampingSeconds * filtered_distance_rate_mps_,
                       config_.max_forward_speed_mps);
    const float bearing_rad = std::atan2(active_target.x_m, active_target.z_m) -
                              std::atan(config_.guide_ray_x);
    command.vyaw = armor.valid ? armor_command.vyaw :
        clamp(-kTrackYawGain * bearing_rad, config_.max_track_yaw_radps);

    if (lateral_control_side_ == 0) {
        if (filtered_lateral_error_m_ > kTrackLateralDeadbandM) {
            lateral_control_side_ = 1;
        } else if (filtered_lateral_error_m_ < -kTrackLateralDeadbandM) {
            lateral_control_side_ = -1;
        }
    } else if (lateral_control_side_ > 0 &&
               filtered_lateral_error_m_ < -kTrackLateralReverseThresholdM) {
        lateral_control_side_ = -1;
    } else if (lateral_control_side_ < 0 &&
               filtered_lateral_error_m_ > kTrackLateralReverseThresholdM) {
        lateral_control_side_ = 1;
    }

    float lateral_position_speed = 0.0f;
    if (lateral_control_side_ > 0 &&
        filtered_lateral_error_m_ > kTrackLateralDeadbandM) {
        lateral_position_speed = -kTrackPositionGain *
            (filtered_lateral_error_m_ - kTrackLateralDeadbandM);
    } else if (lateral_control_side_ < 0 &&
               filtered_lateral_error_m_ < -kTrackLateralDeadbandM) {
        lateral_position_speed = -kTrackPositionGain *
            (filtered_lateral_error_m_ + kTrackLateralDeadbandM);
    }
    const float lateral_damping_speed = -kTrackLateralDampingSeconds *
                                        filtered_lateral_rate_mps_;
    const bool hold_region = target.valid && !center_only && (!armor.valid || frame_front_ready_) &&
        std::abs(distance_error) <= kTrackHoldDistanceWindowM &&
        std::abs(lateral_error) <= 2.0f * lateral_tolerance &&
        std::abs(vertical_error) <= 2.0f * vertical_tolerance;
    if (hold_region) {
        const float dt = std::chrono::duration<float>(now - previous_target_time).count();
        if (dt > 0.0f && dt <= 0.5f) {
            hold_integral_forward_ = clamp(
                hold_integral_forward_ + distance_error * dt,
                kTrackHoldIntegralLimitMps / kTrackHoldIntegralGain);
            hold_integral_lateral_ = clamp(
                hold_integral_lateral_ + filtered_lateral_error_m_ * dt,
                kTrackHoldIntegralLimitMps / kTrackHoldIntegralGain);
        }
    } else if (target.valid) {
        hold_integral_forward_ = 0.0f;
        hold_integral_lateral_ = 0.0f;
    }
    command.vx = clamp(command.vx - kTrackHoldIntegralGain * hold_integral_forward_,
                       config_.max_forward_speed_mps);
    // 距离过近时，径向距离控制只允许远离目标；圆周切向速度单独计算。
    if (active_target.z_m < config_.target_distance_m) {
        command.vx = std::max(0.0f, command.vx);
    }
    const float lateral_integral_speed = -kTrackHoldIntegralGain * hold_integral_lateral_;
    const bool probe_condition = target.valid && !shape_is_satisfactory;
    if (front_alignment_active && target.valid &&
        shape_is_satisfactory) {
        if (front_stable_started_ == std::chrono::steady_clock::time_point{}) {
            front_stable_started_ = now;
        }
        if (now - front_stable_started_ >=
            std::chrono::duration<double>(config_.front_stable_seconds)) {
            front_alignment_complete_ = true;
            front_stable_started_ = {};
        }
    } else if (front_alignment_active) {
        front_stable_started_ = {};
    }
    diagnostics_.front_alignment_complete = front_alignment_complete_;
    if (front_stable_started_ != std::chrono::steady_clock::time_point{}) {
        diagnostics_.front_stable_elapsed_seconds =
            std::chrono::duration<float>(now - front_stable_started_).count();
    }
    const float lateral_correction = lateral_position_speed + lateral_damping_speed +
                                     lateral_integral_speed;
    if (front_alignment_active) {
        command.vx = clamp(command.vx,
                           config_.front_observe_forward_speed_mps);
    }
    if (std::abs(distance_error) <= config_.distance_tolerance_m) command.vx = 0.0f;
    if (armor.valid && !frame_front_ready_ && command.vx < 0.0f) command.vx = 0.0f;
    if (probe_condition) {
        const double x = active_target.x_m;
        const double z = active_target.z_m;
        const float centering_yaw = armor.valid ? armor_command.vyaw : clamp(command.vyaw +
            static_cast<float>(z * lateral_correction / (x * x + z * z)),
            config_.max_track_yaw_radps);
        int probe_direction = shape_probe_.direction();
        ShapeProbeMotion motion = makeShapeProbeMotion(
            config_, active_target, probe_direction, command.vx, centering_yaw);
        const int next_direction = shape_probe_.update(
            shape_ratio, now, motion.angular_speed_radps > 0.0f);
        if (next_direction != probe_direction) {
            probe_direction = next_direction;
            motion = makeShapeProbeMotion(
                config_, active_target, probe_direction, command.vx, centering_yaw);
        }
        command = motion.command;
        diagnostics_.shape_probe_active = motion.angular_speed_radps > 0.0f;
        diagnostics_.shape_probe_direction = probe_direction;
        diagnostics_.shape_probe_radius_m = motion.radius_m;
        diagnostics_.shape_probe_angular_speed_radps = motion.angular_speed_radps;
        diagnostics_.shape_probe_speed_mps = motion.radius_m * motion.angular_speed_radps;
        diagnostics_.shape_probe_yaw_radps = -probe_direction * motion.angular_speed_radps;
    } else {
        shape_probe_.pause();
        // 相机主点与目标像素不同，接近时补偿目标水平射线对应的位置变化。
        command.vy = clamp(lateral_correction + config_.guide_ray_x * command.vx,
                           config_.max_lateral_speed_mps);
    }
    // 正面不足时保留圆周几何；正面成立后由框口中心控制接近方向和高度。
    if (armor.valid) {
        command.vz = armor_command.vz;
        if (center_only) {
            command.vx = 0.0f;
            command.vy = 0.0f;
            command.vyaw = armor_command.vyaw;
        }
    } else {
        if (std::abs(vertical_error) > vertical_tolerance) {
            command.vz = clamp(kTrackVerticalGain * vertical_error,
                               config_.max_vertical_speed_mps);
        } else {
            command.vz = 0.0f;
        }
        const float depth_speed = command.vx - command.vyaw * active_target.x_m;
        command.vz = clamp(command.vz - config_.guide_ray_y * depth_speed,
                           config_.max_vertical_speed_mps);
    }
    diagnostics_.armor_switch_distance_reached = target.valid &&
        std::abs(distance_error) <= config_.distance_tolerance_m && armor.valid &&
        front_alignment_complete_ &&
        shape_ratio >= config_.preferred_ellipse_axis_ratio &&
        average_shape_ratio >= config_.preferred_ellipse_axis_ratio;
    return command;
}

FcCommand FlightStateMachine::update(const FcState& fc,
                                     const VisionTarget& target,
                                     std::chrono::steady_clock::time_point now,
                                     const ArmorTarget& armor) {
    FcCommand command{};
    diagnostics_ = {};
    diagnostics_.front_alignment_complete = front_alignment_complete_;
    diagnostics_.shape_probe_direction = shape_probe_.direction();
    if (state_ == FlightState::FlyForward || state_ == FlightState::FlyBackward)
        diagnostics_.armor = armor_aiming_.diagnostics();

    // 心跳或光流失效时禁止继续输出运动指令。搜索和降落都依赖光流高度
    // 保护，因此不能在数据失效后“保持上一次速度”。
    if (!freshAndUsable(fc)) {
        changeState(FlightState::Failsafe, now);
        return command;
    }
    if (target.valid && (!std::isfinite(target.x_m) || !std::isfinite(target.y_m) ||
        !std::isfinite(target.z_m) || target.z_m <= 0.0f ||
        !std::isfinite(target.ellipse_axis_ratio) || target.ellipse_axis_ratio <= 0.0f ||
        target.ellipse_axis_ratio > 1.0f)) {
        changeState(FlightState::Failsafe, now);
        return command;
    }
    if (armor.valid && (!std::isfinite(armor.error_x_px) || !std::isfinite(armor.error_y_px) ||
        !std::isfinite(armor.bearing_error_rad) || !std::isfinite(armor.elevation_error_rad) ||
        !nonnegative(armor.area_ratio) || armor.area_ratio > 1.0f ||
        (armor.front_geometry_valid && (!nonnegative(armor.front_axis_ratio) || armor.front_axis_ratio > 1.0f ||
         !nonnegative(armor.front_axis_ratio_upper) || armor.front_axis_ratio_upper > 1.0f ||
         armor.front_axis_ratio_upper < armor.front_axis_ratio)))) {
        changeState(FlightState::Failsafe, now);
        return command;
    }
    updateFrameFront(fc, target, armor, now);
    if ((state_ == FlightState::Search || state_ == FlightState::Track || state_ == FlightState::ArmorAlign ||
         (state_ == FlightState::FlyForward && !forward_handoff_complete_)) &&
        frame_alignment_started_ != std::chrono::steady_clock::time_point{} &&
        now - frame_alignment_started_ >= std::chrono::duration<double>(config_.armor.timeout_seconds)) {
        diagnostics_.armor.timed_out = true;
        diagnostics_.armor.elapsed_seconds =
            std::chrono::duration<float>(now - frame_alignment_started_).count();
        changeState(FlightState::Land, now);
        return command;
    }

    switch (state_) {
        case FlightState::Takeoff: {
            const float height = fc.height_valid ? fc.height_m : fc.optical_flow_distance_m;
            // 地面上的有效相对高度可以为 0，不要求先达到最小离地高度才起飞。
            // 仍拒绝非有限值及无效负值，并在下方保留起飞目标高度判断。
            if (!std::isfinite(height) || height < 0.0f) {
                changeState(FlightState::Failsafe, now);
                break;
            }
            if (height + config_.height_tolerance_m < config_.flight_height_m) {
                // 应用层约定 vz > 0 为下降，所以起飞必须是负值。
                command.vz = -config_.takeoff_speed_mps;
            } else {
                changeState(target.valid ? FlightState::Track : FlightState::Search, now);
            }
            break;
        }

        case FlightState::Search: {
            if (armor.valid && frame_front_ready_) {
                changeState(FlightState::ArmorAlign, now);
                command = alignArmor(fc, target, armor, now);
                break;
            }
            if (target.valid) {
                last_target_ = target;
                last_target_seen_ = now;
                changeState(FlightState::Track, now);
                command = trackGuide(target, armor, now);
                break;
            }
            if (now - state_started_ >=
                std::chrono::duration<double>(config_.search_timeout_seconds)) {
                changeState(FlightState::Land, now);
                break;
            }
            // GLOBAL_POSITION_INT.relative_alt 是相对起飞点高度，优先用它稳高；
            // 遥测短暂不可用时，才回退到有效的光流测距高度。
            const float height = fc.height_valid ? fc.height_m : fc.optical_flow_distance_m;
            if (!std::isfinite(height) || height < 0.0f) {
                changeState(FlightState::Failsafe, now);
                break;
            }
            const FcCommand armor_command = armor_aiming_.trackCenter(armor, now);
            if (armor.valid) {
                command = armor_command;
                break;
            }
            const float height_error = config_.flight_height_m - height;
            // 仅在高度超出容差时用 vertical_speed_mps 大小进行升降修正；
            // 容差内保持 vz 为 0，不发送垂直补偿速度。
            if (std::abs(height_error) > config_.height_tolerance_m) {
                // BODY_NED 的 +Z 向下，低于目标高度时输出负 vz 上升。
                command.vz = height_error > 0.0f
                                 ? -config_.max_vertical_speed_mps
                                 : config_.max_vertical_speed_mps;
            }
            command.vyaw = config_.max_search_yaw_radps;
            break;
        }

        case FlightState::Track: {
            command = trackGuide(target, armor, now);
            if (state_ == FlightState::Track && armor.valid && frame_front_ready_) {
                changeState(FlightState::ArmorAlign, now);
                command = alignArmor(fc, target, armor, now);
            }
            break;
        }

        case FlightState::ArmorAlign: {
            command = alignArmor(fc, target, armor, now);
            break;
        }

        case FlightState::FlyForward:
        case FlightState::FlyBackward:
            command = moveAlongHeading(fc, now, armor, target);
            break;

        case FlightState::Land: {
            // 进入降落后先短暂保持高度，再根据光流距离判断停桨条件。
            const float land_elapsed =
                std::chrono::duration<float>(now - state_started_).count();
            if (land_elapsed < config_.landing_guard_seconds) {
                command.vz = 0.0f;
                break;
            }
            // 停桨阈值必须使用光流/测距模块的离地距离。GLOBAL_POSITION_INT
            // 在低空时可能有延迟，不能用它替代最后 10 cm 的安全判断。
            const float optical_height = fc.optical_flow_distance_m;
            if (!std::isfinite(optical_height) || optical_height < 0.0f) {
                changeState(FlightState::Failsafe, now);
                break;
            }
            if (optical_height <= config_.landing_height_m) {
                // 主程序在正常模式下看到 land_done 后发送强制停桨指令；测试模式
                // 只结束状态机，不发送任何停桨/解锁相关命令。
                command.land_done = true;
                changeState(FlightState::Finished, now);
                break;
            }
            // 降落阶段不再依赖目标识别，但仍持续检查心跳、光流和高度。
            command.vz = config_.landing_speed_mps;
            break;
        }

        case FlightState::Finished:
        case FlightState::Failsafe:
            break;
    }
    return command;
}
