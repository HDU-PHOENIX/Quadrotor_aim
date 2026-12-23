#include "state_machine.hpp"
#include "camera_intrinsics.hpp"

#include <opencv2/imgproc.hpp>
#if CV_VERSION_MAJOR >= 5
#include <opencv2/geometry.hpp>
#else
#include <opencv2/calib3d.hpp>
#endif

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

namespace {
using flight_detail::kSingleBarConfirmations;
using flight_detail::nonnegative;
using flight_detail::positive;

double motionSpeed(double vx, double vy, double vz) {
    return std::hypot(std::hypot(vx, vy), vz);
}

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
        {"search_timeout_seconds", &config.flight.search_timeout_seconds},
        {"target_loss_hold_seconds", &config.flight.target_loss_hold_seconds},
        {"search_yaw_speed_deg_s", &search_yaw_deg_s},
        {"target_distance_m", &config.flight.target_distance_m},
        {"distance_tolerance_m", &config.flight.distance_tolerance_m},
        {"forward_speed_mps", &config.flight.max_forward_speed_mps},
        {"lateral_speed_mps", &config.flight.max_lateral_speed_mps},
        {"vertical_speed_mps", &config.flight.max_vertical_speed_mps},
        {"landing_speed_mps", &config.flight.landing_speed_mps},
        {"yaw_max_radps", &config.flight.max_track_yaw_radps},
        {"track_min_ellipse_ratio", &config.flight.preferred_ellipse_axis_ratio},
        {"front_observe_far_ellipse_ratio", &config.flight.front_observe_far_ellipse_ratio},
        {"front_observe_forward_speed_mps", &config.flight.front_observe_forward_speed_mps},
        {"front_observe_distance_m", &config.flight.front_observe_distance_m},
        {"shape_probe_angular_speed_radps", &config.flight.shape_probe_angular_speed_radps},
        {"advance_speed_mps", &config.flight.advance_speed_mps},
        {"advance_duration_seconds", &config.flight.advance_duration_seconds},
        {"advance_timeout_seconds", &config.flight.advance_timeout_seconds},
        {"retreat_distance_m", &config.flight.retreat_distance_m},
        {"light_diameter_m", &config.light_diameter_m},
        {"light_target_y_offset_ratio", &config.light_target_y_offset_ratio},
        {"log_interval_seconds", &config.log_interval_seconds},
    };
    for (const auto& field : numbers)
        if (!readNumber(fly, field.first, *field.second)) return false;
    config.flight.target_heading_rad.reset();
    if (!fly["target_heading_deg"].empty()) {
        float degrees = 0.0f;
        if (!readNumber(fly, "target_heading_deg", degrees)) return false;
        degrees = std::fmod(degrees, 360.0f);
        if (degrees < 0.0f) degrees += 360.0f;
        config.flight.target_heading_rad = static_cast<float>(degrees * (CV_PI / 180.0));
    }
    if (!fly["armor_pass_area_ratio"].empty() &&
        !readNumber(fly, "armor_pass_area_ratio", config.flight.armor_pass_area_ratio)) return false;
    if (!fly["armor_target_y_offset_ratio"].empty() &&
        !readNumber(fly, "armor_target_y_offset_ratio", config.armor_target_y_offset_ratio)) return false;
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
        !nonnegative(config.flight.advance_speed_mps) ||
        !nonnegative(config.flight.advance_duration_seconds) ||
        !nonnegative(config.flight.advance_timeout_seconds) ||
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
    config.flight.focal_px = {config.focal_x_px, static_cast<float>(config.camera_matrix.at<double>(1, 1))};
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
    config.flight.guide_tolerance_y = config.flight.armor.center_tolerance_px / config.flight.focal_px.y;
    if (!positive(config.focal_x_px) || !std::isfinite(config.flight.guide_ray_x) ||
        !std::isfinite(config.flight.guide_ray_y) ||
        !nonnegative(config.flight.guide_tolerance_x) ||
        !nonnegative(config.flight.guide_tolerance_y) ||
        !std::isfinite(config.armor_target_y_offset_ratio)) {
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

FlightVision::FlightVision(const RuntimeConfig& config, cv::Size image_size)
    : config_(config), image_size_(image_size),
      projection_(image_size, config.camera_matrix, config.dist_coeffs, config.armor_target_y_offset_ratio) {}

FrameObservation FlightVision::observe(const cv::Mat& frame, const FlightStateMachine& machine,
                                      std::chrono::steady_clock::time_point observed_at) {
    CV_Assert(frame.size() == image_size_ && frame.type() == CV_8UC3);
    FrameObservation result;
    const bool need_armor = machine.needsArmorObservation();
    if (need_armor) cv::cvtColor(frame, hsv_, cv::COLOR_BGR2HSV);
    if (machine.needsGuideObservation()) {
        // 单独跟踪引导灯时仅转换搜索区域，双检测时从全图 HSV 截取相同区域。
        result.light = need_armor
            ? light_.detectHsv(hsv_, config_.light, config_.light_diameter_m, config_.focal_x_px)
            : light_.detect(frame, config_.light, config_.light_diameter_m, config_.focal_x_px);
        result.guide = makeVisionTarget(result.light, config_);
    }
    if (need_armor) {
        result.armor = armor_.detectHsv(hsv_, config_.armor, observed_at,
                                        config_.flight.armor.max_sample_gap_seconds);
        result.armor_target = projection_.makeTarget(result.armor, machine.state() != FlightState::FlyForward);
    }
    return result;
}

ArmorAimConfig StateMachineConfig::armorAimConfig() const {
    ArmorAimConfig result = armor;
    result.max_vertical_speed_mps = max_vertical_speed_mps;
    result.max_yaw_radps = max_track_yaw_radps;
    return result;
}

FlightStateMachine::FlightStateMachine(StateMachineConfig config)
    : config_(config), armor_aiming_(config.armorAimConfig()), passage_aiming_(config.armorAimConfig()),
      shape_probe_(config.shape_probe_interval_seconds, config.shape_probe_min_improvement,
                    config.armor.max_sample_gap_seconds) {
    if (config.target_heading_rad && !std::isfinite(*config.target_heading_rad))
        throw std::invalid_argument("目标航向必须为有限角度");
    if (!nonnegative(config.max_forward_speed_mps) || !nonnegative(config.advance_speed_mps) ||
        !nonnegative(config.advance_duration_seconds) ||
        !nonnegative(config.retreat_distance_m) || !nonnegative(config.armor_pass_area_ratio))
        throw std::invalid_argument("前飞或后退参数无效");
    configured_motion_speed_mps_ = motionSpeed(config.advance_speed_mps, config.max_lateral_speed_mps,
                                               config.max_vertical_speed_mps);
    // 小距离任务使用相同比例的容差，超时同时计入匀速行程和比例减速时间。
    retreat_tolerance_m_ = std::min(config.distance_tolerance_m, config.retreat_distance_m * 0.10f);
    retreat_timeout_seconds_ = std::numeric_limits<double>::infinity();
    if (config.advance_speed_mps > 0.0f && config.retreat_distance_m > 0.0f && retreat_tolerance_m_ != 0.0f) {
        retreat_timeout_seconds_ = std::max(5.0, 2.0 * (config.retreat_distance_m /
            config.advance_speed_mps + std::log(config.retreat_distance_m / retreat_tolerance_m_) /
            StateMachineConfig::kTrackPositionGain));
    }
    reset();
}

void FlightStateMachine::reset() {
    state_ = FlightState::Takeoff;
    state_started_ = std::chrono::steady_clock::now();
    horizontal_hold_.reset();
    armor_aiming_.reset(state_started_);
    passage_aiming_.reset(state_started_);
    frame_tilt_.reset();
    entry_tilt_.reset();
    tilt_compensated_ = false;
    single_bar_samples_ = 0;
    last_single_bar_ = last_pair_at_ = pair_front_since_ = {};
    gate_reference_.reset();
    close_tracking_ = false;
    heading_selection_ = {};
    previous_heading_rad_ = 0.0f;
    heading_error_rad_.reset();
    heading_at_ = {};
    measured_yaw_radps_.reset();
    forward_handoff_complete_ = false;
    passage_visual_finished_ = false;
    passage_last_visible_ = {};
    passage_samples_.clear();
    passage_peak_area_ = 0.0f;
    passage_started_ = {};
    resetTrackingHistory();
    motion_heading_rad_ = 0.0f;
    motion_origin_x_m_ = motion_origin_y_m_ = motion_origin_z_m_ = 0.0f;
    retreat_origin_x_m_ = retreat_origin_y_m_ = 0.0f;
    motion_last_update_ = motion_last_position_at_ = {};
    motion_last_x_m_ = motion_last_y_m_ = motion_last_z_m_ = 0.0f;
    motion_last_speed_mps_ = 0.0;
    diagnostics_ = {};
}

void FlightStateMachine::resetTrackingHistory(bool reset_probe_direction) {
    last_target_seen_ = {};
    front_stable_started_ = {};
    if (reset_probe_direction) shape_probe_.reset();
    else shape_probe_.pause();
    ellipse_ratio_samples_.clear();
    filtered_lateral_error_m_ = 0.0f;
    filtered_lateral_rate_mps_ = 0.0f;
    filtered_distance_rate_mps_ = 0.0f;
    hold_integral_forward_ = 0.0f;
    hold_integral_lateral_ = 0.0f;
    lateral_control_side_ = 0;
    front_alignment_complete_ = false;
    correcting_oblique_ = false;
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

bool FlightStateMachine::needsGuideObservation() const {
    return state_ == FlightState::Takeoff || state_ == FlightState::Search ||
           state_ == FlightState::Track || state_ == FlightState::ArmorAlign;
}

bool FlightStateMachine::needsArmorObservation() const {
    return state_ == FlightState::Search || state_ == FlightState::Track ||
           state_ == FlightState::ArmorAlign ||
           (state_ == FlightState::FlyForward && !passage_visual_finished_);
}

void FlightStateMachine::changeState(FlightState next,
                                     std::chrono::steady_clock::time_point now) {
    if (state_ == next) return;
    horizontal_hold_.reset();
    gate_reference_.reset();
    state_ = next;
    state_started_ = now;
    diagnostics_.shape_probe_active = false;
    diagnostics_.shape_probe_radius_m = 0.0f;
    diagnostics_.shape_probe_angular_speed_radps = 0.0f;
    diagnostics_.shape_probe_speed_mps = 0.0f;
    diagnostics_.shape_probe_yaw_radps = 0.0f;
    if (next == FlightState::ArmorAlign) armor_aiming_.reset(now);
    if (next == FlightState::Search) {
        heading_selection_ = {};
        heading_error_rad_.reset();
        resetTrackingHistory(false);
    }
}

bool FlightStateMachine::freshAndUsable(const FcState& fc) const {
    return fc.heartbeat_valid && fc.optical_flow_distance_valid &&
           std::isfinite(fc.optical_flow_distance_m) && fc.optical_flow_distance_m >= 0.0f;
}

FcCommand FlightStateMachine::zeroCommand() const {
    return FcCommand{};
}

FcCommand FlightStateMachine::updateAlignment(const FcState& fc, const VisionTarget& guide,
                                             const ArmorTarget& armor,
                                             std::chrono::steady_clock::time_point now) {
    using Time = std::chrono::steady_clock::time_point;
    const auto gap = std::chrono::duration<double>(config_.armor.max_sample_gap_seconds);
    const bool had_pair = last_pair_at_ != Time{} && now >= last_pair_at_ && now - last_pair_at_ <= gap;
    const bool orbiting = (correcting_oblique_ && now >= last_target_seen_ && now - last_target_seen_ <= gap) ||
                          shape_probe_.hasSingleBarDirection(now);
    if (!had_pair || !armor.valid || armor.partial || !guide.valid) pair_front_since_ = {};
    const auto stableAt = [&](Time time) {
        return pair_front_since_ != Time{} &&
            std::chrono::duration<float>(time - pair_front_since_).count() >= config_.front_stable_seconds;
    };
    const bool was_frontal = stableAt(last_pair_at_);
    last_pair_at_ = armor.valid ? now : Time{};
    FcCommand command = armor_aiming_.update(armor, now, guide.valid);
    diagnostics_.armor = armor_aiming_.diagnostics();
    if (diagnostics_.armor.target_lost) {
        changeState(FlightState::Land, now);
        return zeroCommand();
    }
    if (!heading_error_rad_ || !guide.valid || armor.partial) {
        gate_reference_.reset();
    } else if (armor.valid) {
        // 用当前深度把框灯相对位置换算为米，保留相机标定后的目标角度。
        gate_reference_ = GateReference{
            armor.center_ray * guide.z_m - cv::Point2f(guide.x_m, guide.y_m),
            {std::atan(armor.center_ray.x) - armor.bearing_error_rad,
             std::atan(armor.center_ray.y) - armor.elevation_error_rad},
            guide.z_m, now};
    }
    if (!armor.valid) {
        if (!guide.valid || (!config_.target_heading_rad && had_pair && !orbiting && !armor.single_bar_valid)) {
            resetTrackingHistory(false);
            return zeroCommand();
        }
        const auto tracking = updateTracking(guide, armor, now, had_pair && orbiting);
        return gate_reference_ ? bridgeArmorLoss(fc, guide, now, tracking) : tracking;
    }

    const float threshold = config_.preferred_ellipse_axis_ratio;
    const bool visual_direction = !config_.target_heading_rad && threshold > 0.0f;
    bool front = !config_.target_heading_rad || headingReady();
    if (visual_direction) {
        const float required = was_frontal ? threshold : std::sqrt((1.0f + threshold) * 0.5f);
        front = (armor.front_geometry_valid && armor.front_axis_ratio >= required) ||
            (guide.valid && guide.ellipse_axis_ratio >= threshold && guide.horizontalAxisRatio() >= required &&
             (!armor.front_geometry_valid || armor.front_axis_ratio_upper >= threshold));
    }
    if (!front) pair_front_since_ = {};
    if (front && guide.valid && !armor.partial && pair_front_since_ == Time{}) pair_front_since_ = now;
    const bool confirmed = stableAt(now);
    // 完整框口短暂出现时保留绕行方向或尚未完成的单灯条确认，框中心接管高度。
    if (visual_direction && guide.valid && !armor.partial && !confirmed &&
        (orbiting || shape_probe_.singleBarHint(now) != 0 || (!front && diagnostics_.armor.complete))) {
        diagnostics_.armor.complete = false;
        FcCommand tracking = updateTracking(guide, armor, now, true);
        diagnostics_.front_alignment_complete = false;
        const float depth_rate = tracking.vx - tracking.vyaw * guide.x_m;
        tracking.vz = clamp(command.vz - depth_rate * armor.center_ray.y, config_.max_vertical_speed_mps);
        return tracking;
    }
    if (correcting_oblique_ && orbiting) {
        // 停止绕行后重新采集居中观测，避免使用绕行期间积累的稳定帧直接进入前飞。
        armor_aiming_.reset(now);
        diagnostics_.armor.entry_ready = false;
    }
    if (!had_pair || last_target_.valid) resetTrackingHistory(false);
    diagnostics_.front_alignment_complete = confirmed;
    diagnostics_.armor_switch_distance_m = config_.target_distance_m;
    diagnostics_.armor_switch_distance_reached = config_.inApproachRange(guide);
    diagnostics_.armor.complete = confirmed && !heading_selection_.pending() &&
                                  diagnostics_.armor_switch_distance_reached && diagnostics_.armor.entry_ready;
    command = alignArmor(fc, guide, armor, front, command);
    if (!diagnostics_.armor.complete) return command;

    // 框面方向证据不足时，保留已经通过原有航向与居中确认的配置角度。
    if (config_.target_heading_rad) heading_selection_.locked = true;
    // 只在进入前飞时记录一次，后续位置参考的更新不会改变姿态基准。
    entry_tilt_ = frame_tilt_;
    tilt_compensated_ = entry_tilt_.has_value();
    passage_aiming_ = armor_aiming_;
    captureMotionReference(fc);
    passage_samples_.clear();
    motion_last_update_ = motion_last_position_at_ = {};
    changeState(FlightState::FlyForward, now);
    return updateMotion(fc, now, armor);
}

bool FlightStateMachine::updateMotionPosition(const FcState& fc, std::chrono::steady_clock::time_point now) {
    if (!fc.local_position_valid || !fc.heading_valid ||
        !std::isfinite(fc.local_x_m) || !std::isfinite(fc.local_y_m) ||
        !std::isfinite(fc.local_z_m) || !std::isfinite(fc.heading_rad) ||
        !std::isfinite(fc.local_vx_mps) || !std::isfinite(fc.local_vy_mps) ||
        !std::isfinite(fc.local_vz_mps) || now < state_started_ ||
        (motion_last_update_ != std::chrono::steady_clock::time_point{} && now < motion_last_update_))
        return false;
    motion_last_update_ = now;
    const float position_change = std::hypot(
        std::hypot(fc.local_x_m - motion_last_x_m_, fc.local_y_m - motion_last_y_m_),
        fc.local_z_m - motion_last_z_m_);
    const double measured_speed = motionSpeed(fc.local_vx_mps, fc.local_vy_mps, fc.local_vz_mps);
    if (motion_last_position_at_ != std::chrono::steady_clock::time_point{} && position_change > 0.0f) {
        const float dt = std::chrono::duration<float>(now - motion_last_position_at_).count();
        const float bounded_dt = std::min(dt, config_.armor.max_sample_gap_seconds);
        // 前飞速度改变时保留实测余速，正常减速位移不作为定位跳变。
        const double speed_bound = std::max({configured_motion_speed_mps_, measured_speed, motion_last_speed_mps_});
        // 给位置噪声和响应延迟保留余量，拒绝估计器坐标跳变造成的虚假位移。
        if (dt <= 0.0f || position_change > 2.0f * speed_bound * bounded_dt +
                                                   2.0f * config_.distance_tolerance_m)
            return false;
    }
    if (motion_last_position_at_ == std::chrono::steady_clock::time_point{} || position_change > 0.0f) {
        motion_last_x_m_ = fc.local_x_m;
        motion_last_y_m_ = fc.local_y_m;
        motion_last_z_m_ = fc.local_z_m;
        motion_last_speed_mps_ = measured_speed;
        motion_last_position_at_ = now;
    }
    return true;
}

FcCommand FlightStateMachine::updateMotion(const FcState& fc,
                                          std::chrono::steady_clock::time_point now,
                                          const ArmorTarget& armor) {
    const auto previous_update = motion_last_update_;
    if (!updateMotionPosition(fc, now)) {
        changeState(FlightState::Failsafe, now);
        return zeroCommand();
    }
    float elapsed = std::chrono::duration<float>(now - state_started_).count();
    bool use_visual = false;
    bool begin_retreat = false;
    if (state_ == FlightState::FlyForward && !passage_visual_finished_) {
        // 进入前飞后不再退回对齐状态，丢失目标时按最后参考方向继续穿越。
        passage_visual_finished_ = forward_handoff_complete_ &&
            now - passage_last_visible_ > std::chrono::duration<double>(config_.armor.max_sample_gap_seconds);
        // 贴近框口时灯条可能被画面边缘截断。面积明显回落的中心不能继续引导。
        use_visual = armor.valid && !passage_visual_finished_ &&
            (armor.partial || armor.area_ratio >= passage_peak_area_ * kMinRetainedArea);
        if (use_visual) {
            if (!forward_handoff_complete_) {
                armor_aiming_.update(armor, now, false, true);
                diagnostics_.armor = armor_aiming_.diagnostics();
                if (passageAreaReady(fc, armor, now) && diagnostics_.armor.complete) {
                    passage_started_ = now;
                    forward_handoff_complete_ = true;
                }
            }
            if (forward_handoff_complete_ && !armor.partial)
                passage_peak_area_ = std::max(passage_peak_area_, armor.area_ratio);
            passage_last_visible_ = now;
            captureMotionReference(fc);
        } else {
            armor_aiming_.trackCenter({}, now);
            passage_aiming_.trackCenter({}, now);
            if (passage_last_visible_ == previous_update) captureMotionReference(fc);
        }
        // 先处理本帧面积确认，仅在尚未确认时检查前飞总时长。
        begin_retreat = !forward_handoff_complete_ && elapsed >= config_.advance_timeout_seconds;
    }
    if (state_ == FlightState::FlyForward && forward_handoff_complete_) {
        const float passage_elapsed = std::chrono::duration<float>(now - passage_started_).count();
        begin_retreat = passage_elapsed >= config_.advance_duration_seconds;
    }
    if (begin_retreat) {
        // 到时当帧使用后退控制，框口仍在画面中时也停止视觉修正。
        use_visual = false;
        retreat_origin_x_m_ = fc.local_x_m;
        retreat_origin_y_m_ = fc.local_y_m;
        changeState(FlightState::FlyBackward, now);
        elapsed = 0.0f;
    }
    diagnostics_.motion_elapsed_seconds = elapsed;
    if (use_visual) {
        ArmorTarget control_target = armor;
        const bool compensated = compensateTilt(control_target);
        // 姿态失效或恢复时不能把两个坐标系的差值当成框口移动速度。
        if (compensated != tilt_compensated_) passage_aiming_.reset(now);
        tilt_compensated_ = compensated;
        return flyWithVision(fc, control_target, passage_aiming_.trackCenter(control_target, now));
    }

    float speed = config_.advance_speed_mps;
    // 丢框后前飞仍沿本次选定的航向修正路径，后退继续使用原有的实测参考。
    const float path_heading = state_ == FlightState::FlyForward
        ? selectedHeadingRad().value_or(motion_heading_rad_) : motion_heading_rad_;
    const cv::Point2f heading{std::cos(path_heading), std::sin(path_heading)};
    if (state_ == FlightState::FlyBackward) {
        const float travelled = -((fc.local_x_m - retreat_origin_x_m_) * heading.x +
                                  (fc.local_y_m - retreat_origin_y_m_) * heading.y);
        const float remaining = config_.retreat_distance_m - travelled;
        diagnostics_.retreat_travelled_m = travelled;
        diagnostics_.retreat_remaining_m = std::max(0.0f, remaining);
        if (remaining <= retreat_tolerance_m_ || speed == 0.0f) {
            changeState(FlightState::Land, now);
            return zeroCommand();
        }
        diagnostics_.retreat_timed_out = elapsed >= retreat_timeout_seconds_;
        if (diagnostics_.retreat_timed_out) {
            changeState(FlightState::Land, now);
            return zeroCommand();
        }
        speed = -std::min(speed, StateMachineConfig::kTrackPositionGain * remaining);
    }
    return moveAlongHeading(fc, heading, speed);
}

FcCommand FlightStateMachine::updateTracking(const VisionTarget& target, const ArmorTarget& armor,
                                            std::chrono::steady_clock::time_point now, bool correct_oblique) {
    diagnostics_.armor_switch_distance_m = config_.target_distance_m;
    const auto elapsed = now - last_target_seen_;
    float dt = std::chrono::duration<float>(elapsed).count();
    if (!target.valid) {
        ellipse_ratio_samples_.clear();
        shape_probe_.pause();
        front_stable_started_ = {};
        const auto hold_duration = std::chrono::duration<double>(config_.target_loss_hold_seconds);
        // 起飞后直接进入 TRACK 时，首次跟踪尚未保存位置，只保留等待时间。
        const auto last_seen = last_target_.valid ? last_target_seen_ : state_started_;
        if (now - last_seen > hold_duration) {
            changeState(FlightState::Search, now);
            return zeroCommand();
        }
        if (heading_error_rad_ || !last_target_.valid) return zeroCommand();
    } else if (last_target_seen_ == std::chrono::steady_clock::time_point{} ||
               dt > config_.armor.max_sample_gap_seconds || dt < 0.0f) {
        resetTrackingHistory(false);
        dt = std::chrono::duration<float>(now - last_target_seen_).count();
    }
    return trackGuide(target, armor, now, dt, correct_oblique);
}

FcCommand FlightStateMachine::update(const FcState& fc,
                                     const VisionTarget& target,
                                     std::chrono::steady_clock::time_point now,
                                     const ArmorTarget& armor,
                                     const FcState* frame_state) {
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
    if (armor.single_bar_valid && (!std::isfinite(armor.single_bar_left_ray_x) ||
        !std::isfinite(armor.single_bar_right_ray_x) ||
        armor.single_bar_left_ray_x >= armor.single_bar_right_ray_x)) {
        changeState(FlightState::Failsafe, now);
        return command;
    }
    if (armor.valid && (!std::isfinite(armor.error_x_px) || !std::isfinite(armor.error_y_px) ||
        armor.orbit_hint < -1 || armor.orbit_hint > 1 ||
        !std::isfinite(armor.center_ray.x) || !std::isfinite(armor.center_ray.y) ||
        !std::isfinite(armor.bearing_error_rad) || !std::isfinite(armor.elevation_error_rad) ||
        !nonnegative(armor.area_ratio) || armor.area_ratio > 1.0f ||
        (armor.front_geometry_valid && (!nonnegative(armor.front_axis_ratio) || armor.front_axis_ratio > 1.0f ||
         !nonnegative(armor.front_axis_ratio_upper) || armor.front_axis_ratio_upper > 1.0f ||
         armor.front_axis_ratio_upper < armor.front_axis_ratio)))) {
        changeState(FlightState::Failsafe, now);
        return command;
    }
    // 取图时的姿态用于视觉补偿，速度、航向与保护条件继续使用识别完成后的最新遥测。
    frame_tilt_.reset();
    const auto& pose = frame_state ? *frame_state : fc;
    if (armor.valid && pose.attitude_valid && positive(config_.focal_px.x) && positive(config_.focal_px.y) &&
        std::isfinite(pose.roll_rad) && std::isfinite(pose.pitch_rad) &&
        pose.heading_received_at != std::chrono::steady_clock::time_point{} && now >= pose.heading_received_at &&
        now - pose.heading_received_at <= std::chrono::duration<double>(config_.armor.max_sample_gap_seconds))
        frame_tilt_ = cv::Vec2f(pose.roll_rad, pose.pitch_rad);
    const bool reached_distance = target.valid &&
        target.z_m <= config_.target_distance_m + config_.distance_tolerance_m;
    const bool approaching = state_ == FlightState::Search || state_ == FlightState::Track;
    const bool turning = (approaching || state_ == FlightState::ArmorAlign) &&
                         (heading_error_rad_ || reached_distance);
    if (config_.target_heading_rad && (turning || state_ == FlightState::FlyForward)) {
        if (!fc.heading_valid || !std::isfinite(fc.heading_rad)) {
            changeState(FlightState::Failsafe, now);
            return zeroCommand();
        }
        // 提前识别灯条不能代替测距。接管后允许距离波动，避免两套方向控制反复切换。
        if (!heading_error_rad_) {
            resetTrackingHistory();
            last_pair_at_ = pair_front_since_ = {};
            if (state_ == FlightState::ArmorAlign) armor_aiming_.reset(now);
        }
        // 飞控航向顺时针增加，应用层正偏航角速度让机头向左转。
        constexpr float revolution = static_cast<float>(2.0 * CV_PI);
        if (turning && !heading_selection_.locked) {
            const float previous_offset = heading_selection_.offset_rad;
            selectHeading(pose, target, armor, now);
            if (heading_selection_.offset_rad != previous_offset) {
                pair_front_since_ = front_stable_started_ = {};
                front_alignment_complete_ = false;
            }
        }
        const float target_heading = *config_.target_heading_rad + heading_selection_.offset_rad;
        const float error = std::remainder(fc.heading_rad - target_heading, revolution);
        // 仅在收到新的航向样本时计算转速。无独立接收时间的观测使用本次采样时间。
        const auto sample = fc.heading_received_at == std::chrono::steady_clock::time_point{}
            ? now : fc.heading_received_at;
        const float dt = std::chrono::duration<float>(sample - heading_at_).count();
        const float age = std::chrono::duration<float>(now - sample).count();
        if (!heading_error_rad_ || !turning || dt < 0.0f || dt > config_.armor.max_sample_gap_seconds ||
            age < 0.0f || age > config_.armor.max_sample_gap_seconds) {
            measured_yaw_radps_.reset();
        } else if (dt > 0.0f) {
            // 选择新目标时，只用相邻的实测航向计算转速，避免把目标变化计入横移补偿。
            measured_yaw_radps_ = clamp(std::remainder(previous_heading_rad_ - fc.heading_rad, revolution) / dt,
                                        config_.max_track_yaw_radps);
        }
        heading_at_ = sample;
        previous_heading_rad_ = fc.heading_rad;
        heading_error_rad_ = error;
    }
    if (approaching && !close_tracking_) {
        // 单灯条连续确认、完整框口出现或进入目标距离带后，持续按近处要求调整。
        if (!armor.single_bar_valid || now < last_single_bar_ ||
            now - last_single_bar_ > std::chrono::duration<double>(config_.armor.max_sample_gap_seconds))
            single_bar_samples_ = 0;
        if (armor.single_bar_valid && now != last_single_bar_) {
            ++single_bar_samples_;
            last_single_bar_ = now;
        }
        if (armor.valid || single_bar_samples_ >= kSingleBarConfirmations || reached_distance)
            close_tracking_ = true;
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
                applyHorizontalHold(fc, command);
            } else {
                changeState(target.valid ? FlightState::Track : FlightState::Search, now);
            }
            break;
        }

        case FlightState::Search: {
            if (armor.valid) {
                changeState(FlightState::ArmorAlign, now);
                command = updateAlignment(fc, target, armor, now);
                break;
            }
            if (target.valid) {
                last_target_seen_ = now;
                changeState(FlightState::Track, now);
                command = updateTracking(target, armor, now);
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
            applyHorizontalHold(fc, command);
            break;
        }

        case FlightState::Track: {
            if (armor.valid) {
                changeState(FlightState::ArmorAlign, now);
                command = updateAlignment(fc, target, armor, now);
            } else {
                command = updateTracking(target, armor, now);
            }
            break;
        }

        case FlightState::ArmorAlign: {
            command = updateAlignment(fc, target, armor, now);
            break;
        }

        case FlightState::FlyForward:
        case FlightState::FlyBackward:
            command = updateMotion(fc, now, armor);
            break;

        case FlightState::Land: {
            // 进入降落后先短暂保持高度，再根据光流距离判断停桨条件。
            const float land_elapsed =
                std::chrono::duration<float>(now - state_started_).count();
            if (land_elapsed < config_.landing_guard_seconds) {
                command.vz = 0.0f;
                applyHorizontalHold(fc, command);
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
            applyHorizontalHold(fc, command);
            break;
        }

        case FlightState::Finished:
        case FlightState::Failsafe:
            break;
    }
    // 视觉控制有时在同一帧进入前飞或降落，只在最终仍为悬停时保持位置。
    if (state_ == FlightState::Track || state_ == FlightState::ArmorAlign) {
        if (const auto ray = visualHoldRay(target, armor, command)) applyHorizontalHold(fc, command, ray);
        else horizontal_hold_.reset();
    }
    return command;
}
