#include "aim_armor.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace {
bool positive(float value) { return std::isfinite(value) && value > 0.0f; }

bool validConfig(const ArmorAimConfig& config) {
    return positive(config.center_tolerance_px) && positive(config.hold_seconds) &&
           positive(config.timeout_seconds) && positive(config.loss_timeout_seconds) &&
           positive(config.filter_seconds) && positive(config.position_gain) &&
           positive(config.max_lateral_speed_mps) && positive(config.max_vertical_speed_mps) &&
           config.timeout_seconds > config.hold_seconds &&
           config.timeout_seconds >= config.loss_timeout_seconds;
}

float correction(float raw_px, float filtered_px, float error_m,
                 float tolerance_px, float gain, float limit) {
    if (std::abs(raw_px) <= tolerance_px) return 0.0f;
    // 越过中心时立即采用当前方向，避免滤波残留造成反向修正。
    const float effective_px = raw_px * filtered_px > 0.0f
                                  ? std::min(std::abs(raw_px), std::abs(filtered_px))
                                  : std::abs(raw_px);
    return std::clamp(gain * error_m * effective_px / std::abs(raw_px), -limit, limit);
}
}  // namespace

bool loadArmorAimConfig(const cv::FileStorage& file, ArmorAimConfig& config) {
    const std::pair<const char*, float*> fields[] = {
        {"armor_center_tolerance_px", &config.center_tolerance_px},
        {"armor_center_hold_seconds", &config.hold_seconds},
        {"armor_align_timeout_seconds", &config.timeout_seconds},
        {"armor_loss_timeout_seconds", &config.loss_timeout_seconds},
        {"armor_center_filter_seconds", &config.filter_seconds},
        {"armor_center_gain", &config.position_gain},
        {"armor_lateral_speed_mps", &config.max_lateral_speed_mps},
        {"armor_vertical_speed_mps", &config.max_vertical_speed_mps},
    };
    for (const auto& field : fields) {
        const cv::FileNode node = file[field.first];
        if (!node.isInt() && !node.isReal()) return false;
        node >> *field.second;
    }
    return validConfig(config);
}

ArmorTarget makeArmorTarget(const ArmorResult& result, cv::Size image_size,
                           const cv::Mat& camera_matrix) {
    ArmorTarget target;
    if (!result.found || !result.pose_valid || image_size.width <= 0 || image_size.height <= 0 ||
        camera_matrix.rows != 3 || camera_matrix.cols != 3 || camera_matrix.type() != CV_64F ||
        !cv::checkRange(camera_matrix)) return target;
    const double fx = camera_matrix.at<double>(0, 0);
    const double fy = camera_matrix.at<double>(1, 1);
    if (fx <= 0.0 || fy <= 0.0 || !std::isfinite(result.tvec[2]) || result.tvec[2] <= 0.0 ||
        !std::isfinite(result.pixel_center.x) || !std::isfinite(result.pixel_center.y) ||
        result.pixel_center.x < 0.0f || result.pixel_center.x >= image_size.width ||
        result.pixel_center.y < 0.0f || result.pixel_center.y >= image_size.height) return target;
    // 以画面的几何中心作为目标像素，PnP 深度只用于换算修正速度的尺度。
    target.error_x_px = result.pixel_center.x - image_size.width * 0.5f;
    target.error_y_px = result.pixel_center.y - image_size.height * 0.5f;
    target.distance_m = static_cast<float>(result.tvec[2]);
    target.error_x_m = static_cast<float>(target.error_x_px * result.tvec[2] / fx);
    target.error_y_m = static_cast<float>(target.error_y_px * result.tvec[2] / fy);
    target.valid = positive(target.distance_m) && std::isfinite(target.error_x_m) &&
                   std::isfinite(target.error_y_m);
    return target;
}

ArmorAiming::ArmorAiming(ArmorAimConfig config) : config_(config) {
    if (!validConfig(config_)) throw std::invalid_argument("Armor 中心调整参数无效");
}

void ArmorAiming::reset(std::chrono::steady_clock::time_point now) {
    started_ = last_seen_ = now;
    stable_started_ = {};
    initialized_ = false;
    filtered_x_px_ = filtered_y_px_ = 0.0f;
    diagnostics_ = {};
}

FcCommand ArmorAiming::update(const ArmorTarget& target,
                            std::chrono::steady_clock::time_point now) {
    FcCommand command{};
    diagnostics_ = {};
    diagnostics_.elapsed_seconds = std::chrono::duration<float>(now - started_).count();
    diagnostics_.loss_seconds = std::chrono::duration<float>(now - last_seen_).count();
    diagnostics_.timed_out = diagnostics_.elapsed_seconds >= config_.timeout_seconds;
    diagnostics_.target_valid = target.valid && positive(target.distance_m) &&
        std::isfinite(target.error_x_px) && std::isfinite(target.error_y_px) &&
        std::isfinite(target.error_x_m) && std::isfinite(target.error_y_m);
    if (diagnostics_.timed_out) return command;
    if (!diagnostics_.target_valid) {
        stable_started_ = {};
        initialized_ = false;
        diagnostics_.target_lost = diagnostics_.loss_seconds >= config_.loss_timeout_seconds;
        return command;
    }
    const float dt = diagnostics_.loss_seconds;
    if (!initialized_ || dt > 0.20f) {
        filtered_x_px_ = target.error_x_px;
        filtered_y_px_ = target.error_y_px;
        stable_started_ = {};
        initialized_ = true;
    } else {
        const float alpha = 1.0f - std::exp(-std::max(0.0f, dt) / config_.filter_seconds);
        filtered_x_px_ += alpha * (target.error_x_px - filtered_x_px_);
        filtered_y_px_ += alpha * (target.error_y_px - filtered_y_px_);
    }
    last_seen_ = now;
    diagnostics_.loss_seconds = 0.0f;
    diagnostics_.filtered_x_px = filtered_x_px_;
    diagnostics_.filtered_y_px = filtered_y_px_;
    diagnostics_.centered = std::abs(target.error_x_px) <= config_.center_tolerance_px &&
        std::abs(target.error_y_px) <= config_.center_tolerance_px &&
        std::abs(filtered_x_px_) <= config_.center_tolerance_px &&
        std::abs(filtered_y_px_) <= config_.center_tolerance_px;
    if (diagnostics_.centered) {
        if (stable_started_ == std::chrono::steady_clock::time_point{}) stable_started_ = now;
        diagnostics_.stable_seconds = std::chrono::duration<float>(now - stable_started_).count();
        diagnostics_.complete = diagnostics_.stable_seconds >= config_.hold_seconds;
        return command;
    }
    stable_started_ = {};
    command.vy = -correction(target.error_x_px, filtered_x_px_, target.error_x_m,
                            config_.center_tolerance_px, config_.position_gain,
                            config_.max_lateral_speed_mps);
    command.vz = correction(target.error_y_px, filtered_y_px_, target.error_y_m,
                           config_.center_tolerance_px, config_.position_gain,
                           config_.max_vertical_speed_mps);
    return command;
}
