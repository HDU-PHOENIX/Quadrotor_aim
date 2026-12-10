#include "aim_armor.hpp"

#if CV_VERSION_MAJOR >= 5
#include <opencv2/geometry.hpp>
#else
#include <opencv2/calib3d.hpp>
#endif

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace {
constexpr float kYawGain = 0.80f;
// 垂直角度误差换算为升降速度，单位米/秒/弧度。
constexpr float kVerticalGain = 0.60f;

bool positive(float value) { return std::isfinite(value) && value > 0.0f; }

bool validTarget(const ArmorTarget& target) {
    return target.valid && std::isfinite(target.error_x_px) && std::isfinite(target.error_y_px) &&
           std::isfinite(target.bearing_error_rad) && std::isfinite(target.elevation_error_rad);
}

bool validConfig(const ArmorAimConfig& config) {
    return positive(config.center_tolerance_px) &&
           positive(config.timeout_seconds) && positive(config.loss_timeout_seconds) &&
           positive(config.filter_seconds) &&
           positive(config.max_vertical_speed_mps) && positive(config.max_yaw_radps) &&
           positive(config.max_sample_gap_seconds) &&
           config.timeout_seconds >= config.loss_timeout_seconds;
}

float correction(float raw_error, float filtered_error, float angular_error,
                 float tolerance, float gain, float limit) {
    if (std::abs(raw_error) <= tolerance) return 0.0f;
    // 误差变号后立即采用当前方向，避免滤波残留造成反向修正。
    const float effective_error = raw_error * filtered_error > 0.0f
        ? std::min(std::abs(raw_error), std::abs(filtered_error)) : std::abs(raw_error);
    return std::clamp(gain * angular_error * effective_error / std::abs(raw_error), -limit, limit);
}
}  // namespace

bool loadArmorAimConfig(const cv::FileStorage& file, ArmorAimConfig& config) {
    const std::pair<const char*, float*> fields[] = {
        {"center_tolerance_px", &config.center_tolerance_px},
        {"armor_align_timeout_seconds", &config.timeout_seconds},
        {"armor_loss_timeout_seconds", &config.loss_timeout_seconds},
        {"armor_center_filter_seconds", &config.filter_seconds},
    };
    for (const auto& field : fields) {
        const cv::FileNode node = file[field.first];
        if (!node.isInt() && !node.isReal()) return false;
        node >> *field.second;
    }
    return validConfig(config);
}

ArmorTarget makeArmorTarget(const ArmorResult& result, cv::Size image_size,
                           const cv::Mat& camera_matrix, const cv::Mat& dist_coeffs) {
    ArmorTarget target;
    if (!result.found || image_size.width <= 0 || image_size.height <= 0 ||
        camera_matrix.rows != 3 || camera_matrix.cols != 3 || camera_matrix.type() != CV_64F ||
        !cv::checkRange(camera_matrix) ||
        (!dist_coeffs.empty() && !cv::checkRange(dist_coeffs))) return target;
    const double fx = camera_matrix.at<double>(0, 0);
    const double fy = camera_matrix.at<double>(1, 1);
    if (fx <= 0.0 || fy <= 0.0 ||
        !std::isfinite(result.pixel_center.x) || !std::isfinite(result.pixel_center.y) ||
        result.pixel_center.x < 0.0f || result.pixel_center.x >= image_size.width ||
        result.pixel_center.y < 0.0f || result.pixel_center.y >= image_size.height) return target;
    // 画面中心与检测中心同时去畸变，角度偏差用于 yaw 和高度控制。
    target.error_x_px = result.pixel_center.x - image_size.width * 0.5f;
    target.error_y_px = result.pixel_center.y - image_size.height * 0.5f;
    std::vector<cv::Point2f> reference;
    cv::undistortPoints(std::vector<cv::Point2f>{result.pixel_center, {image_size.width * 0.5f,
                                                image_size.height * 0.5f}},
                       reference, camera_matrix, dist_coeffs);
    target.bearing_error_rad = std::atan(reference[0].x) - std::atan(reference[1].x);
    target.elevation_error_rad = std::atan(reference[0].y) - std::atan(reference[1].y);
    target.valid = std::isfinite(target.bearing_error_rad) && std::isfinite(target.elevation_error_rad);
    return target;
}

ArmorAiming::ArmorAiming(ArmorAimConfig config) : config_(config) {
    if (!validConfig(config_)) throw std::invalid_argument("Armor 调整参数无效");
}

void ArmorAiming::reset(std::chrono::steady_clock::time_point now) {
    started_ = last_seen_ = now;
    initialized_ = false;
    filtered_x_px_ = filtered_y_px_ = 0.0f;
    diagnostics_ = {};
}

FcCommand ArmorAiming::update(const ArmorTarget& target,
                            std::chrono::steady_clock::time_point now,
                            bool guide_visible) {
    FcCommand command{};
    diagnostics_ = {};
    diagnostics_.elapsed_seconds = std::chrono::duration<float>(now - started_).count();
    diagnostics_.loss_seconds = std::chrono::duration<float>(now - last_seen_).count();
    diagnostics_.timed_out = diagnostics_.elapsed_seconds >= config_.timeout_seconds;
    diagnostics_.target_valid = validTarget(target);
    if (diagnostics_.timed_out) return command;
    if (!diagnostics_.target_valid) {
        initialized_ = false;
        if (guide_visible) {
            last_seen_ = now;
            diagnostics_.loss_seconds = 0.0f;
        }
        diagnostics_.target_lost = diagnostics_.loss_seconds >= config_.loss_timeout_seconds;
        return command;
    }
    updateFilter(target, now);
    diagnostics_.loss_seconds = 0.0f;
    diagnostics_.filtered_x_px = filtered_x_px_;
    diagnostics_.filtered_y_px = filtered_y_px_;
    diagnostics_.centered = std::abs(target.error_x_px) <= config_.center_tolerance_px &&
        std::abs(target.error_y_px) <= config_.center_tolerance_px;
    if (diagnostics_.centered) {
        diagnostics_.complete = true;
        return command;
    }
    command.vyaw = -correction(target.error_x_px, filtered_x_px_, target.bearing_error_rad,
        config_.center_tolerance_px, kYawGain, config_.max_yaw_radps);
    command.vz = correction(target.error_y_px, filtered_y_px_, target.elevation_error_rad,
        config_.center_tolerance_px, kVerticalGain, config_.max_vertical_speed_mps);
    return command;
}

float ArmorAiming::trackHeight(const ArmorTarget& target,
                               std::chrono::steady_clock::time_point now) {
    if (!validTarget(target)) {
        initialized_ = false;
        return 0.0f;
    }
    updateFilter(target, now);
    return correction(target.error_y_px, filtered_y_px_, target.elevation_error_rad,
        config_.center_tolerance_px, kVerticalGain, config_.max_vertical_speed_mps);
}

void ArmorAiming::updateFilter(const ArmorTarget& target,
                              std::chrono::steady_clock::time_point now) {
    const float dt = std::chrono::duration<float>(now - last_seen_).count();
    if (!initialized_ || dt > config_.max_sample_gap_seconds || dt < 0.0f) {
        filtered_x_px_ = target.error_x_px;
        filtered_y_px_ = target.error_y_px;
        initialized_ = true;
    } else {
        const float alpha = 1.0f - std::exp(-std::max(0.0f, dt) / config_.filter_seconds);
        filtered_x_px_ += alpha * (target.error_x_px - filtered_x_px_);
        filtered_y_px_ += alpha * (target.error_y_px - filtered_y_px_);
    }
    last_seen_ = now;
}
