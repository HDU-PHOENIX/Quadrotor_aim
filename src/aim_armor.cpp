#include "aim_armor.hpp"
#include "camera_intrinsics.hpp"

#include <opencv2/imgproc.hpp>

#if CV_VERSION_MAJOR >= 5
#include <opencv2/geometry.hpp>
#else
#include <opencv2/calib3d.hpp>
#endif

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>

namespace {
constexpr float kYawGain = 0.80f;
constexpr std::size_t kMotionWindowSize = 4;
constexpr unsigned int kRequiredConfirmations = 3;
constexpr double kFrontDirectionOrthogonality = 0.20;
constexpr float kFrontEndpointErrorPx = 1.0f;

bool positive(float value) { return std::isfinite(value) && value > 0.0f; }
bool nonnegative(float value) { return std::isfinite(value) && value >= 0.0f; }

bool normalizeDirection(cv::Vec3d& direction) {
    const double length = cv::norm(direction);
    if (!std::isfinite(length) || length <= std::numeric_limits<double>::epsilon()) return false;
    direction *= 1.0 / length;
    return true;
}

// 每条边的两个端点各有四种扰动，按需计算本帧的 16 种边线。
using FrameLineCache = std::array<std::array<std::optional<cv::Vec3d>, 16>, 4>;

unsigned int cornerOffset(unsigned int pattern, std::size_t corner) {
    return (pattern >> (2 * corner)) & 3u;
}

bool frameNormal(const std::array<cv::Vec3d, 4>& corners, cv::Vec3d& normal,
                 FrameLineCache* cache = nullptr, unsigned int pattern = 0) {
    for (std::size_t i = 0; i < corners.size(); ++i) {
        const cv::Vec3d first = corners[(i + 1) % 4] - corners[i];
        const cv::Vec3d second = corners[(i + 2) % 4] - corners[(i + 1) % 4];
        if (first[0] * second[1] - first[1] * second[0] <= 0.0) return false;
    }
    constexpr std::size_t endpoints[4][2]{{0, 1}, {3, 2}, {0, 3}, {1, 2}};
    std::array<cv::Vec3d, 4> lines;
    for (std::size_t edge = 0; edge < lines.size(); ++edge) {
        const auto& [from, to] = endpoints[edge];
        const auto index = 4 * cornerOffset(pattern, from) + cornerOffset(pattern, to);
        auto* cached = cache ? &(*cache)[edge][index] : nullptr;
        if (cached && cached->has_value()) {
            lines[edge] = cached->value();
            continue;
        }
        lines[edge] = corners[from].cross(corners[to]);
        if (!normalizeDirection(lines[edge])) return false;
        if (cached) *cached = lines[edge];
    }
    cv::Vec3d horizontal = lines[0].cross(lines[1]);
    cv::Vec3d vertical = lines[2].cross(lines[3]);
    if (!normalizeDirection(horizontal) || !normalizeDirection(vertical) ||
        std::abs(horizontal.dot(vertical)) > kFrontDirectionOrthogonality) return false;
    normal = horizontal.cross(vertical);
    return normalizeDirection(normal);
}

bool frameFrontRatio(const ArmorResult& result, const std::vector<cv::Point2f>& rays,
                     const cv::Mat& camera_matrix, const cv::Mat& dist_coeffs,
                     cv::Size image_size, ArmorTarget& target) {
    if (!result.bar_axes_reliable || rays.size() != 4) return false;
    std::array<cv::Vec3d, 4> corners;
    std::vector<cv::Point2f> perturbed_pixels;
    perturbed_pixels.reserve(16);
    for (std::size_t i = 0; i < corners.size(); ++i) {
        corners[i] = cv::Vec3d(rays[i].x, rays[i].y, 1.0);
        for (int offset = 0; offset < 4; ++offset) {
            const cv::Point2f pixel = result.corners[i] + cv::Point2f(
                offset & 1 ? kFrontEndpointErrorPx : -kFrontEndpointErrorPx,
                offset & 2 ? kFrontEndpointErrorPx : -kFrontEndpointErrorPx);
            if (pixel.x < 0.0f || pixel.y < 0.0f ||
                pixel.x >= image_size.width || pixel.y >= image_size.height) return false;
            perturbed_pixels.push_back(pixel);
        }
    }
    cv::Vec3d nominal_normal;
    if (!frameNormal(corners, nominal_normal)) return false;
    cv::Vec3d nominal_center = corners[0].cross(corners[2]).cross(corners[1].cross(corners[3]));
    if (!normalizeDirection(nominal_center)) return false;
    std::vector<cv::Point2f> perturbed_rays;
    cv::undistortPoints(perturbed_pixels, perturbed_rays, camera_matrix, dist_coeffs);
    double minimum_ratio = std::abs(nominal_normal.dot(nominal_center));
    double maximum_ratio = minimum_ratio;
    FrameLineCache cache;
    // 用端点坐标一个像素的不确定度计算评分区间，由状态机判断是否达到门槛。
    for (unsigned int pattern = 0; pattern < 256; ++pattern) {
        std::array<cv::Vec3d, 4> sample;
        for (std::size_t i = 0; i < sample.size(); ++i) {
            const auto& ray = perturbed_rays[i * 4 + cornerOffset(pattern, i)];
            sample[i] = cv::Vec3d(ray.x, ray.y, 1.0);
        }
        cv::Vec3d normal;
        if (!frameNormal(sample, normal, &cache, pattern)) return false;
        cv::Vec3d center = sample[0].cross(sample[2]).cross(sample[1].cross(sample[3]));
        if (!normalizeDirection(center)) return false;
        const double ratio = std::abs(normal.dot(center));
        minimum_ratio = std::min(minimum_ratio, ratio);
        maximum_ratio = std::max(maximum_ratio, ratio);
    }
    target.front_axis_ratio = static_cast<float>(std::clamp(minimum_ratio, 0.0, 1.0));
    target.front_axis_ratio_upper = static_cast<float>(std::clamp(maximum_ratio, 0.0, 1.0));
    // 评分沿用平滑角点，航向估计使用与取图时刻一致的测量值。
    if (result.measured_corners) {
        std::array<cv::Point2f, 4> measured_rays;
        cv::undistortPoints(*result.measured_corners, measured_rays, camera_matrix, dist_coeffs);
        for (std::size_t i = 0; i < corners.size(); ++i)
            corners[i] = {measured_rays[i].x, measured_rays[i].y, 1.0};
        if (!frameNormal(corners, nominal_normal)) return true;
    }
    // 两个法向量描述同一平面，选择相机前方的方向，保留左右偏角的符号。
    if (nominal_normal[2] < 0.0) nominal_normal *= -1.0;
    target.front_normal = {nominal_normal[2], nominal_normal[0], nominal_normal[1]};
    return true;
}

bool validTarget(const ArmorTarget& target) {
    return target.valid && std::isfinite(target.error_x_px) && std::isfinite(target.error_y_px) &&
           std::isfinite(target.bearing_error_rad) && std::isfinite(target.elevation_error_rad);
}

bool validConfig(const ArmorAimConfig& config) {
    return nonnegative(config.center_tolerance_px) &&
           nonnegative(config.loss_timeout_seconds) &&
           nonnegative(config.filter_seconds) && nonnegative(config.response_seconds) &&
           nonnegative(config.max_vertical_speed_mps) && nonnegative(config.max_yaw_radps) &&
           positive(config.max_sample_gap_seconds);
}

float correction(float raw_error, float filtered_error, float angular_error,
                 float angular_speed, float tolerance, float response_seconds,
                 float gain, float limit) {
    float position_correction = 0.0f;
    if (std::abs(raw_error) > tolerance) {
        // 误差变号后立即采用当前方向，避免滤波残留造成反向修正。
        const float effective_error = raw_error * filtered_error > 0.0f
            ? std::min(std::abs(raw_error), std::abs(filtered_error)) : std::abs(raw_error);
        position_correction = angular_error * effective_error / std::abs(raw_error);
    }
    // 中心进入区域后保留速度反馈，以减小继续穿过中心的运动。
    return std::clamp(gain * (position_correction + response_seconds * angular_speed), -limit, limit);
}
}  // namespace

bool loadArmorAimConfig(const cv::FileStorage& file, ArmorAimConfig& config) {
    const std::pair<const char*, float*> fields[] = {
        {"center_tolerance_px", &config.center_tolerance_px},
        {"armor_loss_timeout_seconds", &config.loss_timeout_seconds},
        {"armor_center_filter_seconds", &config.filter_seconds},
    };
    for (const auto& field : fields) {
        const cv::FileNode node = file[field.first];
        if (!node.isInt() && !node.isReal()) return false;
        node >> *field.second;
    }
    const cv::FileNode response = file["armor_response_seconds"];
    if (!response.empty()) {
        if (!response.isInt() && !response.isReal()) return false;
        response >> config.response_seconds;
    }
    return validConfig(config);
}

namespace {
bool hasObservation(const ArmorResult& result, bool evaluate_front) {
    return result.found || (evaluate_front && result.single_bar_found);
}

bool validCalibration(cv::Size image_size, const cv::Mat& camera_matrix, const cv::Mat& dist_coeffs) {
    if (image_size.width <= 0 || image_size.height <= 0 ||
        camera_matrix.rows != 3 || camera_matrix.cols != 3 || camera_matrix.type() != CV_64F ||
        !cv::checkRange(camera_matrix) ||
        (!dist_coeffs.empty() && !validDistortionCoefficients(dist_coeffs))) return false;
    return camera_matrix.at<double>(0, 0) > 0.0 && camera_matrix.at<double>(1, 1) > 0.0;
}

cv::Point2f targetPixel(cv::Size size, float offset_ratio) {
    return {size.width * 0.5f, size.height * (0.5f + offset_ratio)};
}

cv::Point2f pixelRay(cv::Point2f pixel, const cv::Mat& camera_matrix, const cv::Mat& dist_coeffs) {
    std::array<cv::Point2f, 1> ray;
    cv::undistortPoints(std::array<cv::Point2f, 1>{pixel}, ray, camera_matrix, dist_coeffs);
    return ray.front();
}

cv::Point2f rayAngles(cv::Point2f ray) {
    return {std::atan(ray.x), std::atan(ray.y)};
}

ArmorTarget projectArmor(const ArmorResult& result, cv::Size image_size,
                         const cv::Mat& camera_matrix, const cv::Mat& dist_coeffs,
                         cv::Point2f target_pixel, const cv::Point2f* target_angles,
                         bool evaluate_front) {
    ArmorTarget target;
    if (!result.found) {
        const LightBar& bar = result.single_bar;
        const auto inside = [&](const cv::Point2f& point) {
            return std::isfinite(point.x) && std::isfinite(point.y) &&
                point.x >= 0.0f && point.y >= 0.0f &&
                point.x < image_size.width && point.y < image_size.height;
        };
        if (!std::isfinite(bar.length) || !std::isfinite(bar.width) || !bar.hasReliableAxis() ||
            !inside(bar.center) || !inside(bar.top) || !inside(bar.bottom) ||
            !inside(bar.rect.center) || !std::isfinite(bar.rect.angle) ||
            !positive(bar.rect.size.width) || !positive(bar.rect.size.height)) return target;
        std::vector<cv::Point2f> pixels(4), rays;
        bar.rect.points(pixels.data());
        for (const auto& point : pixels) if (!inside(point)) return target;
        cv::undistortPoints(pixels, rays, camera_matrix, dist_coeffs);
        float left = std::numeric_limits<float>::infinity();
        float right = -left;
        for (const auto& ray : rays) {
            if (!std::isfinite(ray.x) || !std::isfinite(ray.y)) return target;
            left = std::min(left, ray.x);
            right = std::max(right, ray.x);
        }
        if (left >= right) return target;
        target.single_bar_left_ray_x = left;
        target.single_bar_right_ray_x = right;
        target.single_bar_valid = true;
        return target;
    }
    if (!std::isfinite(result.pixel_center.x) || !std::isfinite(result.pixel_center.y) ||
        result.pixel_center.x < 0.0f || result.pixel_center.x >= image_size.width ||
        result.pixel_center.y < 0.0f || result.pixel_center.y >= image_size.height) return target;
    if (result.partial && result.corners.size() != 4) return target;
    cv::Point2f pixel_center = result.pixel_center;
    if (!result.corners.empty()) {
        if (result.corners.size() != 4) return target;
        for (const auto& point : result.corners)
            if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
                (!result.partial && (point.x < 0.0f || point.y < 0.0f ||
                 point.x >= image_size.width || point.y >= image_size.height)))
                return target;
        if (result.partial) {
            cv::Point2f center;
            if (!armorQuadrilateralCenter(result.corners, center) ||
                cv::norm(center - pixel_center) > 1.0) return target;
            // 恢复中心与可见面积独立使用，残缺观测不提供正面评分。
            const std::vector<cv::Point2f> boundary{{0.0f, 0.0f},
                {static_cast<float>(image_size.width), 0.0f},
                {static_cast<float>(image_size.width), static_cast<float>(image_size.height)},
                {0.0f, static_cast<float>(image_size.height)}};
            std::vector<cv::Point2f> visible;
            target.area_ratio = cv::intersectConvexConvex(result.corners, boundary, visible) /
                (static_cast<float>(image_size.width) * image_size.height);
            target.partial = true;
        } else {
            std::vector<cv::Point2f> rays;
            cv::undistortPoints(result.corners, rays, camera_matrix, dist_coeffs);
            cv::Point2f center;
            if (!armorQuadrilateralCenter(rays, center)) return target;
            target.center_ray = center;
            std::vector<cv::Point2f> projected;
            cv::projectPoints(std::vector<cv::Point3f>{{center.x, center.y, 1.0f}},
                              cv::Vec3d::all(0.0), cv::Vec3d::all(0.0), camera_matrix,
                              dist_coeffs, projected);
            pixel_center = projected[0];
            target.area_ratio = static_cast<float>(cv::contourArea(result.corners) /
                (static_cast<double>(image_size.width) * image_size.height));
            if (evaluate_front && result.bar_axes_reliable) {
                target.front_geometry_valid = frameFrontRatio(result, rays, camera_matrix, dist_coeffs,
                                                              image_size, target);
                const double left = cv::norm(rays[3] - rays[0]);
                const double right = cv::norm(rays[2] - rays[1]);
                const double fy = camera_matrix.at<double>(1, 1);
                // 等高灯条中较长的一侧更近。长度差需超过四个端点的定位误差。
                if (std::abs(left - right) * fy > 4.0 * kFrontEndpointErrorPx)
                    target.orbit_hint = left > right ? -1 : 1;
            }
        }
    }
    // 完整框口的中心射线来自去畸变后的四角，其他观测使用原图中心。
    if (result.partial || result.corners.empty())
        target.center_ray = pixelRay(pixel_center, camera_matrix, dist_coeffs);
    const auto desired = target_angles ? *target_angles
                                       : rayAngles(pixelRay(target_pixel, camera_matrix, dist_coeffs));
    const auto angles = rayAngles(target.center_ray);
    target.error_x_px = pixel_center.x - target_pixel.x;
    target.error_y_px = pixel_center.y - target_pixel.y;
    target.bearing_error_rad = angles.x - desired.x;
    target.elevation_error_rad = angles.y - desired.y;
    target.valid = std::isfinite(target.center_ray.x) && std::isfinite(target.center_ray.y) &&
        std::isfinite(target.error_x_px) && std::isfinite(target.error_y_px) &&
        std::isfinite(target.bearing_error_rad) && std::isfinite(target.elevation_error_rad) &&
        nonnegative(target.area_ratio);
    return target;
}
}  // namespace

ArmorTarget makeArmorTarget(const ArmorResult& result, cv::Size image_size,
                           const cv::Mat& camera_matrix, const cv::Mat& dist_coeffs,
                           float armor_target_y_offset_ratio, bool evaluate_front) {
    if (!hasObservation(result, evaluate_front) ||
        !validCalibration(image_size, camera_matrix, dist_coeffs)) return {};
    return projectArmor(result, image_size, camera_matrix, dist_coeffs,
                        targetPixel(image_size, armor_target_y_offset_ratio), nullptr, evaluate_front);
}

ArmorProjection::ArmorProjection(cv::Size image_size, const cv::Mat& camera_matrix,
                                 const cv::Mat& dist_coeffs, float armor_target_y_offset_ratio)
    : image_size_(image_size), target_pixel_(targetPixel(image_size, armor_target_y_offset_ratio)) {
    if (!validCalibration(image_size, camera_matrix, dist_coeffs)) return;
    camera_matrix_ = camera_matrix.clone();
    dist_coeffs_ = dist_coeffs.clone();
    target_angles_ = rayAngles(pixelRay(target_pixel_, camera_matrix_, dist_coeffs_));
}

ArmorTarget ArmorProjection::makeTarget(const ArmorResult& result, bool evaluate_front) const {
    if (!hasObservation(result, evaluate_front) || camera_matrix_.empty()) return {};
    return projectArmor(result, image_size_, camera_matrix_, dist_coeffs_,
                        target_pixel_, &target_angles_, evaluate_front);
}

ArmorAiming::ArmorAiming(ArmorAimConfig config) : config_(config) {
    if (!validConfig(config_)) throw std::invalid_argument("Armor 调整参数无效");
}

void ArmorAiming::reset(std::chrono::steady_clock::time_point now) {
    started_ = last_seen_ = now;
    clearMotionHistory();
    diagnostics_ = {};
}

FcCommand ArmorAiming::update(const ArmorTarget& target,
                            std::chrono::steady_clock::time_point now,
                            bool guide_visible, bool flying_forward) {
    FcCommand command{};
    diagnostics_ = {};
    diagnostics_.elapsed_seconds = std::chrono::duration<float>(now - started_).count();
    diagnostics_.loss_seconds = std::chrono::duration<float>(now - last_seen_).count();
    diagnostics_.target_valid = validTarget(target);
    if (!diagnostics_.target_valid) {
        clearMotionHistory();
        if (guide_visible) {
            last_seen_ = now;
            diagnostics_.loss_seconds = 0.0f;
        }
        diagnostics_.target_lost = !guide_visible &&
            diagnostics_.loss_seconds >= config_.loss_timeout_seconds;
        return command;
    }
    const bool new_sample = updateFilter(target, now);
    // 居中判定使用完整容差；对齐阶段的控制死区取一半，
    // 使位置修正进入容差后平滑收缩，避免在容差边界跳变消失。
    const float control_deadband_px = flying_forward ? 0.0f
        : config_.center_tolerance_px * 0.5f;
    command = centerCommand(target, control_deadband_px);
    diagnostics_.loss_seconds = 0.0f;
    diagnostics_.filtered_x_px = filtered_x_px_;
    diagnostics_.filtered_y_px = filtered_y_px_;
    const float tolerance = config_.center_tolerance_px;
    const auto centered = [tolerance](const ArmorTarget& sample) {
        return std::abs(sample.error_x_px) <= tolerance && std::abs(sample.error_y_px) <= tolerance;
    };
    diagnostics_.centered = centered(target);
    diagnostics_.velocity_x_pxps = velocity_.x_pxps;
    diagnostics_.velocity_y_pxps = velocity_.y_pxps;
    diagnostics_.predicted_x_px = target.error_x_px + config_.response_seconds * velocity_.x_pxps;
    diagnostics_.predicted_y_px = target.error_y_px + config_.response_seconds * velocity_.y_pxps;
    const float motion = std::max(std::abs(velocity_.x_pxps), std::abs(velocity_.y_pxps)) *
                         config_.response_seconds;
    const bool predictable = samples_.size() >= 3;
    const bool in_range = !target.partial && diagnostics_.centered &&
        std::abs(diagnostics_.predicted_x_px) <= tolerance && std::abs(diagnostics_.predicted_y_px) <= tolerance;
    // 启程时最近两帧都要完整居中，最新一帧还要满足预测位置和移动量限制。
    if (!flying_forward && new_sample && predictable && in_range && motion <= tolerance) {
        const auto& previous = samples_[samples_.size() - 2].target;
        diagnostics_.entry_ready = !previous.partial && centered(previous);
    }
    diagnostics_.motion_settled = predictable && motion <= tolerance * 0.5f;
    const bool ready = in_range && diagnostics_.motion_settled;
    if (new_sample) {
        confirmations_.push_back(ready);
        if (confirmations_.size() > kMotionWindowSize) confirmations_.pop_front();
    }
    diagnostics_.confirmation_count = static_cast<unsigned int>(
        std::count(confirmations_.begin(), confirmations_.end(), true));
    diagnostics_.complete = new_sample && ready &&
        diagnostics_.confirmation_count >= kRequiredConfirmations;
    return command;
}

FcCommand ArmorAiming::trackCenter(const ArmorTarget& target,
                                  std::chrono::steady_clock::time_point now) {
    if (!validTarget(target)) {
        clearMotionHistory();
        return {};
    }
    updateFilter(target, now);
    return centerCommand(target, 0.0f);
}

FcCommand ArmorAiming::centerCommand(const ArmorTarget& target, float deadband_px) const {
    FcCommand command;
    command.vyaw = -correction(target.error_x_px, filtered_x_px_, target.bearing_error_rad,
        velocity_.bearing_radps, deadband_px, config_.response_seconds,
        kYawGain, config_.max_yaw_radps);
    command.vz = correction(target.error_y_px, filtered_y_px_, target.elevation_error_rad,
        velocity_.elevation_radps, deadband_px, config_.response_seconds,
        kVerticalGain, config_.max_vertical_speed_mps);
    return command;
}

void ArmorAiming::clearMotionHistory() {
    samples_.clear();
    confirmations_.clear();
    velocity_ = {};
    filtered_x_px_ = filtered_y_px_ = 0.0f;
}

bool ArmorAiming::updateFilter(const ArmorTarget& target,
                              std::chrono::steady_clock::time_point now) {
    float dt = 0.0f;
    if (!samples_.empty()) {
        dt = std::chrono::duration<float>(now - samples_.back().time).count();
        if (dt == 0.0f) return false;
        const auto& previous = samples_.back().target;
        const double movement = std::hypot(
            static_cast<double>(target.error_x_px) - previous.error_x_px,
            static_cast<double>(target.error_y_px) - previous.error_y_px);
        if (dt < 0.0f || dt > config_.max_sample_gap_seconds ||
            movement > 4.0 * config_.center_tolerance_px) {
            clearMotionHistory();
        }
    }
    if (samples_.empty() || config_.filter_seconds == 0.0f) {
        filtered_x_px_ = target.error_x_px;
        filtered_y_px_ = target.error_y_px;
    } else {
        const float alpha = 1.0f - std::exp(-dt / config_.filter_seconds);
        filtered_x_px_ += alpha * (target.error_x_px - filtered_x_px_);
        filtered_y_px_ += alpha * (target.error_y_px - filtered_y_px_);
    }
    samples_.push_back({now, target});
    if (samples_.size() > kMotionWindowSize) samples_.pop_front();
    velocity_ = {};
    if (samples_.size() >= 2) {
        double mean_time = 0.0;
        for (const auto& sample : samples_)
            mean_time += std::chrono::duration<double>(sample.time - now).count();
        mean_time /= samples_.size();
        double variance = 0.0, x_sum = 0.0, y_sum = 0.0, bearing_sum = 0.0, elevation_sum = 0.0;
        const auto& origin = samples_.front().target;
        for (const auto& sample : samples_) {
            const double time = std::chrono::duration<double>(sample.time - now).count() - mean_time;
            variance += time * time;
            x_sum += time * (sample.target.error_x_px - origin.error_x_px);
            y_sum += time * (sample.target.error_y_px - origin.error_y_px);
            bearing_sum += time * (sample.target.bearing_error_rad - origin.bearing_error_rad);
            elevation_sum += time * (sample.target.elevation_error_rad - origin.elevation_error_rad);
        }
        velocity_.x_pxps = static_cast<float>(x_sum / variance);
        velocity_.y_pxps = static_cast<float>(y_sum / variance);
        velocity_.bearing_radps = static_cast<float>(bearing_sum / variance);
        velocity_.elevation_radps = static_cast<float>(elevation_sum / variance);
    }
    last_seen_ = now;
    return true;
}
