#include "state_machine.hpp"

#if CV_VERSION_MAJOR >= 5
#include <opencv2/geometry.hpp>
#else
#include <opencv2/calib3d.hpp>
#endif

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace {
using flight_detail::kSingleBarConfirmations;
using flight_detail::nonnegative;
using flight_detail::positive;

// TRACK 阶段的反馈增益和误差阈值。
constexpr float kTrackVerticalGain = 0.35f;
constexpr float kTrackYawGain = 0.15f;
constexpr float kTrackLateralDeadbandM = 0.005f;
constexpr float kTrackLateralReverseThresholdM = 0.02f;
constexpr float kTrackLateralDampingGain = 0.05f;
constexpr float kTrackForwardDampingGain = 0.35f;
constexpr float kLateralEmaWeight = 0.25f;
constexpr float kDistanceRateEmaWeight = 0.20f;
constexpr float kTrackHoldIntegralGain = 0.08f;
constexpr float kTrackHoldIntegralLimitMps = 0.04f;
constexpr float kTrackHoldIntegralLimit = kTrackHoldIntegralLimitMps / kTrackHoldIntegralGain;
constexpr float kTrackHoldDistanceWindowM = 0.10f;

// 框口居中与穿越共用的横移反馈增益，单位米/秒/弧度。
constexpr float kPassageLateralGain = 0.44f;

float smooth(float previous, float sample, float weight) {
    return weight * sample + (1.0f - weight) * previous;
}

float withFeedforward(float correction, float feedforward, float limit) {
    correction = std::clamp(correction, -limit, limit);
    const float headroom = std::max(0.0f, limit - std::abs(correction));
    return correction + std::clamp(feedforward, -headroom, headroom);
}

struct BodyVelocity {
    float forward;
    float right;
};

BodyVelocity bodyVelocity(const FcState& fc) {
    const float c = std::cos(fc.heading_rad), s = std::sin(fc.heading_rad);
    return {fc.local_vx_mps * c + fc.local_vy_mps * s,
            -fc.local_vx_mps * s + fc.local_vy_mps * c};
}

float gateRightSpeed(const StateMachineConfig& config, const ArmorTarget& armor,
                     BodyVelocity measured, float speed, float speed_reduction = 0.0f) {
    // 沿框中心射线运动时横向余速为零，机头旋转引起的图像移动不参与制动。
    const float drift = measured.right - measured.forward * armor.center_ray.x;
    const float travel = kPassageLateralGain * config.armor.response_seconds;
    const float damping = travel > 0.0f ? travel / std::max(config.target_distance_m, travel) : 0.0f;
    // 前飞减速时补偿减少的横向纠偏量，主点偏移的补偿仍随前飞指令减小。
    const float gain = kPassageLateralGain + speed_reduction;
    const float correction = gain * armor.bearing_error_rad - damping * drift;
    return withFeedforward(correction, speed * armor.center_ray.x, config.max_lateral_speed_mps);
}
}  // namespace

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
    last_sample_ = last_hint_seen_ = {};
    applied_hint_direction_ = 0;
    pause();
}

void AxisRatioProbe::pause() {
    window_started_ = {};
    ratio_sum_ = 0.0;
    sample_count_ = 0;
    best_average_ = 0.0f;
    baseline_valid_ = false;
    pending_hint_direction_ = 0;
    hint_confirmations_ = 0;
}

int AxisRatioProbe::update(float ratio, Clock::time_point now, bool active,
                          int suggested_direction) {
    if (suggested_direction < -1 || suggested_direction > 1)
        throw std::invalid_argument("单灯条圆周方向无效");
    if (!active) {
        pause();
        return direction_;
    }
    if (!std::isfinite(ratio) || ratio <= 0.0f || ratio > 1.0f)
        throw std::invalid_argument("引导灯轴比无效");
    if (last_sample_ != Clock::time_point{}) {
        const float gap = std::chrono::duration<float>(now - last_sample_).count();
        if (gap < 0.0f) throw std::invalid_argument("轴比观测时间顺序无效");
        if (gap == 0.0f) return direction_;
        if (gap > max_sample_gap_seconds_) {
            pause();
            applied_hint_direction_ = 0;
            last_hint_seen_ = {};
        }
    }
    if (last_hint_seen_ != Clock::time_point{} &&
        now - last_hint_seen_ > std::chrono::duration<double>(max_sample_gap_seconds_)) {
        applied_hint_direction_ = pending_hint_direction_ = 0;
        hint_confirmations_ = 0;
        last_hint_seen_ = {};
    }
    if (suggested_direction == 0) {
        pending_hint_direction_ = 0;
        hint_confirmations_ = 0;
    } else {
        last_hint_seen_ = now;
        if (pending_hint_direction_ != suggested_direction) {
            pending_hint_direction_ = suggested_direction;
            hint_confirmations_ = 0;
        }
        hint_confirmations_ = std::min(hint_confirmations_ + 1, kSingleBarConfirmations);
        if (hint_confirmations_ >= kSingleBarConfirmations &&
            applied_hint_direction_ != suggested_direction) {
            applied_hint_direction_ = suggested_direction;
            // 同侧提示只采用一次，后续轴比反向不会被持续遮挡覆盖。
            if (direction_ != suggested_direction) {
                direction_ = suggested_direction;
                pause();
            }
        }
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
            // 反向后的完整窗口重新建立基准，避免旧方向的混合样本连续反向。
            best_average_ = 0.0f;
            baseline_valid_ = false;
        } else {
            best_average_ = std::max(best_average_, average);
            baseline_valid_ = true;
        }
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

float StateMachineConfig::guideYawRate(const VisionTarget& target) const {
    const float bearing = std::atan2(target.x_m, target.z_m) - std::atan(guide_ray_x);
    return -kTrackYawGain * bearing;
}

float FlightStateMachine::clamp(float value, float limit) const {
    if (!std::isfinite(value)) return 0.0f;
    return std::max(-limit, std::min(limit, value));
}

float FlightStateMachine::approachScale(const ArmorTarget& armor, float tolerance) {
    const float error = std::max(std::abs(armor.error_x_px), std::abs(armor.error_y_px));
    // 两倍容差内全速，四倍容差处才完全停止，避免误差大时前飞和横向修正同时归零。
    return tolerance > 0.0f ? std::clamp(2.0f - error / (2.0f * tolerance), 0.0f, 1.0f)
                            : (error == 0.0f ? 1.0f : 0.0f);
}

void FlightStateMachine::captureMotionReference(const FcState& fc) {
    motion_heading_rad_ = fc.heading_rad;
    motion_origin_x_m_ = fc.local_x_m;
    motion_origin_y_m_ = fc.local_y_m;
    motion_origin_z_m_ = fc.local_z_m;
}

FcCommand FlightStateMachine::alignArmor(const FcState& fc, const VisionTarget& guide,
                                        const ArmorTarget& armor, bool front, FcCommand command) {
    // yaw 可以抵消画面横移。用飞控速度检查响应时间内仍会产生的侧向和高度位移。
    const BodyVelocity measured = bodyVelocity(fc);
    const bool velocity_valid = fc.local_position_valid && fc.heading_valid &&
        std::isfinite(measured.forward) && std::isfinite(measured.right) && std::isfinite(fc.local_vz_mps);
    const float depth = guide.valid ? std::min(guide.z_m, config_.target_distance_m)
                                    : config_.target_distance_m;
    const bool excess_motion =
        std::abs(measured.right) * config_.armor.response_seconds > 0.5f * depth * config_.guide_tolerance_x ||
        std::abs(fc.local_vz_mps) * config_.armor.response_seconds > 0.5f * depth * config_.guide_tolerance_y;
    if (!diagnostics_.armor.complete) {
        // 完整框口方向可信且运动趋稳时，利用引导灯距离限制居中阶段的低速接近。
        const float near_distance = config_.target_distance_m + config_.distance_tolerance_m;
        const float tolerance = config_.armor.center_tolerance_px;
        if (front && !armor.partial && guide.valid && guide.z_m > near_distance &&
            velocity_valid && !excess_motion && diagnostics_.armor.motion_settled &&
            std::abs(diagnostics_.armor.predicted_x_px) < 2.0f * tolerance &&
            std::abs(diagnostics_.armor.predicted_y_px) < 2.0f * tolerance &&
            (config_.armor_pass_area_ratio == 0.0f || armor.area_ratio < config_.armor_pass_area_ratio)) {
            const float speed = std::min({config_.front_observe_forward_speed_mps,
                config_.max_forward_speed_mps,
                StateMachineConfig::kTrackPositionGain * (guide.z_m - near_distance)}) *
                approachScale(armor, tolerance);
            command.vx = -speed;
            command.vz = withFeedforward(command.vz, speed * armor.center_ray.y,
                                         config_.max_vertical_speed_mps);
        }
    } else if (!front || excess_motion) {
        diagnostics_.armor.complete = false;
    }
    // 暂停接近或机体仍有余速时也保持横移反馈。圆周修正由状态机单独处理。
    if (velocity_valid && !diagnostics_.armor.complete)
        command.vy = -gateRightSpeed(config_, armor, measured, -command.vx);
    return command;
}

float FlightStateMachine::PassageSample::progress(const FcState& fc) const {
    return (fc.local_x_m - x_m) * std::cos(heading_rad) +
           (fc.local_y_m - y_m) * std::sin(heading_rad);
}

bool FlightStateMachine::passageAreaReady(const FcState& fc, const ArmorTarget& armor,
                                         std::chrono::steady_clock::time_point now) {
    // 裁剪面积不代表完整尺度增长，只继续中心控制。
    if (armor.partial) return false;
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
        if (passage_samples_[i].area < passage_samples_[i - 1].area * kMinRetainedArea) return false;
        if (passage_samples_[i].area > passage_samples_[i - 1].area) ++growing;
    }
    const auto& first = passage_samples_.front();
    const float forward_m = first.progress(fc);
    const float scale = std::sqrt(armor.area_ratio / first.area);
    return growing >= 2 && std::isfinite(forward_m) && forward_m >= 0.02f &&
           std::isfinite(scale) && scale >= 1.10f;
}

FcCommand FlightStateMachine::moveAlongHeading(const FcState& fc, const ArmorTarget& armor,
                                              cv::Point2f heading, float speed,
                                              const FcCommand* visual_command) const {
    // 使用当前参考保持航向、高度和直线路径，NED 位置用于计算横向偏差。
    const float cross_error = -(fc.local_x_m - motion_origin_x_m_) * heading.y +
                               (fc.local_y_m - motion_origin_y_m_) * heading.x;
    float right_speed;
    if (visual_command) {
        right_speed = gateRightSpeed(config_, armor, bodyVelocity(fc), speed, config_.advance_speed_mps - speed);
    } else {
        right_speed = -StateMachineConfig::kTrackPositionGain * cross_error;
    }
    const float heading_error = std::remainder(motion_heading_rad_ - fc.heading_rad,
                                                static_cast<float>(2.0 * CV_PI));
    const float body_forward = speed * std::cos(heading_error) -
                               right_speed * std::sin(heading_error);
    const float body_right = speed * std::sin(heading_error) +
                             right_speed * std::cos(heading_error);
    const auto componentScale = [](float component, float limit) {
        return std::abs(component) > limit ? limit / std::abs(component) : 1.0f;
    };
    const float scale = std::min(componentScale(body_forward, config_.advance_speed_mps),
                                 componentScale(body_right, config_.max_lateral_speed_mps));
    FcCommand command;
    command.vx = -body_forward * scale;
    command.vy = -body_right * scale;
    if (visual_command) {
        // 视觉中心修正优先，前馈（沿装甲板射线下降）只用剩余余量，防止前馈饱和挤掉修正。
        command.vz = withFeedforward(visual_command->vz, speed * armor.center_ray.y,
                                     config_.max_vertical_speed_mps);
    } else {
        command.vz = clamp(kTrackVerticalGain * (motion_origin_z_m_ - fc.local_z_m),
                           config_.max_vertical_speed_mps);
    }
    command.vyaw = visual_command ? visual_command->vyaw :
        clamp(-0.8f * heading_error, config_.max_track_yaw_radps);
    return command;
}

FcCommand FlightStateMachine::trackGuide(const VisionTarget& target, const ArmorTarget& armor,
                                        std::chrono::steady_clock::time_point now, float dt,
                                        bool correct_oblique) {
    FcCommand command{};
    const bool approach_stopped = armor.single_bar_valid ||
        frame_alignment_started_ != std::chrono::steady_clock::time_point{};
    const VisionTarget& active_target = target.valid ? target : last_target_;
    const float distance_error = active_target.z_m - config_.target_distance_m;
    const float lateral_error = active_target.x_m - config_.guide_ray_x * active_target.z_m;
    const float vertical_error = active_target.y_m - config_.guide_ray_y * active_target.z_m;
    const float lateral_tolerance = config_.guide_tolerance_x * active_target.z_m;
    const float vertical_tolerance = config_.guide_tolerance_y * active_target.z_m;

    // 重复时间戳仍更新位置，速度和积分共用有效的采样间隔。
    const bool valid_interval = target.valid && dt > 0.0f && dt <= 0.5f;
    const float previous_error = filtered_lateral_error_m_;
    if (target.valid) {
        filtered_lateral_error_m_ = last_target_.valid
            ? smooth(previous_error, lateral_error, kLateralEmaWeight) : lateral_error;
    }
    if (valid_interval && last_target_.valid) {
        const float lateral_rate = (filtered_lateral_error_m_ - previous_error) / dt;
        const float distance_rate = (target.z_m - last_target_.z_m) / dt;
        filtered_lateral_rate_mps_ = smooth(filtered_lateral_rate_mps_, lateral_rate, kLateralEmaWeight);
        filtered_distance_rate_mps_ = smooth(filtered_distance_rate_mps_, distance_rate, kDistanceRateEmaWeight);
    } else {
        filtered_lateral_rate_mps_ = 0.0f;
        filtered_distance_rate_mps_ = 0.0f;
    }

    const float shape_ratio = active_target.ellipse_axis_ratio;
    if (target.valid) {
        last_target_ = target;
        last_target_seen_ = now;
        const auto trend_window = std::chrono::duration<double>(config_.shape_probe_interval_seconds);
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

    const float alignment_span = config_.front_observe_distance_m - config_.target_distance_m;
    // 没有远近距离跨度时，直接使用目标位置的轴比要求。
    const float alignment_progress = alignment_span > 0.0f ? std::clamp(
        (config_.front_observe_distance_m - active_target.z_m) / alignment_span, 0.0f, 1.0f) : 1.0f;
    const float required_shape_ratio = approach_stopped ? config_.preferred_ellipse_axis_ratio :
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
    command.vx = clamp(-StateMachineConfig::kTrackPositionGain * distance_error * shape_scale -
                           kTrackForwardDampingGain * filtered_distance_rate_mps_,
                       config_.max_forward_speed_mps);
    command.vyaw = clamp(config_.guideYawRate(active_target), config_.max_track_yaw_radps);

    // 首次越过死区确定方向，越过反向阈值后才切换方向。
    const float direction_threshold = lateral_control_side_ == 0
        ? kTrackLateralDeadbandM : kTrackLateralReverseThresholdM;
    if (std::abs(filtered_lateral_error_m_) > direction_threshold)
        lateral_control_side_ = filtered_lateral_error_m_ > 0.0f ? 1 : -1;
    const float lateral_position_speed = lateral_control_side_ * filtered_lateral_error_m_ > kTrackLateralDeadbandM
        ? -StateMachineConfig::kTrackPositionGain *
            (filtered_lateral_error_m_ - lateral_control_side_ * kTrackLateralDeadbandM)
        : 0.0f;
    const float lateral_damping_speed = -kTrackLateralDampingGain *
                                        filtered_lateral_rate_mps_;
    const bool hold_region = target.valid &&
        std::abs(distance_error) <= kTrackHoldDistanceWindowM &&
        std::abs(lateral_error) <= 2.0f * lateral_tolerance &&
        std::abs(vertical_error) <= 2.0f * vertical_tolerance;
    if (hold_region && valid_interval) {
        if (!approach_stopped)
            hold_integral_forward_ = clamp(hold_integral_forward_ + distance_error * dt,
                                           kTrackHoldIntegralLimit);
        hold_integral_lateral_ = clamp(hold_integral_lateral_ + filtered_lateral_error_m_ * dt,
                                       kTrackHoldIntegralLimit);
    } else if (target.valid && !hold_region) {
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
    const bool probe_condition = target.valid && (correct_oblique || armor.single_bar_valid || !shape_is_satisfactory);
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
    if (approach_stopped) {
        // 近处只保留距离过近时的后退。
        command.vx = distance_error < -config_.distance_tolerance_m
            ? std::max(0.0f, command.vx) : 0.0f;
        hold_integral_forward_ = 0.0f;
    }
    const float vertical_feedback = std::abs(vertical_error) > vertical_tolerance
        ? clamp(kTrackVerticalGain * vertical_error, config_.max_vertical_speed_mps) : 0.0f;
    // 斜视圆周修正时垂直通道由 Armor 指令接管（调用方覆盖 vz），
    // 引导灯垂直误差不参与水平运动缩放，避免两个高度控制互相挤压平移预算。
    const float scale_feedback = correct_oblique ? 0.0f : vertical_feedback;
    const auto guideMotionScale = [&](const FcCommand& candidate) {
        const float feedforward = -config_.guide_ray_y *
            (candidate.vx - candidate.vyaw * active_target.x_m);
        if (feedforward > 0.0f)
            return std::clamp((config_.max_vertical_speed_mps - scale_feedback) / feedforward,
                              0.0f, 1.0f);
        if (feedforward < 0.0f)
            return std::clamp((-config_.max_vertical_speed_mps - scale_feedback) / feedforward,
                              0.0f, 1.0f);
        return 1.0f;
    };
    if (probe_condition) {
        const double x = active_target.x_m;
        const double z = active_target.z_m;
        const float centering_yaw = clamp(command.vyaw +
            static_cast<float>(z * lateral_correction / (x * x + z * z)),
            config_.max_track_yaw_radps);
        int probe_direction = shape_probe_.direction();
        int suggested_direction = correct_oblique ? armor.orbit_hint : 0;
        if (!armor.valid && armor.single_bar_valid) {
            // 遮挡关系：右灯条可见时向右绕行，左灯条可见时向左绕行。
            const float guide_ray_x = target.x_m / target.z_m;
            if (armor.single_bar_left_ray_x > guide_ray_x + config_.guide_tolerance_x)
                suggested_direction = -1;
            else if (armor.single_bar_right_ray_x < guide_ray_x - config_.guide_tolerance_x)
                suggested_direction = 1;
        }
        const float depth_speed = approach_stopped
            ? command.vx - centering_yaw * active_target.x_m : command.vx;
        ShapeProbeMotion motion = makeShapeProbeMotion(
            config_, active_target, probe_direction, depth_speed, centering_yaw);
        const int next_direction = shape_probe_.update(
            shape_ratio, now, motion.angular_speed_radps * guideMotionScale(motion.command) > 0.0f,
            suggested_direction);
        if (next_direction != probe_direction) {
            probe_direction = next_direction;
            motion = makeShapeProbeMotion(
                config_, active_target, probe_direction, depth_speed, centering_yaw);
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
        if (approach_stopped) {
            // 横向位置修正也保持非负径向速度，使用共同缩放遵守平移上限。
            command.vx = std::max(0.0f, command.vx -
                active_target.x_m * command.vy / active_target.z_m);
            if (command.vx > config_.max_forward_speed_mps) {
                const float scale = config_.max_forward_speed_mps / command.vx;
                command.vx *= scale;
                command.vy *= scale;
            }
        }
    }
    // 垂直速度不足时共同降低平移和 yaw，保持下移射线与圆周运动关系。
    const float motion_scale = guideMotionScale(command);
    command.vx *= motion_scale;
    command.vy *= motion_scale;
    command.vyaw *= motion_scale;
    diagnostics_.shape_probe_active = diagnostics_.shape_probe_active && motion_scale > 0.0f;
    diagnostics_.shape_probe_angular_speed_radps *= motion_scale;
    diagnostics_.shape_probe_speed_mps *= motion_scale;
    diagnostics_.shape_probe_yaw_radps *= motion_scale;
    const float depth_speed = command.vx - command.vyaw * active_target.x_m;
    command.vz = clamp(vertical_feedback - config_.guide_ray_y * depth_speed,
                       config_.max_vertical_speed_mps);
    diagnostics_.armor_switch_distance_reached = target.valid &&
        std::abs(distance_error) <= config_.distance_tolerance_m && armor.valid &&
        front_alignment_complete_ &&
        shape_ratio >= config_.preferred_ellipse_axis_ratio &&
        average_shape_ratio >= config_.preferred_ellipse_axis_ratio;
    return command;
}
