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

// 本地水平定点使用位置反馈和实测速度阻尼，限制合成修正速度。
constexpr float kHoldPositionGain = 0.30f;
constexpr float kHorizontalVelocityDamping = 0.35f;
constexpr float kHoldSpeedLimitMps = 0.06f;
constexpr float kHoldMaxPositionStepM = 0.50f;
// 用跟踪死区对应的定点速度区分实际修正和微小残余指令。
constexpr float kHoldIdleSpeedMps = kHoldPositionGain * kTrackLateralDeadbandM;

// 框口居中与穿越共用的横移反馈增益，单位米/秒/弧度。
constexpr float kPassageLateralGain = 0.44f;
// 一度以内开始确认正面稳定性，容差内仍按当前航向误差修正。
constexpr float kHeadingToleranceRad = static_cast<float>(CV_PI / 180.0);
constexpr float kHeadingSearchRad = static_cast<float>(5.0 * CV_PI / 180.0);
constexpr float kFullTurnRad = static_cast<float>(5.0 * CV_PI / 180.0);
constexpr float kHeadingGain = 2.0f;
// 回正时让航向和水平视线在相近的时间内收敛，前飞沿用原有航向增益。
constexpr float kTurnGain = 2.8f;
constexpr float kTurnVerticalScale = 2.0f;
// 水平视线偏离目标 20° 后逐渐限制向画面外侧的运动，30° 时优先恢复居中。
constexpr float kTurnSlowBearing = static_cast<float>(20.0 * CV_PI / 180.0);
constexpr float kTurnStopBearing = static_cast<float>(30.0 * CV_PI / 180.0);

float outwardMotionScale(float bearing_error) {
    return std::clamp((kTurnStopBearing - std::abs(bearing_error)) /
                      (kTurnStopBearing - kTurnSlowBearing), 0.0f, 1.0f);
}

float smooth(float previous, float sample, float weight) {
    return weight * sample + (1.0f - weight) * previous;
}

float smoothStep(float fraction) {
    const float t = std::clamp(fraction, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

double componentScale(double speed, double limit) {
    return std::abs(speed) > limit ? limit / std::abs(speed) : 1.0;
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

BodyVelocity toBodyVelocity(float north, float east, float heading_rad) {
    const float c = std::cos(heading_rad), s = std::sin(heading_rad);
    return {north * c + east * s, -north * s + east * c};
}

BodyVelocity bodyVelocity(const FcState& fc) {
    return toBodyVelocity(fc.local_vx_mps, fc.local_vy_mps, fc.heading_rad);
}

cv::Matx33d tiltRotation(const cv::Vec2f& tilt) {
    const double roll = tilt[0], pitch = tilt[1];
    const double cr = std::cos(roll), sr = std::sin(roll);
    const double cp = std::cos(pitch), sp = std::sin(pitch);
    return cv::Matx33d(cp, sp * sr, sp * cr,
                      0.0, cr, -sr,
                      -sp, cp * sr, cp * cr);
}

bool validVelocity(const FcState& fc, BodyVelocity measured) {
    return fc.local_position_valid && fc.heading_valid && std::isfinite(measured.forward) &&
           std::isfinite(measured.right) && std::isfinite(fc.local_vz_mps);
}

float lateralDamping(float gain, float response, float depth) {
    const float travel = gain * response;
    return travel > 0.0f ? travel / std::max(depth, travel) : 0.0f;
}

float gateRightSpeed(const StateMachineConfig& config, const ArmorTarget& armor,
                     BodyVelocity measured, float forward_speed, float gain = kPassageLateralGain) {
    // 沿框中心射线运动时横向余速为零，机头旋转引起的图像移动不参与制动。
    const float drift = measured.right - measured.forward * armor.center_ray.x;
    const float damping = lateralDamping(gain, config.armor.response_seconds,
                                         config.target_distance_m);
    // 横移前馈随前进速度和框中心射线变化，优先保留纠偏与侧滑制动。
    const float correction = gain * armor.bearing_error_rad - damping * drift;
    return withFeedforward(correction, forward_speed * armor.center_ray.x, config.max_lateral_speed_mps);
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
    last_sample_ = last_confirmed_single_ = {};
    pause();
}

void AxisRatioProbe::clearTrend() {
    window_started_ = {};
    ratio_sum_ = 0.0;
    sample_count_ = 0;
    best_average_ = 0.0f;
    baseline_valid_ = false;
    declining_ = false;
}

void AxisRatioProbe::pause() {
    clearTrend();
    last_single_observation_ = {};
    pending_hint_direction_ = 0;
    hint_confirmations_ = 0;
}

int AxisRatioProbe::singleBarHint(Clock::time_point now) const {
    // 单灯条之间允许短暂出现完整框口，每次观测仍需连续，双灯条不刷新单灯条时间。
    const auto gap = std::chrono::duration<float>(max_sample_gap_seconds_);
    if (!pending_single_bar_ || !hint_confirmations_ || now < last_sample_ ||
        now - last_sample_ > gap || now - last_single_observation_ > 2 * gap) return 0;
    return pending_hint_direction_;
}

bool AxisRatioProbe::hasSingleBarDirection(Clock::time_point now) const {
    if (hint_confirmations_ == kSingleBarConfirmations && singleBarHint(now) != 0) return true;
    // 配对和单灯条观测均中断时，仅短暂保留上次确认的方向。
    return last_confirmed_single_ != Clock::time_point{} && now >= last_confirmed_single_ &&
        now - last_confirmed_single_ <= std::chrono::duration<float>(max_sample_gap_seconds_);
}

void AxisRatioProbe::observeHint(int hint, bool single_bar, Clock::time_point now) {
    const int recent_single = singleBarHint(now);
    if (!single_bar && recent_single != 0) return;
    const bool confirmed = hasSingleBarDirection(now);
    if (hint == 0 || (confirmed && !single_bar)) {
        pending_hint_direction_ = 0;
        hint_confirmations_ = 0;
        return;
    }
    if (pending_hint_direction_ != hint || pending_single_bar_ != single_bar ||
        (single_bar && recent_single == 0)) {
        pending_hint_direction_ = hint;
        pending_single_bar_ = single_bar;
        hint_confirmations_ = 0;
    }
    // 同侧单灯条在短暂失配后重现时延续确认。双灯条长度差只在连续确认时采用一次。
    if (single_bar) {
        last_single_observation_ = now;
        if (confirmed && hint == direction_) {
            last_confirmed_single_ = now;
            hint_confirmations_ = kSingleBarConfirmations;
            return;
        }
    }
    if (hint_confirmations_ == kSingleBarConfirmations) return;
    if (++hint_confirmations_ == kSingleBarConfirmations) {
        if (single_bar) last_confirmed_single_ = now;
        if (direction_ != hint) clearTrend();
        direction_ = hint;
    }
}

int AxisRatioProbe::update(float ratio, Clock::time_point now, bool active,
                          int suggested_direction, bool single_bar) {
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
            last_confirmed_single_ = {};
        }
    }
    last_sample_ = now;
    observeHint(suggested_direction, single_bar, now);
    if (hasSingleBarDirection(now) || singleBarHint(now) != 0) {
        clearTrend();
        return direction_;
    }
    if (window_started_ == Clock::time_point{}) window_started_ = now;
    ratio_sum_ += ratio;
    ++sample_count_;
    if (sample_count_ >= 2 &&
        now - window_started_ >= std::chrono::duration<float>(interval_seconds_)) {
        const float average = static_cast<float>(ratio_sum_ / sample_count_);
        // 两个连续窗口都明显低于当前方向的最佳均值，才允许轴比触发反向。
        const bool below_best = baseline_valid_ && best_average_ - average > min_ratio_drop_;
        if (below_best && declining_) {
            direction_ = -direction_;
            clearTrend();
        } else {
            declining_ = below_best;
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
    // 切向速度达到上限时仍需调整距离，平移和圆周偏航共同缩放。
    const double vx = tangent_vx + radial_vx;
    const double vy = tangent_vy + radial_vy;
    const double scale = std::min(componentScale(vx, forward_limit), componentScale(vy, lateral_limit));
    motion.command.vx = static_cast<float>(scale * vx);
    motion.command.vy = static_cast<float>(scale * vy);
    motion.command.vyaw = static_cast<float>(centering_yaw - scale * signed_omega);
    motion.angular_speed_radps = static_cast<float>(scale * omega);
    return motion;
}

VisionTarget makeVisionTarget(const LightResult& light, const RuntimeConfig& config) {
    VisionTarget target;
    if (!light.found || !std::isfinite(light.center.x) || !std::isfinite(light.center.y) ||
        !std::isfinite(light.estimated_distance) ||
        light.estimated_distance <= 0.05f || light.estimated_distance > 20.0f ||
        !std::isfinite(light.ellipse_axis_ratio) || light.ellipse_axis_ratio <= 0.0f ||
        light.ellipse_axis_ratio > 1.0f) return target;
    std::vector<cv::Point2f> rays;
    cv::undistortPoints(std::vector<cv::Point2f>{light.center}, rays,
                       config.camera_matrix, config.dist_coeffs);
    if (!std::isfinite(rays[0].x) || !std::isfinite(rays[0].y)) return target;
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

int StateMachineConfig::singleBarDirection(const VisionTarget& guide, const ArmorTarget& armor) const {
    if (!guide.valid || !positive(guide.z_m) || armor.valid || !armor.single_bar_valid) return 0;
    // 灯条倾斜时端点可能跨过引导灯，用去畸变后横向范围的中点判断所在侧。
    const float midpoint = 0.5f * armor.single_bar_left_ray_x + 0.5f * armor.single_bar_right_ray_x;
    const float offset = midpoint - guide.x_m / guide.z_m;
    if (std::abs(offset) <= guide_tolerance_x) return 0;
    return offset > 0.0f ? -1 : 1;
}

float FlightStateMachine::clamp(float value, float limit) const {
    if (!std::isfinite(value)) return 0.0f;
    return std::max(-limit, std::min(limit, value));
}

std::optional<cv::Point2f> FlightStateMachine::visualHoldRay(const VisionTarget& guide,
                                                          const ArmorTarget& armor,
                                                          const FcCommand& command) const {
    const bool facing = config_.target_heading_rad ? headingReady() : diagnostics_.front_alignment_complete;
    if (!facing || !config_.inApproachRange(guide) || diagnostics_.shape_probe_active) return std::nullopt;
    // 转向补偿与视觉横移可能相消，单独检查偏航对应的切向速度。
    if (std::max({std::abs(command.vx), std::abs(command.vy), std::abs(command.vz),
                  std::abs(command.vyaw) * guide.z_m}) > kHoldIdleSpeedMps) return std::nullopt;
    if (armor.valid) {
        if (armor.partial || !diagnostics_.armor.centered) return std::nullopt;
        return armor.center_ray;
    }
    if (std::abs(guide.x_m - config_.guide_ray_x * guide.z_m) > config_.guide_tolerance_x * guide.z_m ||
        std::abs(guide.y_m - config_.guide_ray_y * guide.z_m) > config_.guide_tolerance_y * guide.z_m)
        return std::nullopt;
    return cv::Point2f(config_.guide_ray_x, config_.guide_ray_y);
}

void FlightStateMachine::applyHorizontalHold(const FcState& fc, FcCommand& command,
                                             std::optional<cv::Point2f> ray) {
    if (!fc.local_position_valid || !fc.heading_valid || !std::isfinite(fc.heading_rad) ||
        !std::isfinite(fc.local_x_m) || !std::isfinite(fc.local_y_m) ||
        !std::isfinite(fc.local_vx_mps) || !std::isfinite(fc.local_vy_mps)) {
        horizontal_hold_.reset();
        return;
    }
    const cv::Point2f position(fc.local_x_m, fc.local_y_m);
    // 定位估计器可能在有效标志不变时重置坐标。只检查相邻位移，允许缓慢漂移累积。
    if (!horizontal_hold_ || cv::norm(position - horizontal_hold_->previous_m) > kHoldMaxPositionStepM) {
        horizontal_hold_ = HorizontalHold{position, position};
        return;
    }
    horizontal_hold_->previous_m = position;

    // 旋转搜索期间参考点固定在本地坐标系，每帧按当前航向转换到机体系。
    cv::Point2f correction = (horizontal_hold_->origin_m - position) * kHoldPositionGain;
    // 视觉控制已有速度反馈，悬停时只补充位置误差。
    if (!ray) correction -= cv::Point2f(fc.local_vx_mps, fc.local_vy_mps) * kHorizontalVelocityDamping;
    const float speed = std::hypot(correction.x, correction.y);
    correction *= static_cast<float>(componentScale(speed, kHoldSpeedLimitMps));
    const auto body = toBodyVelocity(correction.x, correction.y, fc.heading_rad);

    // 应用层前进和右移为负。起飞、搜索和降落独立保持水平位置。
    if (!ray) {
        command.vx = clamp(-body.forward, config_.max_forward_speed_mps);
        command.vy = clamp(-body.right, config_.max_lateral_speed_mps);
        return;
    }

    // 微小残余指令与定点同向时仅补足差值，反向时保留视觉指令。
    const auto supplement = [](float original, float requested) {
        if (original * requested < 0.0f || std::abs(requested) <= std::abs(original)) return 0.0f;
        return requested - original;
    };
    const float limit = std::min(config_.max_forward_speed_mps, config_.front_observe_forward_speed_mps);
    const float delta_vx = supplement(command.vx, clamp(-body.forward, limit));
    // 只为新增的前后速度补偿水平和垂直视线，原有转向补偿保持不变。
    const float lateral = clamp(-body.right + delta_vx * ray->x, config_.max_lateral_speed_mps);
    const float delta_vy = supplement(command.vy, lateral);
    const float scale = componentScale(std::hypot(delta_vx, delta_vy), kHoldSpeedLimitMps);
    command.vx += scale * delta_vx;
    command.vy += scale * delta_vy;
    command.vz = withFeedforward(command.vz, -scale * delta_vx * ray->y, config_.max_vertical_speed_mps);
}

float FlightStateMachine::approachSpeed(const VisionTarget& guide, const ArmorTarget& armor,
                                        float forward, float right, float down, bool visual_ready) const {
    if (config_.inApproachRange(guide)) return 0.0f;
    const float limit = std::min(config_.front_observe_forward_speed_mps, config_.max_forward_speed_mps);
    const float distance_error = guide.z_m - config_.target_distance_m;
    const float response = config_.armor.response_seconds;
    float remaining = std::abs(distance_error);
    if (config_.target_heading_rad && response > 0.0f) {
        // 先扣除实测余速行程。边界外半个容差内按距离的平方根减速，避免停在边界外。
        const float band = config_.distance_tolerance_m;
        const float outside = remaining - band;
        const float taper = outside >= 0.5f * band ? 1.0f : std::sqrt(std::max(0.0f, 2.0f * outside / band));
        const float closing = distance_error > 0.0f ? forward : -forward;
        remaining = std::max(0.0f, remaining - std::max(0.0f, closing) * response) * taper;
    }
    const float radial = std::min(StateMachineConfig::kTrackPositionGain * remaining, limit);
    if (distance_error < 0.0f) return radial;

    const auto& aim = diagnostics_.armor;
    const float tolerance = config_.armor.center_tolerance_px;
    const float observed = std::max(std::abs(armor.error_x_px), std::abs(armor.error_y_px));
    const float predicted = std::max(std::abs(aim.predicted_x_px), std::abs(aim.predicted_y_px));
    // 两倍容差以内保持接近速度，四倍容差以外优先居中。
    const auto scale = [](float error, float band) {
        return band > 0.0f ? std::clamp(2.0f - error / (2.0f * band), 0.0f, 1.0f)
                           : (error == 0.0f ? 1.0f : 0.0f);
    };
    if (!config_.target_heading_rad) {
        if (!visual_ready || !aim.motion_settled || predicted > 2.0f * tolerance) return 0.0f;
        return -radial * scale(observed, tolerance);
    }

    // 固定航向模式同步调整距离和中心。剔除沿视线接近的分量，按预计侧滑和升降位移限速。
    const float horizontal = std::abs(right - forward * armor.center_ray.x) * response;
    const float vertical = std::abs(down - forward * armor.center_ray.y) * response;
    const float correction = std::min({scale(std::max(observed, predicted), tolerance),
                                       scale(horizontal, guide.z_m * config_.guide_tolerance_x),
                                       scale(vertical, guide.z_m * config_.guide_tolerance_y)});
    const float speed = response > 0.0f ? std::min(0.5f * remaining / response, limit) : radial;
    return -speed * correction * (1.0f - turnWeight());
}

std::optional<float> FlightStateMachine::selectedHeadingRad() const {
    if (!config_.target_heading_rad || !heading_selection_.locked) return std::nullopt;
    constexpr float turn = static_cast<float>(2.0 * CV_PI);
    const float angle = std::fmod(*config_.target_heading_rad + heading_selection_.offset_rad, turn);
    return angle < 0.0f ? angle + turn : angle;
}

void FlightStateMachine::selectHeading(const FcState& pose, const VisionTarget& guide,
                                       const ArmorTarget& armor, std::chrono::steady_clock::time_point now) {
    auto& selection = heading_selection_;
    if (selection.locked || now == selection.last_frame) return;
    constexpr float turn = static_cast<float>(2.0 * CV_PI);
    const auto gap = std::chrono::duration<float>(config_.armor.max_sample_gap_seconds);
    const bool fresh = pose.heading_received_at == std::chrono::steady_clock::time_point{} ||
        (now >= pose.heading_received_at && now - pose.heading_received_at <= gap);
    const float offset = std::remainder(pose.heading_rad - *config_.target_heading_rad, turn);
    const bool in_window = pose.heading_valid && fresh && std::abs(offset) <= kHeadingSearchRad + 1e-6f &&
                           config_.inApproachRange(guide);
    if (!in_window || now < selection.last_frame || now - selection.last_frame > gap) {
        selection.count = 0;
        selection.single_count = 0;
        selection.offset_rad = 0.0f;
    }
    selection.last_frame = now;
    if (!in_window) return;

    if (!armor.valid || armor.partial) {
        selection.count = 0;
        const int side = config_.singleBarDirection(guide, armor);
        if (side * selection.single_count <= 0) selection.single_count = 0;
        if (std::abs(selection.single_count) < static_cast<int>(kSingleBarConfirmations))
            selection.single_count += side;
        // 单灯条只引导小范围转向，预留一度制动余量。完整框口负责确定最终航向。
        if (std::abs(selection.single_count) == static_cast<int>(kSingleBarConfirmations))
            selection.offset_rad = side * (kHeadingSearchRad - kHeadingToleranceRad);
        return;
    }
    selection.single_count = 0;

    // 用引导灯排除明显斜视，角度由取图时的机头航向与框面法向量共同确定。
    auto normal = armor.front_normal;
    if (frame_tilt_) normal = tiltRotation(*frame_tilt_) * normal;
    if (!armor.front_geometry_valid || !(normal[0] > 0.0) ||
        guide.horizontalAxisRatio() < config_.preferred_ellipse_axis_ratio) {
        selection.count = 0;
        selection.offset_rad = 0.0f;
        return;
    }
    const float candidate = std::remainder(offset + static_cast<float>(std::atan2(normal[1], normal[0])), turn);
    if (!std::isfinite(candidate) || std::abs(candidate) > 2.0f * kHeadingSearchRad) {
        selection.count = 0;
        selection.offset_rad = 0.0f;
        return;
    }
    const auto index = selection.count % selection.offsets.size();
    selection.offsets[index] = candidate;
    selection.headings[index] = offset;
    if (++selection.count < selection.offsets.size()) return;

    // 完整观测已足够时解除单灯条提示，限制转动期间图像与姿态的时间差带来的角度误差。
    selection.offset_rad = 0.0f;
    const auto span = std::minmax_element(selection.headings.begin(), selection.headings.end());
    if (*span.second - *span.first > kHeadingToleranceRad) return;
    auto angles = selection.offsets;
    std::sort(angles.begin(), angles.end());
    if (angles.back() - angles.front() > 2.0f * kHeadingToleranceRad) return;
    const float median = angles[1];
    selection.offset_rad = std::abs(median) <= kHeadingToleranceRad ? 0.0f : clamp(median, kHeadingSearchRad);
    selection.locked = true;
}

bool FlightStateMachine::headingReady() const {
    return heading_error_rad_ && std::abs(*heading_error_rad_) <= kHeadingToleranceRad;
}

float FlightStateMachine::turnWeight() const {
    // 中等角度仍需快速回正，接近容差时让增强量和变化率共同归零。
    const float t = smoothStep((std::abs(heading_error_rad_.value_or(0.0f)) - kHeadingToleranceRad) /
                               (kFullTurnRad - kHeadingToleranceRad));
    return t * (2.0f - t);
}

float FlightStateMachine::headingRate() const {
    const float error = heading_error_rad_.value_or(0.0f);
    // 一度以内及前飞期间沿用原偏航反馈，增强部分在容差边界连续降为零。
    const float outside = state_ == FlightState::FlyForward ? 0.0f : error - clamp(error, kHeadingToleranceRad);
    return clamp(kHeadingGain * error + (kTurnGain - kHeadingGain) * outside, config_.max_track_yaw_radps);
}

float FlightStateMachine::applyHeadingTurn(FcCommand& command, const VisionTarget& guide, float ray_x,
                                            float bearing_error, float right_speed,
                                            std::optional<GateFeedback> gate) const {
    // 仅有框口时按距离上界估算转向所需的横移，前后速度保持为零。
    const float depth = guide.valid ? guide.z_m : config_.target_distance_m + config_.distance_tolerance_m;
    const float weight = turnWeight();
    const float requested = headingRate();
    const float lateral_limit = config_.max_lateral_speed_mps;
    const float response = config_.armor.response_seconds;
    const float edge_scale = outwardMotionScale(bearing_error);
    float yaw = clamp(requested, lateral_limit / depth);
    if (bearing_error * yaw > 0.0f) yaw *= edge_scale;
    // 航向确认仍使用一度容差，转向和精细居中之间连续改变修正力度。
    float turn_feedback = command.vx * ray_x - kTurnGain * depth * bearing_error;
    // 引导灯采用已滤波的观测速度，框口采用机体实测速度，各自只制动一次。
    if (!gate) turn_feedback -= kTrackLateralDampingGain * filtered_lateral_rate_mps_;
    float feedback = smooth(command.vy, turn_feedback, weight);
    if (gate && response > 0.0f && gate->slip != 0.0f) {
        float slip = gate->slip;
        // 扣除已实现的同向转向分量，静止或逆向移动时不产生额外驱动。
        const float tangent = measured_yaw_radps_.value_or(yaw) * depth * (1.0f + ray_x * ray_x);
        slip -= std::clamp(tangent, std::min(0.0f, slip), std::max(0.0f, slip));
        // 预计侧滑超过剩余偏差的一半时逐步加强制动，经过中心时保持阻尼连续。
        const float speed_to_center = depth * std::abs(bearing_error) / response;
        const float braking = slip != 0.0f ? smoothStep(2.0f - speed_to_center / std::abs(slip)) : 0.0f;
        const float damping = lateralDamping(smooth(kPassageLateralGain, gate->gain, braking),
                                             response, depth);
        // 余速在响应时间内足以越过中心时，额外抑制超出剩余距离的速度。
        const float excess = std::max(0.0f, std::abs(slip) - speed_to_center);
        feedback += damping * slip +
                    std::max(0.0f, kHorizontalVelocityDamping - damping) * std::copysign(excess, slip);
    }
    feedback = clamp(feedback, lateral_limit);
    const float reserve = requested * feedback < 0.0f ? (1.0f - weight) * std::abs(feedback) : 0.0f;
    yaw = clamp(yaw, (lateral_limit - reserve) / depth);
    const float forward_limit = std::min(config_.max_forward_speed_mps, config_.front_observe_forward_speed_mps);
    // 横移速度的方向滞后于机头转动，形成向外的径向漂移。只在转向且距离偏远时补偿。
    float drift = 0.0f;
    if (weight > 0.0f && guide.valid && depth > config_.target_distance_m && response > 0.0f) {
        drift = weight * std::clamp(yaw * clamp(right_speed, lateral_limit) * response, 0.0f,
                                    (depth - config_.target_distance_m) / response);
    }
    const float desired_vx = command.vx + yaw * depth * ray_x;
    const float vx = guide.valid ? clamp(desired_vx - drift, forward_limit) : 0.0f;
    // 转向本身能让目标回到中心时，减小朝画面边缘的反向横移。
    float vy = feedback - yaw * depth + (vx - desired_vx) * ray_x;
    if (vy * bearing_error > 0.0f) vy *= edge_scale;
    const float scale = componentScale(vy, lateral_limit);
    command.vx = scale * vx;
    command.vy = scale * vy;
    command.vyaw = scale * yaw;
    return command.vx - command.vyaw * depth * ray_x;
}

void FlightStateMachine::captureMotionReference(const FcState& fc) {
    motion_heading_rad_ = fc.heading_rad;
    motion_origin_x_m_ = fc.local_x_m;
    motion_origin_y_m_ = fc.local_y_m;
    motion_origin_z_m_ = fc.local_z_m;
}

FcCommand FlightStateMachine::alignArmor(const FcState& fc, const VisionTarget& guide,
                                        const ArmorTarget& armor, bool front, FcCommand command) {
    const BodyVelocity measured = bodyVelocity(fc);
    const bool velocity_valid = validVelocity(fc, measured);
    const float depth = guide.valid ? std::min(guide.z_m, config_.target_distance_m)
                                    : config_.target_distance_m;
    const float response = config_.armor.response_seconds;
    if (diagnostics_.armor.complete) {
        // 导航异常由切换当帧的 updateMotionPosition 统一处理。
        if (!velocity_valid) return command;
        // 射线容差等于像素容差除以焦距。扣除沿视线的运动后，在参考深度处按米预测偏差。
        const auto withinRange = [&](float error_px, float ray, float velocity, float ray_tolerance) {
            const float travel = (velocity - measured.forward * ray) * response;
            const float tolerance = config_.armor.center_tolerance_px;
            if (tolerance == 0.0f) return travel == 0.0f;
            const float limit = depth * ray_tolerance;
            const float error_m = (error_px / tolerance) * limit;
            return std::abs(travel) <= limit && std::abs(error_m - travel) <= limit;
        };
        if (withinRange(armor.error_x_px, armor.center_ray.x, measured.right, config_.guide_tolerance_x) &&
            withinRange(armor.error_y_px, armor.center_ray.y, fc.local_vz_mps, config_.guide_tolerance_y))
            return command;
        diagnostics_.armor.complete = false;
    }
    const bool measured_gate = velocity_valid && guide.valid && !armor.partial;
    if (measured_gate) {
        // 视觉回正模式下，距离过远时仍按半个容差限制低速接近。
        const bool ready = front &&
            std::abs(measured.right) * response <= 0.5f * depth * config_.guide_tolerance_x &&
            std::abs(fc.local_vz_mps) * response <= 0.5f * depth * config_.guide_tolerance_y;
        command.vx = approachSpeed(guide, armor, measured.forward, measured.right,
                                   fc.local_vz_mps, ready);
    }
    // 首次到达指定距离前，航向误差尚未启用，框口居中只使用平移。
    if (heading_error_rad_ || (config_.target_heading_rad && measured_gate))
        return steerGate(command, guide, armor.center_ray, armor.bearing_error_rad,
                         velocity_valid ? measured.forward : 0.0f, velocity_valid ? measured.right : 0.0f,
                         !armor.partial);
    if (velocity_valid) command.vy = -gateRightSpeed(config_, armor, measured, -command.vx);
    if (config_.target_heading_rad) command.vyaw = 0.0f;
    command.vz = withFeedforward(command.vz, -command.vx * armor.center_ray.y,
                                 config_.max_vertical_speed_mps);
    return command;
}

FcCommand FlightStateMachine::steerGate(FcCommand command, const VisionTarget& guide, cv::Point2f ray,
                                        float bearing, float forward, float right, bool full_gate) const {
    if (full_gate)
        command.vz = clamp(smooth(1.0f, kTurnVerticalScale, turnWeight()) * command.vz,
                           config_.max_vertical_speed_mps);
    float gain = kPassageLateralGain;
    if (full_gate && guide.valid && config_.guide_tolerance_x > 0.0f && config_.armor.center_tolerance_px > 0.0f) {
        // 仅在当前和预测中心仍偏向同一侧时加强横移，接近中心时提前恢复精细制动。
        const float remaining = std::min(std::abs(bearing) / config_.guide_tolerance_x,
            std::copysign(1.0f, bearing) * diagnostics_.armor.predicted_x_px / config_.armor.center_tolerance_px);
        const float depth = std::min(guide.z_m, config_.target_distance_m + config_.distance_tolerance_m);
        gain = smooth(gain, std::max(gain, kTurnGain * depth), smoothStep((remaining - 1.0f) * 0.5f));
    }
    command.vy = command.vx * ray.x - gain * bearing;
    const float damping_gain = full_gate && guide.valid
        ? smooth(gain, kTurnGain * guide.z_m, turnWeight()) : kPassageLateralGain;
    const float depth_rate = applyHeadingTurn(command, guide, ray.x, bearing,
                                               full_gate ? right : 0.0f,
                                               GateFeedback{right - forward * ray.x, damping_gain});
    command.vz = withFeedforward(command.vz, -depth_rate * ray.y, config_.max_vertical_speed_mps);
    return command;
}

FcCommand FlightStateMachine::bridgeArmorLoss(const FcState& fc, const VisionTarget& guide,
                                              std::chrono::steady_clock::time_point now, FcCommand tracking) {
    const auto& ref = *gate_reference_;
    const float age = std::chrono::duration<float>(now - ref.observed_at).count();
    const float window = std::min(config_.armor.max_sample_gap_seconds, config_.target_loss_hold_seconds);
    const float change = std::abs(guide.z_m - ref.depth_m);
    if (age < 0.0f || age >= window || change >= config_.distance_tolerance_m ||
        !config_.inApproachRange(guide)) {
        gate_reference_.reset();
        return tracking;
    }
    // 仅以当前引导灯更新视线，不向框口滤波、稳定确认或测距逻辑写入估计值。
    const auto ray = (cv::Point2f(guide.x_m, guide.y_m) + ref.offset_m) / guide.z_m;
    const float bearing = std::atan(ray.x) - ref.target_angles.x;
    const float elevation = std::atan(ray.y) - ref.target_angles.y;
    FcCommand estimate;
    if (std::abs(elevation) > 0.5f * config_.guide_tolerance_y)
        estimate.vz = clamp(ArmorAiming::kVerticalGain * elevation, config_.max_vertical_speed_mps);
    const auto measured = bodyVelocity(fc);
    const bool valid = validVelocity(fc, measured);
    estimate = steerGate(estimate, guide, ray, bearing, valid ? measured.forward : 0.0f,
                         valid ? measured.right : 0.0f, false);
    // 时间或测距变化接近上限时，逐步恢复引导灯反馈。
    const float weight = 1.0f - smoothStep(std::max(age / window, change / config_.distance_tolerance_m));
    tracking.vx = smooth(tracking.vx, estimate.vx, weight);
    tracking.vy = smooth(tracking.vy, estimate.vy, weight);
    tracking.vz = smooth(tracking.vz, estimate.vz, weight);
    tracking.vyaw = smooth(tracking.vyaw, estimate.vyaw, weight);
    return tracking;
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

bool FlightStateMachine::compensateTilt(ArmorTarget& target) const {
    if (!entry_tilt_ || !frame_tilt_) return false;
    // 相机射线按机体前、右、下排列。只消除相对入口姿态的横滚和俯仰，保留航向变化。
    const auto ray = target.center_ray;
    const cv::Vec3d corrected = tiltRotation(*entry_tilt_).t() *
        (tiltRotation(*frame_tilt_) * cv::Vec3d(1.0, ray.x, ray.y));
    if (!(corrected[0] > 1e-6)) return false;
    const cv::Point2f stabilized(static_cast<float>(corrected[1] / corrected[0]),
                                 static_cast<float>(corrected[2] / corrected[0]));
    // 从原始角误差恢复配置目标，按去畸变后的焦距统一计算控制滤波所用的像素偏差。
    const float goal_x = std::atan(ray.x) - target.bearing_error_rad;
    const float goal_y = std::atan(ray.y) - target.elevation_error_rad;
    const float dx = (stabilized.x - std::tan(goal_x)) * config_.focal_px.x;
    const float dy = (stabilized.y - std::tan(goal_y)) * config_.focal_px.y;
    if (!std::isfinite(dx) || !std::isfinite(dy)) return false;
    target.center_ray = stabilized;
    target.error_x_px = dx;
    target.error_y_px = dy;
    target.bearing_error_rad = std::atan(stabilized.x) - goal_x;
    target.elevation_error_rad = std::atan(stabilized.y) - goal_y;
    return true;
}

FcCommand FlightStateMachine::flyWithVision(const FcState& fc, const ArmorTarget& armor,
                                           const FcCommand& correction) const {
    // 前飞设定值立即生效，横移和升降仅补偿已经产生的前向运动。
    const auto measured = bodyVelocity(fc);
    const float speed = std::clamp(measured.forward, 0.0f, config_.advance_speed_mps);
    FcCommand command;
    command.vx = -config_.advance_speed_mps;
    // 横向偏差除以剩余飞行时间约为角误差乘以前速，增益上限沿用居中阶段的尺度。
    const float max_gain = std::max(kPassageLateralGain, kTurnGain * config_.target_distance_m);
    const float gain = std::min(kPassageLateralGain + speed, max_gain);
    command.vy = -gateRightSpeed(config_, armor, measured, speed, gain);
    command.vz = withFeedforward(correction.vz, speed * armor.center_ray.y, config_.max_vertical_speed_mps);
    command.vyaw = config_.target_heading_rad ? headingRate() : correction.vyaw;
    return command;
}

FcCommand FlightStateMachine::moveAlongHeading(const FcState& fc, cv::Point2f heading, float speed) const {
    FcCommand command;
    // 按最近的航向和位置参考维持直线路径。
    const float cross_error = -(fc.local_x_m - motion_origin_x_m_) * heading.y +
                               (fc.local_y_m - motion_origin_y_m_) * heading.x;
    const float right_speed = -StateMachineConfig::kTrackPositionGain * cross_error;
    const bool fixed_forward = state_ == FlightState::FlyForward && heading_error_rad_.has_value();
    const float heading_error = fixed_forward ? -*heading_error_rad_ :
        std::remainder(motion_heading_rad_ - fc.heading_rad, static_cast<float>(2.0 * CV_PI));
    const float c = std::cos(heading_error), s = std::sin(heading_error);
    if (state_ == FlightState::FlyForward && c > 0.0f) {
        // 固定机体前进速度，令路径横向速度等于 body_right * c - speed * s。
        command.vx = -speed;
        command.vy = -clamp(right_speed + speed * s, config_.max_lateral_speed_mps * c) / c;
    } else {
        // 后退或机头已偏离参考航向至少 90 度时，沿参考路径投影并共同限幅。
        const float body_forward = speed * c - right_speed * s;
        const float body_right = speed * s + right_speed * c;
        const float scale = std::min(componentScale(body_forward, config_.advance_speed_mps),
                                     componentScale(body_right, config_.max_lateral_speed_mps));
        command.vx = -body_forward * scale;
        command.vy = -body_right * scale;
    }
    command.vz = clamp(kTrackVerticalGain * (motion_origin_z_m_ - fc.local_z_m),
                       config_.max_vertical_speed_mps);
    command.vyaw = fixed_forward ? headingRate() : clamp(-0.8f * heading_error, config_.max_track_yaw_radps);
    return command;
}

struct FlightStateMachine::GuideFrame {
    const VisionTarget& target;
    const ArmorTarget& armor;
    std::chrono::steady_clock::time_point now;
    float dt;
    float lateral_error;
    bool observed;
    bool close_control;
    bool correct_oblique;

    float motionScale(const StateMachineConfig& config, const FcCommand& command,
                      float vertical_feedback) const {
        // 斜视修正时由 Armor 接管高度，引导灯的高度误差不占用平移余量。
        const float feedback = correct_oblique && armor.valid ? 0.0f : vertical_feedback;
        const float feedforward = -config.guide_ray_y * (command.vx - command.vyaw * target.x_m);
        if (feedforward > 0.0f)
            return std::clamp((config.max_vertical_speed_mps - feedback) / feedforward, 0.0f, 1.0f);
        if (feedforward < 0.0f)
            return std::clamp((-config.max_vertical_speed_mps - feedback) / feedforward, 0.0f, 1.0f);
        return 1.0f;
    }
};

struct FlightStateMachine::GuideAlignment {
    bool active;
    bool satisfactory;
    float speed_scale;
};

void FlightStateMachine::filterGuideMotion(const GuideFrame& frame) {
    const float previous_error = filtered_lateral_error_m_;
    if (frame.observed) {
        filtered_lateral_error_m_ = last_target_.valid
            ? smooth(previous_error, frame.lateral_error, kLateralEmaWeight) : frame.lateral_error;
    }
    if (frame.dt > 0.0f && last_target_.valid) {
        const float lateral_rate = (filtered_lateral_error_m_ - previous_error) / frame.dt;
        const float distance_rate = (frame.target.z_m - last_target_.z_m) / frame.dt;
        filtered_lateral_rate_mps_ = smooth(filtered_lateral_rate_mps_, lateral_rate, kLateralEmaWeight);
        filtered_distance_rate_mps_ = smooth(filtered_distance_rate_mps_, distance_rate, kDistanceRateEmaWeight);
    } else {
        filtered_lateral_rate_mps_ = 0.0f;
        filtered_distance_rate_mps_ = 0.0f;
    }

    if (frame.observed) {
        last_target_ = frame.target;
        last_target_seen_ = frame.now;
    }
}

FlightStateMachine::GuideAlignment FlightStateMachine::evaluateGuideAlignment(const GuideFrame& frame) {
    const float shape_ratio = frame.target.ellipse_axis_ratio;
    if (frame.observed) {
        const auto trend_window = std::chrono::duration<double>(config_.shape_probe_interval_seconds);
        ellipse_ratio_samples_.emplace_back(frame.now, shape_ratio);
        while (!ellipse_ratio_samples_.empty() &&
               frame.now - ellipse_ratio_samples_.front().first > trend_window * 2) {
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
        (config_.front_observe_distance_m - frame.target.z_m) / alignment_span, 0.0f, 1.0f) : 1.0f;
    const float required_shape_ratio = frame.close_control ? config_.preferred_ellipse_axis_ratio :
        config_.front_observe_far_ellipse_ratio +
        alignment_progress * (config_.preferred_ellipse_axis_ratio -
                              config_.front_observe_far_ellipse_ratio);
    // 选定航向后按角差确认回正，轴比平均值仅用于未配置航向的视觉绕行。
    const bool fixed = config_.target_heading_rad.has_value();
    const bool satisfactory = fixed ? headingReady() :
        shape_ratio >= required_shape_ratio && average_shape_ratio >= required_shape_ratio;
    if (frame.observed && !satisfactory) {
        front_alignment_complete_ = false;
        front_stable_started_ = {};
        if (!fixed) hold_integral_forward_ = 0.0f;
    }

    const bool front_alignment_active = !front_alignment_complete_ && (!fixed || heading_error_rad_);
    diagnostics_.average_shape_ratio = average_shape_ratio;
    diagnostics_.required_shape_ratio = required_shape_ratio;
    diagnostics_.front_alignment_active = front_alignment_active;
    const float shape_scale = !fixed && required_shape_ratio > 0.0f ? std::clamp(
        average_shape_ratio / required_shape_ratio, 0.25f, 1.0f) : 1.0f;
    return {front_alignment_active, satisfactory, shape_scale};
}

void FlightStateMachine::updateFrontStability(const GuideFrame& frame, const GuideAlignment& alignment) {
    if (alignment.active && frame.observed && alignment.satisfactory) {
        if (front_stable_started_ == std::chrono::steady_clock::time_point{})
            front_stable_started_ = frame.now;
        if (frame.now - front_stable_started_ >= std::chrono::duration<double>(config_.front_stable_seconds)) {
            front_alignment_complete_ = true;
            front_stable_started_ = {};
        }
    } else if (alignment.active) {
        front_stable_started_ = {};
    }
    diagnostics_.front_alignment_complete = front_alignment_complete_;
    if (front_stable_started_ != std::chrono::steady_clock::time_point{}) {
        diagnostics_.front_stable_elapsed_seconds =
            std::chrono::duration<float>(frame.now - front_stable_started_).count();
    }
}

FcCommand FlightStateMachine::guideFeedback(const GuideFrame& frame, const GuideAlignment& alignment) {
    const VisionTarget& active_target = frame.target;
    const float distance_error = active_target.z_m - config_.target_distance_m;
    const float vertical_error = active_target.y_m - config_.guide_ray_y * active_target.z_m;
    const float lateral_tolerance = config_.guide_tolerance_x * active_target.z_m;
    const float vertical_tolerance = config_.guide_tolerance_y * active_target.z_m;
    FcCommand command{};
    command.vx = clamp(-StateMachineConfig::kTrackPositionGain * distance_error * alignment.speed_scale -
                           kTrackForwardDampingGain * filtered_distance_rate_mps_,
                       config_.max_forward_speed_mps);
    if (!config_.target_heading_rad)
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
    const bool hold_region = frame.observed &&
        std::abs(distance_error) <= kTrackHoldDistanceWindowM &&
        std::abs(frame.lateral_error) <= 2.0f * lateral_tolerance &&
        std::abs(vertical_error) <= 2.0f * vertical_tolerance;
    if (hold_region && frame.dt > 0.0f) {
        if (!frame.close_control)
            hold_integral_forward_ = clamp(hold_integral_forward_ + distance_error * frame.dt,
                                           kTrackHoldIntegralLimit);
        hold_integral_lateral_ = clamp(hold_integral_lateral_ + filtered_lateral_error_m_ * frame.dt,
                                       kTrackHoldIntegralLimit);
    } else if (frame.observed && !hold_region) {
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
    updateFrontStability(frame, alignment);
    command.vy = lateral_position_speed + lateral_damping_speed + lateral_integral_speed;
    if (alignment.active || frame.close_control)
        command.vx = clamp(command.vx, config_.front_observe_forward_speed_mps);
    if (config_.inApproachRange(active_target)) command.vx = 0.0f;
    if (frame.close_control) {
        // 单灯条尚未确认时暂停接近；回正期间只用当前测距修正径向距离。
        if (!frame.observed || (!close_tracking_ && distance_error > 0.0f)) command.vx = 0.0f;
        if (distance_error > 0.0f) command.vx = std::min(0.0f, command.vx);
        hold_integral_forward_ = 0.0f;
    }
    // 转向时引导灯偏低容易被画面底部裁切，优先将它移回配置的高度。
    const float vertical_gain = vertical_error > 0.0f
        ? smooth(kTrackVerticalGain, kTurnGain, turnWeight()) : kTrackVerticalGain;
    command.vz = std::abs(vertical_error) > vertical_tolerance
        ? clamp(vertical_gain * vertical_error, config_.max_vertical_speed_mps) : 0.0f;
    return command;
}

float FlightStateMachine::applyShapeProbe(const GuideFrame& frame, float vertical_feedback, FcCommand& command) {
    const auto& target = frame.target;
    const auto& armor = frame.armor;
    const double x = target.x_m;
    const double z = target.z_m;
    const float centering_yaw = clamp(command.vyaw +
        static_cast<float>(z * command.vy / (x * x + z * z)), config_.max_track_yaw_radps);
    int probe_direction = shape_probe_.direction();
    const int single_direction = config_.singleBarDirection(target, armor);
    const int suggested_direction = frame.correct_oblique && armor.valid ? armor.orbit_hint : single_direction;
    const float depth_speed = frame.close_control
        ? command.vx - centering_yaw * target.x_m : command.vx;
    ShapeProbeMotion motion = makeShapeProbeMotion(
        config_, target, probe_direction, depth_speed, centering_yaw);
    float scale = frame.motionScale(config_, motion.command, vertical_feedback);
    const int next_direction = shape_probe_.update(
        target.ellipse_axis_ratio, frame.now, motion.angular_speed_radps * scale > 0.0f,
        suggested_direction, !armor.valid);
    // 方向冲突尚未确认时，过渡的双灯条帧也保持水平暂停。
    const int pending = shape_probe_.singleBarHint(frame.now);
    if (motion.angular_speed_radps > 0.0f && pending != 0 && pending != next_direction &&
        !shape_probe_.hasSingleBarDirection(frame.now)) {
        command.vx = command.vy = 0.0f;
        command.vyaw = centering_yaw;
        return frame.motionScale(config_, command, vertical_feedback);
    }
    if (next_direction != probe_direction) {
        probe_direction = next_direction;
        motion = makeShapeProbeMotion(config_, target, probe_direction, depth_speed, centering_yaw);
        scale = frame.motionScale(config_, motion.command, vertical_feedback);
    }
    command = motion.command;
    diagnostics_.shape_probe_active = motion.angular_speed_radps > 0.0f;
    diagnostics_.shape_probe_direction = probe_direction;
    diagnostics_.shape_probe_radius_m = motion.radius_m;
    diagnostics_.shape_probe_angular_speed_radps = motion.angular_speed_radps;
    diagnostics_.shape_probe_speed_mps = motion.radius_m * motion.angular_speed_radps;
    diagnostics_.shape_probe_yaw_radps = -probe_direction * motion.angular_speed_radps;
    return scale;
}

FcCommand FlightStateMachine::trackGuide(const VisionTarget& target, const ArmorTarget& armor,
                                        std::chrono::steady_clock::time_point now, float dt,
                                        bool correct_oblique) {
    const VisionTarget& active_target = target.valid ? target : last_target_;
    // 重复时间戳仍更新位置，速度和积分共用有效的采样间隔。
    const float interval = target.valid && dt > 0.0f && dt <= 0.5f ? dt : 0.0f;
    const float lateral_error = active_target.x_m - config_.guide_ray_x * active_target.z_m;
    const GuideFrame frame{active_target, armor, now, interval, lateral_error, target.valid,
                           armor.single_bar_valid || close_tracking_, correct_oblique};
    filterGuideMotion(frame);
    const GuideAlignment alignment = evaluateGuideAlignment(frame);
    FcCommand command = guideFeedback(frame, alignment);
    const float vertical_feedback = command.vz;
    float motion_scale;
    if (config_.target_heading_rad) {
        const float ray_x = active_target.x_m / active_target.z_m;
        const float bearing = std::atan(ray_x) - std::atan(config_.guide_ray_x);
        // 接近会放大离轴目标的偏差。靠近边缘时先为居中预留横移，再分配接近速度。
        if (command.vx < 0.0f && bearing * ray_x > 0.0f && std::abs(bearing) > kTurnSlowBearing) {
            const float reserve = (1.0f - outwardMotionScale(bearing)) * std::abs(command.vy);
            const float available = std::max(0.0f, config_.max_lateral_speed_mps - reserve);
            command.vx = std::max(command.vx, -available / std::abs(ray_x));
        }
        command.vy += ray_x * command.vx;
        if (heading_error_rad_) applyHeadingTurn(command, active_target, ray_x, bearing);
        else command.vy = clamp(command.vy, config_.max_lateral_speed_mps);
        motion_scale = frame.motionScale(config_, command, vertical_feedback);
    } else if (frame.observed && (correct_oblique || armor.single_bar_valid ||
                           shape_probe_.hasSingleBarDirection(now) || !alignment.satisfactory)) {
        motion_scale = applyShapeProbe(frame, vertical_feedback, command);
    } else {
        shape_probe_.pause();
        // 相机主点与目标像素不同，接近时补偿目标水平射线对应的位置变化。
        command.vy = clamp(command.vy + config_.guide_ray_x * command.vx,
                           config_.max_lateral_speed_mps);
        if (frame.close_control) {
            // 横移产生的径向分量由前后速度抵消，两个方向共同缩放保持运动方向。
            command.vx -= active_target.x_m * command.vy / active_target.z_m;
            const float limit = std::min(config_.max_forward_speed_mps, config_.front_observe_forward_speed_mps);
            const float scale = componentScale(command.vx, limit);
            command.vx *= scale;
            command.vy *= scale;
        }
        motion_scale = frame.motionScale(config_, command, vertical_feedback);
    }
    // 垂直速度不足时共同降低平移和 yaw，保持下移射线与圆周运动关系。
    command.vx *= motion_scale;
    command.vy *= motion_scale;
    command.vyaw *= motion_scale;
    diagnostics_.shape_probe_active = diagnostics_.shape_probe_active && motion_scale > 0.0f;
    correcting_oblique_ = diagnostics_.shape_probe_active;
    diagnostics_.shape_probe_angular_speed_radps *= motion_scale;
    diagnostics_.shape_probe_speed_mps *= motion_scale;
    diagnostics_.shape_probe_yaw_radps *= motion_scale;
    const float depth_speed = command.vx - command.vyaw * active_target.x_m;
    command.vz = clamp(vertical_feedback - config_.guide_ray_y * depth_speed,
                       config_.max_vertical_speed_mps);
    diagnostics_.armor_switch_distance_reached = config_.inApproachRange(target);
    return command;
}
