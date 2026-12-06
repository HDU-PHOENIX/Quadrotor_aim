#include "state_machine.hpp"

#include <algorithm>
#include <cmath>

namespace {
constexpr float kImageWidth = 320.0f;  // 处理图像宽度（像素）
}  // namespace

FlightStateMachine::FlightStateMachine(StateMachineConfig config)
    : config_(config) {
    reset();
}

void FlightStateMachine::reset() {
    state_ = FlightState::Takeoff;
    state_started_ = std::chrono::steady_clock::now();
    target_hold_started_ = {};
    last_target_seen_ = {};
    front_stable_started_ = {};
    armor_prepare_started_ = {};
    armor_vision_wait_started_ = {};
    armor_near_started_ = {};
    armor_attack_lost_started_ = {};
    shape_degradation_started_ = {};
    ratio_window_evaluated_ = {};
    ellipse_ratio_samples_.clear();
    previous_ratio_window_average_ = 0.0f;
    filtered_lateral_error_m_ = 0.0f;
    filtered_lateral_rate_mps_ = 0.0f;
    filtered_distance_rate_mps_ = 0.0f;
    hold_integral_forward_ = 0.0f;
    hold_integral_lateral_ = 0.0f;
    shape_probe_direction_ = 1;
    ratio_decline_window_count_ = 0;
    lateral_control_side_ = 0;
    front_alignment_complete_ = false;
    lateral_filter_initialized_ = false;
    distance_filter_initialized_ = false;
    armor_target_y_m_ = 0.0f;
    armor_ascent_start_height_m_ = 0.0f;
    armor_ascent_start_height_valid_ = false;
    armor_near_confirmed_ = false;
    last_target_ = {};
}

const char* FlightStateMachine::stateName() const {
    switch (state_) {
        case FlightState::Takeoff: return "TAKEOFF";
        case FlightState::Search: return "SEARCH";
        case FlightState::Track: return "TRACK";
        case FlightState::ArmorPrepare: return "ARMOR_PREPARE";
        case FlightState::ArmorAscent: return "ARMOR_ASCENT";
        case FlightState::ArmorAttack: return "ARMOR_ATTACK";
        case FlightState::ArmorRetreat: return "ARMOR_RETREAT";
        case FlightState::Land: return "LAND";
        case FlightState::Finished: return "FINISHED";
        case FlightState::Failsafe: return "FAILSAFE";
    }
    return "UNKNOWN";
}

bool FlightStateMachine::terminal() const {
    return state_ == FlightState::Finished || state_ == FlightState::Failsafe;
}

void FlightStateMachine::changeState(FlightState next,
                                     std::chrono::steady_clock::time_point now) {
    if (state_ == next) return;
    state_ = next;
    state_started_ = now;
    target_hold_started_ = {};
    armor_prepare_started_ = {};
    armor_vision_wait_started_ = {};
    if (next == FlightState::ArmorAttack) {
        armor_near_started_ = {};
        armor_attack_lost_started_ = {};
        armor_near_confirmed_ = false;
        diagnostics_.armor_near_elapsed_seconds = 0.0f;
        diagnostics_.armor_attack_lost_elapsed_seconds = 0.0f;
    }
    if (next == FlightState::ArmorPrepare) {
        armor_target_y_m_ = 0.0f;
    }
    if (next == FlightState::ArmorAscent || next == FlightState::ArmorAttack) {
        armor_target_y_m_ = config_.armor_upward_offset_m;
    }
    if (next == FlightState::ArmorAscent) {
        armor_ascent_start_height_valid_ = false;
        armor_ascent_start_height_m_ = 0.0f;
    }
    if (next == FlightState::Search) {
        last_target_seen_ = {};
        last_target_ = {};
        front_stable_started_ = {};
        shape_degradation_started_ = {};
        ratio_window_evaluated_ = {};
        ellipse_ratio_samples_.clear();
        front_alignment_complete_ = false;
        ratio_decline_window_count_ = 0;
        filtered_lateral_error_m_ = 0.0f;
        filtered_lateral_rate_mps_ = 0.0f;
        filtered_distance_rate_mps_ = 0.0f;
        hold_integral_forward_ = 0.0f;
        hold_integral_lateral_ = 0.0f;
        lateral_control_side_ = 0;
        lateral_filter_initialized_ = false;
        distance_filter_initialized_ = false;
    }
}

float FlightStateMachine::clamp(float value, float limit) const {
    if (!std::isfinite(value)) return 0.0f;
    return std::max(-limit, std::min(limit, value));
}

bool FlightStateMachine::freshAndUsable(const FcState& fc) const {
    return fc.heartbeat_valid && fc.optical_flow_distance_valid;
}

FcCommand FlightStateMachine::zeroCommand() const {
    return FcCommand{};
}

FcCommand FlightStateMachine::update(const FcState& fc,
                                     const VisionTarget& target,
                                     std::chrono::steady_clock::time_point now,
                                     const AimArmorStatus& armor_status) {
    FcCommand command{};
    diagnostics_ = {};
    diagnostics_.front_alignment_complete = front_alignment_complete_;
    diagnostics_.shape_probe_direction = shape_probe_direction_;
    diagnostics_.armor_target_y_m = armor_target_y_m_;
    diagnostics_.armor_active = state_ == FlightState::ArmorPrepare ||
                                state_ == FlightState::ArmorAscent ||
                                state_ == FlightState::ArmorAttack;
    diagnostics_.armor_ascent_active = state_ == FlightState::ArmorAscent;
    diagnostics_.armor_retreat_active = state_ == FlightState::ArmorRetreat;
    if (state_ == FlightState::ArmorAscent) {
        diagnostics_.armor_ascent_elapsed_seconds =
            std::chrono::duration<float>(now - state_started_).count();
        if (armor_ascent_start_height_valid_) {
            diagnostics_.armor_ascent_progress_m =
                std::max(0.0f, fc.optical_flow_distance_m - armor_ascent_start_height_m_);
        }
    }
    if (state_ == FlightState::ArmorAttack) {
        diagnostics_.armor_attack_elapsed_seconds =
            std::chrono::duration<float>(now - state_started_).count();
    }

    // 心跳或光流失效时禁止继续输出运动指令。搜索和降落都依赖光流高度
    // 保护，因此不能在数据失效后“保持上一次速度”。
    if (!freshAndUsable(fc)) {
        changeState(FlightState::Failsafe, now);
        return command;
    }

    switch (state_) {
        case FlightState::Takeoff: {
            if (target.valid) {
                changeState(FlightState::Track, now);
                break;
            }
            const float height = fc.height_valid ? fc.height_m : fc.optical_flow_distance_m;
            // 地面上的有效相对高度可以为 0，不要求先达到最小离地高度才起飞。
            // 仍拒绝非有限值及无效负值，并在下方保留起飞目标高度判断。
            if (!std::isfinite(height) || height < 0.0f) {
                changeState(FlightState::Failsafe, now);
                break;
            }
            if (height + 0.05f < config_.takeoff_height_m) {
                // 应用层约定 vz > 0 为下降，所以起飞必须是负值。
                command.vz = -config_.takeoff_speed_mps;
            } else {
                changeState(FlightState::Search, now);
            }
            break;
        }

        case FlightState::Search: {
            if (target.valid) {
                last_target_ = target;
                last_target_seen_ = now;
                changeState(FlightState::Track, now);
                break;
            }
            if (now - state_started_ >=
                std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                    std::chrono::duration<float>(config_.search_timeout_seconds))) {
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
            const float height_error = config_.search_height_m - height;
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
            const auto previous_target_time = last_target_seen_;
            if (target.valid) {
                const float previous_filtered_error = filtered_lateral_error_m_;
                const float previous_distance = last_target_.z_m;
                if (!lateral_filter_initialized_) {
                    filtered_lateral_error_m_ = target.x_m;
                    filtered_lateral_rate_mps_ = 0.0f;
                    lateral_filter_initialized_ = true;
                } else {
                    constexpr float kLateralErrorEmaWeight = 0.25f;
                    filtered_lateral_error_m_ =
                        kLateralErrorEmaWeight * target.x_m +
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
                ratio_window_evaluated_ = {};
                previous_ratio_window_average_ = 0.0f;
                ratio_decline_window_count_ = 0;
                shape_degradation_started_ = {};
                front_stable_started_ = {};
                const auto hold_duration = std::chrono::duration_cast<
                    std::chrono::steady_clock::duration>(
                    std::chrono::duration<float>(config_.target_loss_hold_seconds));
                if (last_target_seen_ == std::chrono::steady_clock::time_point{} ||
                    now - last_target_seen_ > hold_duration) {
                    changeState(FlightState::Search, now);
                    break;
                }
            }
            const VisionTarget& active_target = target.valid ? target : last_target_;
            const float distance_error = active_target.z_m - config_.target_distance_m;

            // 跟踪时三个平移轴独立控制，避免高度未对齐时暂停前后/左右移动。
            // 应用层约定 vx<0 向前、vy<0 向右、vz>0 向下。
            const float shape_ratio = std::isfinite(active_target.ellipse_axis_ratio)
                                           ? std::max(0.0f, std::min(1.0f, active_target.ellipse_axis_ratio))
                                           : 0.0f;
            const auto trend_window = std::chrono::duration_cast<
                std::chrono::steady_clock::duration>(
                std::chrono::duration<float>(config_.shape_probe_interval_seconds));
            if (target.valid) {
                ellipse_ratio_samples_.emplace_back(now, shape_ratio);
                const auto oldest_sample = now - trend_window * 2;
                while (!ellipse_ratio_samples_.empty() &&
                       ellipse_ratio_samples_.front().first < oldest_sample) {
                    ellipse_ratio_samples_.pop_front();
                }
            }
            float average_shape_ratio = shape_ratio;
            float recent_window_average = shape_ratio;
            bool trend_windows_ready = false;
            if (!ellipse_ratio_samples_.empty()) {
                const auto recent_start = now - trend_window;
                float recent_sum = 0.0f;
                int recent_count = 0;
                int previous_count = 0;
                float all_sum = 0.0f;
                for (const auto& sample : ellipse_ratio_samples_) {
                    all_sum += sample.second;
                    if (sample.first >= recent_start) {
                        recent_sum += sample.second;
                        ++recent_count;
                    } else {
                        ++previous_count;
                    }
                }
                average_shape_ratio = all_sum /
                    static_cast<float>(ellipse_ratio_samples_.size());
                if (recent_count > 0) {
                    recent_window_average = recent_sum / static_cast<float>(recent_count);
                }
                trend_windows_ready = recent_count >= 2 && previous_count >= 2;
            }

            const bool far_front_observation = active_target.z_m >=
                config_.front_observe_distance_m;
            const float alignment_near_distance = config_.target_distance_m +
                                                  config_.target_distance_tolerance_m;
            const float alignment_span = config_.front_observe_distance_m -
                                         alignment_near_distance;
            const float alignment_progress = std::max(
                0.0f, std::min(1.0f, (config_.front_observe_distance_m - active_target.z_m) /
                                        alignment_span));
            const float required_shape_ratio = config_.front_observe_far_ellipse_ratio +
                alignment_progress * (config_.preferred_ellipse_axis_ratio -
                                      config_.front_observe_far_ellipse_ratio);
            const bool center_is_stable = std::abs(active_target.x_m) <=
                                              config_.lateral_tolerance_m &&
                                          std::abs(active_target.y_m) <=
                                              config_.vertical_tolerance_m;
            if (trend_windows_ready &&
                (ratio_window_evaluated_ == std::chrono::steady_clock::time_point{} ||
                 now - ratio_window_evaluated_ >= trend_window)) {
                if (ratio_window_evaluated_ != std::chrono::steady_clock::time_point{}) {
                    const float delta = recent_window_average - previous_ratio_window_average_;
                    if (delta < -config_.shape_probe_min_improvement) {
                        ++ratio_decline_window_count_;
                    } else {
                        ratio_decline_window_count_ = 0;
                    }
                    if (ratio_decline_window_count_ >= 2) {
                        shape_probe_direction_ = -shape_probe_direction_;
                        ratio_decline_window_count_ = 0;
                    }
                }
                previous_ratio_window_average_ = recent_window_average;
                ratio_window_evaluated_ = now;
            }

            const bool quality_is_degrading = target.valid &&
                ((average_shape_ratio < required_shape_ratio -
                                      config_.shape_probe_min_improvement) ||
                 !center_is_stable);
            if (front_alignment_complete_ && quality_is_degrading) {
                if (shape_degradation_started_ == std::chrono::steady_clock::time_point{}) {
                    shape_degradation_started_ = now;
                } else if (now - shape_degradation_started_ >= trend_window * 2) {
                    front_alignment_complete_ = false;
                    front_stable_started_ = {};
                    shape_degradation_started_ = {};
                    hold_integral_forward_ = 0.0f;
                }
            } else {
                shape_degradation_started_ = {};
            }

            const bool front_alignment_active = !front_alignment_complete_;
            diagnostics_.average_shape_ratio = average_shape_ratio;
            diagnostics_.required_shape_ratio = required_shape_ratio;
            diagnostics_.front_alignment_active = front_alignment_active;
            const float shape_scale = std::max(
                0.25f, std::min(1.0f, average_shape_ratio / required_shape_ratio));
            command.vx = clamp(-config_.position_gain * distance_error * shape_scale -
                                   config_.track_forward_damping_seconds * filtered_distance_rate_mps_,
                               config_.max_forward_speed_mps);
            const float bearing_rad = std::atan2(active_target.x_m, active_target.z_m);
            command.vyaw = clamp(-config_.track_yaw_gain * bearing_rad,
                                 config_.max_track_yaw_radps);

            if (lateral_control_side_ == 0) {
                if (filtered_lateral_error_m_ > config_.track_lateral_deadband_m) {
                    lateral_control_side_ = 1;
                } else if (filtered_lateral_error_m_ < -config_.track_lateral_deadband_m) {
                    lateral_control_side_ = -1;
                }
            } else if (lateral_control_side_ > 0 &&
                       filtered_lateral_error_m_ < -config_.track_lateral_reverse_threshold_m) {
                lateral_control_side_ = -1;
            } else if (lateral_control_side_ < 0 &&
                       filtered_lateral_error_m_ > config_.track_lateral_reverse_threshold_m) {
                lateral_control_side_ = 1;
            }

            float lateral_position_speed = 0.0f;
            if (lateral_control_side_ > 0 &&
                filtered_lateral_error_m_ > config_.track_lateral_deadband_m) {
                lateral_position_speed = -config_.position_gain *
                    (filtered_lateral_error_m_ - config_.track_lateral_deadband_m);
            } else if (lateral_control_side_ < 0 &&
                       filtered_lateral_error_m_ < -config_.track_lateral_deadband_m) {
                lateral_position_speed = -config_.position_gain *
                    (filtered_lateral_error_m_ + config_.track_lateral_deadband_m);
            }
            const float lateral_damping_speed = -config_.track_lateral_damping_seconds *
                                                filtered_lateral_rate_mps_;
            const bool hold_region = target.valid &&
                std::abs(distance_error) <= 2.0f * config_.target_distance_tolerance_m &&
                std::abs(target.x_m) <= 2.0f * config_.lateral_tolerance_m &&
                std::abs(target.y_m) <= 2.0f * config_.vertical_tolerance_m;
            if (hold_region) {
                const float dt = std::chrono::duration<float>(now - previous_target_time).count();
                if (dt > 0.0f && dt <= 0.5f) {
                    hold_integral_forward_ = clamp(
                        hold_integral_forward_ + distance_error * dt,
                        config_.track_hold_integral_limit_mps / config_.track_hold_integral_gain);
                    hold_integral_lateral_ = clamp(
                        hold_integral_lateral_ + filtered_lateral_error_m_ * dt,
                        config_.track_hold_integral_limit_mps / config_.track_hold_integral_gain);
                }
            } else if (target.valid) {
                hold_integral_forward_ = 0.0f;
                hold_integral_lateral_ = 0.0f;
            }
            command.vx = clamp(command.vx - config_.track_hold_integral_gain * hold_integral_forward_,
                               config_.max_forward_speed_mps);
            // 以配置的目标距离作为前后移动的分界点。距离小于目标值时，禁止继续向前，
            // 允许输出零速度或向后速度，避免距离阻尼和积分项抵消距离误差修正。
            if (active_target.z_m < config_.target_distance_m) {
                command.vx = std::max(0.0f, command.vx);
            }
            const float lateral_integral_speed = -config_.track_hold_integral_gain * hold_integral_lateral_;
            float shape_probe_speed = 0.0f;
            const bool probe_condition = target.valid && front_alignment_active &&
                average_shape_ratio < required_shape_ratio;
            if (probe_condition) {
                shape_probe_speed = shape_probe_direction_ * std::min(
                    config_.shape_probe_speed_mps,
                    config_.max_lateral_speed_mps);
            }
            diagnostics_.shape_probe_active = probe_condition;
            diagnostics_.shape_probe_direction = shape_probe_direction_;
            if (front_alignment_active && target.valid &&
                average_shape_ratio >= required_shape_ratio && center_is_stable) {
                if (front_stable_started_ == std::chrono::steady_clock::time_point{}) {
                    front_stable_started_ = now;
                } else if (now - front_stable_started_ >=
                           std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                               std::chrono::duration<float>(config_.front_stable_seconds))) {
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
            if (shape_probe_speed != 0.0f) {
                // 绕行期间让位置修正保留有限余量，避免抵消圆弧运动。
                const float bounded_correction = clamp(
                    lateral_correction, std::abs(shape_probe_speed) * 0.35f);
                command.vy = clamp(shape_probe_speed + bounded_correction,
                                   config_.max_lateral_speed_mps);
            } else {
                command.vy = clamp(lateral_correction, config_.max_lateral_speed_mps);
            }
            if (front_alignment_active) {
                command.vx = clamp(command.vx,
                                   config_.front_observe_forward_speed_mps);
            }
            // 根据目标相对坐标和实际平移速度计算偏航前馈，使机头持续朝向目标。
            const float target_range_squared = active_target.x_m * active_target.x_m +
                                               active_target.z_m * active_target.z_m;
            const float shape_yaw_limit = std::min(config_.shape_probe_yaw_radps,
                                                   config_.max_track_yaw_radps);
            const float shape_yaw_feedforward = shape_probe_speed != 0.0f
                ? clamp((active_target.x_m * command.vx - active_target.z_m * command.vy) /
                            std::max(target_range_squared, 0.01f),
                        shape_yaw_limit)
                : 0.0f;
            command.vyaw = clamp(command.vyaw + shape_yaw_feedforward,
                                 config_.max_track_yaw_radps);
            // 根据引导灯垂直误差修正高度，进入容差后停止发送垂直速度。
            if (std::abs(active_target.y_m) > config_.vertical_tolerance_m) {
                command.vz = clamp(config_.vertical_gain * active_target.y_m,
                                   config_.max_vertical_speed_mps);
            } else {
                command.vz = 0.0f;
            }
            const bool in_position = std::abs(distance_error) <=
                                         config_.target_distance_tolerance_m &&
                                     std::abs(active_target.x_m) <= config_.lateral_tolerance_m &&
                                     std::abs(active_target.y_m) <=
                                         config_.landing_vertical_tolerance_m &&
                                     average_shape_ratio >= required_shape_ratio &&
                                     front_alignment_complete_;
            diagnostics_.landing_conditions_met = target.valid && in_position;
            if (target.valid && in_position) {
                if (target_hold_started_ == std::chrono::steady_clock::time_point{}) {
                    target_hold_started_ = now;
                } else if (now - target_hold_started_ >=
                           std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                               std::chrono::duration<float>(config_.hold_seconds))) {
                    diagnostics_.target_stable_elapsed_seconds =
                        std::chrono::duration<float>(now - target_hold_started_).count();
                    if (!config_.armor_enabled || !config_.armor_vision_mode ||
                        armor_status.acquire_ready) {
                        changeState(config_.armor_enabled ? FlightState::ArmorPrepare
                                                         : FlightState::Land,
                                    now);
                        break;
                    }
                    if (armor_vision_wait_started_ ==
                        std::chrono::steady_clock::time_point{}) {
                        armor_vision_wait_started_ = now;
                    } else if (now - armor_vision_wait_started_ >=
                               std::chrono::duration_cast<
                                   std::chrono::steady_clock::duration>(
                                   std::chrono::duration<float>(
                                       config_.armor_vision_acquire_timeout_seconds))) {
                        changeState(FlightState::ArmorRetreat, now);
                        break;
                    }
                }
                diagnostics_.target_stable_elapsed_seconds =
                    std::chrono::duration<float>(now - target_hold_started_).count();
            } else {
                // 位置稳定计时只接受实时识别，丢帧期间不累计稳定时间。
                target_hold_started_ = {};
                armor_vision_wait_started_ = {};
            }
            break;
        }

        case FlightState::ArmorPrepare: {
            if (config_.armor_vision_mode &&
                std::chrono::duration<float>(now - state_started_).count() >=
                    config_.armor_vision_acquire_timeout_seconds &&
                !armor_status.acquire_ready) {
                changeState(FlightState::ArmorRetreat, now);
                break;
            }
            const auto loss_hold = std::chrono::duration_cast<
                std::chrono::steady_clock::duration>(
                std::chrono::duration<float>(config_.target_loss_hold_seconds));
            if (target.valid) {
                last_target_ = target;
                last_target_seen_ = now;
            } else if (last_target_seen_ == std::chrono::steady_clock::time_point{} ||
                       now - last_target_seen_ > loss_hold) {
                changeState(FlightState::ArmorRetreat, now);
                break;
            }
            const VisionTarget& active_target = target.valid ? target : last_target_;
            const float distance_error = active_target.z_m - config_.target_distance_m;
            command.vx = clamp(-config_.position_gain * distance_error,
                               config_.max_forward_speed_mps);
            command.vy = clamp(-config_.position_gain * active_target.x_m,
                               config_.armor_max_lateral_speed_mps);
            command.vz = std::abs(active_target.y_m) > config_.vertical_tolerance_m
                             ? clamp(config_.vertical_gain * active_target.y_m,
                                     config_.max_vertical_speed_mps)
                             : 0.0f;
            command.vyaw = clamp(-config_.track_yaw_gain *
                                     std::atan2(active_target.x_m,
                                                std::max(active_target.z_m, 0.01f)),
                                 config_.armor_max_yaw_radps);
            const bool stable = target.valid &&
                (!config_.armor_vision_mode || armor_status.acquire_ready) &&
                std::abs(distance_error) <= config_.target_distance_tolerance_m &&
                std::abs(active_target.x_m) <= config_.lateral_tolerance_m &&
                std::abs(active_target.y_m) <= config_.vertical_tolerance_m;
            if (stable) {
                if (armor_prepare_started_ == std::chrono::steady_clock::time_point{}) {
                    armor_prepare_started_ = now;
                } else if (now - armor_prepare_started_ >=
                           std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                               std::chrono::duration<float>(
                                   config_.armor_prepare_hold_seconds))) {
                    changeState(FlightState::ArmorAscent, now);
                    break;
                }
            } else {
                armor_prepare_started_ = {};
            }
            break;
        }

        case FlightState::ArmorAscent: {
            if (config_.armor_vision_mode && !armor_status.trackable) {
                changeState(FlightState::ArmorRetreat, now);
                break;
            }
            const float elapsed = std::chrono::duration<float>(now - state_started_).count();
            diagnostics_.armor_ascent_elapsed_seconds = elapsed;
            if (!armor_ascent_start_height_valid_) {
                armor_ascent_start_height_m_ = fc.optical_flow_distance_m;
                armor_ascent_start_height_valid_ = true;
            }
            const float ascent_progress_m = std::max(
                0.0f, fc.optical_flow_distance_m - armor_ascent_start_height_m_);
            diagnostics_.armor_ascent_progress_m = ascent_progress_m;
            if (ascent_progress_m >= config_.armor_ascent_height_m) {
                changeState(FlightState::ArmorAttack, now);
                break;
            }
            if (elapsed >= config_.armor_ascent_timeout_seconds) {
                changeState(FlightState::ArmorRetreat, now);
                break;
            }
            if (config_.armor_vision_mode && !armor_status.fresh) {
                // 灯条暂时丢失时发送零速度，等待新图像或由丢失帧保护触发后退。
                break;
            }
            // 按预设速度垂直上升到攻击高度；此阶段不使用倾斜状态下的光流高度反馈。
            command.vz = -config_.armor_ascent_speed_mps;
            break;
        }

        case FlightState::ArmorAttack: {
            diagnostics_.armor_near_confirmed = armor_near_confirmed_;
            const float elapsed = std::chrono::duration<float>(now - state_started_).count();
            diagnostics_.armor_attack_elapsed_seconds = elapsed;
            // 使用配置的攻击持续时间控制前进阶段，并保留最长时间作为保护上限。
            // 攻击距离仍用于计算固定俯冲轨迹的垂直速度比例。
            const float attack_distance_m = config_.target_distance_m +
                                            config_.armor_forward_offset_m;
            if (elapsed >= config_.armor_attack_duration_seconds ||
                elapsed >= config_.armor_attack_timeout_seconds) {
                changeState(FlightState::ArmorRetreat, now);
                break;
            }

            if (config_.armor_vision_mode) {
                const bool near_candidate = armor_status.fresh &&
                    armor_status.pixel_area_px2 >= config_.armor_vision_near_area_px2;
                if (near_candidate) {
                    if (armor_near_started_ == std::chrono::steady_clock::time_point{}) {
                        armor_near_started_ = now;
                    }
                    diagnostics_.armor_near_elapsed_seconds =
                        std::chrono::duration<float>(now - armor_near_started_).count();
                    if (diagnostics_.armor_near_elapsed_seconds >=
                        config_.armor_vision_near_confirm_seconds) {
                        diagnostics_.armor_near_confirmed = true;
                    }
                } else if (armor_status.fresh && !armor_near_confirmed_) {
                    armor_near_started_ = {};
                    diagnostics_.armor_near_elapsed_seconds = 0.0f;
                } else if (!armor_status.fresh && !armor_near_confirmed_) {
                    armor_near_started_ = {};
                    diagnostics_.armor_near_elapsed_seconds = 0.0f;
                }
                if (diagnostics_.armor_near_elapsed_seconds >=
                    config_.armor_vision_near_confirm_seconds) {
                    armor_near_confirmed_ = true;
                }
                diagnostics_.armor_near_confirmed = armor_near_confirmed_;

                if (armor_near_confirmed_ && !armor_status.fresh) {
                    if (armor_attack_lost_started_ == std::chrono::steady_clock::time_point{}) {
                        armor_attack_lost_started_ = now;
                    }
                    diagnostics_.armor_attack_lost_elapsed_seconds =
                        std::chrono::duration<float>(now - armor_attack_lost_started_).count();
                    if (diagnostics_.armor_attack_lost_elapsed_seconds >=
                        config_.armor_vision_impact_loss_seconds) {
                        changeState(FlightState::ArmorRetreat, now);
                        break;
                    }
                } else if (armor_status.fresh) {
                    armor_attack_lost_started_ = {};
                    diagnostics_.armor_attack_lost_elapsed_seconds = 0.0f;
                }
            }
            if (target.valid) {
                last_target_ = target;
                last_target_seen_ = now;
            }
            // 撞击阶段使用准备阶段确认的相对几何关系，保持方向并执行固定斜线轨迹。
            // 机身倾斜后不再根据视觉误差或光流高度改变运动指令。
            command.vx = -config_.armor_attack_speed_mps;
            const float descent_distance_m = config_.armor_ascent_height_m -
                                             config_.armor_upward_offset_m;
            command.vz = config_.armor_attack_speed_mps *
                         descent_distance_m / attack_distance_m;

            // 使用经过滤波的 PnP 横向、纵向位置修正撞击方向。
            if (config_.armor_vision_mode && armor_status.has_last_valid) {
                const float lateral_error_m = armor_status.x_m;
                if (std::abs(lateral_error_m) > config_.armor_vision_error_threshold_m) {
                    command.vy = clamp(-config_.armor_vision_lateral_gain * lateral_error_m,
                                       config_.armor_max_lateral_speed_mps);
                } else {
                    command.vy = 0.0f;
                }
                const float vertical_error_m = armor_status.y_m;
                if (std::abs(vertical_error_m) > config_.armor_vision_error_threshold_m) {
                    const float vertical_correction = clamp(
                        config_.armor_vision_vertical_gain * vertical_error_m,
                        config_.armor_vision_max_vertical_correction_mps);
                    command.vz = std::max(0.0f, command.vz + vertical_correction);
                }
            }

            break;
        }

        case FlightState::ArmorRetreat: {
            const float elapsed = std::chrono::duration<float>(now - state_started_).count();
            if (elapsed >= config_.armor_retreat_distance_m /
                             config_.armor_retreat_speed_mps) {
                changeState(FlightState::Land, now);
                break;
            }
            command.vx = config_.armor_retreat_speed_mps;
            break;
        }

        case FlightState::Land: {
            // 进入降落后先短暂保持高度，避免撞击后装甲板被光流误判为地面。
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
