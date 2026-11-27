#include "state_machine.hpp"

#include <algorithm>
#include <cmath>

FlightStateMachine::FlightStateMachine(StateMachineConfig config)
    : config_(config) {
    reset();
}

void FlightStateMachine::reset() {
    state_ = FlightState::Takeoff;
    state_started_ = std::chrono::steady_clock::now();
    target_hold_started_ = {};
    last_target_seen_ = {};
    shape_probe_started_ = {};
    filtered_ellipse_axis_ratio_ = 1.0f;
    best_ellipse_axis_ratio_ = 0.0f;
    filtered_lateral_error_m_ = 0.0f;
    filtered_lateral_rate_mps_ = 0.0f;
    filtered_distance_rate_mps_ = 0.0f;
    hold_integral_forward_ = 0.0f;
    hold_integral_lateral_ = 0.0f;
    shape_probe_direction_ = 1;
    shape_probe_reversed_ = false;
    shape_probe_completed_ = false;
    shape_ratio_target_reached_ = false;
    lateral_control_side_ = 0;
    ellipse_ratio_filter_initialized_ = false;
    shape_probe_active_ = false;
    lateral_filter_initialized_ = false;
    distance_filter_initialized_ = false;
    last_target_ = {};
}

const char* FlightStateMachine::stateName() const {
    switch (state_) {
        case FlightState::Takeoff: return "TAKEOFF";
        case FlightState::Search: return "SEARCH";
        case FlightState::Track: return "TRACK";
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
    if (next == FlightState::Search) {
        last_target_seen_ = {};
        last_target_ = {};
        shape_probe_started_ = {};
        ellipse_ratio_filter_initialized_ = false;
        shape_probe_active_ = false;
        shape_probe_reversed_ = false;
        shape_probe_completed_ = false;
        shape_ratio_target_reached_ = false;
        best_ellipse_axis_ratio_ = 0.0f;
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
                                     std::chrono::steady_clock::time_point now) {
    FcCommand command{};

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
            const float shape_recovery_hysteresis = std::min(
                config_.shape_probe_min_improvement,
                config_.preferred_ellipse_axis_ratio * 0.25f);
            const float shape_recovery_threshold = std::max(
                0.0f, config_.preferred_ellipse_axis_ratio - shape_recovery_hysteresis);
            const bool shape_distance_allowed = active_target.z_m >
                config_.target_distance_m - config_.target_distance_tolerance_m;
            if (target.valid && shape_ratio_target_reached_ && shape_distance_allowed &&
                shape_ratio < shape_recovery_threshold) {
                // 轴比明显低于合格线时重新启动圆弧修正，避免短暂达标后持续失去正面视角。
                shape_ratio_target_reached_ = false;
                ellipse_ratio_filter_initialized_ = false;
                shape_probe_active_ = false;
                shape_probe_reversed_ = false;
            }
            const float shape_scale = std::max(
                0.25f, std::min(1.0f, shape_ratio / config_.preferred_ellipse_axis_ratio));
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
            const float lateral_integral_speed = -config_.track_hold_integral_gain * hold_integral_lateral_;
            float shape_probe_speed = 0.0f;
            float shape_probe_yaw = 0.0f;
            const bool shape_search_allowed = target.valid && !shape_probe_completed_ &&
                !shape_ratio_target_reached_ && shape_distance_allowed;
            if (shape_search_allowed) {
                if (!ellipse_ratio_filter_initialized_) {
                    filtered_ellipse_axis_ratio_ = shape_ratio;
                    best_ellipse_axis_ratio_ = shape_ratio;
                    shape_probe_started_ = now;
                    shape_probe_reversed_ = false;
                    shape_probe_active_ = true;
                    ellipse_ratio_filter_initialized_ = true;
                } else {
                    constexpr float kEllipseRatioEmaWeight = 0.25f;
                    filtered_ellipse_axis_ratio_ =
                        kEllipseRatioEmaWeight * shape_ratio +
                        (1.0f - kEllipseRatioEmaWeight) * filtered_ellipse_axis_ratio_;
                    const auto probe_interval = std::chrono::duration_cast<
                        std::chrono::steady_clock::duration>(
                        std::chrono::duration<float>(config_.shape_probe_interval_seconds));
                    if (now - shape_probe_started_ >= probe_interval && shape_probe_active_) {
                        const float peak_drop = best_ellipse_axis_ratio_ -
                                                filtered_ellipse_axis_ratio_;
                        if (peak_drop >= config_.shape_probe_min_improvement) {
                            if (shape_probe_reversed_) {
                                // 反向绕行仍未改善轴比，保持当前位置并停止形状修正。
                                shape_probe_active_ = false;
                                shape_probe_completed_ = true;
                            } else {
                                // 轴比越过局部峰值时，同时反转横移和偏航方向。
                                shape_probe_direction_ = -shape_probe_direction_;
                                shape_probe_reversed_ = true;
                                best_ellipse_axis_ratio_ = filtered_ellipse_axis_ratio_;
                            }
                        } else if (filtered_ellipse_axis_ratio_ > best_ellipse_axis_ratio_) {
                            best_ellipse_axis_ratio_ = filtered_ellipse_axis_ratio_;
                        }
                        shape_probe_started_ = now;
                    }
                }
            }
            const bool probe_condition = shape_search_allowed &&
                shape_ratio < config_.preferred_ellipse_axis_ratio;
            if (shape_search_allowed &&
                shape_ratio >= config_.preferred_ellipse_axis_ratio) {
                shape_probe_active_ = false;
                shape_ratio_target_reached_ = true;
            }
            if (probe_condition && shape_probe_active_) {
                shape_probe_speed = shape_probe_direction_ * std::min(
                    config_.shape_probe_speed_mps, config_.max_lateral_speed_mps);
                shape_probe_yaw = shape_probe_direction_ * std::min(
                    config_.shape_probe_yaw_radps, config_.max_track_yaw_radps);
            } else if (!probe_condition) {
                shape_probe_started_ = {};
                ellipse_ratio_filter_initialized_ = false;
                shape_probe_active_ = false;
                shape_probe_reversed_ = false;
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
            command.vyaw = clamp(command.vyaw + shape_probe_yaw,
                                 config_.max_track_yaw_radps);
            if (probe_condition) {
                if (distance_error > config_.target_distance_tolerance_m) {
                    // 形状优化期间继续前进，并随轴比下降减小前进速度。
                    const float forward_speed = std::min(
                        config_.max_forward_speed_mps,
                        config_.position_gain * distance_error) * shape_scale;
                    command.vx = -forward_speed;
                }
            }

            // 灯中心低于图像中心时向下修正；误差较小时延续配置的上升补偿速度。
            if (std::abs(active_target.y_m) > config_.vertical_tolerance_m) {
                command.vz = clamp(config_.vertical_gain * active_target.y_m,
                                   config_.max_vertical_speed_mps);
            } else {
                command.vz = -config_.max_vertical_speed_mps;
            }
            const bool in_position = std::abs(distance_error) <=
                                         config_.target_distance_tolerance_m &&
                                     std::abs(active_target.x_m) <= config_.lateral_tolerance_m &&
                                     std::abs(active_target.y_m) <= config_.vertical_tolerance_m &&
                                     shape_ratio >= config_.preferred_ellipse_axis_ratio;
            if (target.valid && in_position) {
                if (target_hold_started_ == std::chrono::steady_clock::time_point{}) {
                    target_hold_started_ = now;
                } else if (now - target_hold_started_ >=
                           std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                               std::chrono::duration<float>(config_.hold_seconds))) {
                    changeState(FlightState::Land, now);
                }
            } else {
                // 位置稳定计时只接受实时识别，丢帧期间不累计稳定时间。
                target_hold_started_ = {};
            }
            break;
        }

        case FlightState::Land: {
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
