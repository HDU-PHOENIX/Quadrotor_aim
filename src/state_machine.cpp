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
    shape_probe_baseline_ratio_ = 1.0f;
    filtered_ellipse_axis_ratio_ = 1.0f;
    shape_probe_direction_ = 1;
    ellipse_ratio_filter_initialized_ = false;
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
            if (target.valid) {
                last_target_ = target;
                last_target_seen_ = now;
            } else {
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
            const float shape_scale = std::max(
                0.25f, std::min(1.0f, shape_ratio / config_.preferred_ellipse_axis_ratio));
            command.vx = clamp(-config_.position_gain * distance_error * shape_scale,
                               config_.max_forward_speed_mps);
            const float bearing_rad = std::atan2(active_target.x_m, active_target.z_m);
            command.vyaw = clamp(-config_.track_yaw_gain * bearing_rad,
                                 config_.max_track_yaw_radps);

            const float lateral_center_speed = clamp(-config_.position_gain * active_target.x_m,
                                                     config_.max_lateral_speed_mps);
            if (target.valid && shape_ratio < config_.preferred_ellipse_axis_ratio) {
                if (!ellipse_ratio_filter_initialized_) {
                    filtered_ellipse_axis_ratio_ = shape_ratio;
                    shape_probe_baseline_ratio_ = shape_ratio;
                    shape_probe_started_ = now;
                    ellipse_ratio_filter_initialized_ = true;
                } else {
                    constexpr float kEllipseRatioEmaWeight = 0.25f;
                    filtered_ellipse_axis_ratio_ =
                        kEllipseRatioEmaWeight * shape_ratio +
                        (1.0f - kEllipseRatioEmaWeight) * filtered_ellipse_axis_ratio_;
                    const auto probe_interval = std::chrono::duration_cast<
                        std::chrono::steady_clock::duration>(
                        std::chrono::duration<float>(config_.shape_probe_interval_seconds));
                    if (now - shape_probe_started_ >= probe_interval) {
                        const float improvement = filtered_ellipse_axis_ratio_ -
                                                  shape_probe_baseline_ratio_;
                        if (improvement < config_.shape_probe_min_improvement) {
                            shape_probe_direction_ = -shape_probe_direction_;
                        }
                        shape_probe_baseline_ratio_ = filtered_ellipse_axis_ratio_;
                        shape_probe_started_ = now;
                    }
                }
                // 以固定方向进行短时横向探测，偏航继续把灯保持在视线中心附近。
                // 轴比没有改善时，下一段探测自动改为相反方向。
                command.vy = shape_probe_direction_ * std::min(
                    config_.shape_probe_speed_mps, config_.max_lateral_speed_mps);
            } else {
                shape_probe_started_ = {};
                ellipse_ratio_filter_initialized_ = false;
                command.vy = lateral_center_speed;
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
                                     std::abs(active_target.y_m) <= config_.vertical_tolerance_m;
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
