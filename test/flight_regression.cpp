#include "state_machine.hpp"
#include "camera_intrinsics.hpp"
#include <algorithm>
#include <limits>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>

void check(bool good, const char* what) {
    if (!good) throw std::runtime_error(what);
}
// 使用不同的起飞/悬停速度，验证两种参数没有混用，也没有叠加。
void checkHeightSpeedControl() {
    StateMachineConfig config;
    config.target_distance_m = 0.30f;
    config.takeoff_speed_mps = 0.2f;
    config.max_vertical_speed_mps = 0.08f;
    config.height_tolerance_m = 0.0625f;
    config.front_stable_seconds = 0.10f;
    const auto start = std::chrono::steady_clock::now();
    const auto time = [&](double seconds) {
        return start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(seconds));
    };
    const auto near = [](float a, float b) { return std::abs(a - b) < 1e-6f; };
    FcState fc;
    fc.heartbeat_valid = fc.optical_flow_distance_valid = fc.height_valid = true;
    fc.height_m = config.flight_height_m;
    fc.optical_flow_distance_m = config.flight_height_m;
    FlightStateMachine sm(config);
    sm.update(fc, VisionTarget{}, time(0));
    auto command = sm.update(fc, VisionTarget{}, time(0.1));
    check(sm.state() == FlightState::Search && near(command.vz, 0.0f),
          "search sends no vertical correction inside the target-height tolerance");
    fc.height_m = config.flight_height_m - 0.2f;
    command = sm.update(fc, VisionTarget{}, time(0.2));
    check(near(command.vz, -config.max_vertical_speed_mps),
          "search climb uses configured vertical speed");
    fc.height_m = config.flight_height_m + 0.2f;
    command = sm.update(fc, VisionTarget{}, time(0.3));
    check(near(command.vz, config.max_vertical_speed_mps),
          "search descent uses configured vertical speed");
    // 容差边界保持 vz 为 0，越过边界后才使用垂直速度修正。
    for (float offset : {-config.height_tolerance_m, 0.0f, config.height_tolerance_m}) {
        fc.height_m = config.flight_height_m + offset;
        command = sm.update(fc, VisionTarget{}, time(0.4));
        check(near(command.vz, 0.0f),
              "search sends no vertical correction throughout inclusive height tolerance");
    }
    fc.height_valid = false;
    fc.optical_flow_distance_m = config.flight_height_m - config.height_tolerance_m - 0.001f;
    command = sm.update(fc, VisionTarget{}, time(0.5));
    check(near(command.vz, -config.max_vertical_speed_mps), "optical fallback climbs at configured vertical speed");
    fc.optical_flow_distance_m = config.flight_height_m + config.height_tolerance_m + 0.001f;
    command = sm.update(fc, VisionTarget{}, time(0.6));
    check(near(command.vz, config.max_vertical_speed_mps), "optical fallback descends at configured vertical speed");
    fc.height_valid = true;
    fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;

    VisionTarget target{true, 0.2f, 0.2f, 1.0f};
    sm.update(fc, target, time(1));
    command = sm.update(fc, target, time(1.1));
    check(near(command.vz, 0.35f * target.y_m),
          "tracking vertical alignment overrides hover compensation");
    target.y_m = -0.2f;
    command = sm.update(fc, target, time(1.2));
    check(near(command.vz, 0.35f * target.y_m),
          "tracking upward alignment overrides hover compensation");
    target.y_m = 0;
    command = sm.update(fc, target, time(1.3));
    check(command.vyaw != 0 && near(command.vz, 0.0f),
          "垂直误差进入容差后停止发送垂直速度");
    target.x_m = 0;
    command = sm.update(fc, target, time(1.4));
    check(command.vx != 0 && near(command.vz, 0.0f),
          "前进控制保持垂直速度为零");
    command = sm.update(fc, VisionTarget{}, time(1.5));
    check(sm.state() == FlightState::Track && near(command.vz, 0.0f),
          "短暂丢失目标时保持垂直速度为零");
    target.z_m = config.target_distance_m;
    const ArmorTarget visible_armor{true, 0.0f, -20.0f, 0.0f, -0.10f};
    for (int i = 0; i < 15 && sm.state() == FlightState::Track; ++i)
        command = sm.update(fc, target, time(2.0 + i * 0.05), visible_armor);
    check(sm.state() == FlightState::ArmorAlign && command.vx == 0.0f && command.vy == 0.0f &&
              command.vz < 0.0f && command.vyaw == 0.0f,
          "正面到位且可见 Armor 时立即根据二维中心上升");

    sm.reset();
    fc.height_m = 0;
    fc.optical_flow_distance_m = 0.05f;
    command = sm.update(fc, VisionTarget{}, time(10));
    check(near(command.vz, -config.takeoff_speed_mps), "takeoff ignores hover compensation");
    fc.heartbeat_valid = false;
    command = sm.update(fc, target, time(10.1));
    check(sm.state() == FlightState::Failsafe && command.vz == 0,
          "telemetry failure never applies hover compensation");

    // 搜索高度超出容差时直接使用配置的垂直速度。
    fc.heartbeat_valid = true;
    fc.height_m = config.flight_height_m - config.height_tolerance_m - 0.1f;
    fc.optical_flow_distance_m = fc.height_m;
    for (float speed : {0.02f, 0.08f, 0.3f}) {
        config.max_vertical_speed_mps = speed;
        FlightStateMachine checked(config);
        fc.height_m = config.flight_height_m;
        checked.update(fc, VisionTarget{}, time(11));
        fc.height_m = config.flight_height_m - config.height_tolerance_m - 0.1f;
        command = checked.update(fc, VisionTarget{}, time(11.1));
        check(near(command.vz, -speed), "search correction follows configured vertical speed");
    }
    std::cout << "PASS: takeoff/hover/correction speed selection, thresholds and safety isolation\n";
}

void checkPassageLateralControl() {
    RuntimeConfig runtime;
    check(loadRuntimeConfig("config/fly_config.yaml", "config/camera_config.yaml",
                            "config/armor_config.yaml", runtime), "读取穿框横移测试配置");
    const auto start = std::chrono::steady_clock::now();
    const auto time = [&](double seconds) {
        return start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(seconds));
    };
    const auto observation = [&](float offset, float vertical = 0.0f) {
        ArmorResult result;
        result.found = true;
        result.pixel_center = {160.0f + offset,
            180.0f * (0.5f + runtime.armor_target_y_offset_ratio) + vertical};
        return makeArmorTarget(result, {320, 180}, runtime.camera_matrix,
                               runtime.dist_coeffs, runtime.armor_target_y_offset_ratio);
    };
    const ArmorTarget centered = observation(0.0f);
    check(centered.valid, "正式相机模型生成有效中心射线");
    for (float distance : {0.20f, 0.40f, 0.80f}) {
        for (float heading : {0.0f, 1.2f}) {
            auto config = runtime.flight;
            config.target_heading_rad = heading;
            config.target_distance_m = distance;
            config.advance_speed_mps = 0.60f;
            // 速度反馈测试在第 0.30 到 0.90 秒连续采集七帧，期间需要保持前飞。
            config.advance_timeout_seconds = 2.0f;
            config.armor.center_tolerance_px = 5.0f;
            config.armor.response_seconds = 0.20f;
            FcState fc;
            fc.heartbeat_valid = fc.optical_flow_distance_valid = fc.height_valid = true;
            fc.local_position_valid = fc.heading_valid = true;
            fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
            fc.local_z_m = -config.flight_height_m;
            fc.heading_rad = heading;
            const VisionTarget guide{true, config.guide_ray_x * distance,
                                      config.guide_ray_y * distance, distance, 1.0f};
            const auto moving = [&](float forward, float right) {
                FcState state = fc;
                state.local_vx_mps = forward * std::cos(heading) - right * std::sin(heading);
                state.local_vy_mps = forward * std::sin(heading) + right * std::cos(heading);
                return state;
            };
            const auto enterForward = [&](StateMachineConfig parameters) {
                FlightStateMachine machine(parameters);
                machine.update(fc, guide, time(0.0));
                FcCommand entry;
                for (int sample = 1; sample <= 10 && machine.state() != FlightState::FlyForward; ++sample)
                    entry = machine.update(fc, guide, time(sample * 0.05), centered);
                check(machine.state() == FlightState::FlyForward, "通过正式居中确认进入前飞");
                check(entry.vx == -parameters.advance_speed_mps && std::abs(entry.vy) < 1e-6f &&
                      std::abs(entry.vz) < 1e-6f, "静止居中时前飞首帧使用配置速度，横移和升降前馈为零");
                return machine;
            };
            auto site_speed = config;
            site_speed.advance_speed_mps = runtime.flight.advance_speed_mps;
            enterForward(site_speed);
            if (distance == 0.40f) {
                auto rapid = config;
                rapid.advance_speed_mps = 10.0f;
                const auto ready = enterForward(rapid);
                const auto target = observation(5.0f);
                float last = 0.0f;
                for (float measured : {0.0f, 0.30f, 0.70f, 2.0f}) {
                    auto flight = ready;
                    const float along = measured * target.center_ray.x;
                    const auto move = flight.update(moving(measured, along), {}, time(0.30), target);
                    const float gain = (-move.vy - along) / target.bearing_error_rad;
                    check(move.vx == -rapid.advance_speed_mps &&
                              std::abs(gain - std::min(0.44f + measured, 1.12f)) < 1e-5f && gain >= last - 1e-5f,
                          "横移纠偏随实测速度增强，达到居中增益上限后保持稳定");
                    last = gain;
                }
                auto accelerating = ready;
                const auto move = accelerating.update(moving(4.0f, 0.0f), {}, time(0.30), centered);
                check(move.vx == -rapid.advance_speed_mps && std::abs(move.vy) < rapid.max_lateral_speed_mps,
                      "框中心到位且横移尚未跟上时，适中的实测前速不使横移饱和");
            }
            config.max_lateral_speed_mps = 0.0f;
            const auto reference = enterForward(config);
            for (float limit : {0.0f, 0.02f, 0.30f}) {
                config.max_lateral_speed_mps = limit;
                const auto initialized = enterForward(config);
                for (float offset : {0.0f, config.armor.center_tolerance_px * 0.5f,
                                     -config.armor.center_tolerance_px * 0.5f,
                                     config.armor.center_tolerance_px * 5.0f,
                                     -config.armor.center_tolerance_px * 5.0f}) {
                    auto machine = initialized;
                    auto comparison = reference;
                    const ArmorTarget target = observation(offset);
                    check(target.valid, "左右偏移通过正式相机模型换算");
                    const auto command = machine.update(fc, guide, time(0.30), target);
                    const auto control = comparison.update(fc, guide, time(0.30), target);
                    check(command.vx == -config.advance_speed_mps && command.vx == control.vx &&
                              command.vz == control.vz &&
                              command.vyaw == control.vyaw && machine.state() == comparison.state(),
                          "横移反馈不改变前进、升降、yaw 和状态切换");
                    check(std::abs(command.vy) <= limit + 1e-6f, "横移反馈遵守原有速度上限");
                    const float expected = std::clamp(0.44f * target.bearing_error_rad, -limit, limit);
                    check(std::abs(command.vy + expected) < 1e-6f,
                          "机体尚未前进时直接按视觉偏差修正横移，单独遵守横移限速");
                }
            }
            const auto initialized = enterForward(config);
            const auto forward = [&](const FcState& state, const ArmorTarget& target) {
                auto machine = initialized;
                return machine.update(state, guide, time(0.30), target);
            };
            const float speed = config.advance_speed_mps;
            for (float measured : {-0.1f, 0.0f, 0.15f, 0.30f, speed, 1.5f * speed}) {
                const auto cmd = forward(moving(measured, measured * centered.center_ray.x), centered);
                const float feed = std::clamp(measured, 0.0f, speed);
                check(cmd.vx == -speed && std::abs(cmd.vy + feed * centered.center_ray.x) < 1e-6f &&
                          std::abs(cmd.vz - feed * centered.center_ray.y) < 1e-6f,
                      "前馈随实测前向速度变化，后退不产生反向前馈，超速时按设定值封顶");
            }
            auto faster_config = config;
            faster_config.advance_speed_mps = 2.0f * speed;
            auto vertical_motion = enterForward(faster_config);
            double at = 0.3;
            for (float dy : {-2.0f, -22.0f, -34.0f, -38.0f, -21.0f, 3.0f, 24.0f}) {
                const auto target = observation(0.0f, dy);
                const auto command = vertical_motion.update(fc, {}, time(at), target);
                check(target.valid && vertical_motion.state() == FlightState::FlyForward &&
                          command.vx == -faster_config.advance_speed_mps,
                      "每秒十帧下框口快速上下移动时仍保持穿框速度");
                if (std::abs(dy) >= 24.0f)
                    check(command.vz * dy > 0.0f, "大幅上下偏移时保持升降纠偏");
                at += 0.1;
            }
            const float along_ray = speed * centered.center_ray.x;
            const auto straight = forward(moving(speed, along_ray), centered);
            check(std::abs(straight.vy + along_ray) < 1e-6f, "沿框中心射线飞行时不产生额外制动");
            for (float side : {-1.0f, 1.0f}) {
                const auto drift = moving(speed, along_ray + side * 0.12f);
                const auto brake = forward(drift, centered);
                check((brake.vy - straight.vy) * side > 0.0f && brake.vx == straight.vx &&
                          std::abs(brake.vz - straight.vz) < 1e-6f && brake.vyaw == straight.vyaw,
                      "画面居中时按实际航向抑制侧滑，其他方向的指令保持不变");
                float last = 0.0f;
                for (float factor : {2.0f, 3.0f, 4.0f, 5.0f}) {
                    const auto target = observation(side * factor * config.armor.center_tolerance_px);
                    const auto velocity = moving(speed, speed * target.center_ray.x);
                    const auto output = forward(velocity, target);
                    check(output.vx == -speed && -output.vy * side > last,
                          "水平偏差增大时保持前飞速度并加强横向修正");
                    auto faster = enterForward(faster_config);
                    const auto fast = faster.update(velocity, guide, time(0.30), target);
                    check(fast.vx == -faster_config.advance_speed_mps &&
                              std::abs(fast.vy - output.vy) < 1e-6f && std::abs(fast.vz - output.vz) < 1e-6f,
                          "实测速度相同时提高前飞设定值，横移和升降保持一致");
                    last = -output.vy * side;
                }
            }
            config.armor.response_seconds = 0.0f;
            auto disabled = enterForward(config);
            const auto unbraked = disabled.update(moving(speed, along_ray + 0.12f), guide, time(0.30), centered);
            check(std::abs(unbraked.vy + along_ray) < 1e-6f, "零响应时间关闭横移制动并保留射线前馈");
        }
    }
    std::cout << "通过：穿框独立横移反馈、左右方向、速度上限和其他控制通道\n";
}

void checkGuideContourAndRoi() {
    LightDetectorParams params;
    params.max_aspect_ratio_diff = 0.55f;
    const cv::Scalar green(0, 255, 0);
    cv::Mat full = cv::Mat::zeros(180, 320, CV_8UC3);
    cv::circle(full, {100, 90}, 14, green, cv::FILLED);
    cv::Mat visible = full.clone();
    visible.colRange(0, 105).setTo(cv::Scalar::all(0));
    cv::Mat hsv;
    cv::cvtColor(visible, hsv, cv::COLOR_BGR2HSV);
    LightTracker tracker;
    const LightResult complete = tracker.detect(full, params, 0.055f, 300.f);
    check(complete.found && complete.estimated_distance > 0.f && !tracker.lastRoi().empty(),
          "有效引导灯提供测距并建立搜索区域");
    const cv::Rect original_roi = tracker.lastRoi();
    for (int miss = 1; miss <= 3; ++miss) {
        const auto current = miss == 2 ? tracker.detect(visible, params, 0.055f, 300.f)
                                       : tracker.detectHsv(hsv, params, 0.055f, 300.f);
        check(!current.found && current.estimated_distance < 0.f && current.center == cv::Point2f{},
              "未通过形状检查的绿色轮廓不提供位置和距离");
        check(miss < 3 ? tracker.lastRoi() == original_roi : tracker.lastRoi().empty(),
              "连续三次丢失引导灯后恢复全图搜索");
    }
    check(tracker.detect(full, params, 0.055f, 300.f).found, "恢复有效引导灯检测");
}

int main() {
    checkGuideContourAndRoi();
    checkHeightSpeedControl();
    checkPassageLateralControl();
    cv::FileStorage fly("config/fly_config.yaml", cv::FileStorage::READ);
    StateMachineConfig config;
    config.front_stable_seconds = 0.10f;
    fly["target_distance_m"] >> config.target_distance_m;
    fly["search_timeout_seconds"] >> config.search_timeout_seconds;
    fly["target_loss_hold_seconds"] >> config.target_loss_hold_seconds;
    FcState fc;
    fc.heartbeat_valid = fc.optical_flow_distance_valid = true;
    fc.optical_flow_distance_m = 1.0f;
    const auto start = std::chrono::steady_clock::now();
    const auto time = [&](double seconds) {
        return start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(seconds));
    };
    VisionTarget target{true, 0, 0, config.target_distance_m + 0.01f};
    const ArmorTarget visible_armor{true, 0.0f, -20.0f, 0.0f, -0.10f};
    FlightStateMachine sm(config);
    sm.update(fc, target, time(0));
    check(sm.state() == FlightState::Track, "enter Track");
    target.z_m = config.target_distance_m + 0.5f;
    auto command = sm.update(fc, target, time(0.1), visible_armor);
    check(sm.state() == FlightState::ArmorAlign && command.vx == 0.0f &&
              command.vy == 0.0f && command.vz < 0.0f,
          "远处完整 Armor 可见时立即停止水平平移并调整框口中心");
    check(!sm.diagnostics().armor_switch_distance_reached,
          "提前接管时保留实际距离条件");
    command = sm.update(fc, VisionTarget{}, time(1.2));
    check(sm.state() == FlightState::ArmorAlign && command.vx == 0 && command.vy == 0 &&
              command.vz == 0 && command.vyaw == 0,
          "Armor 调整等待识别时保持停止");
    std::cout << "PASS: 完整框口可见后立即进入 Armor 调整\n";

    sm.reset();
    target.z_m = config.target_distance_m + 0.01f;
    sm.update(fc, target, time(10));
    check(sm.state() == FlightState::Track, "缺少 Armor 观测时保持 TRACK");
    target.ellipse_axis_ratio = 0.1f;
    target.x_m = 0.3f;
    target.y_m = 0.3f;
    command = sm.update(fc, target, time(10.1), visible_armor);
    check(sm.state() == FlightState::ArmorAlign && command.vx == 0.0f && command.vy == 0.0f &&
              command.vz < 0.0f && !sm.diagnostics().shape_probe_active,
          "完整 Armor 可见时停止圆周并开始居中，引导灯低轴比不覆盖框口控制");
    target.z_m = config.target_distance_m;
    command = sm.update(fc, target, time(10.2), visible_armor);
    check(sm.state() == FlightState::ArmorAlign && command.vx == 0.0f && command.vy == 0.0f &&
              command.vz < 0.0f && !sm.diagnostics().shape_probe_active,
          "居中阶段距离变化保持框口高度反馈并停止水平平移");
    target.x_m = 0.08f;
    target.y_m = -0.05f;
    target.ellipse_axis_ratio = 1.0f;
    for (int i = 0; i < 8; ++i)
        sm.update(fc, target, time(10.25 + i * 0.05), visible_armor);
    check(sm.state() == FlightState::ArmorAlign, "框口尚未居中时保持中心调整状态");
    std::cout << "PASS: 完整框口居中阶段的控制来源与水平停止\n";

    sm.reset();
    target = {true, 0.2f, 0.1f, 1.0f};
    sm.update(fc, target, time(25));
    command = sm.update(fc, target, time(25.1));
    check(command.vz > 0 && command.vx < 0 && command.vyaw < 0,
          "vertical, lateral-position and yaw corrections run concurrently");
    target.y_m = 0.0f;
    command = sm.update(fc, target, time(25.2));
    check(command.vyaw < 0 && command.vx < 0 && std::abs(command.vy) > 0,
          "yaw, lateral-position and forward corrections run concurrently");
    target.x_m = 0.0f;
    target.z_m = 1.0f;
    command = sm.update(fc, target, time(25.3));
    check(command.vx < 0 && command.vyaw == 0, "forward approach after alignment");
    std::cout << "PASS: concurrent vertical, position, yaw and forward control\n";

    command = sm.update(fc, VisionTarget{}, time(25.4));
    check(sm.state() == FlightState::Track && command.vx < 0,
          "brief target loss holds last visual target");
    command = sm.update(fc, VisionTarget{}, time(25.3 + config.target_loss_hold_seconds - 0.01));
    check(sm.state() == FlightState::Track, "target hold remains before timeout");
    command = sm.update(fc, VisionTarget{}, time(25.3 + config.target_loss_hold_seconds + 0.01));
    check(sm.state() == FlightState::Search && command.vx == 0,
          "target loss timeout returns to Search without stale motion");
    sm.update(fc, VisionTarget{}, time(28 + config.search_timeout_seconds + 0.1));
    check(sm.state() == FlightState::Land, "search timeout lands without arrival");
    std::cout << "CONFIRMED: search timeout enters Land even without reaching target\n";

    sm.reset();
    fc.height_valid = true;
    const float saved_flight_height = config.flight_height_m;
    config.flight_height_m += 0.4f;
    fc.height_m = config.flight_height_m;
    fc.optical_flow_distance_m = config.flight_height_m + 0.2f;
    FlightStateMachine search_sm(config);
    search_sm.update(fc, VisionTarget{}, time(50));
    fc.height_m = config.flight_height_m - 0.2f;
    command = search_sm.update(fc, VisionTarget{}, time(51));
    check(search_sm.state() == FlightState::Search, "takeoff reaches Search");
    command = search_sm.update(fc, VisionTarget{}, time(51.1));
    check(search_sm.state() == FlightState::Search &&
              std::abs(command.vz + config.max_vertical_speed_mps) < 1e-6f && command.vyaw > 0,
          "search climbs at configured vertical speed using relative altitude");
    fc.height_m = config.flight_height_m + 0.4f;
    command = search_sm.update(fc, VisionTarget{}, time(51.2));
    check(std::abs(command.vz - config.max_vertical_speed_mps) < 1e-6f,
          "search descends at configured vertical speed when above setpoint");
    fc.height_m = config.flight_height_m + config.height_tolerance_m * 0.5f;
    command = search_sm.update(fc, VisionTarget{}, time(51.3));
    check(std::abs(command.vz) < 1e-6f,
          "search sends no vertical correction inside height tolerance");
    config.flight_height_m = saved_flight_height;
    std::cout << "PASS: search altitude feedback direction and relative-altitude priority\n";

    sm.reset(); fc.height_valid = true; fc.height_m = 0; fc.optical_flow_distance_m = 0.08f;
    command = sm.update(fc, VisionTarget{}, time(60));
    check(sm.state() == FlightState::Takeoff && command.vz == -config.takeoff_speed_mps,
          "zero relative altitude permits takeoff");
    std::cout << "PASS: valid relative altitude 0 m permits takeoff\n";
    fc.height_m = config.flight_height_m;
    sm.update(fc, VisionTarget{}, time(61));
    check(sm.state() == FlightState::Search, "configured height enters Search");

    sm.reset(); fc.height_valid = false;
    command = sm.update(fc, VisionTarget{}, time(62));
    check(sm.state() == FlightState::Takeoff && command.vz < 0,
          "valid optical flow permits takeoff without relative altitude");
    fc.optical_flow_distance_valid = false;
    command = sm.update(fc, VisionTarget{}, time(63));
    check(sm.state() == FlightState::Failsafe && command.vz == 0,
          "missing height prevents movement");
    fc.optical_flow_distance_valid = true;
    for (float bad : {std::numeric_limits<float>::quiet_NaN(),
                      std::numeric_limits<float>::infinity(), -0.1f}) {
        sm.reset(); fc.height_valid = true; fc.height_m = bad;
        command = sm.update(fc, VisionTarget{}, time(64));
        check(sm.state() == FlightState::Failsafe && command.vz == 0,
              "invalid relative height prevents movement");
    }
    sm.reset(); fc.height_valid = false; fc.heartbeat_valid = false;
    command = sm.update(fc, VisionTarget{}, time(65));
    check(sm.state() == FlightState::Failsafe && command.vz == 0,
          "missing heartbeat prevents movement");
    std::cout << "PASS: target takeoff height, height fallback, missing data and invalid data\n";

    cv::FileStorage camera("config/camera_config.yaml", cv::FileStorage::READ);
    cv::FileStorage calibration("camera_calibration/camera_calibration.yaml", cv::FileStorage::READ);
    check(camera.isOpened() && calibration.isOpened(), "calibration fixtures readable");
    cv::Mat original;
    calibration["camera_matrix"] >> original;
    for (const auto size : {cv::Size(320,180), cv::Size(640,360), cv::Size(1280,720)}) {
        cv::Mat actual, expected = original.clone();
        expected.row(0) *= static_cast<double>(size.width) / static_cast<int>(calibration["image_width"]);
        expected.row(1) *= static_cast<double>(size.height) / static_cast<int>(calibration["image_height"]);
        check(readScaledCameraMatrix(camera, size, actual), "production calibration loader succeeds");
        check(cv::norm(actual, expected, cv::NORM_INF) < 1e-9, "runtime intrinsics match original calibration");
        const double ideal_radius_px = expected.at<double>(0,0) * .055 / (2 * .50);
        const double range = actual.at<double>(0,0) * .055 / (2 * ideal_radius_px);
        check(std::abs(range - .50) < 1e-9, "ideal 50 cm distance remains 50 cm");
        std::cout << "PASS: " << size.width << 'x' << size.height << " intrinsics and 50 cm range\n";
    }
    // 处理分辨率不属于标定参考尺寸，改动后不得使内参被重复缩放。
    const auto fixture = [&](int width, int height, cv::Mat matrix, bool include_width = true) {
        cv::FileStorage out("", cv::FileStorage::WRITE | cv::FileStorage::MEMORY);
        if (include_width) out << "calibration_image_width" << width;
        out << "calibration_image_height" << height;
        out << "input_width" << 640 << "input_height" << 360;
        out << "camera_matrix" << matrix;
        return out.releaseAndGetString();
    };
    cv::Mat loaded;
    cv::FileStorage changed_input(fixture(1280,720,original), cv::FileStorage::READ | cv::FileStorage::MEMORY);
    check(readScaledCameraMatrix(changed_input, cv::Size(320,180), loaded), "changed processing resolution loads");
    check(std::abs(loaded.at<double>(0,0) - original.at<double>(0,0)/4) < 1e-9,
          "processing config does not affect calibration scale");
    check(!readScaledCameraMatrix(changed_input, cv::Size(0,180), loaded) && loaded.empty(),
          "invalid output size rejected and output cleared");
    cv::Mat bad_focal = original.clone(); bad_focal.at<double>(0,0) = -1;
    cv::Mat bad_nan = original.clone(); bad_nan.at<double>(0,2) = std::numeric_limits<double>::quiet_NaN();
    cv::Mat bad_bottom = original.clone(); bad_bottom.at<double>(2,2) = 0;
    for (const auto& text : {fixture(0,720,original), fixture(1280,720,original,false),
                             fixture(1280,720,cv::Mat::eye(2,2,CV_64F)),
                             fixture(1280,720,bad_focal), fixture(1280,720,bad_nan),
                             fixture(1280,720,bad_bottom)}) {
        cv::FileStorage invalid(text, cv::FileStorage::READ | cv::FileStorage::MEMORY);
        loaded = original.clone();
        check(!readScaledCameraMatrix(invalid, cv::Size(320,180), loaded) && loaded.empty(),
              "invalid calibration rejected and output cleared");
    }
    std::cout << "PASS: processing resolution independence and invalid calibration rejection\n";
}
