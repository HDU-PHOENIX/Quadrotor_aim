#include "state_machine.hpp"

#if CV_VERSION_MAJOR >= 5
#include <opencv2/geometry.hpp>
#else
#include <opencv2/calib3d.hpp>
#endif
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
using Clock = std::chrono::steady_clock;
const auto start = Clock::now();

void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

Clock::time_point timeAt(double seconds) {
    return start + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seconds));
}

cv::Point2f centerRay(const RuntimeConfig& config) {
    std::vector<cv::Point2f> rays;
    cv::undistortPoints(std::vector<cv::Point2f>{{160.0f, 90.0f}}, rays,
                       config.camera_matrix, config.dist_coeffs);
    return rays[0];
}

ArmorTarget projectedPoint(const RuntimeConfig& runtime, const cv::Vec3d& camera_point) {
    if (camera_point[2] <= 0.0) return {};
    std::vector<cv::Point2d> projected;
    cv::projectPoints(std::vector<cv::Point3d>{{camera_point[0], camera_point[1], camera_point[2]}},
                      cv::Vec3d::all(0.0), cv::Vec3d::all(0.0), runtime.camera_matrix,
                      runtime.dist_coeffs, projected);
    ArmorResult result;
    result.found = true;
    result.pixel_center = cv::Point2f(projected[0]);
    return makeArmorTarget(result, cv::Size(320, 180), runtime.camera_matrix, runtime.dist_coeffs);
}

ArmorTarget projectedFrame(const RuntimeConfig& runtime, const cv::Vec3d& rotation,
                           float depth = 1.0f, bool reliable = true) {
    const std::vector<cv::Point3f> rectangle{{-0.20f, -0.12f, 0.0f}, {0.20f, -0.12f, 0.0f},
                                            {0.20f, 0.12f, 0.0f}, {-0.20f, 0.12f, 0.0f}};
    ArmorResult result;
    result.found = true;
    result.bar_axes_reliable = reliable;
    cv::projectPoints(rectangle, rotation, cv::Vec3d(0.0, 0.0, depth),
                      runtime.camera_matrix, runtime.dist_coeffs, result.corners);
    check(armorQuadrilateralCenter(result.corners, result.pixel_center),
          "真实矩形投影产生有效四角和透视中心");
    return makeArmorTarget(result, {320, 180}, runtime.camera_matrix, runtime.dist_coeffs);
}

VisionTarget guideTarget(const RuntimeConfig& config, float y, float depth) {
    LightResult light;
    light.found = true;
    light.center = cv::Point2f(160.0f, y);
    light.ellipse_axis_ratio = 1.0f;
    light.estimated_distance = depth;
    return makeVisionTarget(light, config);
}

cv::Scalar panelColor(const ArmorParams& params, int saturation = 255) {
    const int hue = params.color == "blue" ? (params.blue_h_min + params.blue_h_max) / 2 :
                                           (params.red_h1_min + params.red_h1_max) / 2;
    cv::Mat hsv(1, 1, CV_8UC3, cv::Scalar(hue, saturation, 220));
    cv::Mat bgr;
    cv::cvtColor(hsv, bgr, cv::COLOR_HSV2BGR);
    const auto color = bgr.at<cv::Vec3b>(0, 0);
    return cv::Scalar(color[0], color[1], color[2]);
}

void fillPolygon(cv::Mat& image, const std::vector<cv::Point2f>& vertices, const cv::Scalar& color) {
    std::vector<cv::Point> raster;
    for (const auto& point : vertices) raster.emplace_back(cvRound(point.x), cvRound(point.y));
    cv::fillConvexPoly(image, raster, color, cv::LINE_AA);
}

void drawBar(cv::Mat& image, cv::Point2f top, cv::Point2f bottom, float width,
              const cv::Scalar& color) {
    const auto direction = bottom - top;
    const float length = static_cast<float>(cv::norm(direction));
    const cv::Point2f normal(-direction.y / length * width * 0.5f,
                             direction.x / length * width * 0.5f);
    fillPolygon(image, {top - normal, top + normal, bottom + normal, bottom - normal}, color);
}

// 使用已知图像四边形绘制两根灯条，通过矩形中心的透视投影验证检测中心。
void checkQuadrilateralDetection(const RuntimeConfig& runtime) {
    const std::vector<std::vector<cv::Point2f>> quadrilaterals{
        {{110.0f, 55.0f}, {200.0f, 55.0f}, {200.0f, 115.0f}, {110.0f, 115.0f}},
        {{104.0f, 48.0f}, {209.0f, 68.0f}, {199.0f, 116.0f}, {109.0f, 118.0f}},
        {{112.0f, 68.0f}, {203.0f, 48.0f}, {207.0f, 118.0f}, {117.0f, 116.0f}}};
    int observations = 0;
    for (const auto& quad : quadrilaterals) {
        const std::vector<cv::Point2f> unit{{0.0f, 0.0f}, {1.0f, 0.0f},
                                           {1.0f, 1.0f}, {0.0f, 1.0f}};
        std::vector<cv::Point2f> expected_center;
        cv::perspectiveTransform(std::vector<cv::Point2f>{{0.5f, 0.5f}}, expected_center,
                                 cv::getPerspectiveTransform(unit, quad));
        for (int saturation : {120, 255}) {
            for (bool white_core : {false, true}) {
                cv::Mat high(720, 1280, CV_8UC3, cv::Scalar::all(0));
                const auto color = panelColor(runtime.armor, saturation);
                drawBar(high, quad[0] * 4.0f, quad[3] * 4.0f, 24.0f, color);
                drawBar(high, quad[1] * 4.0f, quad[2] * 4.0f, 24.0f, color);
                if (white_core) {
                    drawBar(high, quad[0] * 4.0f, quad[3] * 4.0f, 8.0f, cv::Scalar::all(255));
                    drawBar(high, quad[1] * 4.0f, quad[2] * 4.0f, 8.0f, cv::Scalar::all(255));
                }
                cv::Mat image;
                cv::resize(high, image, cv::Size(320, 180), 0.0, 0.0, cv::INTER_AREA);
                const auto detected = detectArmor(image, runtime.armor);
                check(detected.found && detected.corners.size() == 4,
                      "正视及透视四边形的两根灯条获得四个端点");
                for (std::size_t i = 0; i < quad.size(); ++i)
                    check(cv::norm(quad[i] - detected.corners[i]) <= 2.0,
                          "图像灯条端点符合已知四边形位置");
                check(cv::norm(detected.pixel_center - expected_center[0]) <= 1.5,
                      "二维中心符合矩形中心的透视投影");
                const auto target = makeArmorTarget(detected, image.size(), runtime.camera_matrix,
                                                     runtime.dist_coeffs);
                check(target.valid && std::isfinite(target.bearing_error_rad) &&
                          std::isfinite(target.elevation_error_rad), "二维检测结果转换为有限视线角误差");
                ++observations;
            }
        }
    }
    cv::Mat image(180, 320, CV_8UC3, cv::Scalar::all(0));
    check(!detectArmor(image, runtime.armor).found, "空白图像没有 Armor 观测");
    drawBar(image, {110.0f, 55.0f}, {110.0f, 115.0f}, 6.0f, panelColor(runtime.armor));
    check(!detectArmor(image, runtime.armor).found, "单根灯条不能组成 Armor");
    image.setTo(cv::Scalar::all(0));
    drawBar(image, {110.0f, 55.0f}, {110.0f, 115.0f}, 6.0f, cv::Scalar::all(255));
    drawBar(image, {200.0f, 55.0f}, {200.0f, 115.0f}, 6.0f, cv::Scalar::all(255));
    check(!detectArmor(image, runtime.armor).found, "没有目标颜色的白色亮区不能组成 Armor");
    image.setTo(cv::Scalar::all(0));
    drawBar(image, {110.0f, 55.0f}, {110.0f, 115.0f}, 6.0f, cv::Scalar(0, 255, 0));
    drawBar(image, {200.0f, 55.0f}, {200.0f, 115.0f}, 6.0f, cv::Scalar(0, 255, 0));
    check(!detectArmor(image, runtime.armor).found, "目标颜色范围外的灯条不能组成 Armor");
    std::cout << "通过：" << runtime.armor.color << " 的 " << observations
              << " 组二维端点、透视中心和颜色负例\n";
}

// 世界坐标中的灯条平面保持固定，相机航向为从前向转向右侧的正角度。
cv::Vec3d worldToCamera(const cv::Vec3d& world, const cv::Vec3d& camera, double heading) {
    const auto delta = world - camera;
    return {std::cos(heading) * delta[0] - std::sin(heading) * delta[2], delta[1],
            std::sin(heading) * delta[0] + std::cos(heading) * delta[2]};
}

cv::Mat renderFixedPlane(const RuntimeConfig& runtime, const cv::Vec3d& camera, double heading,
                         double plane_z = 1.0, double half_width = 0.20, double half_height = 0.12,
                         double bar_half_width = 0.012) {
    cv::Mat high(720, 1280, CV_8UC3, cv::Scalar::all(0));
    cv::Mat matrix = runtime.camera_matrix.clone();
    matrix.row(0) *= 4.0;
    matrix.row(1) *= 4.0;
    for (double x : {-half_width, half_width}) {
        std::vector<cv::Point3d> points;
        for (const auto& world : {cv::Vec3d(x - bar_half_width, -half_height, plane_z),
                                  cv::Vec3d(x + bar_half_width, -half_height, plane_z),
                                  cv::Vec3d(x + bar_half_width, half_height, plane_z),
                                  cv::Vec3d(x - bar_half_width, half_height, plane_z)}) {
            const auto point = worldToCamera(world, camera, heading);
            if (point[2] <= 0.0) return cv::Mat(180, 320, CV_8UC3, cv::Scalar::all(0));
            points.emplace_back(point[0], point[1], point[2]);
        }
        std::vector<cv::Point2d> projected;
        cv::projectPoints(points, cv::Vec3d::all(0.0), cv::Vec3d::all(0.0), matrix,
                          runtime.dist_coeffs, projected);
        std::vector<cv::Point2f> vertices;
        for (const auto& point : projected) vertices.emplace_back(point);
        fillPolygon(high, vertices, panelColor(runtime.armor));
    }
    cv::Mat image;
    cv::resize(high, image, cv::Size(320, 180), 0.0, 0.0, cv::INTER_AREA);
    return image;
}

void checkFixedPlaneControl(const RuntimeConfig& runtime) {
    for (double initial_heading : {-0.25, 0.25}) {
        for (double initial_height : {-0.15, 0.15}) {
            cv::Vec3d camera(0.05, initial_height, 0.0);
            double heading = initial_heading;
            ArmorAiming aiming(runtime.flight.armor);
            aiming.reset(timeAt(20.0));
            FcCommand velocity;
            bool complete = false;
            for (int step = 1; step < runtime.flight.armor.timeout_seconds * runtime.communication.send_rate_hz; ++step) {
                const double dt = 1.0 / runtime.communication.send_rate_hz;
                const auto image = renderFixedPlane(runtime, camera, heading);
                const auto detected = detectArmor(image, runtime.armor);
                const auto target = makeArmorTarget(detected, image.size(), runtime.camera_matrix, runtime.dist_coeffs);
                check(target.valid, "固定世界平面投影经正式检测器得到二维中心观测");
                const auto command = aiming.update(target, timeAt(20.0 + step * dt));
                check(command.vx == 0.0f && command.vy == 0.0f &&
                          std::abs(command.vz) <= runtime.flight.max_vertical_speed_mps &&
                          std::abs(command.vyaw) <= runtime.flight.max_track_yaw_radps,
                      "二维闭环只使用限速 yaw 与升降");
                if (aiming.diagnostics().complete) {
                    const auto actual_center = projectedPoint(runtime,
                        worldToCamera({0.0, 0.0, 1.0}, camera, heading));
                    check(actual_center.valid, "固定平面的真实中心保持在画面内");
                    check(aiming.diagnostics().motion_settled &&
                              std::abs(actual_center.error_x_px) <= runtime.flight.armor.center_tolerance_px + 1.5f &&
                              std::abs(actual_center.error_y_px) <= runtime.flight.armor.center_tolerance_px + 1.5f,
                          "固定平面的真实中心低速进入画面中心区域");
                    complete = true;
                    break;
                }
                const double alpha = 1.0 - std::exp(-dt / 0.15);
                velocity.vz += static_cast<float>(alpha * (command.vz - velocity.vz));
                velocity.vyaw += static_cast<float>(alpha * (command.vyaw - velocity.vyaw));
                camera[1] += velocity.vz * dt;
                heading -= velocity.vyaw * dt;
            }
            check(complete && camera[0] == 0.05 && camera[2] == 0.0,
                  "四种初始角度与高度通过实际相机运动在超时前完成二维居中");
        }
    }
}

void checkTrackCenterPriority(const RuntimeConfig& runtime) {
    const auto& config = runtime.flight;
    const float desired_y = 180.0f * (0.5f + runtime.light_target_y_offset_ratio);
    const float guide_y = std::min(175.0f, desired_y + 12.0f);
    const float depth = std::max(config.front_observe_distance_m,
                                config.target_distance_m + 2.0f * config.distance_tolerance_m);
    auto guide = guideTarget(runtime, guide_y, depth);
    guide.ellipse_axis_ratio = config.preferred_ellipse_axis_ratio * 0.70f;
    const auto observe = [&](cv::Point2f pixel) {
        ArmorResult result;
        result.found = true;
        result.pixel_center = pixel;
        return makeArmorTarget(result, cv::Size(320, 180), runtime.camera_matrix, runtime.dist_coeffs);
    };
    const auto above = observe({185.0f, 60.0f});
    const auto centered = observe({160.0f, 90.0f});
    const auto below = observe({185.0f, 120.0f});
    check(above.valid && centered.valid && below.valid && guide.valid,
          "中心优先级使用实际相机标定换算的像素观测");

    FcState fc;
    fc.heartbeat_valid = fc.height_valid = fc.optical_flow_distance_valid = true;
    fc.local_position_valid = fc.heading_valid = true;
    fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
    FlightStateMachine priority(config), guide_only(config);
    ArmorAiming expected_center(config.armorAimConfig());
    expected_center.reset(timeAt(80.0));
    priority.update(fc, guide, timeAt(80.0));
    guide_only.update(fc, guide, timeAt(80.0));
    FcCommand guide_command;
    const auto step = [&](const ArmorTarget& armor, double seconds) {
        guide_command = guide_only.update(fc, guide, timeAt(seconds));
        const auto command = priority.update(fc, guide, timeAt(seconds), armor);
        const auto expected = expected_center.trackCenter(armor, timeAt(seconds));
        check(priority.state() == FlightState::Track,
              "尚未正对时保留引导灯观察状态");
        if (armor.valid) {
            const double radius_squared = guide.x_m * guide.x_m + guide.z_m * guide.z_m;
            const double translation = (guide.z_m * command.vy - guide.x_m * command.vx) / radius_squared;
            check(priority.diagnostics().shape_probe_active &&
                      std::abs(translation + command.vyaw - expected.vyaw) < 1e-6 &&
                      std::abs(command.vz - expected.vz) < 1e-6,
                  "尚未正对时圆周修正继续执行，框口中心反馈同时控制视线和高度");
        }
        check(std::abs(command.vz) <= config.max_vertical_speed_mps &&
                  std::abs(command.vyaw) <= config.max_track_yaw_radps,
              "中心修正遵守垂直和偏航速度上限");
        check(!priority.diagnostics().armor_switch_distance_reached &&
                  !priority.passageCommitted(),
              "中心反馈不跳过大致正面对框及穿越条件");
        return command;
    };
    auto command = step(above, 80.05);
    check(guide_command.vz > 0.0f && command.vz < 0.0f && command.vyaw < 0.0f,
          "首个有效框口观测立即向右转动并上升，无须等待距离或稳定时间");
    command = step(centered, 80.10);
    check(command.vz > 0.0f, "向画面下方经过中心时继续制动原来的上升运动");
    for (int frame = 1; frame <= 4; ++frame)
        command = step(centered, 80.10 + frame * 0.05);
    check(command.vz == 0.0f && guide_command.vz > 0.0f && priority.diagnostics().shape_probe_active,
          "框口中心稳定但轴比不足时继续正面修正，升降保持中心反馈");
    command = step(below, 80.35);
    check(command.vz > 0.0f && command.vyaw < 0.0f, "框口位于右下方时向右转动并下降");
    command = step({}, 80.40);
    check(std::abs(command.vz - guide_command.vz) < 1e-6f &&
              std::abs(command.vyaw - guide_command.vyaw) < 1e-6f,
          "当帧框口不可见时立即恢复引导灯的高度和偏航反馈");
    command = step(above, 80.45);
    ArmorAiming fresh(config.armorAimConfig());
    fresh.reset(timeAt(80.45));
    const auto fresh_command = fresh.trackCenter(above, timeAt(80.45));
    const double recovered_translation = (guide.z_m * command.vy - guide.x_m * command.vx) /
        (guide.x_m * guide.x_m + guide.z_m * guide.z_m);
    check(command.vz < 0.0f && std::abs(command.vz - fresh_command.vz) < 1e-6f &&
              std::abs(recovered_translation + command.vyaw - fresh_command.vyaw) < 1e-6f,
          "框口重新出现后重新建立中心滤波并采用当前方向");
    command = step(below, 80.50);
    check(command.vz > 0.0f, "框口越过画面中心后立即采用下降方向");
    command = step(above, 80.50 + config.armor.timeout_seconds + 1.0);
    check(command.vz < 0.0f && command.vyaw < 0.0f,
          "引导灯跟踪阶段的中心控制不受后续调整计时影响");

    const auto near_guide = guideTarget(runtime, guide_y, config.target_distance_m);
    const double near_start = 81.55 + config.armor.timeout_seconds;
    for (int i = 0; i < 80 && priority.state() == FlightState::Track; ++i)
        priority.update(fc, near_guide, timeAt(near_start + i * 0.05), above);
    check(priority.state() == FlightState::ArmorAlign &&
              !priority.diagnostics().armor.timed_out &&
              priority.diagnostics().armor.elapsed_seconds == 0.0f,
          "正面条件成立时立即进入中心调整并开始该阶段计时");
}

void checkSearchAndGuideLossPriority(const RuntimeConfig& runtime) {
    const auto& config = runtime.flight;
    ArmorResult result;
    result.found = true;
    result.pixel_center = {195.0f, 55.0f};
    const auto above = makeArmorTarget(result, {320, 180}, runtime.camera_matrix, runtime.dist_coeffs);
    result.pixel_center = {125.0f, 125.0f};
    const auto below = makeArmorTarget(result, {320, 180}, runtime.camera_matrix, runtime.dist_coeffs);
    check(above.valid && below.valid, "搜索与丢失恢复使用标定相机的真实像素射线");
    FcState fc;
    fc.heartbeat_valid = fc.height_valid = fc.optical_flow_distance_valid = true;
    fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
    FlightStateMachine searching(config);
    searching.update(fc, {}, timeAt(110.0));
    check(searching.state() == FlightState::Search && searching.needsArmorObservation(),
          "搜索阶段持续获取框口观测");
    fc.height_m = config.flight_height_m + 2.0f * config.height_tolerance_m;
    auto command = searching.update(fc, {}, timeAt(110.05), above);
    check(searching.state() == FlightState::Search && command.vx == 0.0f && command.vy == 0.0f &&
              command.vyaw < 0.0f && command.vz < 0.0f,
          "搜索阶段首个框口观测立即覆盖搜索旋转和高度修正");
    command = searching.update(fc, {}, timeAt(110.10));
    check(command.vyaw == config.max_search_yaw_radps && command.vz == config.max_vertical_speed_mps,
          "搜索阶段框口丢失当帧恢复旋转与搜索高度");
    command = searching.update(fc, {}, timeAt(110.15), below);
    ArmorAiming fresh(config.armorAimConfig());
    fresh.reset(timeAt(110.15));
    const auto expected = fresh.trackCenter(below, timeAt(110.15));
    check(command.vyaw > 0.0f && command.vz > 0.0f &&
              std::abs(command.vyaw - expected.vyaw) < 1e-6f &&
              std::abs(command.vz - expected.vz) < 1e-6f,
          "搜索重获框口使用新观测，不沿用丢失前的中心运动");
    const float depth = config.target_distance_m + 1.0f;
    const VisionTarget guide{true, config.guide_ray_x * depth, config.guide_ray_y * depth, depth, 0.4f};
    command = searching.update(fc, guide, timeAt(110.20), above);
    check(searching.state() == FlightState::Track && searching.diagnostics().shape_probe_active &&
              command.vyaw < 0.0f && command.vz < 0.0f,
          "搜索发现尚未正对的引导灯后，当帧执行圆周及框口中心修正");
    command = searching.update(fc, {}, timeAt(110.25), above);
    check(searching.state() == FlightState::Track && command.vyaw < 0.0f && command.vz < 0.0f,
          "引导灯刚丢失时当前框口继续决定偏航与升降");
    const double guide_expired = 110.20 + config.target_loss_hold_seconds + 0.05;
    command = searching.update(fc, {}, timeAt(guide_expired), above);
    check(searching.state() == FlightState::Track && searching.needsArmorObservation() &&
              command.vx == 0.0f && command.vy == 0.0f && command.vyaw < 0.0f && command.vz < 0.0f &&
              !searching.diagnostics().armor_switch_distance_reached && !searching.passageCommitted(),
          "引导灯历史超时后仍采用当前框口居中，并停止距离与穿越确认");
    command = searching.update(fc, {}, timeAt(guide_expired + 0.05));
    check(searching.state() == FlightState::Search && command.vx == 0.0f && command.vy == 0.0f &&
              command.vz == 0.0f && command.vyaw == 0.0f,
          "两种视觉都不可用且引导灯超时后返回搜索");

    fc.height_m = config.flight_height_m;
    FlightStateMachine timeout(config);
    timeout.update(fc, {}, timeAt(130.0));
    command = timeout.update(fc, {}, timeAt(130.0 + config.search_timeout_seconds + 0.01), above);
    check(timeout.state() == FlightState::Land && command.vyaw == 0.0f && command.vz == 0.0f,
          "搜索阶段即使框口有效仍遵守搜索总超时");
}

void checkEarlyFrontTransitions(const RuntimeConfig& runtime) {
    auto config = runtime.flight;
    config.front_stable_seconds = 30.0f;
    FcState fc;
    fc.heartbeat_valid = fc.height_valid = fc.optical_flow_distance_valid = true;
    fc.local_position_valid = fc.heading_valid = true;
    fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
    const auto outside = projectedPoint(runtime, {0.20, -0.18, 1.0});
    check(outside.valid && std::abs(outside.error_y_px) > config.armor.center_tolerance_px,
          "提前正面判定使用尚未居中的真实像素投影");
    const VisionTarget front{true, 0.0f, 0.0f, config.target_distance_m + 1.0f, 0.95f};
    auto oblique = front;
    oblique.ellipse_axis_ratio = config.preferred_ellipse_axis_ratio - 0.10f;
    FlightStateMachine early(config);
    early.update(fc, front, timeAt(140.0));
    auto command = early.update(fc, front, timeAt(140.05), outside);
    check(early.state() == FlightState::ArmorAlign && command.vx == 0.0f && command.vy == 0.0f &&
              command.vyaw < 0.0f && command.vz < 0.0f,
          "提前识别框口且当前引导灯足够正面时，当帧进入居中且无需等待距离或稳定时间");

    FlightStateMachine correcting(config);
    correcting.update(fc, oblique, timeAt(141.0));
    command = correcting.update(fc, oblique, timeAt(141.05), outside);
    check(correcting.state() == FlightState::Track && correcting.diagnostics().shape_probe_active &&
              !correcting.passageCommitted() && command.vz < 0.0f,
          "提前识别但未正对时继续正面修正，不能直接前飞");

    const auto frontal_bars = projectedFrame(runtime, {0.0, 0.20, 0.0});
    const auto oblique_bars = projectedFrame(runtime, {0.0, 0.80, 0.0});
    const auto large_oblique_bars = projectedFrame(runtime, {0.0, 0.80, 0.0}, 0.50f);
    const auto uncertain_direction = projectedFrame(runtime, {0.0, 0.610865238, 0.0});
    const auto uncertain_bars = projectedFrame(runtime, {0.0, 0.0, 0.0}, 1.0f, false);
    const auto tiny_bars = projectedFrame(runtime, {0.0, 0.0, 0.0}, 8.0f);
    check(frontal_bars.valid && frontal_bars.front_geometry_valid,
          "清晰矩形投影提供有效的正面方向观测");
    check(frontal_bars.front_axis_ratio >= config.preferred_ellipse_axis_ratio,
          "正面矩形投影达到配置的正面评分要求");
    check(oblique_bars.valid && (!oblique_bars.front_geometry_valid ||
              oblique_bars.front_axis_ratio < config.preferred_ellipse_axis_ratio),
          "中等尺寸的明显斜视投影不能提供正面放行依据");
    check(large_oblique_bars.valid && large_oblique_bars.front_geometry_valid &&
              large_oblique_bars.front_axis_ratio_upper < config.preferred_ellipse_axis_ratio - 0.02f,
          "大尺寸的可靠斜视投影给出整个区间均低于门槛的正面评分");
    check(uncertain_direction.valid && uncertain_direction.front_geometry_valid &&
              uncertain_direction.front_axis_ratio < config.preferred_ellipse_axis_ratio &&
              uncertain_direction.front_axis_ratio_upper >= config.preferred_ellipse_axis_ratio,
          "端点误差区间跨越门槛时，当前方向不能独立确定");
    check(uncertain_bars.valid && !uncertain_bars.front_geometry_valid,
          "灯条方向不可靠时不提供正面证据");
    check(tiny_bars.valid && !tiny_bars.front_geometry_valid,
          "端点仅相隔数个像素时，正面方向无法可靠确定");
    FlightStateMachine bars_only(config);
    bars_only.update(fc, {}, timeAt(142.0));
    command = bars_only.update(fc, {}, timeAt(142.05), frontal_bars);
    check(bars_only.state() == FlightState::ArmorAlign && !bars_only.passageCommitted(),
          "可靠灯条独立证明大致正面时，无需引导灯或目标距离即可进入居中");
    FlightStateMachine uncertain(config);
    uncertain.update(fc, {}, timeAt(143.0));
    uncertain.update(fc, {}, timeAt(143.05), uncertain_bars);
    check(uncertain.state() != FlightState::ArmorAlign && uncertain.state() != FlightState::FlyForward,
          "方向不可靠的灯条不能单独放行穿越准备");
    FlightStateMachine first_uncertain(config);
    first_uncertain.update(fc, {}, timeAt(143.20));
    first_uncertain.update(fc, {}, timeAt(143.25), uncertain_direction);
    check(first_uncertain.state() != FlightState::ArmorAlign &&
              first_uncertain.state() != FlightState::FlyForward,
          "跨门槛的方向区间不能用于首次放行");
    FlightStateMachine bar_override(config);
    bar_override.update(fc, oblique, timeAt(144.0));
    bar_override.update(fc, oblique, timeAt(144.05), frontal_bars);
    check(bar_override.state() == FlightState::ArmorAlign,
          "任一当前可靠正面来源成立即可开始居中");
    FlightStateMachine guide_override(config);
    guide_override.update(fc, front, timeAt(144.20));
    guide_override.update(fc, front, timeAt(144.25), large_oblique_bars);
    check(guide_override.state() == FlightState::ArmorAlign,
          "当前引导灯正面评分成立时可独立提供正面依据");

    FlightStateMachine continuity(config);
    continuity.update(fc, front, timeAt(145.0));
    continuity.update(fc, front, timeAt(145.05), outside);
    auto near_threshold = front;
    near_threshold.ellipse_axis_ratio = config.preferred_ellipse_axis_ratio - 0.01f;
    FlightStateMachine first_below(config);
    first_below.update(fc, near_threshold, timeAt(144.50));
    first_below.update(fc, near_threshold, timeAt(144.55), outside);
    check(first_below.state() == FlightState::Track,
          "首次方向评分仍需达到完整门槛，不能使用保持阶段的回差放行");
    continuity.update(fc, near_threshold, timeAt(145.10), outside);
    check(continuity.state() == FlightState::ArmorAlign,
          "已有连续正面证据时阈值附近的小幅抖动不重启调整");
    FlightStateMachine interval_continuity(config);
    interval_continuity.update(fc, front, timeAt(144.70));
    interval_continuity.update(fc, front, timeAt(144.75), outside);
    interval_continuity.update(fc, {}, timeAt(144.80), uncertain_direction);
    check(interval_continuity.state() == FlightState::ArmorAlign,
          "当前方向区间无法确定时，仅按连续框与世界视线延续已有正面证据");
    for (int frame = 1; frame <= 8; ++frame)
        continuity.update(fc, {}, timeAt(145.10 + frame * 0.05), outside);
    check(continuity.state() == FlightState::ArmorAlign,
          "同一框持续可见且世界视线不变时，短暂缺少方向来源仍保持正面证据");
    auto rotated_fc = fc;
    rotated_fc.heading_rad = 0.25f;
    const auto rotated_view = projectedPoint(runtime, worldToCamera({0.20, -0.18, 1.0},
                                                                   {0.0, 0.0, 0.0}, 0.25));
    continuity.update(rotated_fc, {}, timeAt(145.55), rotated_view);
    check(continuity.state() == FlightState::ArmorAlign,
          "原地转向框中心时航向与视线角相互补偿，世界视线不变可延续证据");
    const auto changed_view = projectedPoint(runtime, {0.70, -0.18, 1.0});
    continuity.update(fc, {}, timeAt(145.60), changed_view);
    check(continuity.state() == FlightState::Track && !continuity.passageCommitted(),
          "世界视线变化超过正面证据角余量时返回正面修正");

    FlightStateMachine denied(config);
    denied.update(fc, front, timeAt(146.0));
    denied.update(fc, front, timeAt(146.05), outside);
    denied.update(fc, oblique, timeAt(146.10), outside);
    check(denied.state() == FlightState::Track && denied.diagnostics().shape_probe_active,
          "当前明确不正的方向观测撤销已有证据并恢复圆周修正");
    FlightStateMachine denied_by_bars(config);
    denied_by_bars.update(fc, front, timeAt(146.20));
    denied_by_bars.update(fc, front, timeAt(146.25), outside);
    denied_by_bars.update(fc, {}, timeAt(146.30), large_oblique_bars);
    check(denied_by_bars.state() == FlightState::Track && !denied_by_bars.passageCommitted(),
          "可靠灯条明确显示不正时撤销旧证据，不直接进入穿越");
    FlightStateMachine stale(config);
    stale.update(fc, front, timeAt(147.0));
    stale.update(fc, front, timeAt(147.05), outside);
    stale.update(fc, {}, timeAt(147.05 + config.armor.max_sample_gap_seconds + 0.01), outside);
    check(stale.state() == FlightState::Track && !stale.passageCommitted(),
          "框口观测间隔超出有效范围后不能沿用旧正面证据");
    FlightStateMachine missing_heading(config);
    missing_heading.update(fc, front, timeAt(148.0));
    missing_heading.update(fc, front, timeAt(148.05), outside);
    auto unknown_heading = fc;
    unknown_heading.heading_valid = false;
    missing_heading.update(unknown_heading, {}, timeAt(148.10), outside);
    check(missing_heading.state() != FlightState::ArmorAlign &&
              missing_heading.state() != FlightState::FlyForward,
          "航向无效时不能在缺少当前方向来源的情况下延续旧正面证据");
}

// 测试场景给定框宽 0.22 米、高 0.14 米、相机到机尾 0.08 米，不代表实机尺寸。
void checkRenderedPassage(const RuntimeConfig& supplied, double passage_seconds, bool should_clear) {
    RuntimeConfig runtime = supplied;
    runtime.flight.advance_duration_seconds = static_cast<float>(passage_seconds);
    constexpr double plane_z = 0.40;
    constexpr double half_width = 0.11;
    constexpr double half_height = 0.07;
    constexpr double camera_to_tail = 0.08;
    const double dt = 1.0 / runtime.communication.send_rate_hz;
    FlightStateMachine machine(runtime.flight);
    ArmorTracker tracker;
    cv::Vec3d camera(0.0, 0.0, 0.0), speed(0.0, 0.0, 0.0);
    double heading = 0.0, heading_speed = 0.0;
    double committed_at = 0.0, backward_z = 0.0, land_z = 0.0;
    bool committed = false, backward = false, landed = false, crossed = false;
    bool tail_cleared_before_backward = false, observation_lost_after_commit = false;
    int observations = 0;
    FcCommand command;
    for (int step = 0; step < 1200 && machine.state() != FlightState::Finished; ++step) {
        const double seconds = step * dt;
        const auto image = renderFixedPlane(runtime, camera, heading, plane_z, half_width, half_height, 0.006);
        const bool observing = machine.needsArmorObservation();
        const auto detected = observing
            ? tracker.detect(image, runtime.armor, timeAt(160.0 + seconds),
                              runtime.flight.armor.max_sample_gap_seconds)
            : detectArmor(image, runtime.armor);
        if (!observing) tracker.reset();
        const auto observation = makeArmorTarget(detected, image.size(), runtime.camera_matrix,
                                                 runtime.dist_coeffs);
        if (observation.valid) ++observations;
        if (committed && !observation.valid) observation_lost_after_commit = true;
        FcState fc;
        fc.heartbeat_valid = fc.height_valid = fc.optical_flow_distance_valid = true;
        fc.local_position_valid = fc.heading_valid = true;
        fc.height_m = fc.optical_flow_distance_m = static_cast<float>(runtime.flight.flight_height_m - camera[1]);
        fc.local_x_m = static_cast<float>(camera[2]);
        fc.local_y_m = static_cast<float>(camera[0]);
        fc.local_z_m = static_cast<float>(camera[1] - runtime.flight.flight_height_m);
        fc.local_vx_mps = static_cast<float>(speed[2]);
        fc.local_vy_mps = static_cast<float>(speed[0]);
        fc.local_vz_mps = static_cast<float>(speed[1]);
        fc.heading_rad = static_cast<float>(std::fmod(heading + 2.0 * CV_PI, 2.0 * CV_PI));
        VisionTarget guide;
        if (machine.state() == FlightState::Takeoff || machine.state() == FlightState::Track ||
            machine.state() == FlightState::Search || machine.state() == FlightState::ArmorAlign) {
            const auto point = worldToCamera({0.0, 0.10, plane_z}, camera, heading);
            if (point[2] > 0.0) {
                const float ratio = static_cast<float>(std::abs(std::cos(heading) * point[2] +
                    std::sin(heading) * point[0]) / cv::norm(point));
                guide = {true, static_cast<float>(point[0]), static_cast<float>(point[1]),
                         static_cast<float>(point[2]), ratio};
            }
        }
        const auto previous = machine.state();
        command = machine.update(fc, guide, timeAt(160.0 + seconds),
                                  observing ? observation : ArmorTarget{});
        check(machine.state() != FlightState::Failsafe, "真实投影与连续运动反馈保持控制状态有效");
        check(std::abs(command.vx) <= runtime.flight.max_forward_speed_mps + 1e-6f &&
                  std::abs(command.vy) <= runtime.flight.max_lateral_speed_mps + 1e-6f &&
                  std::abs(command.vz) <= runtime.flight.max_vertical_speed_mps + 1e-6f &&
                  std::abs(command.vyaw) <= runtime.flight.max_track_yaw_radps + 1e-6f,
              "渲染闭环的各方向运动指令遵守配置上限");
        if (!committed && machine.passageCommitted()) {
            committed = true;
            committed_at = seconds;
            check(observation.valid && observation.area_ratio >= runtime.flight.armor_pass_area_ratio,
                  "正式检测器观测到足够大的框后开始计时");
        }
        if (previous == FlightState::FlyForward && machine.state() == FlightState::FlyBackward) {
            check(committed && seconds - committed_at + 1e-6 >= passage_seconds,
                  "穿越计时从面积确认时开始，达到配置时间后才后退");
            backward = true;
            backward_z = camera[2];
            tail_cleared_before_backward = camera[2] - camera_to_tail * std::cos(heading) > plane_z;
        }
        if (machine.state() == FlightState::Land && !landed) {
            landed = true;
            land_z = camera[2];
        }
        const double alpha = 1.0 - std::exp(-dt / 0.15);
        const cv::Vec3d requested(-command.vx * std::sin(heading) - command.vy * std::cos(heading),
                                  command.vz,
                                  -command.vx * std::cos(heading) + command.vy * std::sin(heading));
        speed += alpha * (requested - speed);
        heading_speed += alpha * (-command.vyaw - heading_speed);
        const double previous_z = camera[2];
        camera += speed * dt;
        heading += heading_speed * dt;
        if (previous_z <= plane_z && camera[2] > plane_z) {
            crossed = true;
            check(std::abs(camera[0]) + 0.04 < half_width &&
                      std::abs(camera[1]) + 0.03 < half_height,
                  "测试场景中的飞行器包络经过框口内部");
        }
    }
    check(committed && backward && landed && machine.state() == FlightState::Finished && command.land_done,
          "正式检测、前飞、实测位移后退与降落组成完整流程");
    check(observations >= 8, "穿越计时使用多次正式图像检测观测");
    const double retreat = backward_z - land_z;
    check(std::abs(retreat - runtime.flight.retreat_distance_m) <=
              std::min(runtime.flight.distance_tolerance_m, runtime.flight.retreat_distance_m * 0.10f) + 0.01,
          "渲染场景中的实际后退距离达到配置要求");
    if (should_clear) {
        check(crossed && tail_cleared_before_backward &&
                  land_z - camera_to_tail * std::cos(heading) > plane_z && observation_lost_after_commit,
              "足够计时时长下，机尾穿过后才后退，后退完成仍留在框后并正常降落");
    } else {
        check(!tail_cleared_before_backward,
              "过短计时时长的反例揭示面积阈值不能独立保证机尾通过");
    }
    std::cout << "通过：实际灯条渲染穿越，计时时长=" << passage_seconds
              << " 秒，开始后退位置=" << backward_z << " 米，降落位置=" << land_z
              << " 米，框面=" << plane_z << " 米，机尾通过=" << tail_cleared_before_backward << '\n';
}

// 固定引导灯平面，通过世界坐标中的飞行器运动验证圆周调整和轴比反向闭环。
void checkGuideOrbit(const RuntimeConfig& runtime) {
    const auto& config = runtime.flight;
    for (double initial_yaw : {-0.65, 0.65}) {
        double yaw = initial_yaw;
        const double initial_x = config.guide_ray_x * config.target_distance_m;
        const double initial_z = config.target_distance_m;
        double position_x = -(initial_x * std::cos(yaw) - initial_z * std::sin(yaw));
        double position_z = -(initial_x * std::sin(yaw) + initial_z * std::cos(yaw));
        double position_y = -config.guide_ray_y * initial_z;
        const double initial_y = position_y;
        FcState fc;
        fc.heartbeat_valid = fc.height_valid = fc.optical_flow_distance_valid = true;
        fc.local_position_valid = fc.heading_valid = true;
        FlightStateMachine machine(config);
        FcCommand velocity;
        bool completed = false, orbited = false, reversed = false;
        for (int i = 0; i < 600; ++i) {
            const double dt = 1.0 / runtime.communication.send_rate_hz;
            const double cosine = std::cos(yaw), sine = std::sin(yaw);
            const double x = -position_x * cosine - position_z * sine;
            const double z = position_x * sine - position_z * cosine;
            const double y = -position_y;
            check(z > 0.0, "圆周运动期间引导灯保持在相机前方");
            const double length = std::sqrt(x * x + y * y + z * z);
            const float ratio = static_cast<float>(std::clamp(
                std::abs((sine * x + cosine * z) / length), 0.0, 1.0));
            const VisionTarget target{true, static_cast<float>(x), static_cast<float>(y), static_cast<float>(z), ratio};
            const auto armor = projectedPoint(runtime,
                worldToCamera({0.0, -0.10, 0.0}, {position_x, position_y, position_z}, -yaw));
            fc.height_m = fc.optical_flow_distance_m = static_cast<float>(
                config.flight_height_m - (position_y - initial_y));
            // 将同一运动模型的位置和航向转换为飞控 NED 遥测。
            fc.local_x_m = static_cast<float>(position_z);
            fc.local_y_m = static_cast<float>(position_x);
            fc.local_z_m = static_cast<float>(position_y);
            const double heading = std::remainder(-yaw, 2.0 * CV_PI);
            fc.heading_rad = static_cast<float>(heading < 0.0 ? heading + 2.0 * CV_PI : heading);
            const auto command = machine.update(fc, target, timeAt(30.0 + i * dt), armor);
            const auto& diagnostics = machine.diagnostics();
            if (machine.state() == FlightState::ArmorAlign || machine.state() == FlightState::FlyForward) {
                check(armor.valid && ratio >= config.preferred_ellipse_axis_ratio,
                      "圆周调整在当前正面轴比和框口可见满足时完成，无需等待距离或历史均值");
                check(!diagnostics.shape_probe_active && command.vx == 0.0f && command.vy == 0.0f,
                      "正面成立当帧直接使用框口居中控制");
                completed = true;
                break;
            }
            check(machine.state() == FlightState::Track, "圆周运动学验证保持有效跟踪");
            if (diagnostics.shape_probe_active) {
                orbited = orbited || diagnostics.shape_probe_angular_speed_radps > 0.0f;
                reversed = reversed || diagnostics.shape_probe_direction < 0;
                const double translation_rate = (z * command.vy - x * command.vx) / (x * x + z * z);
                check(std::abs(translation_rate - diagnostics.shape_probe_direction *
                               diagnostics.shape_probe_angular_speed_radps) < 1e-5,
                      "圆周实际输出保持切向速度与角速度对应");
            }
            const float alpha = static_cast<float>(1.0 - std::exp(-dt / 0.15));
            velocity.vx += alpha * (command.vx - velocity.vx);
            velocity.vy += alpha * (command.vy - velocity.vy);
            velocity.vz += alpha * (command.vz - velocity.vz);
            velocity.vyaw += alpha * (command.vyaw - velocity.vyaw);
            position_x += (velocity.vx * sine - velocity.vy * cosine) * dt;
            position_z += (-velocity.vx * cosine - velocity.vy * sine) * dt;
            position_y += velocity.vz * dt;
            yaw += velocity.vyaw * dt;
        }
        check(completed && orbited, "两个初始观察方向均通过圆周运动完成正面调整");
        if (initial_yaw < 0.0) check(reversed, "轴比下降的方向通过反向圆周运动恢复正面观察");
    }
}
}  // namespace

int main() {
    RuntimeConfig config;
    check(loadRuntimeConfig("config/fly_config.yaml", "config/camera_config.yaml",
                             "config/armor_config.yaml", config), "加载正式程序共用配置");
    checkTrackCenterPriority(config);
    checkSearchAndGuideLossPriority(config);
    checkEarlyFrontTransitions(config);
    checkGuideOrbit(config);
    const float desired_y = 180.0f * (0.5f + config.light_target_y_offset_ratio);
    const auto guide = guideTarget(config, desired_y, config.flight.target_distance_m);
    check(guide.valid && std::abs(guide.x_m / guide.z_m - config.flight.guide_ray_x) < 1e-6f &&
              std::abs(guide.y_m / guide.z_m - config.flight.guide_ray_y) < 1e-6f,
          "引导灯目标像素保持标定射线");
    check(config.flight.armor.max_vertical_speed_mps == config.flight.max_vertical_speed_mps &&
              config.flight.armor.max_yaw_radps == config.flight.max_track_yaw_radps,
          "二维 Armor 控制复用垂直和偏航速度上限");
    FcState fc;
    fc.heartbeat_valid = fc.height_valid = fc.optical_flow_distance_valid = true;
    fc.local_position_valid = fc.heading_valid = true;
    fc.height_m = fc.optical_flow_distance_m = config.flight.flight_height_m;
    FcState ground = fc;
    ground.height_m = 0.0f;
    ground.optical_flow_distance_m = 0.05f;
    FlightStateMachine takeoff(config.flight);
    check(takeoff.update(ground, guide, timeAt(0.0)).vz < 0.0f && takeoff.state() == FlightState::Takeoff,
          "看见引导灯仍继续完成起飞高度");

    const auto initial = guideTarget(config, 90.0f, 1.0f);
    FlightStateMachine approach(config.flight);
    approach.update(fc, initial, timeAt(0.0));
    const auto approach_command = approach.update(fc, initial, timeAt(0.05));
    const float error_y = initial.y_m - config.flight.guide_ray_y * initial.z_m;
    const float depth_rate = approach_command.vx - approach_command.vyaw * initial.x_m;
    const float error_rate = -approach_command.vz - config.flight.guide_ray_y * depth_rate;
    check(error_y * error_rate < 0.0f, "接近与升降共同减小引导灯垂直误差");
    const auto aligned = guideTarget(config, desired_y, 1.0f);
    FlightStateMachine ray_machine(config.flight);
    ray_machine.update(fc, aligned, timeAt(0.0));
    const auto ray_command = ray_machine.update(fc, aligned, timeAt(0.05));
    const float ray_depth_rate = ray_command.vx - ray_command.vyaw * aligned.x_m;
    const float horizontal_rate = ray_command.vy + ray_command.vyaw * aligned.z_m -
                                  config.flight.guide_ray_x * ray_depth_rate;
    check(std::abs(horizontal_rate) < 1e-5f, "接近时保持引导灯目标水平射线");

    auto offset_guide = guide;
    offset_guide.x_m += 0.10f;
    FlightStateMachine machine(config.flight);
    machine.update(fc, offset_guide, timeAt(1.0));
    double seconds = 1.0;
    for (int i = 0; i < 40; ++i) {
        seconds += 0.05;
        machine.update(fc, offset_guide, timeAt(seconds));
    }
    check(machine.state() == FlightState::Track && machine.diagnostics().front_alignment_complete,
          "轴比稳定与引导灯中心位置分开判定，Armor 不可见时保持跟踪");
    ArmorResult right_above;
    right_above.found = true;
    right_above.pixel_center = {185.0f, 65.0f};
    const auto visible = makeArmorTarget(right_above, cv::Size(320, 180), config.camera_matrix, config.dist_coeffs);
    seconds += 0.05;
    auto command = machine.update(fc, offset_guide, timeAt(seconds), visible);
    check(machine.state() == FlightState::ArmorAlign && command.vx == 0.0f && command.vy == 0.0f &&
              command.vyaw < 0.0f && command.vz < 0.0f,
          "Armor 可见时允许偏离引导灯目标中心进入二维调整");
    const auto ray = centerRay(config);
    const auto centered = projectedPoint(config, {ray.x, ray.y, 1.0});
    check(centered.valid && std::abs(centered.bearing_error_rad) < 1e-6f &&
              std::abs(centered.elevation_error_rad) < 1e-6f, "标定主点偏移下画面中心具有零视线角误差");
    for (int frame = 0; frame < 20 && machine.state() == FlightState::ArmorAlign; ++frame) {
        seconds += 0.05;
        command = machine.update(fc, {}, timeAt(seconds), centered);
        if (frame == 0)
            check(machine.state() == FlightState::ArmorAlign, "首次中心观测保留减速与运动确认");
    }
    check(machine.state() == FlightState::FlyForward && command.vx == 0.0f,
          "中心运动条件通过短窗口确认后从零前飞速度起步");

    checkFixedPlaneControl(config);
    checkQuadrilateralDetection(config);
    RuntimeConfig red = config;
    red.armor.color = "red";
    checkQuadrilateralDetection(red);
    checkRenderedPassage(config, 1.5, true);
    checkRenderedPassage(config, 0.05, false);
    std::cout << "通过：固定世界平面二维闭环、引导灯圆周、运动预测与短窗口中心确认\n";
}
