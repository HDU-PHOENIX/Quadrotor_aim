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
                           float depth = 1.0f, bool reliable = true, cv::Point2f center_ray = {}) {
    const std::vector<cv::Point3f> rectangle{{-0.20f, -0.12f, 0.0f}, {0.20f, -0.12f, 0.0f},
                                            {0.20f, 0.12f, 0.0f}, {-0.20f, 0.12f, 0.0f}};
    ArmorResult result;
    result.found = true;
    result.bar_axes_reliable = reliable;
    cv::projectPoints(rectangle, rotation, cv::Vec3d(center_ray.x * depth, center_ray.y * depth, depth),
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
                const auto forward = makeArmorTarget(detected, image.size(), runtime.camera_matrix,
                                                      runtime.dist_coeffs, 0.0f, false);
                check(forward.valid && !forward.front_geometry_valid && forward.orbit_hint == 0 &&
                          forward.center_ray == target.center_ray && forward.area_ratio == target.area_ratio &&
                          forward.error_x_px == target.error_x_px && forward.error_y_px == target.error_y_px &&
                          forward.bearing_error_rad == target.bearing_error_rad &&
                          forward.elevation_error_rad == target.elevation_error_rad,
                      "前飞跳过方向评估后，框口中心、面积和视线误差保持一致");
                ++observations;
            }
        }
    }
    cv::Mat image(180, 320, CV_8UC3, cv::Scalar::all(0));
    check(!detectArmor(image, runtime.armor).found, "空白图像没有 Armor 观测");
    drawBar(image, {110.0f, 55.0f}, {110.0f, 115.0f}, 6.0f, panelColor(runtime.armor));
    const auto single = detectArmor(image, runtime.armor);
    check(!single.found && single.single_bar_found, "一根清晰灯条只提供方向线索");
    const auto forward_single = makeArmorTarget(single, image.size(), runtime.camera_matrix,
                                                 runtime.dist_coeffs, 0.0f, false);
    check(!forward_single.valid && !forward_single.single_bar_valid, "前飞跳过单灯条方向计算");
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
                         double bar_half_width = 0.012, bool side_obstacles = false) {
    cv::Mat high(720, 1280, CV_8UC3, cv::Scalar::all(0));
    cv::Mat matrix = runtime.camera_matrix.clone();
    matrix.row(0) *= 4.0;
    matrix.row(1) *= 4.0;
    for (double x : {-half_width, half_width}) {
        // 从侧面观察时遮挡近侧灯条，接近正面后两侧灯条都可见。
        if (side_obstacles && x * camera[0] > 0.0 &&
            std::abs(camera[0]) > (plane_z - camera[2]) * std::tan(25.0 * CV_PI / 180.0)) continue;
        std::vector<cv::Point3d> points;
        for (const auto& world : {cv::Vec3d(x - bar_half_width, -half_height, plane_z),
                                  cv::Vec3d(x + bar_half_width, -half_height, plane_z),
                                  cv::Vec3d(x + bar_half_width, half_height, plane_z),
                                  cv::Vec3d(x - bar_half_width, half_height, plane_z)}) {
            const auto point = worldToCamera(world, camera, heading);
            if (point[2] <= 0.0) return cv::Mat(180, 320, CV_8UC3, cv::Scalar::all(0));
            points.emplace_back(point[0], point[1], point[2]);
        }
        // 框面附近整根灯条可能已在相机视场之外，避免在标定域外外推高次畸变。
        const auto outside = [&](double side) {
            return std::all_of(points.begin(), points.end(),
                               [side](const auto& p) { return side * p.x > p.z; });
        };
        if (outside(-1.0) || outside(1.0)) continue;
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
            const int frame_limit = static_cast<int>(std::ceil(30.0 * runtime.communication.send_rate_hz));
            for (int step = 1; step <= frame_limit; ++step) {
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
                  "四种初始角度与高度在三十秒运动学验证范围内完成二维居中");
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
    const auto above = observe({170.0f, 80.0f});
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
        check(priority.state() == FlightState::ArmorAlign,
              "完整框口可见后保持中心调整状态");
        if (armor.valid && !priority.diagnostics().shape_probe_active) {
            check(command.vx == 0.0f &&
                      (armor.error_x_px == 0.0f ? command.vy == 0.0f : command.vy * armor.error_x_px < 0.0f) &&
                      std::abs(command.vyaw - expected.vyaw) < 1e-6 &&
                      std::abs(command.vz - expected.vz) < 1e-6,
                  "非绕行期间根据框中心控制横移、高度与偏航");
        }
        check(std::abs(command.vz) <= config.max_vertical_speed_mps &&
                  std::abs(command.vyaw) <= config.max_track_yaw_radps,
              "中心修正遵守垂直和偏航速度上限");
        check(!priority.diagnostics().armor_switch_distance_reached &&
                  !priority.passageCommitted(),
              "中心反馈不跳过稳定确认及穿越面积条件");
        return command;
    };
    auto command = step(above, 80.05);
    check(guide_command.vz > 0.0f && command.vz < 0.0f && command.vyaw < 0.0f,
          "首个有效框口观测立即向右转动并上升，无须等待距离或稳定时间");
    command = step(centered, 80.10);
    check(command.vz > 0.0f, "向画面下方经过中心时继续制动原来的上升运动");
    command = step(below, 80.15);
    check(command.vz > 0.0f && command.vyaw < 0.0f, "框口位于右下方时向右转动并下降");
    command = step({}, 80.20);
    check(!priority.diagnostics().shape_probe_active && command.vx == 0.0f && command.vy == 0.0f &&
              command.vz == 0.0f && command.vyaw == 0.0f,
          "完整框口丢失一帧时暂停修正，避免立即切换到引导灯");
    command = step({}, 80.25);
    const double recovery_radial = guide.z_m * command.vx + guide.x_m * command.vy;
    check(priority.diagnostics().shape_probe_active && recovery_radial < 0.0 &&
              command.vz > 0.0f,
          "框口连续丢失两帧后恢复引导灯高度和圆周修正，距离过远时接近");
    command = step(above, 80.30);
    ArmorAiming fresh(config.armorAimConfig());
    fresh.reset(timeAt(80.30));
    const auto fresh_command = fresh.trackCenter(above, timeAt(80.30));
    const float depth_rate = command.vx - command.vyaw * guide.x_m;
    check(priority.diagnostics().shape_probe_active && command.vz < 0.0f &&
              std::abs(command.vz - fresh_command.vz + depth_rate * above.center_ray.y) < 1e-6f,
          "重新识别期间保持圆周，升降使用当前框口中心和深度变化");
    command = step(below, 80.35);
    check(command.vz > 0.0f, "框口越过画面中心后立即采用下降方向");
    for (double elapsed : {120.0, 1000010.0}) {
        command = priority.update(fc, guide, timeAt(80.05 + elapsed), above);
        check(priority.state() == FlightState::ArmorAlign && command.vx == 0.0f && command.vy < 0.0f &&
                  command.vz < 0.0f && command.vyaw < 0.0f && !priority.diagnostics().armor.target_lost,
              "反复切换观测来源并长时间等待后，当前框口仍提供中心修正");
    }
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
    check(searching.needsGuideObservation() && !searching.needsArmorObservation(),
          "起飞阶段只检测引导灯");
    searching.update(fc, {}, timeAt(110.0));
    check(searching.state() == FlightState::Search && searching.needsGuideObservation() &&
              searching.needsArmorObservation(), "搜索阶段同时检测引导灯和框口");
    fc.height_m = config.flight_height_m + 2.0f * config.height_tolerance_m;
    auto command = searching.update(fc, {}, timeAt(110.05), above);
    check(searching.state() == FlightState::ArmorAlign && command.vx == 0.0f && command.vy == 0.0f &&
              command.vyaw < 0.0f && command.vz < 0.0f,
          "搜索阶段首个完整框口观测立即进入中心调整并覆盖搜索旋转和高度修正");
    command = searching.update(fc, {}, timeAt(110.10));
    check(searching.state() == FlightState::ArmorAlign && command.vx == 0.0f && command.vy == 0.0f &&
              command.vyaw == 0.0f && command.vz == 0.0f,
          "中心调整期间两类视觉都不可见时等待重新识别");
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
    check(searching.state() == FlightState::ArmorAlign && !searching.diagnostics().shape_probe_active &&
              command.vx == 0.0f && command.vy == 0.0f &&
              command.vyaw < 0.0f && command.vz < 0.0f,
          "完整框口持续可见时，引导灯轴比不会重新启动圆周运动");
    command = searching.update(fc, {}, timeAt(110.25), above);
    check(searching.state() == FlightState::ArmorAlign && command.vyaw < 0.0f && command.vz < 0.0f,
          "引导灯刚丢失时当前框口继续决定偏航与升降");
    const double guide_expired = 110.20 + config.target_loss_hold_seconds + 0.05;
    command = searching.update(fc, {}, timeAt(guide_expired), above);
    check(searching.state() == FlightState::ArmorAlign && searching.needsArmorObservation() &&
              command.vx == 0.0f && command.vy == 0.0f && command.vyaw < 0.0f && command.vz < 0.0f &&
              !searching.diagnostics().armor_switch_distance_reached && !searching.passageCommitted(),
          "引导灯历史超时后仍采用当前框口居中，并停止距离与穿越确认");
    command = searching.update(fc, {}, timeAt(guide_expired + 0.05));
    check(searching.state() == FlightState::ArmorAlign && command.vx == 0.0f && command.vy == 0.0f &&
              command.vz == 0.0f && command.vyaw == 0.0f,
          "中心调整中两种视觉暂时不可见时输出零速度");
    command = searching.update(fc, {}, timeAt(guide_expired + config.armor.loss_timeout_seconds + 0.01));
    check(searching.state() == FlightState::Land && command.vx == 0.0f && command.vy == 0.0f &&
              command.vz == 0.0f && command.vyaw == 0.0f,
          "中心调整中两种视觉连续丢失达到期限后降落");

    fc.height_m = config.flight_height_m;
    FlightStateMachine timeout(config);
    timeout.update(fc, {}, timeAt(130.0));
    command = timeout.update(fc, {}, timeAt(130.0 + config.search_timeout_seconds + 0.01), above);
    check(timeout.state() == FlightState::ArmorAlign && command.vyaw < 0.0f && command.vz < 0.0f,
          "搜索阶段取得完整框口时立即采用当前中心观测");
}

void checkCenteredFrameDirection(const RuntimeConfig& runtime, const FcState& fc) {
    // 沿画面中心射线放置框口，避免标定主点与图像中心的差异影响判定。
    const auto ray = centerRay(runtime);
    const auto frontal = projectedFrame(runtime, {}, 0.50f, true, ray);
    const auto oblique = projectedFrame(runtime, {0.0, CV_PI / 4.0, 0.0}, 0.50f, true, ray);
    const auto unknown = projectedFrame(runtime, {}, 1.0f, false, ray);
    const auto threshold = runtime.flight.preferred_ellipse_axis_ratio;
    check(frontal.front_geometry_valid && frontal.front_axis_ratio >= threshold &&
              oblique.front_geometry_valid && oblique.front_axis_ratio_upper < threshold &&
              !unknown.front_geometry_valid, "居中投影分别提供可靠正面、明确斜视和方向不明的观测");
    const double dt = 1.0 / runtime.communication.send_rate_hz;
    const VisionTarget guide{true, 0.0f, 0.0f, runtime.flight.target_distance_m, 1.0f};
    const auto verify = [&](const ArmorTarget& frame, const VisionTarget& light, bool allow_forward) {
        check(frame.valid && std::abs(frame.error_x_px) < 0.01f && std::abs(frame.error_y_px) < 0.01f,
              "正面程度测试中的双灯条中心始终位于画面中心");
        FlightStateMachine machine(runtime.flight);
        machine.update(fc, {}, timeAt(150.0));
        for (int step = 1; step <= 20; ++step) {
            const auto command = machine.update(fc, light, timeAt(150.0 + step * dt), frame);
            if (machine.state() == FlightState::FlyForward) {
                const double wait = std::max(2.0 * dt, double(runtime.flight.front_stable_seconds));
                check(allow_forward && (step - 1) * dt + 1e-6 >= wait && (step - 2) * dt < wait - 1e-6,
                      "连续静止居中的完整框口在满足观测数量和正面稳定时间的首帧进入前飞");
                return;
            }
            check(machine.state() == FlightState::ArmorAlign && !machine.passageCommitted() &&
                      command.vx == 0.0f &&
                      (machine.diagnostics().shape_probe_active || std::abs(command.vy) < 1e-5f),
                  "缺少测距或方向仍需修正时禁止启动前飞");
        }
        check(!allow_forward, "测距和正面观测同时合格后应当按时前飞");
    };
    verify(frontal, {}, false);
    verify(oblique, {}, false);
    verify(unknown, {}, false);
    verify(frontal, guide, true);
    verify(oblique, guide, false);
    verify(unknown, guide, true);
}

void checkFrameStageTransitions(const RuntimeConfig& runtime) {
    auto config = runtime.flight;
    FcState fc;
    fc.heartbeat_valid = fc.height_valid = fc.optical_flow_distance_valid = true;
    fc.local_position_valid = fc.heading_valid = true;
    fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
    checkCenteredFrameDirection(runtime, fc);
    const auto outside = projectedPoint(runtime, {0.20, -0.18, 1.0});
    check(outside.valid && std::abs(outside.error_y_px) > config.armor.center_tolerance_px,
          "阶段转换使用尚未居中的真实像素投影");
    const VisionTarget front{true, 0.0f, 0.0f, config.target_distance_m + 1.0f, 0.95f};
    auto oblique = front;
    oblique.ellipse_axis_ratio = config.preferred_ellipse_axis_ratio - 0.10f;
    FlightStateMachine early(config);
    early.update(fc, front, timeAt(140.0));
    auto command = early.update(fc, front, timeAt(140.05), outside);
    check(early.state() == FlightState::ArmorAlign && command.vx == 0.0f && command.vy < 0.0f &&
              command.vyaw < 0.0f && command.vz < 0.0f,
          "提前识别完整框口时，当帧暂停前进并向右修正");

    FlightStateMachine correcting(config);
    correcting.update(fc, oblique, timeAt(141.0));
    command = correcting.update(fc, oblique, timeAt(141.05), outside);
    check(correcting.state() == FlightState::ArmorAlign && !correcting.diagnostics().shape_probe_active &&
              !correcting.passageCommitted() && command.vx == 0.0f && command.vy < 0.0f &&
              command.vz < 0.0f && command.vyaw < 0.0f,
          "完整框口可见后轴比不足也停止圆周，先执行中心稳定调整");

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
    double seconds = 142.0;
    for (const auto& bars : {frontal_bars, oblique_bars, large_oblique_bars,
                              uncertain_direction, uncertain_bars, tiny_bars}) {
        FlightStateMachine visible(config);
        visible.update(fc, {}, timeAt(seconds));
        command = visible.update(fc, {}, timeAt(seconds + 0.05), bars);
        check(visible.state() == FlightState::ArmorAlign && !visible.passageCommitted() &&
                  !visible.diagnostics().shape_probe_active && command.vx == 0.0f &&
                  command.vy * bars.error_x_px < 0.0f,
              "完整四角提供框中心后立即停止圆周，几何评分的不确定度不会重启绕行");
        seconds += 0.20;
    }

    ArmorTarget right;
    right.single_bar_valid = true;
    right.single_bar_left_ray_x = 0.20f;
    right.single_bar_right_ray_x = 0.24f;
    const VisionTarget near{true, config.guide_ray_x * config.target_distance_m,
        config.guide_ray_y * config.target_distance_m, config.target_distance_m,
        config.preferred_ellipse_axis_ratio - 0.10f};
    const auto ray = centerRay(runtime);
    const auto centered = projectedFrame(runtime, {}, 0.50f, true, ray);
    check(centered.valid && std::abs(centered.error_x_px) < 0.001f &&
              std::abs(centered.error_y_px) < 0.001f, "稳定确认使用画面中心的真实像素投影");
    FlightStateMachine alternating(config);
    alternating.update(fc, near, timeAt(145.0));
    for (int frame = 1; frame <= 3; ++frame)
        alternating.update(fc, near, timeAt(145.0 + frame * 0.05), right);
    check(alternating.diagnostics().shape_probe_direction == -1,
          "进入居中前通过右灯条确认向右圆周方向");
    seconds = 145.15;
    for (int cycle = 0; cycle < 8; ++cycle) {
        seconds += 0.05;
        command = alternating.update(fc, near, timeAt(seconds), centered);
        check(alternating.state() == FlightState::ArmorAlign && !alternating.passageCommitted() &&
                  alternating.diagnostics().shape_probe_active && command.vy < 0 && command.vyaw > 0,
              "单双灯条交替时，单次完整中心观测保留已确认的绕行方向");
        seconds += 0.05;
        command = alternating.update(fc, near, timeAt(seconds), right);
        check(alternating.state() == FlightState::ArmorAlign && !alternating.passageCommitted() &&
                  alternating.diagnostics().shape_probe_active &&
                  alternating.diagnostics().shape_probe_direction == -1 &&
                  command.vy < 0.0f && command.vyaw > 0.0f,
              "单帧失配时继续绕行，横移与偏航方向保持一致");
    }
    seconds += 0.05;
    command = alternating.update(fc, near, timeAt(seconds), right);
    const double radial = near.z_m * command.vx + near.x_m * command.vy;
    check(alternating.state() == FlightState::ArmorAlign && !alternating.passageCommitted() &&
              alternating.diagnostics().shape_probe_active &&
              alternating.diagnostics().shape_probe_direction == -1 && std::abs(radial) < 1e-6,
          "连续两帧失配后按原方向恢复引导灯修正并保持径向停止");
    auto recovered_guide = near;
    recovered_guide.ellipse_axis_ratio = 0.98f;
    for (int frame = 0; frame < 12 && alternating.state() == FlightState::ArmorAlign; ++frame) {
        seconds += 0.05;
        command = alternating.update(fc, recovered_guide, timeAt(seconds), centered);
        if (frame * 0.05f < config.front_stable_seconds)
            check(alternating.state() == FlightState::ArmorAlign && alternating.diagnostics().shape_probe_active,
                  "正面观测尚未连续满足要求时维持绕行");
        else
            check(!alternating.diagnostics().shape_probe_active,
                  "连续确认完整正面框口后停止绕行并重新检查居中");
    }
    check(alternating.state() == FlightState::FlyForward && !alternating.passageCommitted(),
          "完整框口重新稳定居中后进入视觉前飞，面积计时仍等待后续条件");
}

void checkHeadingSelection(const RuntimeConfig& runtime) {
    constexpr float degree = static_cast<float>(CV_PI / 180.0);
    const auto ray = centerRay(runtime);
    for (float sign : {-1.0f, 1.0f}) {
        auto config = runtime.flight;
        config.target_heading_rad = (sign > 0 ? 358.0f : 2.0f) * degree;
        const float nominal = *config.target_heading_rad;
        const float desired = (sign > 0 ? 2.0f : 358.0f) * degree;
        const VisionTarget guide{true, 0, 0, config.target_distance_m, 1.0f};
        FcState fc;
        fc.heartbeat_valid = fc.height_valid = fc.optical_flow_distance_valid = true;
        fc.local_position_valid = fc.heading_valid = true;
        fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
        fc.heading_rad = nominal;
        const auto gate = [&](float angle) {
            return projectedFrame(runtime, {0, angle * degree, 0}, 0.50f, true, ray);
        };
        const auto view = gate(sign * 4.0f);
        const auto opposite = gate(-sign * 4.0f);
        const auto frontal = gate(0);
        check(view.front_geometry_valid && std::abs(std::atan2(view.front_normal[1], view.front_normal[0]) -
              sign * 4.0 * degree) < 1e-5, "去畸变四角的法向保留左右方向");
        FlightStateMachine initial(config);
        initial.update(fc, guide, timeAt(0));
        auto machine = initial;
        // 单个异常角度、缺少引导灯、重复时间戳均不能单独选定航向。
        machine.update(fc, guide, timeAt(0.05), opposite);
        machine.update(fc, {}, timeAt(0.10), view);
        machine.update(fc, guide, timeAt(0.15), view);
        machine.update(fc, guide, timeAt(0.15), view);
        machine.update(fc, guide, timeAt(0.20), view);
        check(!machine.selectedHeadingRad(), "缺少连续有效观测时不确定方向");
        const auto turn = machine.update(fc, guide, timeAt(0.25), view);
        check(machine.selectedHeadingRad() && std::abs(*machine.selectedHeadingRad() - desired) < 1e-5f &&
              turn.vyaw * sign < 0 && turn.vy * sign > 0, "跨越零度按最短方向回正并同步横移");

        // 在相机坐标系中投影偏转的框面，图像处理期间机头继续转动。
        auto tilted = initial;
        auto pose = fc;
        pose.attitude_valid = true;
        pose.roll_rad = 0.12f * sign;
        pose.pitch_rad = 0.10f;
        cv::Matx33d roll, pitch, yaw;
        cv::Rodrigues(cv::Vec3d(0, 0, -pose.roll_rad), roll);
        cv::Rodrigues(cv::Vec3d(-pose.pitch_rad, 0, 0), pitch);
        cv::Rodrigues(cv::Vec3d(0, sign * 4.0f * degree, 0), yaw);
        cv::Vec3d rotation;
        cv::Rodrigues(roll * pitch * yaw, rotation);
        const auto tilted_view = projectedFrame(runtime, rotation, 0.50f, true, ray);
        auto current = fc;
        current.heading_rad += sign * degree;
        for (int i = 1; i <= 3; ++i) {
            pose.heading_received_at = timeAt(i * 0.05 - 0.02);
            tilted.update(current, guide, timeAt(i * 0.05), tilted_view, &pose);
        }
        check(tilted.selectedHeadingRad() && std::abs(*tilted.selectedHeadingRad() - desired) < 1e-5f,
              "按取图姿态消除横滚和俯仰，识别期间的航向变化不影响方向估计");

        auto bounded = initial;
        const auto outside = gate(sign * 7.0f);
        for (int i = 1; i <= 3; ++i) bounded.update(fc, guide, timeAt(i * 0.05), outside);
        check(bounded.selectedHeadingRad() && std::abs(std::remainder(*bounded.selectedHeadingRad() - nominal,
              2.0 * CV_PI) - sign * 5.0 * degree) < 1e-5, "搜索区间以配置航向为中心，修正最多五度");

        auto returning = initial;
        auto far = guide;
        far.z_m += 2.0f * config.distance_tolerance_m;
        returning.update(fc, guide, timeAt(0.05));
        for (int i = 2; i <= 6; ++i) returning.update(fc, far, timeAt(i * 0.05), view);
        for (int i = 7; i <= 9; ++i) {
            returning.update(fc, guide, timeAt(i * 0.05), view);
            check(returning.state() == FlightState::ArmorAlign, "重新进入测距范围后等待框面方向确认和回正");
        }
        check(returning.selectedHeadingRad() && std::abs(*returning.selectedHeadingRad() - desired) < 1e-5f,
              "重新进入测距范围后使用范围内的连续三帧观测");

        auto single = initial;
        ArmorTarget bar;
        bar.single_bar_valid = true;
        bar.single_bar_left_ray_x = -0.2f * sign - 0.01f;
        bar.single_bar_right_ray_x = -0.2f * sign + 0.01f;
        for (int i = 1; i <= 3; ++i) {
            const auto motion = single.update(fc, guide, timeAt(i * 0.05), bar);
            check(!single.selectedHeadingRad() && (i < 3 ? motion.vyaw == 0 : motion.vyaw * sign < 0),
                  "连续同侧单灯条仅提供临时转向方向");
        }
        auto wobble = single;
        auto rotating = fc;
        for (int i = 4; i <= 6; ++i) {
            rotating.heading_rad = desired + sign * (i == 5 ? -0.7f : 0.7f) * degree;
            const auto motion = wobble.update(rotating, guide, timeAt(i * 0.05), frontal);
            if (i == 6)
                check(!wobble.selectedHeadingRad() && motion.vyaw * sign > 0,
                      "转动期间的连续观测解除单灯条提示，航向尚未稳定时继续修正");
        }
        for (int i = 7; i <= 9; ++i) wobble.update(fc, guide, timeAt(i * 0.05), frontal);
        check(wobble.selectedHeadingRad() && std::abs(*wobble.selectedHeadingRad() - nominal) < 1e-5f,
              "机头稳定后重新估计框面方向");

        for (int i = 4; i <= 6; ++i) single.update(fc, guide, timeAt(i * 0.05), opposite);
        check(single.selectedHeadingRad() && std::abs(std::remainder(*single.selectedHeadingRad() - nominal,
              2.0 * CV_PI) + sign * 4.0 * degree) < 1e-5, "双灯条法向可以纠正单灯条方向提示");

        const auto selected = machine.selectedHeadingRad();
        machine.update(fc, guide, timeAt(0.30), bar);
        for (int i = 7; i <= 10; ++i) {
            machine.update(fc, guide, timeAt(i * 0.05), opposite);
            check(machine.selectedHeadingRad() == selected && machine.state() == FlightState::ArmorAlign,
                  "居中阶段锁定本次目标，仍需满足相对该目标的一度误差");
        }
        fc.heading_rad = desired;
        for (int i = 11; i <= 14; ++i) {
            machine.update(fc, guide, timeAt(i * 0.05), frontal);
            check(machine.state() == (i < 14 ? FlightState::ArmorAlign : FlightState::FlyForward),
                  "选定航向后按原有正面稳定时间进入前飞");
        }
        auto absent = machine;
        absent.update(fc, {}, timeAt(0.75));
        auto moved = fc;
        moved.local_x_m = 0.05f * std::cos(desired);
        moved.local_y_m = 0.05f * std::sin(desired);
        const auto along = absent.update(moved, {}, timeAt(0.80));
        check(std::abs(along.vy) < 1e-5f && along.vx == -config.advance_speed_mps,
              "失去框口后沿选定航向移动时不会产生额外横移");

        fc.heading_rad = desired - sign * 0.4f * degree;
        for (int i = 15; i <= 17; ++i) {
            const auto cmd = machine.update(fc, {}, timeAt(i * 0.05), i == 16 ? ArmorTarget{} : opposite);
            check(machine.selectedHeadingRad() == selected && cmd.vx == -config.advance_speed_mps &&
                  std::abs(cmd.vyaw + sign * 0.8f * degree) < 1e-4f,
                  "前飞看到框口、丢框和重获时均持续消除一度以内的航向误差");
        }
        machine.reset();
        check(!machine.selectedHeadingRad(), "新任务清除上次选定的航向");
    }
}

void checkPassageTilt(const RuntimeConfig& runtime) {
    auto config = runtime.flight;
    config.advance_timeout_seconds = 2.0f;
    const float heading = config.target_heading_rad.value();
    const float depth = config.target_distance_m;
    const VisionTarget guide{true, config.guide_ray_x * depth, config.guide_ray_y * depth, depth};
    FcState fc;
    fc.heartbeat_valid = fc.optical_flow_distance_valid = fc.height_valid = true;
    fc.local_position_valid = fc.heading_valid = true;
    fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
    fc.heading_rad = heading;

    // 在相机坐标系中独立旋转固定框的视线，横滚绕光轴，俯仰绕向右的轴。
    const auto rotation = [](double roll, double pitch) {
        cv::Matx33d rx, rz;
        cv::Rodrigues(cv::Vec3d(pitch, 0, 0), rx);
        cv::Rodrigues(cv::Vec3d(0, 0, roll), rz);
        return rx * rz;
    };
    const cv::Vec2f initial(0.06f, -0.035f);
    const auto reference = rotation(initial[0], initial[1]);
    const auto observe = [&](cv::Vec2f pose, float offset = 0.0f) {
        const float goal_y = 180.0f * (0.5f + runtime.armor_target_y_offset_ratio);
        std::vector<cv::Point2f> ray;
        cv::undistortPoints(std::vector<cv::Point2f>{{160.0f + offset, goal_y - offset}}, ray,
                            runtime.camera_matrix, runtime.dist_coeffs);
        const auto point = rotation(pose[0], pose[1]).t() * reference * cv::Vec3d(ray[0].x, ray[0].y, 1.0);
        std::vector<cv::Point2d> image;
        cv::projectPoints(std::vector<cv::Point3d>{{point[0], point[1], point[2]}},
                          cv::Vec3d::all(0), cv::Vec3d::all(0), runtime.camera_matrix, runtime.dist_coeffs, image);
        ArmorResult result;
        result.found = true;
        result.pixel_center = cv::Point2f(image.front());
        return makeArmorTarget(result, {320, 180}, runtime.camera_matrix, runtime.dist_coeffs,
                               runtime.armor_target_y_offset_ratio);
    };
    const auto centered = observe(initial);
    auto snapshot = [&](cv::Vec2f pose, double seconds) {
        FcState frame = fc;
        frame.attitude_valid = true;
        frame.roll_rad = pose[0];
        frame.pitch_rad = pose[1];
        frame.heading_received_at = timeAt(seconds);
        return frame;
    };
    FlightStateMachine machine(config);
    double seconds = 0.0;
    machine.update(fc, guide, timeAt(seconds));
    for (int i = 1; i <= 10 && machine.state() != FlightState::FlyForward; ++i) {
        seconds += 0.05;
        const auto frame = snapshot(initial, seconds);
        machine.update(fc, guide, timeAt(seconds), centered, &frame);
    }
    check(machine.state() == FlightState::FlyForward, "非零入口姿态不改变前飞准入条件");
    const auto step = [&](const ArmorTarget& target, const FcState& frame) {
        seconds += 0.05;
        const auto cmd = machine.update(fc, {}, timeAt(seconds), target, &frame);
        check(machine.state() == FlightState::FlyForward && cmd.vx == -config.advance_speed_mps,
              "姿态补偿期间保持配置的前进速度");
        return cmd;
    };
    const cv::Vec2f tilted(-0.22f, -0.19f);
    const auto shifted = observe(tilted);
    check(shifted.valid && std::abs(shifted.error_y_px) > 20.0f, "俯仰使原始像素产生明显纵向位移");
    for (const auto& pose : {cv::Vec2f(0.22f, 0.04f), tilted, cv::Vec2f(-0.14f, 0.10f), tilted}) {
        const auto cmd = step(observe(pose), snapshot(pose, seconds));
        check(std::abs(cmd.vy) < 1e-5f && std::abs(cmd.vz) < 1e-5f,
              "纯横滚和俯仰不引入位移指令或虚假移动速度");
    }
    check(!machine.diagnostics().armor.centered, "面积确认仍检查原始中心偏差");
    auto stale = snapshot(tilted, seconds - config.armor.max_sample_gap_seconds);
    check(step(shifted, stale).vz < 0.0f, "姿态过期时按当前视觉观测修正");
    check(std::abs(step(shifted, snapshot(tilted, seconds)).vz) < 1e-5f,
          "姿态恢复时不从原始像素和补偿像素之间的差值推算速度");
    for (float offset : {-12.0f, 12.0f}) {
        step({}, snapshot(tilted, seconds));
        const auto cmd = step(observe(tilted, offset), snapshot(tilted, seconds));
        check(cmd.vy * offset < 0 && cmd.vz * offset < 0, "重获框口后补偿姿态并修正真实横向与高度偏差");
    }
    fc.local_vx_mps = 0.5f * std::cos(heading) - 0.5f * centered.center_ray.x * std::sin(heading);
    fc.local_vy_mps = 0.5f * std::sin(heading) + 0.5f * centered.center_ray.x * std::cos(heading);
    step({}, snapshot(tilted, seconds));
    const auto moving = step(shifted, snapshot(tilted, seconds));
    check(std::abs(moving.vy + 0.5f * centered.center_ray.x) < 1e-5f &&
              std::abs(moving.vz - 0.5f * centered.center_ray.y) < 1e-5f,
          "实测速度前馈与视觉纠偏使用同一条补偿后的射线");
}

enum class PassageTrigger { Area, Timeout, Either, EarlyRetreat };
enum class BarOcclusion { None, Fixed, Intermittent };

// 测试场景给定框宽 0.22 米、高 0.14 米、相机到机尾 0.08 米，不代表实机尺寸。
void checkRenderedPassage(const RuntimeConfig& supplied, double passage_seconds, bool stay_beyond_frame,
                          double offset_sign = 0.0, double initial_angle = 0.0,
                          PassageTrigger expected = PassageTrigger::Area, BarOcclusion occlusion = BarOcclusion::None,
                          int periods_per_frame = 1, double edge_side = 0.0,
                          bool delayed_vision = false, double drift_side = 0.0, double gate_offset_deg = 0.0) {
    const bool side_obstacles = occlusion != BarOcclusion::None;
    const bool intermittent = occlusion == BarOcclusion::Intermittent;
    RuntimeConfig runtime = supplied;
    runtime.flight.advance_duration_seconds = static_cast<float>(passage_seconds);
    // 渲染坐标的正 Z 方向垂直穿过框口。将位置、速度和航向一起转到飞控 NED 坐标系。
    const bool fixed_heading = runtime.flight.target_heading_rad.has_value();
    const double gate_heading = runtime.flight.target_heading_rad.value_or(0.0f) + gate_offset_deg * CV_PI / 180.0;
    const double upper_depth = runtime.flight.target_distance_m + runtime.flight.distance_tolerance_m;
    // 将边缘起步的视线等比例缩放到接管范围内，保持水平和垂直视角。
    const double edge_scale = upper_depth / 0.60;
    const double initial_guide_x_m = edge_side * 0.39 * edge_scale;
    const double c = std::cos(gate_heading), s = std::sin(gate_heading);
    constexpr double plane_z = 0.40;
    constexpr double half_width = 0.11;
    constexpr double half_height = 0.07;
    constexpr double camera_to_tail = 0.08;
    const double dt = static_cast<double>(periods_per_frame) / runtime.communication.send_rate_hz;
    FlightStateMachine machine(runtime.flight);
    FlightVision vision(runtime, {320, 180});
    ArmorTracker tracker;
    cv::Vec3d camera(offset_sign * 0.05, offset_sign * 0.04, 0.0), speed(0.0, 0.0, 0.0);
    if (drift_side != 0.0) {
        // 从测距上界内侧开始，让固定航向先接管，再施加一次向后和侧向的速度扰动。
        const double depth = upper_depth - 0.1 * runtime.flight.distance_tolerance_m;
        // 相对配置目标固定起始垂直偏差，调整目标像素时保持扰动幅度一致。
        const float initial_y = 180.0f * (0.5f + runtime.armor_target_y_offset_ratio) + 17.5f;
        const auto initial = guideTarget(runtime, initial_y, static_cast<float>(depth));
        camera = {drift_side * 0.035 - initial.x_m, -initial.y_m, plane_z - depth};
    } else if (initial_guide_x_m != 0.0) {
        // 将边缘观测的相机坐标转换到固定框所在的世界坐标，航向偏差由场景给定。
        const double depth = 0.54 * edge_scale;
        camera[0] = -initial_guide_x_m * std::cos(initial_angle) - depth * std::sin(initial_angle);
        camera[1] = 0.10 - 0.19 * edge_scale;
        camera[2] = plane_z + initial_guide_x_m * std::sin(initial_angle) - depth * std::cos(initial_angle);
    } else if (initial_angle != 0.0) {
        const double range = occlusion == BarOcclusion::Fixed ? 1.10 :
            (intermittent && fixed_heading ? upper_depth : 0.60);
        camera[0] = -range * std::sin(initial_angle);
        camera[2] = plane_z - range * std::cos(initial_angle);
    }
    const double ground_y = runtime.flight.flight_height_m + camera[1];
    double heading = initial_angle, heading_speed = 0.0;
    double committed_at = 0.0, backward_z = 0.0, land_z = 0.0;
    double flight_started = -1.0, backward_at = -1.0;
    double backward_x = 0.0, backward_heading = 0.0, retreat = 0.0;
    bool committed = false, backward = false, landed = false, crossed = false;
    bool tail_cleared_before_backward = false, observation_lost_after_commit = false;
    bool disturbed = false, corrected = false;
    double drift_at = -1.0, farthest = 0.0, lateral_overshoot_px = 0.0;
    bool returned_to_range = false;
    int outside_frames = 0, approaching_frames = 0;
    bool single_orbit = false, pair_orbit = false, reached_distance = false, single_approach = false;
    double alignment_at = -1.0, orbit_at = -1.0;
    double turn_started = -1.0, heading_in_range = -1.0, center_in_range = -1.0;
    double overshoot_deg = 0.0;
    bool area_reached = false, centered_above_threshold = false;
    int observations = 0;
    FcCommand command;
    VisionTarget previous_guide;
    ArmorTarget previous_armor;
    ArmorTarget last_observation;
    for (int step = 0; step < 1200 && machine.state() != FlightState::Finished; ++step) {
        const double seconds = step * dt;
        if (drift_side != 0.0 && drift_at < 0.0 && machine.state() == FlightState::ArmorAlign) {
            speed += cv::Vec3d(drift_side * 0.10, drift_side * 0.06, -0.72);
            drift_at = seconds;
        }
        // 进入前飞后的首个周期施加一次侧向和垂直速度扰动，后续图像随实际运动变化。
        if (offset_sign != 0.0 && !disturbed && machine.state() == FlightState::FlyForward) {
            speed[0] += offset_sign * 0.10;
            speed[1] += offset_sign * 0.06;
            disturbed = true;
        }
        const bool observing = machine.needsArmorObservation();
        ArmorTarget observation;
        if (observing) {
            // 在斜视区间让近侧灯条隔帧露出，进入正面后两根灯条持续可见。
            const bool occluded = side_obstacles && (!intermittent || step % 2 == 1);
            const auto image = renderFixedPlane(runtime, camera, heading, plane_z, half_width, half_height,
                                                0.006, occluded);
            const auto now = timeAt(160.0 + seconds);
            const auto frame = vision.observe(image, machine, now);
            observation = frame.armor_target;
            // 用独立的 BGR 检测和逐次投影核对共用入口，覆盖居中和前飞两种处理路径。
            const auto detected = tracker.detect(image, runtime.armor, now,
                                                 runtime.flight.armor.max_sample_gap_seconds);
            const auto reference = makeArmorTarget(detected, image.size(), runtime.camera_matrix,
                runtime.dist_coeffs, runtime.armor_target_y_offset_ratio, machine.state() != FlightState::FlyForward);
            check(frame.armor.found == detected.found && frame.armor.corners == detected.corners &&
                  frame.armor.pixel_center == detected.pixel_center && observation.valid == reference.valid &&
                  observation.partial == reference.partial && observation.area_ratio == reference.area_ratio,
                  "共用视觉入口与独立检测的框口位置、面积和有效性一致");
            check(observation.single_bar_valid == reference.single_bar_valid &&
                  observation.single_bar_left_ray_x == reference.single_bar_left_ray_x &&
                  observation.single_bar_right_ray_x == reference.single_bar_right_ray_x &&
                  observation.front_geometry_valid == reference.front_geometry_valid &&
                  observation.front_normal == reference.front_normal &&
                  observation.front_axis_ratio == reference.front_axis_ratio &&
                  observation.front_axis_ratio_upper == reference.front_axis_ratio_upper &&
                  observation.orbit_hint == reference.orbit_hint, "单灯条方向和正面评分一致");
            check(observation.error_x_px == reference.error_x_px && observation.error_y_px == reference.error_y_px &&
                  observation.center_ray == reference.center_ray &&
                  observation.bearing_error_rad == reference.bearing_error_rad &&
                  observation.elevation_error_rad == reference.elevation_error_rad,
                  "固定标定的目标点与逐帧投影的像素和角度误差一致");
            if (observation.valid) ++observations;
            if (committed && !backward && !observation.valid) observation_lost_after_commit = true;
        }
        FcState fc;
        fc.heartbeat_valid = fc.height_valid = fc.optical_flow_distance_valid = true;
        fc.local_position_valid = fc.heading_valid = true;
        fc.height_m = fc.optical_flow_distance_m = static_cast<float>(ground_y - camera[1]);
        fc.local_x_m = static_cast<float>(c * camera[2] - s * camera[0]);
        fc.local_y_m = static_cast<float>(s * camera[2] + c * camera[0]);
        fc.local_z_m = static_cast<float>(camera[1] - ground_y);
        fc.local_vx_mps = static_cast<float>(c * speed[2] - s * speed[0]);
        fc.local_vy_mps = static_cast<float>(s * speed[2] + c * speed[0]);
        fc.local_vz_mps = static_cast<float>(speed[1]);
        fc.heading_rad = static_cast<float>(std::fmod(gate_heading + heading + 2.0 * CV_PI, 2.0 * CV_PI));
        VisionTarget guide;
        if (machine.needsGuideObservation()) {
            const auto point = worldToCamera({0.0, 0.10, plane_z}, camera, heading);
            if (point[2] > 0.0 && (!fixed_heading || projectedPoint(runtime, point).valid)) {
                // 框面法向为世界坐标的正 Z 轴，使用同一坐标系的引导灯视线计算轴比。
                const float ratio = static_cast<float>(std::abs(plane_z - camera[2]) / cv::norm(point));
                guide = {true, static_cast<float>(point[0]), static_cast<float>(point[1]),
                         static_cast<float>(point[2]), ratio};
            }
        }
        const auto previous = machine.state();
        if (delayed_vision) {
            // 相机观测延迟一个视觉周期，飞控姿态和速度仍取本周期的测量值。
            if (machine.needsGuideObservation()) std::swap(previous_guide, guide);
            if (observing) std::swap(previous_armor, observation);
        }
        command = machine.update(fc, guide, timeAt(160.0 + seconds), observation);
        if (drift_at >= 0.0 && previous == FlightState::ArmorAlign) {
            // 按本周期相机真实位置计算超调，包含切换到前飞的当帧。
            const auto center = worldToCamera({0.0, 0.0, plane_z}, camera, heading);
            const auto pixel = projectedPoint(runtime, center);
            check(pixel.valid, "扰动恢复期间框中心保持可见");
            lateral_overshoot_px = std::max(lateral_overshoot_px, drift_side * pixel.error_x_px);
            check(center[2] >= runtime.flight.target_distance_m - runtime.flight.distance_tolerance_m,
                  "恢复距离时不会越过近侧边界");
            if (center[2] > upper_depth)
                check(!returned_to_range, "恢复距离后不再越过远侧边界");
            else if (farthest > upper_depth)
                returned_to_range = true;
            farthest = std::max(farthest, center[2]);
        }
        if (drift_at >= 0.0 && machine.state() == FlightState::ArmorAlign && guide.valid &&
            guide.z_m > upper_depth) {
            ++outside_frames;
            if (command.vx < 0.0f) ++approaching_frames;
        }
        if (fixed_heading && guide.valid && previous != FlightState::Takeoff &&
            guide.z_m <= runtime.flight.target_distance_m + runtime.flight.distance_tolerance_m)
            reached_distance = true;
        if (fixed_heading && previous != FlightState::Takeoff && flight_started < 0.0) {
            check(!machine.diagnostics().shape_probe_active, "固定航向接近和回正期间均不按轴比或灯条绕行");
            if (!reached_distance) {
                check(command.vyaw == 0.0f, "测距到位前灯条和轴比不能触发偏航");
                if (observation.single_bar_valid && command.vx < 0.0f) single_approach = true;
            }
        }
        if (reached_distance && flight_started < 0.0) {
            check(guide.valid || observation.valid, "转向期间引导灯投影保持在画面内或检测到有效框口");
            if (turn_started < 0.0) turn_started = seconds;
            const double error_deg = std::remainder(heading, 2.0 * CV_PI) * 180.0 / CV_PI;
            // 配置有偏差时按选定航向检查稳定时长，穿越瞬间另用真实框面检查角度。
            const auto selected = machine.selectedHeadingRad();
            const double control_error = gate_offset_deg != 0.0 && selected
                ? std::remainder(fc.heading_rad - *selected, 2.0 * CV_PI) * 180.0 / CV_PI : error_deg;
            if (std::abs(control_error) > 1.0) heading_in_range = -1.0;
            else if (heading_in_range < 0.0) heading_in_range = seconds;
            if (error_deg * initial_angle < 0.0)
                overshoot_deg = std::max(overshoot_deg, std::abs(error_deg));
            if (!observation.valid || observation.partial ||
                std::abs(observation.error_x_px) > runtime.flight.armor.center_tolerance_px ||
                std::abs(observation.error_y_px) > runtime.flight.armor.center_tolerance_px)
                center_in_range = -1.0;
            else if (center_in_range < 0.0) center_in_range = seconds;
        }
        if (initial_guide_x_m != 0.0 && step == 1)
            check(reached_distance && command.vyaw == 0.0f && command.vy * initial_guide_x_m < 0.0,
                  "边缘起步时先通过横移恢复位置，暂停会使引导灯移出画面的偏航");
        if (side_obstacles && observation.single_bar_valid && machine.diagnostics().shape_probe_active)
            single_orbit = true;
        if (intermittent && step >= 1 && step <= 6) {
            check(step % 2 == 1 ? observation.single_bar_valid : observation.valid && !observation.partial,
                  "从侧面接近时前六次图像检测交替得到单灯条与完整框口");
            if (fixed_heading)
                check(reached_distance && command.vyaw * heading > 0.0 && command.vy * heading < 0.0,
                      "到达目标距离后从第一次单灯条观测开始同步转向和横移，完整框口出现时继续修正");
            else if (step < 5 && initial_angle > 0.0)
                check(command.vx == 0.0f && command.vy == 0.0f,
                      "右灯条方向确认前暂停水平移动");
            else
                check(machine.diagnostics().shape_probe_active &&
                          machine.diagnostics().shape_probe_direction * initial_angle < 0.0,
                      "交替观测时横向修正持续指向正面");
        }
        if (!fixed_heading && side_obstacles && observation.valid && !pair_orbit && (!intermittent || step >= 5)) {
            check(single_orbit && machine.diagnostics().shape_probe_active &&
                      machine.diagnostics().shape_probe_direction * initial_angle < 0.0,
                  "单灯条确认方向后，第一帧完整双灯条仍沿正确方向回正");
            pair_orbit = true;
        }
        if (previous == FlightState::FlyForward && observing && observation.valid &&
            !observation.partial && observation.area_ratio >= runtime.flight.armor_pass_area_ratio) {
            area_reached = true;
            centered_above_threshold |= machine.diagnostics().armor.complete;
        }
        if (previous != FlightState::FlyForward && machine.state() == FlightState::FlyForward) {
            check(flight_started < 0.0, "真实投影前飞行程只记录一次起始时间");
            const auto& limits = runtime.flight;
            const auto& aim = machine.diagnostics().armor;
            const double tolerance = limits.armor.center_tolerance_px;
            const double response = limits.armor.response_seconds;
            for (const auto* sample : {&last_observation, &observation})
                check(sample->valid && !sample->partial && std::abs(sample->error_x_px) <= tolerance &&
                      std::abs(sample->error_y_px) <= tolerance, "启程前最近两帧均完整居中");
            check(std::abs(aim.velocity_x_pxps * response) <= tolerance + 1e-5 &&
                  std::abs(aim.velocity_y_pxps * response) <= tolerance + 1e-5 &&
                  std::abs(aim.predicted_x_px) <= tolerance && std::abs(aim.predicted_y_px) <= tolerance,
                  "启程时视觉预测位置及移动量均在容差内");
            // 由仿真世界速度和相机焦距独立计算预测像素，核对机体系方向与速度分解。
            const double right = speed[0] * std::cos(heading) - speed[2] * std::sin(heading);
            const double forward = speed[2] * std::cos(heading) + speed[0] * std::sin(heading);
            const double depth = std::min(guide.z_m, limits.target_distance_m);
            const double dx = (right - forward * observation.center_ray.x) * response *
                              runtime.camera_matrix.at<double>(0, 0) / depth;
            const double dy = (speed[1] - forward * observation.center_ray.y) * response *
                              runtime.camera_matrix.at<double>(1, 1) / depth;
            check(std::abs(dx) <= tolerance + 1e-5 && std::abs(dy) <= tolerance + 1e-5 &&
                  std::abs(observation.error_x_px - dx) <= tolerance + 1e-5 &&
                  std::abs(observation.error_y_px - dy) <= tolerance + 1e-5,
                  "启程时机体余速产生的预测位置及移动量均在容差内");
            if (drift_side != 0.0) {
                check(returned_to_range && outside_frames > 0 && approaching_frames == outside_frames,
                      "侧向及后向扰动导致测距超出上界，在可控偏差下持续恢复距离");
                check(lateral_overshoot_px <= limits.armor.center_tolerance_px,
                      "侧向扰动后越过框中心的最大偏差保持在居中容差内");
                check(seconds - drift_at <= 1.4 + 1e-6, "漂移后在限定时间内完成居中并进入前飞");
                std::cout << "漂移恢复 方向=" << drift_side << " 频率=" << 1.0 / dt
                          << " 延迟帧数=" << delayed_vision << " 最大深度=" << farthest
                          << " 横向超调像素=" << lateral_overshoot_px
                          << " 接近帧数=" << approaching_frames << "/" << outside_frames
                          << " 进入前飞用时=" << seconds - drift_at << '\n';
            }
            check(guide.valid && guide.z_m >= runtime.flight.target_distance_m - runtime.flight.distance_tolerance_m &&
                      guide.z_m <= runtime.flight.target_distance_m + runtime.flight.distance_tolerance_m,
                  "穿框起点的当前引导灯测距位于目标距离带内");
            if (fixed_heading) {
                check(machine.selectedHeadingRad().has_value(), "固定航向进入前飞时已确定本次目标航向");
                const auto chosen = *machine.selectedHeadingRad();
                check(std::abs(std::remainder(chosen - gate_heading, 2.0 * CV_PI)) <= CV_PI / 180.0,
                      "选定方向与实际框面法向偏差不超过一度");
                check(std::abs(std::remainder(chosen - *runtime.flight.target_heading_rad, 2.0 * CV_PI)) <=
                      5.0 * CV_PI / 180.0 + 1e-6, "穿越方向限定在配置航向正负五度以内");
                check(std::abs(std::remainder(chosen - fc.heading_rad, 2.0 * CV_PI)) <= CV_PI / 180.0 + 1e-6,
                      "前飞以本次选定的航向检查一度容差");
                check(reached_distance && std::abs(std::remainder(heading, 2.0 * CV_PI)) <= CV_PI / 180.0,
                      "进入前飞时真实机头航向与框面法向的偏差不超过一度");
                check(heading_in_range >= turn_started && center_in_range >= turn_started,
                      "进入前飞时航向和当前框中心均在允许范围内");
                check(seconds - heading_in_range + 1e-6 >= runtime.flight.front_stable_seconds,
                      "航向连续处于一度范围内达到正面稳定时间后才能前飞");
                if (initial_angle != 0.0) {
                    check(overshoot_deg <= 1.0, "转过目标航向后的最大偏差不超过一度");
                    // 以配置速度完成转角和横移的时间为基准，另留一秒供制动和稳定确认。
                    const auto& limits = runtime.flight;
                    const double rate = std::min(limits.max_track_yaw_radps,
                        limits.max_lateral_speed_mps / (limits.target_distance_m + limits.distance_tolerance_m));
                    check(rate > 0.0, "斜视回正测试需要有效的偏航和横移速度");
                    const double motion_time = std::abs(initial_angle) / rate +
                        std::abs(initial_guide_x_m) / limits.max_lateral_speed_mps;
                    check(seconds - turn_started <= motion_time + 1.0,
                          "固定框投影场景在预期时间内完成回正和居中");
                    std::cout << "回正测试 角度=" << initial_angle * 180.0 / CV_PI << " 频率=" << 1.0 / dt
                              << " 视觉延迟帧数=" << delayed_vision
                              << " 接管=" << turn_started << " 航向达标用时=" << heading_in_range - turn_started
                              << " 居中用时=" << center_in_range - turn_started
                              << " 前飞用时=" << seconds - turn_started << " 超调度数=" << overshoot_deg << '\n';
                }
                if (occlusion == BarOcclusion::Fixed && initial_guide_x_m == 0.0)
                    check(single_approach, "远距离侧面遮挡时在单灯条可见的情况下继续接近");
                std::cout << "目标航向=" << chosen * 180.0 / CV_PI << " 度，框面偏角=" << gate_offset_deg
                          << " 度，前飞航向偏差="
                          << heading * 180.0 / CV_PI << " 度\n";
            }
            flight_started = seconds;
        }
        last_observation = observation;
        if (machine.state() == FlightState::ArmorAlign && alignment_at < 0.0)
            alignment_at = seconds;
        if (orbit_at < 0.0 && (machine.diagnostics().shape_probe_active ||
            (reached_distance && command.vy * command.vyaw < 0.0f)))
            orbit_at = seconds;
        if (initial_angle != 0.0 && previous == FlightState::ArmorAlign &&
            machine.state() == FlightState::FlyForward) {
            const double view_angle = std::atan2(-camera[0], plane_z - camera[2]);
            check(orbit_at >= 0.0 && std::cos(view_angle) >= runtime.flight.preferred_ellipse_axis_ratio,
                  "斜视起步经过圆周修正，大致正对框口后才前飞");
            if (side_obstacles)
                check((fixed_heading || pair_orbit) &&
                          std::abs(view_angle) < 0.5 * std::acos(runtime.flight.preferred_ellipse_axis_ratio),
                      "单灯条引导后穿框起点进入更严格的正面角度范围");
            std::cout << "初始视角=" << initial_angle * 180.0 / CV_PI
                      << " 度，前飞起点视角=" << view_angle * 180.0 / CV_PI
                      << " 度，起点深度=" << guide.z_m << " 米"
                      << "，进入框口居中=" << alignment_at << " 秒，首次转向修正="
                      << orbit_at << " 秒，进入前飞=" << flight_started << " 秒\n";
        }
        if (disturbed && observation.valid && command.vx < 0.0f) {
            // 目标射线可以偏离主点，分离沿射线前飞的分量后检查纠偏方向。
            const double forward = std::clamp(speed[2] * std::cos(heading) + speed[0] * std::sin(heading),
                                              0.0, double(runtime.flight.advance_speed_mps));
            const double right_correction = -command.vy - forward * observation.center_ray.x;
            const double down_correction = command.vz - forward * observation.center_ray.y;
            const bool yaw_correct = fixed_heading
                ? (heading == 0.0 ? command.vyaw == 0.0f : command.vyaw * heading > 0.0)
                : command.vyaw * observation.error_x_px < 0.0f;
            if (right_correction * observation.error_x_px > 0.0f && yaw_correct &&
                down_correction * observation.error_y_px > 0.0f)
                corrected = true;
        }
        check(machine.state() != FlightState::Failsafe, "真实投影与连续运动反馈保持控制状态有效");
        if (machine.state() == FlightState::FlyForward)
            check(command.vx == -runtime.flight.advance_speed_mps,
                  "渲染闭环中从开始穿越到切换后退前每帧保持前飞速度");
        const bool crossing = machine.state() == FlightState::FlyForward ||
                              machine.state() == FlightState::FlyBackward;
        const float forward_limit = crossing ? runtime.flight.advance_speed_mps
                                             : runtime.flight.max_forward_speed_mps;
        check(std::abs(command.vx) <= forward_limit + 1e-6f &&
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
        if (previous == FlightState::FlyForward) {
            check(!guide.valid && !machine.needsGuideObservation(),
                  "前飞全程停止检测引导灯，面积确认前后均不依赖引导灯");
            check(flight_started >= 0.0, "前飞计时具有固定的进入时刻");
            const double deadline = committed
                ? committed_at + passage_seconds : flight_started + runtime.flight.advance_timeout_seconds;
            const bool expired = seconds + 1e-6 >= deadline;
            check(machine.state() == (expired ? FlightState::FlyBackward : FlightState::FlyForward),
                  "面积计时和最大前飞期限均在首次到期的控制周期开始后退，观测切换不重置期限");
        }
        if (previous == FlightState::FlyForward && machine.state() == FlightState::FlyBackward) {
            if (expected == PassageTrigger::Area || expected == PassageTrigger::EarlyRetreat)
                check(committed, "指定的面积计时场景必须完成面积确认");
            if (expected == PassageTrigger::Timeout)
                check(area_reached && !centered_above_threshold && !committed,
                      "面积达标但中心未完成稳定确认时应按最大前飞期限后退");
            check(command.vx > 0.0f && !machine.needsArmorObservation(),
                  "到时当帧停止视觉控制并发出后退指令");
            backward = true;
            backward_at = seconds;
            backward_z = camera[2];
            backward_x = camera[0];
            backward_heading = heading;
            tail_cleared_before_backward = camera[2] - camera_to_tail * std::cos(heading) > plane_z;
        }
        if (machine.state() == FlightState::Land && !landed) {
            landed = true;
            land_z = camera[2];
            retreat = (backward_x - camera[0]) * std::sin(backward_heading) +
                      (backward_z - land_z) * std::cos(backward_heading);
        }
        const double alpha = 1.0 - std::exp(-dt / 0.15);
        const cv::Vec3d requested(-command.vx * std::sin(heading) - command.vy * std::cos(heading),
                                  command.vz,
                                  -command.vx * std::cos(heading) + command.vy * std::sin(heading));
        speed += alpha * (requested - speed);
        const double yaw_alpha = delayed_vision ? 1.0 - std::exp(-dt / 0.20) : alpha;
        heading_speed += yaw_alpha * (-command.vyaw - heading_speed);
        const cv::Vec3d previous_camera = camera;
        camera += speed * dt;
        heading += heading_speed * dt;
        if ((previous_camera[2] <= plane_z && camera[2] > plane_z) ||
            (previous_camera[2] > plane_z && camera[2] <= plane_z)) {
            // 用本周期的运动线段与框面的交点计算通过时的实际偏差。
            const double fraction = (plane_z - previous_camera[2]) / (camera[2] - previous_camera[2]);
            const auto intersection = previous_camera + fraction * (camera - previous_camera);
            if (camera[2] > plane_z) {
                crossed = true;
                check(std::abs(intersection[0]) < half_width * 0.5 &&
                          std::abs(intersection[1]) < half_height * 0.5,
                      "前飞时穿越点位于框口中央一半宽度和高度内");
                std::cout << "穿过框面时水平偏差 " << intersection[0] * 1000.0
                          << " 毫米，垂直偏差 " << intersection[1] * 1000.0 << " 毫米\n";
            }
            check(std::abs(intersection[0]) + 0.04 < half_width &&
                      std::abs(intersection[1]) + 0.03 < half_height,
                  "测试场景中的飞行器包络经过框口内部");
        }
    }
    check(backward && landed && machine.state() == FlightState::Finished && command.land_done,
          "正式检测、前飞、实测位移后退与降落组成完整流程");
    check(observations >= 8, "穿框行程使用多次正式图像检测观测");
    if (expected == PassageTrigger::EarlyRetreat)
        check(!tail_cleared_before_backward, "半速下提前计时的反例应能检出机尾未通过框面");
    else if (gate_offset_deg != 0.0 || drift_side != 0.0 || side_obstacles || passage_seconds >= 1.0)
        check(crossed && tail_cleared_before_backward, "完整穿越场景中机尾通过框面后才后退");
    const double expected_backward = committed ? committed_at + passage_seconds
        : flight_started + runtime.flight.advance_timeout_seconds;
    check(backward_at + 1e-6 >= expected_backward && backward_at - dt < expected_backward + 1e-6,
          "实际后退起点对应面积期限或固定最大期限后的首个控制周期");
    check(offset_sign == 0.0 || (disturbed && corrected),
          "带初始偏移和速度扰动时，视觉前飞同时修正横移、偏航和高度");
    check(std::abs(retreat - runtime.flight.retreat_distance_m) <=
              std::min(runtime.flight.distance_tolerance_m, runtime.flight.retreat_distance_m * 0.10f) + 0.01,
          "渲染场景中的实际后退距离达到配置要求");
    if (stay_beyond_frame) {
        check(crossed && tail_cleared_before_backward && observation_lost_after_commit,
              "较长计时场景中框口出画后保持航向与高度，机尾通过后开始后退");
        check(land_z - camera_to_tail * std::cos(heading) > plane_z,
              "较长穿越行程下，完成后退后机尾仍位于框口另一侧");
    }
    if (committed && passage_seconds == 0.0)
        check(!observation_lost_after_commit && !tail_cleared_before_backward,
              "零时长在面积确认当帧后退，框口仍然可见且机尾尚未通过");
    std::cout << "通过：实际灯条渲染穿越，初始视角=" << initial_angle * 180.0 / CV_PI
              << " 度" << (intermittent ? "，近侧灯条交替遮挡" : "") << "，附加横向偏移=" << offset_sign * 0.05
              << " 米，穿框速度=" << runtime.flight.advance_speed_mps
              << " 米/秒，视觉帧率=" << 1.0 / dt
              << "，后退触发=" << (committed ? "面积确认计时" : "最大前飞期限")
              << "，前飞开始=" << flight_started << " 秒，面积确认=" << (committed ? committed_at : -1.0)
              << " 秒，开始后退=" << backward_at << " 秒，面积确认后前飞时间=" << passage_seconds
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
            fc.height_m = fc.optical_flow_distance_m = static_cast<float>(
                config.flight_height_m - (position_y - initial_y));
            // 将同一运动模型的位置和航向转换为飞控 NED 遥测。
            fc.local_x_m = static_cast<float>(position_z);
            fc.local_y_m = static_cast<float>(position_x);
            fc.local_z_m = static_cast<float>(position_y);
            const double heading = std::remainder(-yaw, 2.0 * CV_PI);
            fc.heading_rad = static_cast<float>(heading < 0.0 ? heading + 2.0 * CV_PI : heading);
            const auto command = machine.update(fc, target, timeAt(30.0 + i * dt));
            const auto& diagnostics = machine.diagnostics();
            if (ratio >= config.preferred_ellipse_axis_ratio && diagnostics.front_alignment_complete) {
                const double radial = z * command.vx + x * command.vy;
                check(machine.state() == FlightState::Track && !diagnostics.shape_probe_active &&
                          radial >= -1e-6,
                      "仅引导灯闭环达到最终轴比并完成稳定确认后保持近处跟踪，停止圆周及径向接近");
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
    cv::setNumThreads(1);
    RuntimeConfig site;
    check(loadRuntimeConfig("config/fly_config.yaml", "config/camera_config.yaml",
                             "config/armor_config.yaml", site), "加载正式程序共用配置");
    check(site.flight.target_heading_rad.has_value(), "现场配置提供框口目标航向");
    checkHeadingSelection(site);
    checkPassageTilt(site);
    // 单独验证未配置航向时的视觉判断，保留全部原有圆周与穿框场景。
    auto config = site;
    config.flight.target_heading_rad.reset();
    checkTrackCenterPriority(config);
    checkSearchAndGuideLossPriority(config);
    checkFrameStageTransitions(config);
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
    check(machine.state() == FlightState::ArmorAlign && command.vx == 0.0f && command.vy < 0.0f &&
              command.vyaw < 0.0f && command.vz < 0.0f,
          "Armor 可见时允许偏离引导灯目标中心进入二维调整");
    const auto ray = centerRay(config);
    const auto centered = projectedPoint(config, {ray.x, ray.y, 1.0});
    check(centered.valid && std::abs(centered.bearing_error_rad) < 1e-6f &&
              std::abs(centered.elevation_error_rad) < 1e-6f, "标定主点偏移下画面中心具有零视线角误差");
    for (int frame = 0; frame < 20 && machine.state() == FlightState::ArmorAlign; ++frame) {
        seconds += 0.05;
        command = machine.update(fc, guide, timeAt(seconds), centered);
        if (frame == 0)
            check(machine.state() == FlightState::ArmorAlign, "首次中心观测保留减速与运动确认");
    }
    check(machine.state() == FlightState::FlyForward &&
              std::abs(command.vx + config.flight.advance_speed_mps) < 1e-6f,
          "标定画面中心稳定后在进入前飞当帧输出配置的穿框速度");
    const double timeout = config.flight.advance_timeout_seconds;
    command = machine.update(fc, {}, timeAt(seconds + timeout * 0.5));
    check(machine.state() == FlightState::FlyForward && !machine.passageCommitted() &&
              std::abs(command.vx + config.flight.advance_speed_mps) < 1e-6f,
          "按现场配置前飞时，框口失去观测且尚未超时，继续保持配置速度");
    command = machine.update(fc, {}, timeAt(seconds + timeout));
    const bool retreat = config.flight.advance_speed_mps > 0.0f && config.flight.retreat_distance_m > 0.0f;
    check(retreat ? machine.state() == FlightState::FlyBackward && command.vx > 0.0f
                  : machine.state() == FlightState::Land && command.vx == 0.0f,
          "现场配置的前飞期限到达时，按后退距离和速度进入后退或降落");

    checkFixedPlaneControl(config);
    checkQuadrilateralDetection(config);
    RuntimeConfig red = config;
    red.armor.color = "red";
    checkQuadrilateralDetection(red);
    // 固定框面位于前方 0.40 米，运动时序需覆盖慢速接近、机尾通过和后退。
    auto passage = config;
    passage.flight.target_distance_m = 0.40f;
    passage.flight.advance_speed_mps = 1.20f;
    passage.flight.advance_duration_seconds = 1.0f;
    passage.flight.advance_timeout_seconds = 2.0f;
    auto fixed = passage;
    fixed.armor_target_y_offset_ratio = 0.0f;
    fixed.flight.advance_speed_mps = 0.60f;
    // 固定投影场景的面积门槛用于分别检验面积计时和中心失稳超时。
    fixed.flight.armor_pass_area_ratio = 0.35f;
    checkRenderedPassage(fixed, fixed.flight.advance_duration_seconds, false);
    checkRenderedPassage(fixed, 0.0, false);
    checkRenderedPassage(fixed, 0.05, false);
    checkRenderedPassage(fixed, 1.5, true);
    // 在图像几何中心和配置目标像素下分别验证偏移、速度扰动和两种后退条件。
    auto slower = fixed;
    slower.flight.advance_speed_mps = 0.30f;
    auto early = slower;
    early.flight.armor_pass_area_ratio = 0.10f;
    for (double sign : {-1.0, 1.0}) {
        checkRenderedPassage(early, 1.0, false, sign, 0.0, PassageTrigger::EarlyRetreat);
        checkRenderedPassage(slower, slower.flight.advance_duration_seconds, false, sign);
        checkRenderedPassage(fixed, fixed.flight.advance_duration_seconds, false, sign, 0.0,
                             sign < 0 ? PassageTrigger::Area : PassageTrigger::Timeout);
    }
    // 保持发送频率和观测超时配置，分别检查每个周期和每两个周期更新一次视觉的情况。
    for (int periods : {1, 2})
        for (double sign : {0.0, -1.0, 1.0})
            checkRenderedPassage(passage, passage.flight.advance_duration_seconds, false, sign, 0.0,
                                 PassageTrigger::Either, BarOcclusion::None, periods);
    auto directed = passage;
    directed.flight.target_heading_rad = site.flight.target_heading_rad;
    for (double side : {-1.0, 1.0})
        for (int periods : {1, 2})
            for (bool delay : {false, true})
                checkRenderedPassage(site, site.flight.advance_duration_seconds, false, 0.0, 0.0,
                                     PassageTrigger::Either, BarOcclusion::None, periods, 0.0, delay, side);
    for (int periods : {1, 2})
        for (double sign : {-1.0, 1.0})
            checkRenderedPassage(directed, directed.flight.advance_duration_seconds, false, sign, 0.0,
                                 PassageTrigger::Either, BarOcclusion::None, periods);
    for (double sign : {-1.0, 1.0}) {
        checkRenderedPassage(fixed, fixed.flight.advance_duration_seconds, false, 0.0, sign * CV_PI / 4.0);
        checkRenderedPassage(passage, passage.flight.advance_duration_seconds, false, 0.0, sign * CV_PI / 4.0,
                             PassageTrigger::Either);
        for (int periods : {1, 2}) {
            checkRenderedPassage(site, site.flight.advance_duration_seconds, false, 0.0, sign * CV_PI / 10.0,
                                 PassageTrigger::Either, BarOcclusion::Fixed, periods, sign);
            checkRenderedPassage(site, site.flight.advance_duration_seconds, false, 0.0, sign * CV_PI / 10.0,
                                 PassageTrigger::Either, BarOcclusion::Fixed, periods, sign, true);
            checkRenderedPassage(site, site.flight.advance_duration_seconds, false, 0.0, sign * CV_PI / 4.0,
                                 PassageTrigger::Either, BarOcclusion::Fixed, periods, 0.0, true);
            checkRenderedPassage(passage, passage.flight.advance_duration_seconds, false, 0.0, sign * CV_PI / 4.0,
                                 PassageTrigger::Either, BarOcclusion::Fixed, periods);
            for (auto occlusion : {BarOcclusion::Fixed, BarOcclusion::Intermittent}) {
                checkRenderedPassage(config, config.flight.advance_duration_seconds, false, 0.0, sign * CV_PI / 4.0,
                                     PassageTrigger::Either, occlusion, periods);
                checkRenderedPassage(site, site.flight.advance_duration_seconds, false, 0.0, sign * CV_PI / 4.0,
                                     PassageTrigger::Either, occlusion, periods);
            }
        }
    }
    for (double offset : {-5.0, -3.0, 3.0, 5.0}) {
        for (int periods : {1, 2}) {
            checkRenderedPassage(site, site.flight.advance_duration_seconds, false, 0.0, 0.0,
                                 PassageTrigger::Either, BarOcclusion::None, periods, 0.0, false, 0.0, offset);
            checkRenderedPassage(site, site.flight.advance_duration_seconds, false, 0.0, -offset * CV_PI / 180.0,
                                 PassageTrigger::Either, BarOcclusion::None, periods, 0.0, true, 0.0, offset);
        }
    }
    std::cout << "通过：固定世界平面二维闭环、引导灯圆周、运动预测与短窗口中心确认\n";
}
