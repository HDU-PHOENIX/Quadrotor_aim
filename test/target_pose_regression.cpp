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

bool stopped(const FcCommand& command) {
    return command.vx == 0.0f && command.vy == 0.0f && command.vz == 0.0f && command.vyaw == 0.0f;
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

// 使用已知图像四边形绘制两根灯条，二维中心为四个端点的均值。
void checkQuadrilateralDetection(const RuntimeConfig& runtime) {
    const std::vector<std::vector<cv::Point2f>> quadrilaterals{
        {{110.0f, 55.0f}, {200.0f, 55.0f}, {200.0f, 115.0f}, {110.0f, 115.0f}},
        {{104.0f, 48.0f}, {209.0f, 68.0f}, {199.0f, 116.0f}, {109.0f, 118.0f}},
        {{112.0f, 68.0f}, {203.0f, 48.0f}, {207.0f, 118.0f}, {117.0f, 116.0f}}};
    int observations = 0;
    for (const auto& quad : quadrilaterals) {
        cv::Point2f center;
        for (const auto& point : quad) center += point * 0.25f;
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
                check(cv::norm(detected.pixel_center - center) <= 1.5,
                      "二维中心符合已知四端点均值");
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

cv::Mat renderFixedPlane(const RuntimeConfig& runtime, const cv::Vec3d& camera, double heading) {
    cv::Mat high(720, 1280, CV_8UC3, cv::Scalar::all(0));
    cv::Mat matrix = runtime.camera_matrix.clone();
    matrix.row(0) *= 4.0;
    matrix.row(1) *= 4.0;
    for (double x : {-0.20, 0.20}) {
        std::vector<cv::Point3d> points;
        for (const auto& world : {cv::Vec3d(x - 0.012, -0.12, 1.0), cv::Vec3d(x + 0.012, -0.12, 1.0),
                                  cv::Vec3d(x + 0.012, 0.12, 1.0), cv::Vec3d(x - 0.012, 0.12, 1.0)}) {
            const auto point = worldToCamera(world, camera, heading);
            check(point[2] > 0.0, "固定平面在相机前方");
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
                    cv::Point2f actual_error;
                    for (double x : {-0.20, 0.20}) {
                        for (double y : {-0.12, 0.12}) {
                            const auto point = projectedPoint(runtime, worldToCamera({x, y, 1.0}, camera, heading));
                            check(point.valid, "固定平面四个真实端点保持在画面内");
                            actual_error += cv::Point2f(point.error_x_px, point.error_y_px) * 0.25f;
                        }
                    }
                    check(stopped(command) &&
                              std::abs(actual_error.x) <= runtime.flight.armor.center_tolerance_px + 1.5f &&
                              std::abs(actual_error.y) <= runtime.flight.armor.center_tolerance_px + 1.5f,
                          "固定平面四端点真实投影的均值进入画面中心区域");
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

void checkTrackHeightPriority(const RuntimeConfig& runtime) {
    const auto& config = runtime.flight;
    const float desired_y = 180.0f * (0.5f + runtime.light_target_y_offset_ratio);
    const float guide_y = std::min(175.0f, desired_y + 12.0f);
    const float depth = std::max(config.front_observe_distance_m,
                                config.target_distance_m + 2.0f * config.distance_tolerance_m);
    const auto guide = guideTarget(runtime, guide_y, depth);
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
          "高度优先级使用实际相机标定换算的像素观测");

    FcState fc;
    fc.heartbeat_valid = fc.height_valid = fc.optical_flow_distance_valid = true;
    fc.local_position_valid = fc.heading_valid = true;
    fc.height_m = fc.optical_flow_distance_m = config.flight_height_m;
    FlightStateMachine priority(config), guide_only(config);
    priority.update(fc, guide, timeAt(80.0));
    guide_only.update(fc, guide, timeAt(80.0));
    FcCommand guide_command;
    const auto step = [&](const ArmorTarget& armor, double seconds) {
        guide_command = guide_only.update(fc, guide, timeAt(seconds));
        const auto command = priority.update(fc, guide, timeAt(seconds), armor);
        check(priority.state() == FlightState::Track,
              "距离尚远时气球中心到位仍继续引导灯跟踪");
        check(std::abs(command.vx - guide_command.vx) < 1e-6f &&
                  std::abs(command.vy - guide_command.vy) < 1e-6f &&
                  std::abs(command.vyaw - guide_command.vyaw) < 1e-6f,
              "气球高度优先时前后、横向和偏航仍使用相同引导灯反馈");
        check(std::abs(command.vz) <= config.max_vertical_speed_mps,
              "气球高度优先遵守共同垂直速度上限");
        return command;
    };
    auto command = step(above, 80.05);
    check(guide_command.vz > 0.0f && command.vz < 0.0f,
          "引导灯要求下降而气球位于上方时优先上升");
    command = step(centered, 80.10);
    check(command.vz == 0.0f && guide_command.vz > 0.0f,
          "气球垂直居中后停止升降并排除引导灯接近补偿");
    command = step(below, 80.15);
    check(command.vz > 0.0f, "气球位于画面下方时下降");
    command = step({}, 80.20);
    check(std::abs(command.vz - guide_command.vz) < 1e-6f,
          "当帧气球不可见时立即使用引导灯的垂直反馈");
    command = step(above, 80.25);
    ArmorAiming fresh(config.armorAimConfig());
    fresh.reset(timeAt(80.25));
    const float fresh_speed = fresh.trackHeight(above, timeAt(80.25));
    check(command.vz < 0.0f && std::abs(command.vz - fresh_speed) < 1e-6f,
          "气球重新出现后重新建立高度滤波并采用当前方向");
    command = step(below, 80.30);
    check(command.vz > 0.0f, "气球越过画面中心后立即采用下降方向");
    command = step(above, 80.30 + config.armor.timeout_seconds + 1.0);
    check(command.vz < 0.0f, "引导灯跟踪阶段的气球高度控制不受中心调整计时影响");

    const auto near_guide = guideTarget(runtime, guide_y, config.target_distance_m);
    const double near_start = 81.35 + config.armor.timeout_seconds;
    for (int i = 0; i < 80 && priority.state() == FlightState::Track; ++i)
        priority.update(fc, near_guide, timeAt(near_start + i * 0.05), above);
    check(priority.state() == FlightState::ArmorAlign &&
              !priority.diagnostics().armor.timed_out &&
              priority.diagnostics().armor.elapsed_seconds == 0.0f,
          "进入中心调整状态时独立开始该状态的超时计时");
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
            if (diagnostics.shape_probe_active) {
                orbited = orbited || diagnostics.shape_probe_angular_speed_radps > 0.0f;
                reversed = reversed || diagnostics.shape_probe_direction < 0;
                const double translation_rate = (z * command.vy - x * command.vx) / (x * x + z * z);
                check(std::abs(translation_rate - diagnostics.shape_probe_direction *
                               diagnostics.shape_probe_angular_speed_radps) < 1e-5,
                      "圆周实际输出保持切向速度与角速度对应");
            }
            if (machine.state() == FlightState::ArmorAlign || machine.state() == FlightState::FlyForward) {
                check(armor.valid && std::abs(z - config.target_distance_m) <= config.distance_tolerance_m &&
                          ratio >= config.preferred_ellipse_axis_ratio &&
                          diagnostics.average_shape_ratio >= config.preferred_ellipse_axis_ratio &&
                          diagnostics.front_alignment_complete,
                      "圆周调整在距离、正面轴比及当前 Armor 可见时完成");
                completed = true;
                break;
            }
            check(machine.state() == FlightState::Track, "圆周运动学验证保持有效跟踪");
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
    checkTrackHeightPriority(config);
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
    seconds += 0.05;
    command = machine.update(fc, {}, timeAt(seconds), centered);
    check(machine.state() == FlightState::FlyForward && command.vx < 0.0f,
          "中心单帧进入区域后当帧前飞");

    checkFixedPlaneControl(config);
    checkQuadrilateralDetection(config);
    RuntimeConfig red = config;
    red.armor.color = "red";
    checkQuadrilateralDetection(red);
    std::cout << "通过：固定世界平面二维闭环、引导灯圆周、可见目标切换和单帧中心完成\n";
}
