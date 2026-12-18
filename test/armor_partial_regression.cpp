#include "state_machine.hpp"
#include "camera_intrinsics.hpp"

#include <opencv2/imgproc.hpp>
#if CV_VERSION_MAJOR >= 5
#include <opencv2/geometry.hpp>
#else
#include <opencv2/calib3d.hpp>
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

struct ProjectedFrame {
    cv::Mat image;
    std::vector<cv::Point2f> corners;
    cv::Point2f center;
};

ProjectedFrame project(const cv::Mat& matrix, const cv::Mat& distortion,
                       float roll, float vertical, float height = 0.70f,
                       float horizontal = 0.0f, float yaw = 0.0f) {
    const std::vector<cv::Point3f> points{{-0.3f, -height * 0.5f, 0.0f},
        {0.3f, -height * 0.5f, 0.0f}, {0.3f, height * 0.5f, 0.0f},
        {-0.3f, height * 0.5f, 0.0f}, {0.0f, 0.0f, 0.0f}};
    std::vector<cv::Point2f> projected;
    cv::projectPoints(points, cv::Vec3d(0.0, yaw, roll), cv::Vec3d(horizontal, vertical, 1.0),
                      matrix, distortion, projected);
    ProjectedFrame result{cv::Mat(180, 320, CV_8UC3, cv::Scalar::all(0)),
        {projected.begin(), projected.begin() + 4}, projected[4]};
    if (distortion.empty()) {
        cv::line(result.image, result.corners[0], result.corners[3], cv::Scalar(255, 0, 0), 4, cv::LINE_AA);
        cv::line(result.image, result.corners[1], result.corners[2], cv::Scalar(255, 0, 0), 4, cv::LINE_AA);
    } else {
        // 分段投影真实灯条，保留畸变造成的弯曲和画面边界截断。
        for (float x : {-0.3f, 0.3f}) {
            std::vector<cv::Point3f> bar;
            for (int sample = 0; sample <= 32; ++sample)
                bar.emplace_back(x, height * (sample / 32.0f - 0.5f), 0.0f);
            std::vector<cv::Point2f> image_points;
            cv::projectPoints(bar, cv::Vec3d(0.0, yaw, roll),
                cv::Vec3d(horizontal, vertical, 1.0), matrix, distortion, image_points);
            std::vector<cv::Point> pixels;
            for (const auto& point : image_points)
                pixels.emplace_back(cvRound(point.x * 16.0f), cvRound(point.y * 16.0f));
            cv::polylines(result.image, std::vector<std::vector<cv::Point>>{pixels},
                          false, cv::Scalar(255, 0, 0), 4, cv::LINE_AA, 4);
        }
    }
    return result;
}

ProjectedFrame project(float roll, float vertical, float height = 0.70f,
                       float horizontal = 0.0f, float yaw = 0.0f) {
    const cv::Mat matrix = (cv::Mat_<double>(3, 3) << 180.0, 0.0, 160.0,
        0.0, 180.0, 90.0, 0.0, 0.0, 1.0);
    return project(matrix, {}, roll, vertical, height, horizontal, yaw);
}
}

int main() {
    ArmorParams params;
    check(loadArmorParams("config/armor_config.yaml", params), "无法读取项目灯条配置");
    params.color = "blue";
    cv::FileStorage calibration("config/camera_config.yaml", cv::FileStorage::READ);
    cv::Mat calibrated_matrix, distortion;
    check(calibration.isOpened() && readScaledCameraMatrix(calibration, {320, 180}, calibrated_matrix) &&
          readDistortionCoefficients(calibration, distortion), "无法读取实际相机标定与畸变参数");
    double maximum_calibrated_error = 0.0;
    const auto start = std::chrono::steady_clock::now();
    for (float roll : {-0.20f, 0.20f}) {
        for (float direction : {-1.0f, 1.0f}) {
            const auto full = project(roll, direction * 0.05f);
            const auto clipped = project(roll, direction * 0.13f);
            const auto complete = detectArmor(full.image, params);
            check(complete.found && !complete.partial && complete.corners.size() == 4,
                  "完整投影框口保持原有检测结果");
            check(!detectArmor(clipped.image, params).found, "残缺灯条需要近期完整框口提供约束");
            const auto partial = detectArmor(clipped.image, params, &complete);
            check(partial.found && partial.partial && partial.corners.size() == 4 && !partial.bar_axes_reliable,
                  "一根完整灯条和另一根未截断端点恢复短时中心");
            check(cv::norm(partial.pixel_center - clipped.center) < 2.0,
                  "恢复的中心接近真实投影中心");
            for (int i = 0; i < 4; ++i)
                check(cv::norm(partial.corners[i] - clipped.corners[i]) < 2.0,
                      "恢复的角点接近真实投影端点");
            const cv::Mat matrix = (cv::Mat_<double>(3, 3) << 180.0, 0.0, 160.0,
                0.0, 180.0, 90.0, 0.0, 0.0, 1.0);
            const auto observation = makeArmorTarget(partial, clipped.image.size(), matrix);
            check(observation.valid && observation.partial && !observation.front_geometry_valid &&
                  std::abs(observation.error_y_px - (clipped.center.y - 90.0f)) < 2.0f,
                  "恢复中心经正式观测转换继续提供实际中心误差");
            std::vector<cv::Point2f> visible;
            const std::vector<cv::Point2f> boundary{{0, 0}, {320, 0}, {320, 180}, {0, 180}};
            const float expected_area = cv::intersectConvexConvex(partial.corners, boundary, visible) / 57600.0f;
            check(std::abs(observation.area_ratio - expected_area) < 1e-6f &&
                  observation.area_ratio < cv::contourArea(partial.corners) / 57600.0f,
                  "残缺观测的面积只统计画面内的可见部分");
            ArmorAiming aiming;
            aiming.reset(start);
            for (int sample = 0; sample < 5; ++sample) {
                const auto command = aiming.update(observation,
                    start + std::chrono::milliseconds(50 * sample));
                check(command.vz * observation.error_y_px > 0.0f &&
                      !aiming.diagnostics().complete,
                      "恢复中心参与升降修正，残缺观测不单独完成启程确认");
            }

            StateMachineConfig flight;
            flight.target_distance_m = 1.0f;
            flight.armor.center_tolerance_px = 10.0f;
            flight.preferred_ellipse_axis_ratio = 0.0f;
            FlightStateMachine machine(flight);
            FcState fc;
            fc.heartbeat_valid = fc.optical_flow_distance_valid = fc.height_valid = true;
            fc.local_position_valid = fc.heading_valid = true;
            fc.height_m = fc.optical_flow_distance_m = flight.flight_height_m;
            fc.local_z_m = -flight.flight_height_m;
            const auto full_target = makeArmorTarget(complete, full.image.size(), matrix);
            const VisionTarget guide{true, 0.0f, direction * 0.05f, 1.0f, 1.0f};
            machine.update(fc, guide, start);
            for (int sample = 1; sample <= 6; ++sample)
                machine.update(fc, guide, start + std::chrono::milliseconds(50 * sample), full_target);
            check(machine.state() == FlightState::FlyForward,
                  "真实完整框口投影通过中心确认进入前飞");
            const auto correction = machine.update(fc, {},
                start + std::chrono::milliseconds(350), observation);
            check(machine.state() == FlightState::FlyForward && !machine.passageCommitted() &&
                  correction.vx == -flight.advance_speed_mps && correction.vz * observation.error_y_px > 0.0f,
                  "残缺观测下保持前飞速度并修正高度，裁剪面积不触发计时");
            check(!detectArmor(clipped.image, params, &partial).found,
                  "残缺观测不能替代完整框口成为几何参考");
            const auto shifted = project(roll, direction * 0.13f, 0.70f, 0.40f);
            check(!detectArmor(shifted.image, params, &complete).found,
                  "残缺框口中心超出历史四边形时拒绝推算缺失端点");
            const int clipped_top = direction < 0.0f ? (roll > 0.0f ? 0 : 1)
                : (roll > 0.0f ? 1 : 0);
            const int clipped_bottom = clipped_top == 0 ? 3 : 2;
            cv::Mat ambiguous = clipped.image.clone();
            const cv::Point2f shift(roll * direction < 0.0f ? -14.0f : 14.0f, 0.0f);
            cv::line(ambiguous, clipped.corners[clipped_top] + shift,
                     clipped.corners[clipped_bottom] + shift, cv::Scalar(255, 0, 0), 4, cv::LINE_AA);
            check(!detectArmor(ambiguous, params, &complete).partial,
                  "存在多个可行的残缺灯条组合时拒绝恢复");
            cv::Mat full_priority = full.image.clone();
            cv::line(full_priority, {65, -10}, {65, 75}, cv::Scalar(255, 0, 0), 4, cv::LINE_AA);
            const auto priority = detectArmor(full_priority, params, &complete);
            check(priority.found && !priority.partial &&
                  cv::norm(priority.pixel_center - complete.pixel_center) < 1e-5,
                  "额外残缺灯条不能覆盖完整框口结果");

            ArmorTracker tracker;
            check(tracker.detect(full.image, params, start, 0.20f).found, "跟踪器建立完整观测");
            check(tracker.detect(clipped.image, params, start + std::chrono::milliseconds(50), 0.20f).partial,
                  "跟踪器输出短时残缺中心");
            check(tracker.detect(clipped.image, params, start + std::chrono::milliseconds(150), 0.20f).partial,
                  "完整参考有效期内继续恢复中心");
            check(!tracker.detect(clipped.image, params, start + std::chrono::milliseconds(250), 0.20f).found,
                  "连续残缺观测不能刷新完整参考有效期");
            check(tracker.detect(full.image, params, start + std::chrono::milliseconds(300), 0.20f).found,
                  "重新看到完整框口后恢复完整检测");
            const auto angled = project(roll, direction * 0.05f, 0.70f, 0.0f, 0.10f);
            const auto raw = detectArmor(angled.image, params);
            check(raw.found && tracker.detect(angled.image, params, start + std::chrono::milliseconds(350), 0.20f).found,
                  "完整框口改变视角后保持连续观测");
            const auto filtered = tracker.detect(full.image, params, start + std::chrono::milliseconds(400), 0.20f);
            check(filtered.found && complete.corners != filtered.corners,
                  "相邻完整投影的角点参与平滑");
            const auto restored = tracker.detect(clipped.image, params, start + std::chrono::milliseconds(450), 0.20f);
            check(restored.partial && partial.corners == restored.corners,
                  "残缺恢复使用最近一次完整观测的原始角点");
            check(tracker.detect(angled.image, params, start + std::chrono::milliseconds(500), 0.20f).corners ==
                      raw.corners, "残缺观测后重新建立角点历史");

            const auto both_clipped = project(roll, direction * 0.30f);
            check(!detectArmor(both_clipped.image, params, &complete).found,
                  "两根灯条均被裁剪时不输出无法确定的中心");
            const auto two_ends = project(roll, 0.0f, 1.60f);
            check(!detectArmor(two_ends.image, params, &complete).found,
                  "灯条上下两端均出画时不恢复中心");
            const auto lateral = project(roll, 0.0f, 0.70f, 0.65f);
            check(!detectArmor(lateral.image, params, &complete).partial,
                  "侧向出画不进入单端点恢复");
            for (float yaw : {-0.15f, 0.15f}) {
                const auto perspective_full = project(roll, direction * 0.03f, 0.70f, 0.0f, yaw);
                const auto perspective_clipped = project(roll, direction * 0.13f, 0.70f, 0.0f, yaw);
                const auto reference = detectArmor(perspective_full.image, params);
                check(reference.found && !reference.partial, "透视场景首先建立完整框口");
                const auto recovered = detectArmor(perspective_clipped.image, params, &reference);
                check(recovered.found && recovered.partial &&
                      cv::norm(recovered.pixel_center - perspective_clipped.center) < 2.0,
                      "轻微透视和单端点出画时恢复中心误差保持有限");

                const float base_y = static_cast<float>((90.0 - calibrated_matrix.at<double>(1, 2)) /
                    calibrated_matrix.at<double>(1, 1));
                const float base_x = static_cast<float>((160.0 - calibrated_matrix.at<double>(0, 2)) /
                    calibrated_matrix.at<double>(0, 0));
                const auto real_full = project(calibrated_matrix, distortion, roll,
                    base_y + direction * 0.03f, 0.70f, base_x, yaw);
                const auto real_clipped = project(calibrated_matrix, distortion, roll,
                    base_y + direction * 0.15f, 0.70f, base_x, yaw);
                const auto real_reference = detectArmor(real_full.image, params);
                check(real_reference.found && !real_reference.partial, "实际畸变投影建立完整框口参考");
                const auto real_partial = detectArmor(real_clipped.image, params, &real_reference);
                check(real_partial.found && real_partial.partial, "实际畸变投影恢复单端点残缺框口");
                const auto real_target = makeArmorTarget(real_partial, real_clipped.image.size(),
                    calibrated_matrix, distortion);
                const double center_error = cv::norm(cv::Point2f(real_target.error_x_px + 160.0f,
                    real_target.error_y_px + 90.0f) - real_clipped.center);
                maximum_calibrated_error = std::max(maximum_calibrated_error, center_error);
                std::cout << "实际标定投影 roll=" << roll << " yaw=" << yaw
                          << " 纵向移动方向=" << direction << " 中心误差=" << center_error << " 像素\n";
                check(real_target.valid && real_target.partial && !real_target.front_geometry_valid &&
                      center_error < 2.0, "实际标定下恢复中心及正式观测误差小于两像素");
                auto clipped_corners = real_clipped.corners;
                unsigned int outside = 0;
                for (auto& point : clipped_corners) {
                    if (point.y < 0.0f || point.y >= real_clipped.image.rows) ++outside;
                    point.y = std::clamp(point.y, 0.0f, 179.0f);
                }
                cv::Point2f clipped_center;
                check(outside == 1 && armorQuadrilateralCenter(clipped_corners, clipped_center) &&
                      center_error < cv::norm(clipped_center - real_clipped.center),
                      "恢复中心比裁剪后可见四边形中心更接近真实框口中心");
                std::vector<cv::Point2f> expected_rays;
                cv::undistortPoints(std::vector<cv::Point2f>{real_clipped.center, {160.0f, 90.0f}},
                    expected_rays, calibrated_matrix, distortion);
                check(std::abs(real_target.bearing_error_rad -
                      (std::atan(expected_rays[0].x) - std::atan(expected_rays[1].x))) <
                          2.0 / calibrated_matrix.at<double>(0, 0) &&
                      std::abs(real_target.elevation_error_rad -
                      (std::atan(expected_rays[0].y) - std::atan(expected_rays[1].y))) <
                          2.0 / calibrated_matrix.at<double>(1, 1),
                      "实际畸变投影的水平及垂直角误差保持在两像素对应范围内");
            }
        }
    }
    std::cout << "通过：真实投影灯条的单端点恢复、参考过期及不足观测拒绝，实际标定最大中心误差="
              << maximum_calibrated_error << " 像素\n";
}
