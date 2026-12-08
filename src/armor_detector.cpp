#include "armor_detector.hpp"

#if CV_VERSION_MAJOR >= 5
#include <opencv2/geometry.hpp>
#else
#include <opencv2/calib3d.hpp>
#endif
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <iostream>
#include <utility>

namespace {

std::vector<cv::Point3f> objectPoints(const ArmorParams& params) {
    const float center_spacing = params.outer_spacing_m - params.light_width_m;
    const float half_spacing = center_spacing * 0.5f;
    const float half_length = params.light_length_m * 0.5f;
    return {{-half_spacing, -half_length, 0.0f},
            { half_spacing, -half_length, 0.0f},
            { half_spacing,  half_length, 0.0f},
            {-half_spacing,  half_length, 0.0f}};
}

float normalizedAngle(float angle) {
    while (angle >= 90.0f) angle -= 180.0f;
    while (angle < -90.0f) angle += 180.0f;
    return angle;
}

LightBar makeLightBar(const cv::RotatedRect& rect) {
    cv::Point2f vertices[4];
    rect.points(vertices);
    int longest_edge = 0;
    float longest_length = 0.0f;
    for (int i = 0; i < 4; ++i) {
        const float length = static_cast<float>(cv::norm(vertices[(i + 1) % 4] - vertices[i]));
        if (length > longest_length) {
            longest_length = length;
            longest_edge = i;
        }
    }
    const cv::Point2f axis = (vertices[(longest_edge + 1) % 4] - vertices[longest_edge]) /
                             longest_length;
    const float short_length = static_cast<float>(cv::norm(vertices[(longest_edge + 2) % 4] -
                                                            vertices[(longest_edge + 1) % 4]));
    LightBar light;
    light.center = rect.center;
    light.length = longest_length;
    light.width = short_length;
    light.angle = normalizedAngle(std::atan2(axis.y, axis.x) * 180.0f / CV_PI);
    const cv::Point2f long_axis = axis * (longest_length * 0.5f);
    light.top = light.center + (long_axis.y < 0.0f ? long_axis : -long_axis);
    light.bottom = light.center - (long_axis.y < 0.0f ? long_axis : -long_axis);
    light.rect = rect;
    return light;
}

bool validCameraModel(const cv::Mat& camera_matrix, const cv::Mat& dist_coeffs) {
    return camera_matrix.rows == 3 && camera_matrix.cols == 3 &&
           camera_matrix.type() == CV_64F && !dist_coeffs.empty() &&
           cv::checkRange(camera_matrix) && cv::checkRange(dist_coeffs) &&
           camera_matrix.at<double>(0, 0) > 0.0 && camera_matrix.at<double>(1, 1) > 0.0;
}

}  // namespace

bool loadArmorParams(const std::string& path, ArmorParams& params) {
    cv::FileStorage file(path, cv::FileStorage::READ);
    if (!file.isOpened()) {
        std::cerr << "[配置] 无法打开灯条配置文件：" << path << "\n";
        return false;
    }
    if (!file["color"].isString()) return false;
    file["color"] >> params.color;
    const std::pair<const char*, int*> integers[] = {
        {"red_h1_min", &params.red_h1_min}, {"red_h1_max", &params.red_h1_max},
        {"red_h2_min", &params.red_h2_min}, {"red_h2_max", &params.red_h2_max},
        {"blue_h_min", &params.blue_h_min}, {"blue_h_max", &params.blue_h_max},
        {"saturation_min", &params.saturation_min}, {"value_min", &params.value_min},
        {"min_area", &params.min_area}, {"max_area", &params.max_area},
    };
    for (const auto& entry : integers) {
        if (!file[entry.first].isInt()) return false;
        file[entry.first] >> *entry.second;
    }
    const std::pair<const char*, float*> numbers[] = {
        {"min_aspect_ratio", &params.min_aspect_ratio},
        {"max_aspect_ratio", &params.max_aspect_ratio},
        {"max_bar_angle_deg", &params.max_bar_angle_deg},
        {"max_pair_angle_diff_deg", &params.max_pair_angle_diff_deg},
        {"max_length_ratio_diff", &params.max_length_ratio_diff},
        {"max_vertical_offset_ratio", &params.max_vertical_offset_ratio},
        {"min_center_spacing_ratio", &params.min_center_spacing_ratio},
        {"max_center_spacing_ratio", &params.max_center_spacing_ratio},
        {"light_length_m", &params.light_length_m}, {"light_width_m", &params.light_width_m},
        {"outer_spacing_m", &params.outer_spacing_m},
        {"max_reprojection_error_px", &params.max_reprojection_error_px},
    };
    for (const auto& entry : numbers) {
        const cv::FileNode node = file[entry.first];
        if (!node.isInt() && !node.isReal()) return false;
        node >> *entry.second;
        if (!std::isfinite(*entry.second)) return false;
    }
    return (params.color == "red" || params.color == "blue") &&
        params.red_h1_min >= 0 && params.red_h1_min <= params.red_h1_max && params.red_h1_max <= 179 &&
        params.red_h2_min >= 0 && params.red_h2_min <= params.red_h2_max && params.red_h2_max <= 179 &&
        params.blue_h_min >= 0 && params.blue_h_min <= params.blue_h_max && params.blue_h_max <= 179 &&
        params.saturation_min >= 0 && params.saturation_min <= 255 &&
        params.value_min >= 0 && params.value_min <= 255 &&
        params.min_area >= 0 && params.max_area > 0 && params.max_area >= params.min_area &&
        params.min_aspect_ratio >= 1.0f && params.max_aspect_ratio > params.min_aspect_ratio &&
        params.max_bar_angle_deg >= 0.0f && params.max_bar_angle_deg <= 90.0f &&
        params.max_pair_angle_diff_deg >= 0.0f && params.max_length_ratio_diff >= 0.0f &&
        params.max_vertical_offset_ratio >= 0.0f && params.min_center_spacing_ratio >= 0.0f &&
        params.max_center_spacing_ratio > params.min_center_spacing_ratio &&
        params.light_length_m > 0.0f && params.light_width_m > 0.0f &&
        params.outer_spacing_m > params.light_width_m && params.max_reprojection_error_px > 0.0f;
}

ArmorResult detectArmor(const cv::Mat& image,
                        const ArmorParams& params,
                        const cv::Mat& camera_matrix,
                        const cv::Mat& dist_coeffs) {
    ArmorResult result;
    if (image.empty() || image.type() != CV_8UC3) return result;

    cv::Mat hsv;
    cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
    cv::Mat mask;
    if (params.color == "red") {
        cv::Mat low_red, high_red;
        cv::inRange(hsv, cv::Scalar(params.red_h1_min, params.saturation_min, params.value_min),
                    cv::Scalar(params.red_h1_max, 255, 255), low_red);
        cv::inRange(hsv, cv::Scalar(params.red_h2_min, params.saturation_min, params.value_min),
                    cv::Scalar(params.red_h2_max, 255, 255), high_red);
        cv::bitwise_or(low_red, high_red, mask);
    } else if (params.color == "blue") {
        cv::inRange(hsv, cv::Scalar(params.blue_h_min, params.saturation_min, params.value_min),
                    cv::Scalar(params.blue_h_max, 255, 255), mask);
    } else {
        CV_Error(cv::Error::StsBadArg, "armor color must be red or blue");
    }

    const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    std::vector<LightBar> lights;
    for (const auto& contour : contours) {
        const float area = static_cast<float>(cv::contourArea(contour));
        if (area < params.min_area || area > params.max_area) continue;
        const cv::RotatedRect rectangle = cv::minAreaRect(contour);
        if (rectangle.size.width <= 0.0f || rectangle.size.height <= 0.0f) continue;
        const LightBar light = makeLightBar(rectangle);
        if (light.width <= 0.0f || light.length / light.width < params.min_aspect_ratio ||
            light.length / light.width > params.max_aspect_ratio ||
            90.0f - std::abs(light.angle) > params.max_bar_angle_deg) continue;
        lights.push_back(light);
    }

    float best_score = -std::numeric_limits<float>::infinity();
    std::vector<cv::Point2f> best_corners;
    for (std::size_t i = 0; i < lights.size(); ++i) {
        for (std::size_t j = i + 1; j < lights.size(); ++j) {
            const LightBar* left = &lights[i];
            const LightBar* right = &lights[j];
            if (left->center.x > right->center.x) std::swap(left, right);
            const float mean_length = (left->length + right->length) * 0.5f;
            const float length_difference = std::abs(left->length - right->length) / mean_length;
            const float spacing = static_cast<float>(cv::norm(right->center - left->center));
            const float spacing_ratio = spacing / mean_length;
            const float angle_difference = std::abs(normalizedAngle(left->angle - right->angle));
            const float vertical_offset = std::abs(left->center.y - right->center.y) / mean_length;
            if (length_difference > params.max_length_ratio_diff ||
                spacing_ratio < params.min_center_spacing_ratio ||
                spacing_ratio > params.max_center_spacing_ratio ||
                angle_difference > params.max_pair_angle_diff_deg ||
                vertical_offset > params.max_vertical_offset_ratio) continue;

            const std::vector<cv::Point2f> corners{
                left->top, right->top, right->bottom, left->bottom};
            const float score = mean_length - 2.0f * length_difference * mean_length -
                                vertical_offset * mean_length - angle_difference;
            if (score > best_score) {
                best_score = score;
                best_corners = corners;
            }
        }
    }
    if (best_corners.empty()) return result;

    result.found = true;
    result.corners = best_corners;
    for (const auto& point : result.corners) result.pixel_center += point * 0.25f;
    if (!validCameraModel(camera_matrix, dist_coeffs)) return result;

    const std::vector<cv::Point3f> model = objectPoints(params);
    cv::Vec3d rvec, tvec;
    if (!cv::solvePnP(model, result.corners, camera_matrix, dist_coeffs,
                      rvec, tvec, false, cv::SOLVEPNP_ITERATIVE) ||
        !std::isfinite(tvec[0]) || !std::isfinite(tvec[1]) ||
        !std::isfinite(tvec[2]) || tvec[2] <= 0.0) return result;

    std::vector<cv::Point2f> projected;
    cv::projectPoints(model, rvec, tvec, camera_matrix, dist_coeffs, projected);
    double squared_error = 0.0;
    for (std::size_t i = 0; i < projected.size(); ++i) {
        const double error = cv::norm(projected[i] - result.corners[i]);
        squared_error += error * error;
    }
    result.reproj_err = std::sqrt(squared_error / projected.size());
    if (!std::isfinite(result.reproj_err) || result.reproj_err > params.max_reprojection_error_px) return result;
    result.tvec = tvec;
    // 投影模型原点，获得透视条件下的 Armor 实体中心。
    std::vector<cv::Point2f> center;
    cv::projectPoints(std::vector<cv::Point3f>{{0.0f, 0.0f, 0.0f}}, rvec, tvec,
                      camera_matrix, dist_coeffs, center);
    if (!std::isfinite(center[0].x) || !std::isfinite(center[0].y)) return result;
    result.pixel_center = center[0];
    result.pose_valid = true;
    return result;
}
