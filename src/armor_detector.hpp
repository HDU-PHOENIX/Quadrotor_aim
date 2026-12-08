#pragma once

#include <opencv2/core.hpp>
#include <string>
#include <vector>

struct ArmorParams {
    std::string color = "red";
    int red_h1_min = 0;
    int red_h1_max = 10;
    int red_h2_min = 170;
    int red_h2_max = 179;
    int blue_h_min = 95;
    int blue_h_max = 135;
    int saturation_min = 100;
    int value_min = 120;
    int min_area = 4;
    int max_area = 5000;
    float min_aspect_ratio = 2.0f;
    float max_aspect_ratio = 12.0f;
    float max_bar_angle_deg = 35.0f;
    float max_pair_angle_diff_deg = 15.0f;
    float max_length_ratio_diff = 0.45f;
    float max_vertical_offset_ratio = 0.8f;
    float min_center_spacing_ratio = 0.8f;
    float max_center_spacing_ratio = 4.5f;
    float light_length_m = 0.070f;
    float light_width_m = 0.008f;
    float outer_spacing_m = 0.140f;
    float max_reprojection_error_px = 8.0f;
};

struct LightBar {
    cv::Point2f top;
    cv::Point2f bottom;
    cv::Point2f center;
    float length = 0.0f;
    float width = 0.0f;
    float angle = 0.0f;
    cv::RotatedRect rect;
};

struct ArmorResult {
    bool found = false;
    bool pose_valid = false;
    std::vector<cv::Point2f> corners;
    cv::Point2f pixel_center{0.0f, 0.0f};
    cv::Vec3d tvec{0.0, 0.0, 0.0};
    double reproj_err = 0.0;
};

bool loadArmorParams(const std::string& path, ArmorParams& params);

ArmorResult detectArmor(const cv::Mat& image,
                        const ArmorParams& params,
                        const cv::Mat& camera_matrix,
                        const cv::Mat& dist_coeffs);
