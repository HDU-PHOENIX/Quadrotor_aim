#pragma once

#include <opencv2/core.hpp>
#include <array>
#include <chrono>
#include <optional>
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
};

struct LightBar {
    cv::Point2f top;
    cv::Point2f bottom;
    cv::Point2f center;
    float length = 0.0f;
    float width = 0.0f;
    float angle = 0.0f;
    cv::RotatedRect rect;

    bool hasReliableAxis() const {
        return length >= 12.0f && width > 0.0f && length / width >= 2.0f;
    }
};

struct ArmorResult {
    bool found = false;
    // 两条灯条的中心线端点，顺序为左上、右上、右下、左下。
    std::vector<cv::Point2f> corners;
    // 四个端点对应矩形中心的投影，单位像素。
    cv::Point2f pixel_center{0.0f, 0.0f};
    // 短灯块仍可提供中心，方向证据要求两根清晰细长灯条。
    bool bar_axes_reliable = false;
    // 唯一可见的可靠灯条单独输出，完整框口仍由 found 表示。
    bool single_bar_found = false;
    LightBar single_bar;
    // 使用近期完整框口及三个当前端点恢复一个出画端点。
    bool partial = false;
    // 角点平滑时单独保留取图当帧的几何形状，供航向估计使用。
    std::optional<std::array<cv::Point2f, 4>> measured_corners;
};

bool loadArmorParams(const std::string& path, ArmorParams& params);

bool armorQuadrilateralCenter(const std::vector<cv::Point2f>& corners, cv::Point2f& center);

ArmorResult detectArmor(const cv::Mat& image, const ArmorParams& params,
                        const ArmorResult* previous = nullptr);

struct ArmorDetectionBuffers {
    cv::Mat color_seed, high_red, dim_color, brightness, mask, labels;
};

class ArmorTracker {
public:
    using Clock = std::chrono::steady_clock;

    ArmorResult detect(const cv::Mat& image, const ArmorParams& params,
                       Clock::time_point now, float max_gap_seconds);
    ArmorResult detectHsv(const cv::Mat& hsv, const ArmorParams& params,
                          Clock::time_point now, float max_gap_seconds);
    void reset();

private:
    ArmorDetectionBuffers buffers_;
    ArmorResult previous_;
    std::vector<cv::Point2f> filtered_corners_;
    Clock::time_point last_seen_{};
    Clock::time_point last_frame_{};
    cv::Size image_size_;
    bool timestamp_valid_ = false;
};
