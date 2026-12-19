#include "light_detector.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <opencv2/imgproc.hpp>
#if CV_VERSION_MAJOR >= 5
#include <opencv2/geometry/2d.hpp>
#endif

bool validLightDetectorParams(const LightDetectorParams& p) {
    return p.min_area >= 0 && p.max_area >= p.min_area &&
           std::isfinite(p.min_circularity) && p.min_circularity >= 0.0f &&
           std::isfinite(p.max_aspect_ratio_diff) && p.max_aspect_ratio_diff >= 0.0f &&
           p.green_hue_min <= p.green_hue_max &&
           std::isfinite(p.min_green_ratio) && p.min_green_ratio >= 0.0f;
}

namespace {
float clamp01(float value) {
    return std::max(0.0f, std::min(1.0f, value));
}

LightResult detectRegion(const cv::Mat& image, const LightDetectorParams& params,
                         float physical_diameter_m, float camera_focal_px, bool input_hsv,
                         cv::Mat& mask) {
    LightResult result;
    if (image.empty() || (image.type() != CV_8UC1 && image.type() != CV_8UC3) ||
        !validLightDetectorParams(params) || !std::isfinite(physical_diameter_m) || physical_diameter_m <= 0.0f ||
        !std::isfinite(camera_focal_px) || camera_focal_px < 0.0f) {
        return result;
    }

    const bool color_mode = image.type() == CV_8UC3;
    if (color_mode) {
        cv::Mat hsv;
        if (input_hsv) hsv = image;
        else cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
        cv::inRange(hsv,
                    cv::Scalar(params.green_hue_min, params.green_saturation_min, params.green_value_min),
                    cv::Scalar(params.green_hue_max, 255, 255), mask);
    } else {
        // 仅保留旧接口兼容；真正的绿色识别必须使用 CV_8UC3 输入。
        cv::threshold(image, mask, params.binary_threshold, 255, cv::THRESH_BINARY);
    }

    static const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3));
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    float best_score = -std::numeric_limits<float>::infinity();
    for (const auto& contour : contours) {
        const float area = static_cast<float>(cv::contourArea(contour));
        if (!std::isfinite(area) || area < params.min_area || area > params.max_area) continue;

        const float perimeter = static_cast<float>(cv::arcLength(contour, true));
        if (!std::isfinite(perimeter) || perimeter <= 0.0f) continue;
        const float circularity = 4.0f * static_cast<float>(CV_PI) * area / (perimeter * perimeter);
        if (!std::isfinite(circularity) || circularity < params.min_circularity) continue;

        const cv::Rect box = cv::boundingRect(contour);
        if (box.width <= 0 || box.height <= 0) continue;

        float green_ratio = 0.0f;
        if (color_mode) {
            // 在形态学处理后的掩膜上直接统计候选区域的绿色像素。
            const cv::Mat mask_roi = mask(box);
            const int box_pixels = box.area();
            green_ratio = box_pixels > 0
                              ? static_cast<float>(cv::countNonZero(mask_roi)) /
                                    static_cast<float>(box_pixels)
                              : 0.0f;
            if (green_ratio < params.min_green_ratio) continue;
        }

        const cv::Moments moments = cv::moments(contour);
        if (!std::isfinite(moments.m00) || moments.m00 <= 0.0) continue;
        const double mu20 = moments.mu20 / moments.m00;
        const double mu02 = moments.mu02 / moments.m00;
        const double mu11 = moments.mu11 / moments.m00;
        const double discriminant = std::sqrt(std::max(
            0.0, (mu20 - mu02) * (mu20 - mu02) + 4.0 * mu11 * mu11));
        const double major_moment = 0.5 * (mu20 + mu02 + discriminant);
        const double minor_moment = 0.5 * (mu20 + mu02 - discriminant);
        if (!std::isfinite(major_moment) || !std::isfinite(minor_moment) ||
            major_moment <= 0.0 || minor_moment <= 0.0) continue;
        const float ellipse_axis_ratio = static_cast<float>(
            std::sqrt(minor_moment / major_moment));
        if (!std::isfinite(ellipse_axis_ratio) ||
            ellipse_axis_ratio < 1.0f - params.max_aspect_ratio_diff) continue;
        const cv::Point2f center(static_cast<float>(moments.m10 / moments.m00),
                                 static_cast<float>(moments.m01 / moments.m00));
        if (!std::isfinite(center.x) || !std::isfinite(center.y)) continue;

        // 颜色模式下优先选择“绿色、圆、面积合理”的目标，而不是盲选最大面积。
        const float circularity_score = clamp01(circularity);
        const float area_score = clamp01(std::log1p(area) / std::log1p(static_cast<float>(std::max(1, params.max_area))));
        const float score = color_mode
                                ? 0.55f * green_ratio + 0.30f * circularity_score + 0.15f * area_score
                                : 0.70f * circularity_score + 0.30f * area_score;
        if (score <= best_score) continue;

        best_score = score;
        result.found = true;
        result.center = center;
        result.bounding_box = box;
        result.area = area;
        result.radius = std::sqrt(area / static_cast<float>(CV_PI));
        result.circularity = circularity;
        result.aspect_ratio = static_cast<float>(box.width) / static_cast<float>(box.height);
        result.ellipse_axis_ratio = ellipse_axis_ratio;
        result.green_ratio = green_ratio;
        result.confidence = clamp01(score);
        if (camera_focal_px > 0.0f && result.radius > 0.5f) {
            result.estimated_distance = (camera_focal_px * physical_diameter_m) / (2.0f * result.radius);
        }
    }
    return result;
}
}  // namespace

LightResult detectLight(const cv::Mat& image, const LightDetectorParams& params,
                        float physical_diameter_m, float camera_focal_px) {
    cv::Mat mask;
    return detectRegion(image, params, physical_diameter_m, camera_focal_px, false, mask);
}

void LightTracker::reset() {
    roi_ = {};
    lost_frames_ = 0;
    last_image_size_ = {};
}

void LightTracker::updateRoi(const LightResult& result, const cv::Size& image_size) {
    if (!result.found || image_size.width <= 0 || image_size.height <= 0) {
        roi_ = {};
        return;
    }
    const int margin_x = std::max(12, result.bounding_box.width / 2);
    const int margin_y = std::max(12, result.bounding_box.height / 2);
    const int width = result.bounding_box.width + 2 * margin_x;
    const int height = result.bounding_box.height + 2 * margin_y;
    const int cx = cvRound(result.center.x);
    const int cy = cvRound(result.center.y);
    roi_ = cv::Rect(cx - width / 2, cy - height / 2, width, height) &
           cv::Rect(0, 0, image_size.width, image_size.height);
    if (roi_.area() >= image_size.area() * 0.8) {
        roi_ = {};
    }
}

LightResult LightTracker::detect(const cv::Mat& image,
                                 const LightDetectorParams& params,
                                 float physical_diameter_m,
                                 float camera_focal_px) {
    return track(image, params, physical_diameter_m, camera_focal_px, false);
}

LightResult LightTracker::detectHsv(const cv::Mat& hsv, const LightDetectorParams& params,
                                    float physical_diameter_m, float camera_focal_px) {
    CV_Assert(hsv.empty() || hsv.type() == CV_8UC3);
    return track(hsv, params, physical_diameter_m, camera_focal_px, true);
}

LightResult LightTracker::track(const cv::Mat& image, const LightDetectorParams& params,
                                float physical_diameter_m, float camera_focal_px, bool input_hsv) {
    if (image.empty()) {
        reset();
        return {};
    }
    if (image.size() != last_image_size_) {
        reset();
        last_image_size_ = image.size();
    }

    const cv::Rect image_rect(0, 0, image.cols, image.rows);
    const cv::Rect search_roi = roi_ & image_rect;
    const bool use_roi = search_roi.width >= 24 && search_roi.height >= 24 &&
                         search_roi.area() < image_rect.area() * 0.8;

    const auto detect_window = [&](const cv::Rect& window) {
        LightResult result = detectRegion(image(window), params, physical_diameter_m, camera_focal_px,
                                          input_hsv, mask_);
        if (result.found) {
            result.center += cv::Point2f(window.tl());
            result.bounding_box += window.tl();
        }
        return result;
    };
    LightResult result = detect_window(use_roi ? search_roi : image_rect);
    if (use_roi && !result.found) {
        if (++lost_frames_ < 3) return result;
        result = detect_window(image_rect);
    }
    lost_frames_ = 0;
    updateRoi(result, image.size());
    return result;
}
