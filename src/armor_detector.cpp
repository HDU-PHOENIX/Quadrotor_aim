#include "armor_detector.hpp"

#include <opencv2/imgproc.hpp>
#if CV_VERSION_MAJOR >= 5
#include <opencv2/geometry/2d.hpp>
#endif

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>

namespace {

float normalizedAngle(float angle) {
    while (angle >= 90.0f) angle -= 180.0f;
    while (angle < -90.0f) angle += 180.0f;
    return angle;
}

LightBar makeLightBar(const std::vector<cv::Point>& contour) {
    cv::Vec4f fitted;
    cv::fitLine(contour, fitted, cv::DIST_HUBER, 0.0, 0.01, 0.01);
    cv::Point2f axis(fitted[0], fitted[1]);
    if (axis.y < 0.0f) axis = -axis;
    const cv::Point2f transverse(-axis.y, axis.x);
    const cv::Moments moments = cv::moments(contour);
    const cv::Point2f center(static_cast<float>(moments.m10 / moments.m00),
                            static_cast<float>(moments.m01 / moments.m00));
    float low = std::numeric_limits<float>::infinity();
    float high = -low;
    float width_low = low, width_high = high;
    for (const auto& point : contour) {
        const cv::Point2f offset = cv::Point2f(point) - center;
        const float longitudinal = offset.dot(axis);
        const float lateral = offset.dot(transverse);
        low = std::min(low, longitudinal);
        high = std::max(high, longitudinal);
        width_low = std::min(width_low, lateral);
        width_high = std::max(width_high, lateral);
    }
    LightBar light;
    light.top = center + axis * low;
    light.bottom = center + axis * high;
    light.center = (light.top + light.bottom) * 0.5f;
    light.length = high - low;
    light.width = width_high - width_low;
    light.angle = normalizedAngle(std::atan2(axis.y, axis.x) * 180.0f / CV_PI);
    return light;
}

bool profileExtent(const cv::Mat& profile, float& lower, float& upper) {
    const cv::Mat values = profile.reshape(1, static_cast<int>(profile.total()));
    double minimum, maximum;
    cv::minMaxLoc(values, &minimum, &maximum);
    if (maximum <= minimum) return false;
    const float threshold = static_cast<float>((minimum + maximum) * 0.5);
    int first = 0, last = values.rows - 1;
    while (first < values.rows && values.at<float>(first) < threshold) ++first;
    while (last >= 0 && values.at<float>(last) < threshold) --last;
    if (first <= 0 || last >= values.rows - 1 || first >= last) return false;
    const float previous = values.at<float>(first - 1), next = values.at<float>(last + 1);
    lower = first - 1 + (threshold - previous) / (values.at<float>(first) - previous);
    upper = last + (values.at<float>(last) - threshold) / (values.at<float>(last) - next);
    return std::isfinite(lower) && std::isfinite(upper) && upper > lower;
}

bool refineProfileEdges(const cv::Mat& profile, float& lower, float& upper) {
    if (!profileExtent(profile, lower, upper)) return false;
    const cv::Mat values = profile.reshape(1, static_cast<int>(profile.total()));
    const int middle = static_cast<int>((lower + upper) * 0.5f);
    const auto edgeCenter = [&](float edge, bool rising, float& refined) {
        const int begin = std::max(rising ? 0 : middle, static_cast<int>(std::floor(edge)) - 2);
        const int end = std::min(rising ? middle - 1 : values.rows - 2,
                                  static_cast<int>(std::ceil(edge)) + 2);
        double mass = 0.0, moment = 0.0;
        for (int i = begin; i <= end; ++i) {
            const double difference = (values.at<float>(i + 1) - values.at<float>(i)) *
                                       (rising ? 1.0 : -1.0);
            mass += difference;
            moment += difference * (i + 0.5);
        }
        if (mass <= 0.0) return false;
        refined = static_cast<float>(moment / mass);
        return std::isfinite(refined);
    };
    return edgeCenter(lower, true, lower) && edgeCenter(upper, false, upper) && upper > lower;
}

bool refineLightBar(LightBar& light, const cv::Mat& brightness) {
    const cv::Point2f axis = (light.bottom - light.top) / light.length;
    const cv::Point2f transverse(-axis.y, axis.x);
    const int width = static_cast<int>(std::ceil(light.width)) + 8;
    const int height = static_cast<int>(std::ceil(light.length)) + 8;
    const float center_x = (width - 1) * 0.5f, center_y = (height - 1) * 0.5f;
    const cv::Point2f origin = light.center - transverse * center_x - axis * center_y;
    const cv::Matx23f transform(transverse.x, axis.x, origin.x,
                               transverse.y, axis.y, origin.y);
    cv::Mat patch;
    cv::warpAffine(brightness, patch, transform, cv::Size(width, height),
                    cv::INTER_LINEAR | cv::WARP_INVERSE_MAP, cv::BORDER_CONSTANT);
    cv::Mat horizontal, vertical;
    cv::reduce(patch, horizontal, 0, cv::REDUCE_SUM, CV_32F);
    cv::reduce(patch, vertical, 1, cv::REDUCE_SUM, CV_32F);
    float left, right, top, bottom;
    if (!profileExtent(horizontal, left, right) || !refineProfileEdges(vertical, top, bottom)) return false;
    const cv::Moments horizontal_moments = cv::moments(horizontal);
    if (horizontal_moments.m00 <= 0.0) return false;
    const float transverse_center = static_cast<float>(horizontal_moments.m10 / horizontal_moments.m00);
    // 亮度梯度的重心定位端部，保留像素面积积分提供的亚像素位置。
    const cv::Point2f line_center = light.center + transverse * (transverse_center - center_x);
    light.top = line_center + axis * (top - center_y);
    light.bottom = line_center + axis * (bottom - center_y);
    light.center = (light.top + light.bottom) * 0.5f;
    light.length = bottom - top;
    light.width = right - left;
    return true;
}

bool quadrilateralCenter(const std::vector<cv::Point2f>& corners, const cv::Size& image_size,
                         cv::Point2f& center) {
    if (corners.size() != 4) return false;
    for (const auto& point : corners)
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || point.x < 0.0f || point.y < 0.0f ||
            point.x >= image_size.width || point.y >= image_size.height) return false;
    return armorQuadrilateralCenter(corners, center) && center.x >= 0.0f && center.y >= 0.0f &&
           center.x < image_size.width && center.y < image_size.height;
}

float cornerHistoryWeight(const std::vector<cv::Point2f>& corners, cv::Size image_size) {
    // 画面外围去畸变会放大端点误差，让历史权重在边界附近逐渐降到零。
    const cv::Point2f image_center(image_size.width * 0.5f, image_size.height * 0.5f);
    float radius_sq = 0.0f;
    for (const auto& corner : corners) {
        const auto offset = corner - image_center;
        radius_sq = std::max(radius_sq, offset.dot(offset));
    }
    const float radius_ratio = std::sqrt(radius_sq) / image_size.width;
    return std::clamp((0.40f - radius_ratio) / 0.025f, 0.0f, 1.0f);
}

bool filterCorners(const ArmorResult& current, const std::vector<cv::Point2f>& previous,
                   std::vector<cv::Point2f>& history, cv::Point2f& center,
                   cv::Size image_size, float dt) {
    const float edge_weight = cornerHistoryWeight(current.corners, image_size);
    if (edge_weight <= 0.0f) return false;
    // 两根灯条的中点连线提供当前帧的缩放和旋转，端点围绕各自中点调整。
    const auto span = [](const std::vector<cv::Point2f>& p) {
        return ((p[1] - p[0]) + (p[2] - p[3])) * 0.5f;
    };
    const auto before = span(history);
    const auto now = span(current.corners);
    const float before_sq = before.dot(before);
    const float now_sq = now.dot(now);
    if (before_sq < 1.0f || now_sq < 1.0f) return false;
    const float a = before.dot(now) / before_sq;
    const float b = static_cast<float>(before.cross(now)) / before_sq;
    const auto transform = [a, b](const cv::Point2f& v) {
        return cv::Point2f(a * v.x - b * v.y, b * v.x + a * v.y);
    };
    cv::Point2f delta[2], prior_delta[2];
    for (int i = 0; i < 2; ++i) {
        const auto old_half = transform((history[3 - i] - history[i]) * 0.5f);
        const auto half = (current.corners[3 - i] - current.corners[i]) * 0.5f;
        delta[i] = old_half - half;
        prior_delta[i] = old_half - transform((previous[3 - i] - previous[i]) * 0.5f);
    }

    // 面积等于中点连线与两条半轴之和的叉积，保留当前帧的法向分量之和。
    const cv::Point2f normal(-now.y, now.x);
    const auto common = normal * ((delta[0] + delta[1]).dot(normal) / (2.0f * now_sq));
    delta[0] -= common;
    delta[1] -= common;
    const float shift = std::sqrt(std::max(delta[0].dot(delta[0]), delta[1].dot(delta[1])));
    // 围绕上次滤波形状来回摆动时加强平滑。连续偏向同一侧时缩短响应时间。
    float dot = 0.0f, energy = 0.0f;
    for (int i = 0; i < 2; ++i) {
        dot += delta[i].dot(prior_delta[i]);
        energy += delta[i].dot(delta[i]) + prior_delta[i].dot(prior_delta[i]);
    }
    const float consistency = std::clamp(2.0f * dot / std::max(energy, 1.0f), 0.0f, 1.0f);
    constexpr float kStableSeconds = 0.32f;
    constexpr float kMovingSeconds = 0.06f;
    const float response_rate = (1.0f - consistency) / kStableSeconds + consistency / kMovingSeconds;
    // 快速接近时减少历史影响，端点偏差从 2 到 6 像素时进一步降至零。
    constexpr float kScaleChangeRatio = 0.10f;
    const float scale_change = std::abs(std::sqrt(now_sq / before_sq) - 1.0f);
    const float weight = edge_weight * std::exp(-dt * response_rate - scale_change / kScaleChangeRatio) *
                         std::clamp((6.0f - shift) / 4.0f, 0.0f, 1.0f);
    if (weight <= 0.0f) return false;
    const auto candidate = [&](float w) {
        for (int i = 0; i < 2; ++i) {
            history[i] = current.corners[i] - delta[i] * w;
            history[3 - i] = current.corners[3 - i] + delta[i] * w;
        }
        return quadrilateralCenter(history, image_size, center);
    };
    if (!candidate(weight)) return false;
    // 短灯条的微小转动可能放大对角线交点的偏移，将其限制在一个像素内。
    const auto offset = center - current.pixel_center;
    const float offset_sq = offset.dot(offset);
    if (offset_sq > 1.0f) {
        if (!candidate(weight / offset_sq) || cv::norm(center - current.pixel_center) > 1.0) return false;
    }
    return true;
}

// 同一帧的完整配对与残缺恢复共用上一次观测的几何信息。
struct TrackingReference {
    const std::vector<cv::Point2f>& corners;
    cv::Point2f center;
    double width, height, diagonal, area;

    TrackingReference(const ArmorResult& previous, cv::Size size) : corners(previous.corners) {
        if (!quadrilateralCenter(corners, size, center))
            throw std::invalid_argument("Armor 历史四边形无效");
        width = (cv::norm(corners[1] - corners[0]) + cv::norm(corners[2] - corners[3])) * 0.5;
        height = (cv::norm(corners[3] - corners[0]) + cv::norm(corners[2] - corners[1])) * 0.5;
        diagonal = std::hypot(width, height);
        area = cv::contourArea(corners);
    }
};

bool trackingError(const ArmorResult& current, const TrackingReference& previous, double& error) {
    const double width = previous.width, height = previous.height;
    const double area_ratio = cv::contourArea(current.corners) / previous.area;
    if (area_ratio < 0.25 || area_ratio > 4.0) return false;
    // 完整框允许中心移动一个框口对角线长度，残缺框依赖历史角点恢复，仍要求中心位于原框内。
    if (current.partial) {
        if (cv::pointPolygonTest(previous.corners, current.pixel_center, false) < 0.0) return false;
    } else if (cv::norm(current.pixel_center - previous.center) > previous.diagonal) {
        return false;
    }
    const double center_x = (current.pixel_center.x - previous.center.x) / width;
    const double center_y = (current.pixel_center.y - previous.center.y) / height;
    error = center_x * center_x + center_y * center_y;
    for (std::size_t i = 0; i < current.corners.size(); ++i) {
        const double dx = (current.corners[i].x - previous.corners[i].x) / width;
        const double dy = (current.corners[i].y - previous.corners[i].y) / height;
        if (current.partial && (std::abs(dx) > 1.0 || std::abs(dy) > 1.0)) return false;
        error += (dx * dx + dy * dy) * 0.25;
    }
    const double scale_change = std::log(area_ratio) * 0.5;
    error += scale_change * scale_change;
    return true;
}

bool recoverPartial(const LightBar& full, const LightBar& clipped, bool top_clipped,
                    float axis_uncertainty, const TrackingReference& previous,
                    cv::Size image_size, ArmorResult& result) {
    const bool full_left = full.center.x < clipped.center.x;
    const int full_top = full_left ? 0 : 1;
    const int full_bottom = full_left ? 3 : 2;
    const int other_top = full_left ? 1 : 0;
    const int other_bottom = full_left ? 2 : 3;
    const int visible = top_clipped ? other_bottom : other_top;
    const int missing = top_clipped ? other_top : other_bottom;
    const cv::Point2f observed = top_clipped ? clipped.bottom : clipped.top;
    const auto inside = [&](const cv::Point2f& point) {
        return std::isfinite(point.x) && std::isfinite(point.y) &&
            point.x > 0.0f && point.x < image_size.width - 1 &&
            point.y > 0.0f && point.y < image_size.height - 1;
    };
    if (!inside(full.top) || !inside(full.bottom) || !inside(observed)) return false;
    const std::vector<cv::Point2f> source{
        previous.corners[full_top], previous.corners[full_bottom], previous.corners[visible]};
    const std::vector<cv::Point2f> destination{full.top, full.bottom, observed};
    const cv::Mat transform = cv::getAffineTransform(source, destination);
    if (!cv::checkRange(transform)) return false;
    const double determinant = transform.at<double>(0, 0) * transform.at<double>(1, 1) -
                               transform.at<double>(0, 1) * transform.at<double>(1, 0);
    if (determinant <= 0.0) return false;
    cv::transform(previous.corners, result.corners, transform);
    const auto& endpoint = result.corners[missing];
    if (!std::isfinite(endpoint.x) || !std::isfinite(endpoint.y) ||
        endpoint.x <= 0.0f || endpoint.x >= image_size.width - 1 ||
        (top_clipped ? endpoint.y >= 0.0f : endpoint.y < image_size.height)) return false;
    const cv::Point2f axis = (clipped.bottom - clipped.top) / clipped.length;
    const cv::Point2f offset = endpoint - observed;
    const float line_error = std::abs(offset.cross(axis));
    const float line_tolerance = std::max(2.0f, axis_uncertainty);
    if (line_error > line_tolerance) return false;
    const float recovered_length = static_cast<float>(cv::norm(offset));
    if (!std::isfinite(recovered_length) || recovered_length <= clipped.length ||
        recovered_length / full.length < 0.5f || recovered_length / full.length > 2.0f) return false;
    // 恢复端点与实际截断灯条必须穿过同一处画面边界。
    const float boundary = top_clipped ? 0.0f : image_size.height - 1.0f;
    if (std::abs(axis.y) < 0.5f || std::abs(offset.y) < 1.0f) return false;
    const float expected_x = observed.x + (boundary - observed.y) * offset.x / offset.y;
    const float measured_x = observed.x + (boundary - observed.y) * axis.x / axis.y;
    if (std::abs(expected_x - measured_x) > line_tolerance) return false;
    if (!armorQuadrilateralCenter(result.corners, result.pixel_center) || !inside(result.pixel_center))
        return false;
    result.partial = true;
    double error;
    if (!trackingError(result, previous, error)) return false;
    result.found = true;
    return true;
}

}  // namespace

bool armorQuadrilateralCenter(const std::vector<cv::Point2f>& corners, cv::Point2f& center) {
    if (corners.size() != 4) return false;
    for (const auto& point : corners)
        if (!std::isfinite(point.x) || !std::isfinite(point.y)) return false;
    if (!cv::isContourConvex(corners) || cv::contourArea(corners, true) <= 0.0) return false;
    const cv::Point2d first = cv::Point2d(corners[2]) - cv::Point2d(corners[0]);
    const cv::Point2d second = cv::Point2d(corners[3]) - cv::Point2d(corners[1]);
    const cv::Point2d offset = cv::Point2d(corners[1]) - cv::Point2d(corners[0]);
    const double denominator = first.cross(second);
    if (std::abs(denominator) <= std::numeric_limits<double>::epsilon() *
                                    cv::norm(first) * cv::norm(second)) return false;
    // 矩形对角线交点经过透视投影后仍为框口中心。
    const cv::Point2d intersection = cv::Point2d(corners[0]) +
                                      first * (offset.cross(second) / denominator);
    center = cv::Point2f(intersection);
    return std::isfinite(center.x) && std::isfinite(center.y) &&
           cv::pointPolygonTest(corners, center, false) >= 0.0;
}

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
    };
    for (const auto& entry : numbers) {
        const cv::FileNode node = file[entry.first];
        if (!node.isInt() && !node.isReal()) return false;
        node >> *entry.second;
        if (!std::isfinite(*entry.second)) return false;
    }
    return (params.color == "red" || params.color == "blue") &&
        params.red_h1_min <= params.red_h1_max &&
        params.red_h2_min <= params.red_h2_max &&
        params.blue_h_min <= params.blue_h_max &&
        params.min_area >= 0 && params.max_area >= params.min_area &&
        params.min_aspect_ratio >= 0.0f && params.max_aspect_ratio >= params.min_aspect_ratio &&
        params.max_bar_angle_deg >= 0.0f &&
        params.max_pair_angle_diff_deg >= 0.0f && params.max_length_ratio_diff >= 0.0f &&
        params.max_vertical_offset_ratio >= 0.0f && params.min_center_spacing_ratio >= 0.0f &&
        params.max_center_spacing_ratio >= params.min_center_spacing_ratio;
}

namespace {
cv::Mat toHsv(const cv::Mat& image) {
    if (image.empty() || image.type() != CV_8UC3) return image;
    cv::Mat hsv;
    cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
    return hsv;
}

ArmorResult detectArmorHsv(const cv::Mat& hsv, const ArmorParams& params,
                           const ArmorResult* previous, ArmorDetectionBuffers& buffers) {
    ArmorResult result;
    if (hsv.empty() || hsv.type() != CV_8UC3) return result;
    std::optional<TrackingReference> tracking;
    if (previous && previous->found && !previous->partial) tracking.emplace(*previous, hsv.size());

    auto& color_seed = buffers.color_seed;
    auto& brightness = buffers.brightness;
    auto& mask = buffers.mask;
    auto& labels = buffers.labels;
    const auto colorMask = [&](int saturation, int value, cv::Mat& selected) {
        if (params.color == "red") {
            cv::inRange(hsv, cv::Scalar(params.red_h1_min, saturation, value),
                        cv::Scalar(params.red_h1_max, 255, 255), selected);
            cv::inRange(hsv, cv::Scalar(params.red_h2_min, saturation, value),
                        cv::Scalar(params.red_h2_max, 255, 255), buffers.high_red);
            cv::bitwise_or(selected, buffers.high_red, selected);
        } else if (params.color == "blue") {
            cv::inRange(hsv, cv::Scalar(params.blue_h_min, saturation, value),
                        cv::Scalar(params.blue_h_max, 255, 255), selected);
        } else {
            CV_Error(cv::Error::StsBadArg, "armor color must be red or blue");
        }
    };
    colorMask(params.saturation_min, params.value_min, color_seed);
    if (cv::countNonZero(color_seed) < 2) return result;

    // 颜色用于确认灯条，连接的明亮区域保留低饱和度亮芯和完整端点。
    cv::extractChannel(hsv, brightness, 2);
    cv::threshold(brightness, mask, static_cast<double>(params.value_min) - 1.0,
                  255, cv::THRESH_BINARY);
    colorMask(std::max(1, params.saturation_min / 2), std::max(1, params.value_min / 2), buffers.dim_color);
    cv::bitwise_or(mask, buffers.dim_color, mask);
    // 只统计连通域的面积和颜色像素数，保留所有亮区以免截断相连的灯条。
    const cv::Rect region = cv::boundingRect(mask);
    if (region.empty()) return result;
    cv::Mat active = mask(region);
    const cv::Mat seeds = color_seed(region);
    const int components = cv::connectedComponents(active, labels, 8, CV_32S);
    struct PixelCounts { int area = 0, colored = 0; };
    std::vector<PixelCounts> counts(components);
    for (int y = 0; y < labels.rows; ++y) {
        const auto* colors = seeds.ptr<unsigned char>(y);
        const auto* ids = labels.ptr<int>(y);
        for (int x = 0; x < labels.cols; ++x) {
            if (ids[x] == 0) continue;
            auto& count = counts[ids[x]];
            ++count.area;
            count.colored += colors[x] != 0;
        }
    }
    std::vector<unsigned char> accepted(components, 0);
    bool any_accepted = false;
    for (int id = 1; id < components; ++id) {
        if (counts[id].colored >= 2 && counts[id].colored >= counts[id].area * 0.10f) {
            accepted[id] = 255;
            any_accepted = true;
        }
    }
    if (!any_accepted) return result;
    for (int y = 0; y < labels.rows; ++y) {
        auto* output = active.ptr<unsigned char>(y);
        const auto* ids = labels.ptr<int>(y);
        for (int x = 0; x < labels.cols; ++x) output[x] = accepted[ids[x]];
    }
    static const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);

    struct LightCandidate {
        LightBar light;
        float color_fraction;
        std::size_t contour_index;
    };
    struct PartialCandidate {
        LightBar light;
        bool top_clipped;
        float axis_uncertainty;
    };
    std::vector<LightCandidate> lights;
    std::vector<PartialCandidate> partial_lights;
    for (std::size_t index = 0; index < contours.size(); ++index) {
        const auto& contour = contours[index];
        const float area = static_cast<float>(cv::contourArea(contour));
        if (area <= 0.0f || area < params.min_area || area > params.max_area || contour.size() < 4)
            continue;
        const cv::Rect bounds = cv::boundingRect(contour);
        const bool top_clipped = bounds.y <= 0;
        const bool bottom_clipped = bounds.br().y >= hsv.rows;
        const bool clipped = top_clipped || bottom_clipped;
        if (bounds.x <= 0 || bounds.br().x >= hsv.cols ||
            (clipped && (!tracking || top_clipped == bottom_clipped))) continue;
        LightBar light = makeLightBar(contour);
        if (!refineLightBar(light, brightness)) continue;
        if (light.width <= 0.0f || light.length / light.width < params.min_aspect_ratio ||
            light.length / light.width > params.max_aspect_ratio ||
            90.0f - std::abs(light.angle) > params.max_bar_angle_deg) continue;
        if (clipped) {
            if (light.hasReliableAxis()) {
                // 畸变使灯条略有弯曲，使用实际轮廓相对轴线的包络。
                const cv::Point2f axis = (light.bottom - light.top) / light.length;
                float axis_uncertainty = 0.0f;
                for (const auto& point : contour)
                    axis_uncertainty = std::max(axis_uncertainty,
                        static_cast<float>(std::abs((cv::Point2f(point) - light.center).cross(axis))));
                partial_lights.push_back({light, top_clipped, axis_uncertainty});
            }
            continue;
        }
        const float color_fraction = static_cast<float>(cv::countNonZero(color_seed(bounds))) /
                                     static_cast<float>(bounds.area());
        lights.push_back({light, color_fraction, index});
    }
    float best_score = -std::numeric_limits<float>::infinity();
    double best_tracking_error = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < lights.size(); ++i) {
        for (std::size_t j = i + 1; j < lights.size(); ++j) {
            const LightBar* left = &lights[i].light;
            const LightBar* right = &lights[j].light;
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

            ArmorResult candidate;
            candidate.corners = {left->top, right->top, right->bottom, left->bottom};
            if (!quadrilateralCenter(candidate.corners, hsv.size(), candidate.pixel_center)) continue;
            candidate.found = true;
            double tracking_error = 0.0;
            if (tracking && (!trackingError(candidate, *tracking, tracking_error) ||
                             tracking_error > best_tracking_error)) continue;
            candidate.bar_axes_reliable = left->hasReliableAxis() && right->hasReliableAxis();
            const float color_score = (lights[i].color_fraction + lights[j].color_fraction) * 0.5f;
            const float score = std::log1p(mean_length) + color_score - 2.0f * length_difference -
                                2.0f * vertical_offset - angle_difference / 90.0f;
            if ((!tracking && score > best_score) ||
                (tracking && (tracking_error < best_tracking_error ||
                 (tracking_error == best_tracking_error && score > best_score)))) {
                best_score = score;
                best_tracking_error = tracking_error;
                result = std::move(candidate);
            }
        }
    }
    if (!result.found && tracking) {
        ArmorResult recovered;
        unsigned int matches = 0;
        for (const auto& full : lights) {
            for (const auto& clipped : partial_lights) {
                ArmorResult candidate;
                if (recoverPartial(full.light, clipped.light, clipped.top_clipped,
                                   clipped.axis_uncertainty, *tracking, hsv.size(), candidate)) {
                    recovered = std::move(candidate);
                    ++matches;
                }
            }
        }
        if (matches == 1) result = std::move(recovered);
    }
    if (!result.found && lights.size() == 1 && lights.front().light.hasReliableAxis()) {
        result.single_bar_found = true;
        result.single_bar = lights.front().light;
        result.single_bar.rect = cv::minAreaRect(contours[lights.front().contour_index]);
    }
    return result;
}
}  // namespace

ArmorResult detectArmor(const cv::Mat& image, const ArmorParams& params,
                        const ArmorResult* previous) {
    ArmorDetectionBuffers buffers;
    return detectArmorHsv(toHsv(image), params, previous, buffers);
}

void ArmorTracker::reset() {
    previous_ = {};
    filtered_corners_.clear();
    last_seen_ = {};
    last_frame_ = {};
    image_size_ = {};
    timestamp_valid_ = false;
}

ArmorResult ArmorTracker::detect(const cv::Mat& image, const ArmorParams& params,
                                 Clock::time_point now, float max_gap_seconds) {
    return detectHsv(toHsv(image), params, now, max_gap_seconds);
}

ArmorResult ArmorTracker::detectHsv(const cv::Mat& image, const ArmorParams& params,
                                    Clock::time_point now, float max_gap_seconds) {
    if (!std::isfinite(max_gap_seconds) || max_gap_seconds <= 0.0f)
        throw std::invalid_argument("Armor 连续观测间隔无效");
    if ((timestamp_valid_ && now < last_frame_) ||
        (!image.empty() && image_size_ != image.size())) reset();
    if (!image.empty()) image_size_ = image.size();
    if (previous_.found && std::chrono::duration<double>(now - last_seen_).count() > max_gap_seconds) {
        previous_ = {};
        filtered_corners_.clear();
    }
    const bool new_timestamp = !timestamp_valid_ || now > last_frame_;
    ArmorResult result = detectArmorHsv(image, params, previous_.found ? &previous_ : nullptr, buffers_);
    if (new_timestamp) {
        last_frame_ = now;
        timestamp_valid_ = true;
        if (result.found && !result.partial) {
            cv::Point2f center;
            const bool filtered = !filtered_corners_.empty() &&
                filterCorners(result, previous_.corners, filtered_corners_, center, image_size_,
                              std::chrono::duration<float>(now - last_seen_).count());
            // 配对和残缺恢复只使用原始完整观测。
            previous_ = result;
            if (filtered) {
                std::copy_n(result.corners.begin(), 4, result.measured_corners.emplace().begin());
                result.corners = filtered_corners_;
                result.pixel_center = center;
            } else {
                filtered_corners_ = result.corners;
            }
            last_seen_ = now;
        } else {
            filtered_corners_.clear();
        }
    }
    return result;
}
