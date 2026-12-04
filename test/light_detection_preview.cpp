#include "camera.hpp"
#include "light_detector.hpp"
#include "armor_detector.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <arpa/inet.h>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <cmath>
#include <iostream>
#include <poll.h>
#include <string>
#include <thread>
#include <vector>

#include <sys/socket.h>
#include <unistd.h>

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include <stb_image_write.h>

namespace {
constexpr int kSensorWidth = 1280;
constexpr int kSensorHeight = 720;
constexpr int kSensorFps = 60;
constexpr int kStreamPort = 5000;
constexpr int kStreamFps = 20;
constexpr int kJpegQuality = 75;
constexpr float kLightDiameterM = 0.055f;
std::atomic<bool> g_running{true};

void handleSignal(int) { g_running.store(false); }

void appendJpeg(void* context, void* data, int size) {
    if (!context || !data || size <= 0) return;
    auto& bytes = *static_cast<std::vector<std::uint8_t>*>(context);
    const auto* begin = static_cast<const std::uint8_t*>(data);
    bytes.insert(bytes.end(), begin, begin + size);
}

bool encodeJpeg(const cv::Mat& bgr, std::vector<std::uint8_t>& jpeg) {
    if (bgr.empty() || bgr.type() != CV_8UC3) return false;
    // OpenCV 使用 BGR 排列，而 stb 的 JPEG 接口要求 RGB；编码前显式换序，避免红蓝通道颠倒。
    cv::Mat rgb;
    cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
    if (!rgb.isContinuous()) return false;
    jpeg.clear();
    jpeg.reserve(static_cast<std::size_t>(rgb.total()));
    return stbi_write_jpg_to_func(appendJpeg, &jpeg, rgb.cols, rgb.rows,
                                  3, rgb.data, kJpegQuality) != 0 && !jpeg.empty();
}

class TcpMjpegServer {
public:
    ~TcpMjpegServer() { stop(); }

    bool start(int port) {
        listener_ = ::socket(AF_INET, SOCK_STREAM, 0);
        if (listener_ < 0) {
            std::cerr << "[传输] 创建 TCP 套接字失败：" << std::strerror(errno) << '\n';
            return false;
        }
        int reuse = 1;
        ::setsockopt(listener_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_ANY);
        address.sin_port = htons(static_cast<std::uint16_t>(port));
        if (::bind(listener_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0 ||
            ::listen(listener_, 1) < 0) {
            std::cerr << "[传输] 监听端口失败：" << std::strerror(errno) << '\n';
            stop();
            return false;
        }
        std::cout << "[传输] MJPEG TCP 服务已监听端口 " << port << '\n';
        return true;
    }

    void acceptClientIfReady() {
        if (listener_ < 0 || client_ >= 0) return;
        pollfd descriptor{listener_, POLLIN, 0};
        if (::poll(&descriptor, 1, 0) <= 0 || !(descriptor.revents & POLLIN)) return;
        client_ = ::accept(listener_, nullptr, nullptr);
        if (client_ >= 0) {
            int send_buffer = 256 * 1024;
            ::setsockopt(client_, SOL_SOCKET, SO_SNDBUF, &send_buffer, sizeof(send_buffer));
            std::cout << "[传输] 笔记本已连接\n";
        }
    }

    bool sendFrame(const std::vector<std::uint8_t>& jpeg) {
        if (client_ < 0 || jpeg.empty()) return false;
        std::size_t sent = 0;
        while (sent < jpeg.size() && g_running.load()) {
            const ssize_t count = ::send(client_, jpeg.data() + sent, jpeg.size() - sent,
                                         MSG_NOSIGNAL | MSG_DONTWAIT);
            if (count > 0) {
                sent += static_cast<std::size_t>(count);
                continue;
            }
            if (count < 0 && errno == EINTR) continue;
            if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                pollfd descriptor{client_, POLLOUT, 0};
                if (::poll(&descriptor, 1, 50) > 0 && (descriptor.revents & POLLOUT)) continue;
            }
            disconnectClient();
            return false;
        }
        if (sent == jpeg.size()) return true;
        disconnectClient();
        return false;
    }

    void stop() {
        disconnectClient();
        if (listener_ >= 0) {
            ::shutdown(listener_, SHUT_RDWR);
            ::close(listener_);
            listener_ = -1;
        }
    }

private:
    void disconnectClient() {
        if (client_ >= 0) {
            ::shutdown(client_, SHUT_RDWR);
            ::close(client_);
            client_ = -1;
        }
    }

    int listener_ = -1;
    int client_ = -1;
};

bool readInt(const cv::FileStorage& file, const char* key, int& value) {
    const cv::FileNode node = file[key];
    if (node.empty()) return false;
    node >> value;
    return true;
}

bool readFloat(const cv::FileStorage& file, const char* key, float& value) {
    const cv::FileNode node = file[key];
    if (node.empty()) return false;
    node >> value;
    return std::isfinite(value);
}

struct ShapeProbeConfig {
    float target_distance_m = 0.0f;
    float target_distance_tolerance_m = 0.0f;
    float preferred_ratio = 0.0f;
    float lateral_speed_mps = 0.0f;
    float yaw_speed_radps = 0.0f;
    float interval_seconds = 0.0f;
    float min_improvement = 0.0f;
    float max_lateral_speed_mps = 0.0f;
    float max_yaw_speed_radps = 0.0f;
    float max_forward_speed_mps = 0.0f;
    float position_gain = 0.0f;
};

bool loadShapeProbeConfig(ShapeProbeConfig& config) {
    cv::FileStorage file("config/fly_config.yaml", cv::FileStorage::READ);
    if (!file.isOpened()) {
        std::cerr << "[配置] 无法打开 config/fly_config.yaml。\n";
        return false;
    }
    const bool ok = readFloat(file, "target_distance_m", config.target_distance_m) &&
        readFloat(file, "target_distance_tolerance_m", config.target_distance_tolerance_m) &&
        readFloat(file, "track_min_ellipse_ratio", config.preferred_ratio) &&
        readFloat(file, "shape_probe_speed_mps", config.lateral_speed_mps) &&
        readFloat(file, "shape_probe_yaw_radps", config.yaw_speed_radps) &&
        readFloat(file, "shape_probe_interval_seconds", config.interval_seconds) &&
        readFloat(file, "shape_probe_min_improvement", config.min_improvement) &&
        readFloat(file, "lateral_speed_mps", config.max_lateral_speed_mps) &&
        readFloat(file, "track_yaw_max_radps", config.max_yaw_speed_radps) &&
        readFloat(file, "forward_speed_mps", config.max_forward_speed_mps) &&
        readFloat(file, "position_gain", config.position_gain);
    if (!ok || config.target_distance_m <= 0.0f ||
        config.target_distance_tolerance_m < 0.0f || config.preferred_ratio <= 0.0f ||
        config.preferred_ratio > 1.0f || config.lateral_speed_mps < 0.0f ||
        config.yaw_speed_radps < 0.0f || config.interval_seconds <= 0.0f ||
        config.min_improvement < 0.0f || config.max_lateral_speed_mps <= 0.0f ||
        config.max_yaw_speed_radps <= 0.0f || config.max_forward_speed_mps <= 0.0f ||
        config.position_gain <= 0.0f) {
        std::cerr << "[配置] fly_config.yaml 中形状探测参数缺失或无效。\n";
        return false;
    }
    return true;
}

class ShapeProbePreview {
public:
    explicit ShapeProbePreview(ShapeProbeConfig config) : config_(config) {}

    void update(const LightResult& result, std::chrono::steady_clock::time_point now) {
        const bool eligible = result.found && result.estimated_distance > 0.0f &&
            result.estimated_distance > config_.target_distance_m -
                                       config_.target_distance_tolerance_m;
        const float ratio = result.ellipse_axis_ratio;
        if (!eligible) {
            initialized_ = false;
            active_ = false;
            return;
        }
        if (ratio >= config_.preferred_ratio) {
            initialized_ = false;
            active_ = false;
            return;
        }
        if (!initialized_) {
            filtered_ratio_ = ratio;
            baseline_ratio_ = ratio;
            probe_started_ = now;
            active_ = true;
            initialized_ = true;
        } else {
            filtered_ratio_ = 0.25f * ratio + 0.75f * filtered_ratio_;
            const auto interval = std::chrono::duration_cast<
                std::chrono::steady_clock::duration>(
                std::chrono::duration<float>(config_.interval_seconds));
            if (now - probe_started_ >= interval && active_) {
                if (filtered_ratio_ - baseline_ratio_ < config_.min_improvement) {
                    orbit_direction_ = -orbit_direction_;
                }
                baseline_ratio_ = filtered_ratio_;
                probe_started_ = now;
            }
        }
    }

    std::string direction(const LightResult& result, int image_width) const {
        if (result.found && result.ellipse_axis_ratio >= config_.preferred_ratio) {
            return "RATIO OK: no orbit correction";
        }
        if (!result.found || !initialized_ || !active_ ||
            result.estimated_distance <= config_.target_distance_m -
                                         config_.target_distance_tolerance_m) {
            return "WAIT: target outside probe range";
        }
        const float vy = orbit_direction_ * std::min(
            config_.lateral_speed_mps, config_.max_lateral_speed_mps);
        const float orbit_yaw_speed = std::min(
            {config_.yaw_speed_radps, config_.max_yaw_speed_radps,
             std::abs(vy) / result.estimated_distance});
        const float normalized_center_error =
            (result.center.x - image_width * 0.5f) / (image_width * 0.5f);
        const float center_yaw = -normalized_center_error * config_.max_yaw_speed_radps;
        const float yaw = std::max(-config_.max_yaw_speed_radps,
            std::min(config_.max_yaw_speed_radps,
                     center_yaw - orbit_direction_ * orbit_yaw_speed));
        const float distance_error = result.estimated_distance - config_.target_distance_m;
        const float shape_scale = std::max(0.25f, std::min(
            1.0f, result.ellipse_axis_ratio / config_.preferred_ratio));
        const float forward_command = -config_.position_gain * distance_error;
        const float vx = std::max(-config_.max_forward_speed_mps,
            std::min(config_.max_forward_speed_mps, forward_command)) * shape_scale;
        char text[160];
        std::snprintf(text, sizeof(text), "ORBIT %s vx=%.2f vy=%+.2f yaw=%+.2f",
                      orbit_direction_ > 0 ? "LEFT" : "RIGHT", vx, vy, yaw);
        return text;
    }

    float preferredRatio() const { return config_.preferred_ratio; }

private:
    ShapeProbeConfig config_;
    bool initialized_ = false;
    bool active_ = false;
    int orbit_direction_ = 1;
    float filtered_ratio_ = 1.0f;
    float baseline_ratio_ = 1.0f;
    std::chrono::steady_clock::time_point probe_started_{};
};

bool loadCameraConfig(int& width, int& height, float& focal_px,
                      LightDetectorParams& params) {
    cv::FileStorage config("config/camera_config.yaml", cv::FileStorage::READ);
    if (!config.isOpened()) {
        std::cerr << "[配置] 无法打开 config/camera_config.yaml，请从项目目录启动程序。\n";
        return false;
    }
    int calibration_width = 0;
    int calibration_height = 0;
    cv::Mat camera_matrix;
    config["camera_matrix"] >> camera_matrix;
    bool ok = readInt(config, "input_width", width) && readInt(config, "input_height", height) &&
              readInt(config, "calibration_image_width", calibration_width) &&
              readInt(config, "calibration_image_height", calibration_height) &&
              readInt(config, "light_threshold", params.binary_threshold) &&
              readInt(config, "light_min_area", params.min_area) &&
              readInt(config, "light_max_area", params.max_area) &&
              readInt(config, "green_hue_min", params.green_hue_min) &&
              readInt(config, "green_hue_max", params.green_hue_max) &&
              readInt(config, "green_saturation_min", params.green_saturation_min) &&
              readInt(config, "green_value_min", params.green_value_min) &&
              readFloat(config, "light_min_circularity", params.min_circularity) &&
              readFloat(config, "light_max_aspect_ratio_diff", params.max_aspect_ratio_diff) &&
              readFloat(config, "min_green_ratio", params.min_green_ratio);
    if (!ok || camera_matrix.rows != 3 || camera_matrix.cols != 3 ||
        camera_matrix.type() != CV_64F || calibration_width <= 0 || calibration_height <= 0 ||
        width <= 0 || height <= 0 || (width & 1) || (height & 1) ||
        width > kSensorWidth || height > kSensorHeight || params.min_area < 0 ||
        params.max_area < params.min_area || params.green_hue_min < 0 ||
        params.green_hue_max > 179 || params.green_hue_min > params.green_hue_max ||
        params.green_saturation_min < 0 || params.green_saturation_min > 255 ||
        params.green_value_min < 0 || params.green_value_min > 255 ||
        params.min_circularity < 0.0f || params.min_circularity > 1.0f ||
        params.max_aspect_ratio_diff < 0.0f || params.min_green_ratio < 0.0f ||
        params.min_green_ratio > 1.0f) {
        std::cerr << "[配置] 相机尺寸或引导灯识别参数缺失/无效，请检查 camera_config.yaml。\n";
        return false;
    }
    focal_px = static_cast<float>(camera_matrix.at<double>(0, 0) * width /
                                  calibration_width);
    return true;
}

bool loadArmorParams(ArmorParams& params) {
    cv::FileStorage file("config/armor_config.yaml", cv::FileStorage::READ);
    if (!file.isOpened()) {
        std::cerr << "[配置] 无法打开 config/armor_config.yaml。\n";
        return false;
    }
    const cv::FileNode color = file["color"];
    if (color.empty()) return false;
    color >> params.color;
    const bool loaded = readInt(file, "red_h1_min", params.red_h1_min) &&
        readInt(file, "red_h1_max", params.red_h1_max) &&
        readInt(file, "red_h2_min", params.red_h2_min) &&
        readInt(file, "red_h2_max", params.red_h2_max) &&
        readInt(file, "blue_h_min", params.blue_h_min) &&
        readInt(file, "blue_h_max", params.blue_h_max) &&
        readInt(file, "saturation_min", params.saturation_min) &&
        readInt(file, "value_min", params.value_min) &&
        readInt(file, "min_area", params.min_area) &&
        readInt(file, "max_area", params.max_area) &&
        readFloat(file, "min_aspect_ratio", params.min_aspect_ratio) &&
        readFloat(file, "max_aspect_ratio", params.max_aspect_ratio) &&
        readFloat(file, "max_bar_angle_deg", params.max_bar_angle_deg) &&
        readFloat(file, "max_pair_angle_diff_deg", params.max_pair_angle_diff_deg) &&
        readFloat(file, "max_length_ratio_diff", params.max_length_ratio_diff) &&
        readFloat(file, "max_vertical_offset_ratio", params.max_vertical_offset_ratio) &&
        readFloat(file, "min_center_spacing_ratio", params.min_center_spacing_ratio) &&
        readFloat(file, "max_center_spacing_ratio", params.max_center_spacing_ratio) &&
        readFloat(file, "light_length_m", params.light_length_m) &&
        readFloat(file, "light_width_m", params.light_width_m) &&
        readFloat(file, "outer_spacing_m", params.outer_spacing_m) &&
        readFloat(file, "max_reprojection_error_px", params.max_reprojection_error_px);
    const bool valid = loaded && (params.color == "red" || params.color == "blue") &&
        params.red_h1_min >= 0 && params.red_h1_min <= params.red_h1_max && params.red_h1_max <= 179 &&
        params.red_h2_min >= 0 && params.red_h2_min <= params.red_h2_max && params.red_h2_max <= 179 &&
        params.blue_h_min >= 0 && params.blue_h_min <= params.blue_h_max && params.blue_h_max <= 179 &&
        params.saturation_min >= 0 && params.saturation_min <= 255 &&
        params.value_min >= 0 && params.value_min <= 255 &&
        params.min_area > 0 && params.max_area >= params.min_area &&
        params.min_aspect_ratio > 1.0f && params.max_aspect_ratio > params.min_aspect_ratio &&
        params.max_bar_angle_deg >= 0.0f && params.max_bar_angle_deg <= 90.0f &&
        params.max_pair_angle_diff_deg >= 0.0f &&
        params.max_length_ratio_diff >= 0.0f &&
        params.max_vertical_offset_ratio >= 0.0f &&
        params.min_center_spacing_ratio > 0.0f &&
        params.max_center_spacing_ratio > params.min_center_spacing_ratio &&
        params.light_length_m > 0.0f && params.light_width_m > 0.0f &&
        params.outer_spacing_m > params.light_width_m &&
        params.max_reprojection_error_px > 0.0f;
    if (!valid) std::cerr << "[配置] armor_config.yaml 中的识别参数缺失或无效。\n";
    return valid;
}

bool loadRecordOverlay(bool& enabled) {
    cv::FileStorage file("config/fly_config.yaml", cv::FileStorage::READ);
    int value = -1;
    if (!file.isOpened() || !readInt(file, "record_overlay", value) ||
        (value != 0 && value != 1)) {
        std::cerr << "[配置] fly_config.yaml 中的 record_overlay 缺失或无效，只能填写 0 或 1。\n";
        return false;
    }
    enabled = value == 1;
    return true;
}

bool loadScaledCameraModel(int width, int height, cv::Mat& camera_matrix, cv::Mat& dist_coeffs) {
    cv::FileStorage file("config/camera_config.yaml", cv::FileStorage::READ);
    if (!file.isOpened()) return false;
    int calibration_width = 0;
    int calibration_height = 0;
    file["camera_matrix"] >> camera_matrix;
    file["dist_coeffs"] >> dist_coeffs;
    if (!readInt(file, "calibration_image_width", calibration_width) ||
        !readInt(file, "calibration_image_height", calibration_height) ||
        camera_matrix.rows != 3 || camera_matrix.cols != 3 ||
        camera_matrix.type() != CV_64F || dist_coeffs.empty() ||
        calibration_width <= 0 || calibration_height <= 0) return false;
    const double scale_x = static_cast<double>(width) / calibration_width;
    const double scale_y = static_cast<double>(height) / calibration_height;
    camera_matrix.at<double>(0, 0) *= scale_x;
    camera_matrix.at<double>(0, 2) *= scale_x;
    camera_matrix.at<double>(1, 1) *= scale_y;
    camera_matrix.at<double>(1, 2) *= scale_y;
    return cv::checkRange(camera_matrix) && cv::checkRange(dist_coeffs);
}

void drawArmorOverlay(cv::Mat& frame, const ArmorResult& armor,
                      const ArmorParams& params, bool draw_text) {
    if (armor.found && armor.corners.size() == 4) {
        for (std::size_t i = 0; i < armor.corners.size(); ++i) {
            cv::line(frame, armor.corners[i], armor.corners[(i + 1) % armor.corners.size()],
                     cv::Scalar(0, 165, 255), 2, cv::LINE_AA);
            cv::circle(frame, armor.corners[i], 3, cv::Scalar(255, 255, 0), -1, cv::LINE_AA);
        }
        cv::drawMarker(frame, armor.pixel_center, cv::Scalar(0, 0, 255), cv::MARKER_CROSS, 12, 2);
        if (!draw_text) return;
        char line[128];
        if (armor.pose_valid) {
            std::snprintf(line, sizeof(line), "ARMOR %s Z=%.2fm err=%.1fpx",
                          params.color.c_str(), armor.tvec[2], armor.reproj_err);
        } else {
            std::snprintf(line, sizeof(line), "ARMOR %s FOUND PNP INVALID", params.color.c_str());
        }
        cv::putText(frame, line, cv::Point(8, frame.rows - 30), cv::FONT_HERSHEY_SIMPLEX,
                    0.42, cv::Scalar(0, 165, 255), 1, cv::LINE_AA);
    } else {
        if (!draw_text) return;
        char line[64];
        std::snprintf(line, sizeof(line), "ARMOR %s NOT FOUND", params.color.c_str());
        cv::putText(frame, line, cv::Point(8, frame.rows - 30), cv::FONT_HERSHEY_SIMPLEX,
                    0.42, cv::Scalar(0, 165, 255), 1, cv::LINE_AA);
    }
}

void drawOverlay(cv::Mat& frame, const LightResult& result, double fps,
                 const ShapeProbePreview& shape_probe, bool draw_text) {
    const cv::Point center(frame.cols / 2, frame.rows / 2);
    cv::drawMarker(frame, center, cv::Scalar(255, 255, 0), cv::MARKER_CROSS, 18, 1);
    if (result.found) {
        cv::rectangle(frame, result.bounding_box, cv::Scalar(0, 255, 0), 2);
        cv::drawMarker(frame, result.center, cv::Scalar(0, 0, 255), cv::MARKER_CROSS, 18, 2);
    }
    if (!draw_text) return;
    if (result.found) {
        cv::putText(frame, "GREEN FOUND", cv::Point(8, 24), cv::FONT_HERSHEY_SIMPLEX,
                    0.6, cv::Scalar(0, 255, 0), 2);
        char info[128];
        std::snprintf(info, sizeof(info), "ratio=%.3f / %.3f  center=(%.0f,%.0f)",
                      result.ellipse_axis_ratio, shape_probe.preferredRatio(),
                      result.center.x, result.center.y);
        cv::putText(frame, info, cv::Point(8, 48), cv::FONT_HERSHEY_SIMPLEX,
                    0.48, cv::Scalar(255, 255, 0), 1);
    } else {
        cv::putText(frame, "GREEN NOT FOUND", cv::Point(8, 24), cv::FONT_HERSHEY_SIMPLEX,
                    0.6, cv::Scalar(0, 0, 255), 2);
    }
    const std::string direction = "SHAPE: " + shape_probe.direction(result, frame.cols);
    cv::putText(frame, direction, cv::Point(8, 72), cv::FONT_HERSHEY_SIMPLEX,
                0.36, cv::Scalar(255, 255, 0), 1);
    char fps_text[48];
    std::snprintf(fps_text, sizeof(fps_text), "FPS %.1f", fps);
    cv::putText(frame, fps_text, cv::Point(8, frame.rows - 10), cv::FONT_HERSHEY_SIMPLEX,
                0.5, cv::Scalar(255, 255, 0), 1);
}
}  // namespace

int main() {
    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);

    int width = 0, height = 0;
    float focal_px = 0.0f;
    LightDetectorParams params;
    if (!loadCameraConfig(width, height, focal_px, params)) return 2;
    ArmorParams armor_params;
    cv::Mat armor_camera_matrix, armor_dist_coeffs;
    if (!loadArmorParams(armor_params) ||
        !loadScaledCameraModel(width, height, armor_camera_matrix, armor_dist_coeffs)) {
        std::cerr << "[配置] 无法加载 Armor 检测参数或相机标定数据。\n";
        return 2;
    }
    ShapeProbeConfig shape_config;
    if (!loadShapeProbeConfig(shape_config)) return 2;
    ShapeProbePreview shape_probe(shape_config);
    bool draw_text_overlay = false;
    if (!loadRecordOverlay(draw_text_overlay)) return 2;

    Camera camera;
    if (!camera.open(0, kSensorWidth, kSensorHeight, kSensorFps, width, height)) {
        std::cerr << "[相机] 打开失败：" << camera.lastError() << '\n';
        return 1;
    }
    if (!camera.configureExposureFromFile("config/camera_config.yaml")) {
        std::cerr << "[相机] 曝光配置失败：" << camera.lastError() << '\n';
        camera.close();
        return 1;
    }
    if (!camera.usesHardwareScaledOutput()) {
        std::cerr << "[相机] VPSS 硬件缩放不可用，停止测试以避免 CPU 回退造成帧率下降。"
                  << "请检查初始化日志及上次程序的资源释放情况。\n";
        camera.close();
        return 1;
    }

    TcpMjpegServer server;
    if (!server.start(kStreamPort)) {
        camera.close();
        return 1;
    }
    std::cout << "[测试] 分辨率=" << width << 'x' << height
              << "，引导灯参数来自 camera_config.yaml，Armor 参数来自 armor_config.yaml；"
              << "文字参数显示=" << (draw_text_overlay ? "开启" : "关闭")
              << "，识别框始终显示；仅检测并发送预览，不连接飞控。\n";

    cv::Mat frame;
    std::vector<std::uint8_t> jpeg;
    std::uint64_t frames = 0, failures = 0;
    auto report_time = std::chrono::steady_clock::now();
    auto next_frame = report_time;
    auto last_report = report_time;

    while (g_running.load() && camera.isOpened()) {
        next_frame += std::chrono::microseconds(1000000 / kStreamFps);
        const auto start = std::chrono::steady_clock::now();
        server.acceptClientIfReady();
        if (!camera.readBgr(frame, 500)) {
            ++failures;
            if (failures % 20 == 1) std::cerr << "[相机] 取帧失败：" << camera.lastError() << '\n';
            std::this_thread::sleep_until(next_frame);
            continue;
        }
        const LightResult result = detectLight(frame, params, kLightDiameterM, focal_px);
        const ArmorResult armor_result = detectArmor(
            frame, armor_params, armor_camera_matrix, armor_dist_coeffs);
        shape_probe.update(result, std::chrono::steady_clock::now());
        const double elapsed = std::chrono::duration<double>(start - last_report).count();
        const double fps = elapsed > 0.0 ? 1.0 / elapsed : 0.0;
        drawOverlay(frame, result, fps, shape_probe, draw_text_overlay);
        drawArmorOverlay(frame, armor_result, armor_params, draw_text_overlay);
        last_report = start;

        if (!encodeJpeg(frame, jpeg)) {
            ++failures;
            std::cerr << "[传输] JPEG 编码失败。\n";
        } else {
            server.acceptClientIfReady();
            if (server.sendFrame(jpeg)) ++frames;
        }

        const auto now = std::chrono::steady_clock::now();
        if (now - report_time >= std::chrono::seconds(2)) {
            std::cout << "[统计] 已编码并发送帧=" << frames << "，读取/编码失败=" << failures << '\n';
            frames = failures = 0;
            report_time = now;
        }
        std::this_thread::sleep_until(next_frame);
    }

    server.stop();
    camera.close();
    std::cout << "[测试] 已停止并释放相机及 VPSS 资源。\n";
    return 0;
}
