#include "camera.hpp"
#include "communicate.hpp"
#include "light_detector.hpp"
#include "armor_detector.hpp"
#include "state_machine.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#if CV_VERSION_MAJOR >= 5
#include <opencv2/geometry.hpp>
#else
#include <opencv2/calib3d.hpp>
#endif

#include <arpa/inet.h>
#include <algorithm>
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

bool loadPreviewConfig(RuntimeConfig& config) {
    cv::FileStorage file("config/fly_config.yaml", cv::FileStorage::READ);
    if (!file.isOpened()) {
        std::cerr << "[配置] 无法打开 config/fly_config.yaml。\n";
        return false;
    }
    int overlay = -1;
    if (!readInt(file, "record_overlay", overlay) || (overlay != 0 && overlay != 1)) {
        std::cerr << "[配置] fly_config.yaml 中的 record_overlay 缺失或无效，只能填写 0 或 1。\n";
        return false;
    }
    config.record_overlay = overlay == 1;
    auto& serial = config.communication;
    serial.heading_preview_only = true;
    if (!file["serial_device"].isString() || !readInt(file, "baud_rate", serial.baud) ||
        !readInt(file, "send_rate_hz", serial.send_rate_hz)) {
        std::cerr << "[配置] fly_config.yaml 中的串口参数缺失或无效。\n";
        return false;
    }
    file["serial_device"] >> serial.device;
    auto& flight = config.flight;
    const bool ok = readFloat(file, "target_distance_m", flight.target_distance_m) &&
        readFloat(file, "track_min_ellipse_ratio", flight.preferred_ellipse_axis_ratio) &&
        readFloat(file, "shape_probe_angular_speed_radps", flight.shape_probe_angular_speed_radps) &&
        readFloat(file, "light_target_y_offset_ratio", config.light_target_y_offset_ratio) &&
        readFloat(file, "lateral_speed_mps", flight.max_lateral_speed_mps) &&
        readFloat(file, "yaw_max_radps", flight.max_track_yaw_radps) &&
        readFloat(file, "forward_speed_mps", flight.max_forward_speed_mps) &&
        readFloat(file, "front_observe_forward_speed_mps", flight.front_observe_forward_speed_mps);
    if (!ok || flight.target_distance_m <= 0.0f ||
        flight.preferred_ellipse_axis_ratio <= 0.0f || flight.preferred_ellipse_axis_ratio > 1.0f ||
        flight.shape_probe_angular_speed_radps <= 0.0f ||
        config.light_target_y_offset_ratio < 0.0f || config.light_target_y_offset_ratio > 0.40f ||
        flight.max_lateral_speed_mps <= 0.0f || flight.max_track_yaw_radps <= 0.0f ||
        flight.max_forward_speed_mps < 0.0f || flight.front_observe_forward_speed_mps < 0.0f) {
        std::cerr << "[配置] fly_config.yaml 中形状探测参数缺失或无效。\n";
        return false;
    }
    return true;
}

class ShapeProbePreview {
public:
    ShapeProbePreview(const RuntimeConfig& config, const cv::Mat& camera_matrix,
                      const cv::Mat& dist_coeffs, cv::Size image_size)
        : config_(config), trend_(config.flight.shape_probe_interval_seconds,
                                  config.flight.shape_probe_min_improvement, 4.0f / kStreamFps) {
        config_.camera_matrix = camera_matrix;
        config_.dist_coeffs = dist_coeffs;
        std::vector<cv::Point2f> reference;
        cv::undistortPoints(std::vector<cv::Point2f>{{image_size.width * 0.5f,
            image_size.height * (0.5f + config.light_target_y_offset_ratio)}}, reference,
            camera_matrix, dist_coeffs);
        config_.flight.guide_ray_x = reference[0].x;
    }

    void update(const LightResult& result, std::chrono::steady_clock::time_point now) {
        target_ = makeVisionTarget(result, config_);
        motion_ = {};
        if (!target_.valid || result.ellipse_axis_ratio >= preferredRatio()) {
            trend_.pause();
            return;
        }
        const int orbit_direction = trend_.direction();
        const auto& flight = config_.flight;
        const float center_yaw = flight.guideYawRate(target_);
        const float distance_error = target_.z_m - flight.target_distance_m;
        const float shape_scale = std::clamp(target_.ellipse_axis_ratio / preferredRatio(), 0.25f, 1.0f);
        const float forward_command = -StateMachineConfig::kTrackPositionGain * distance_error;
        const float vx = std::clamp(forward_command, -flight.max_forward_speed_mps,
                                    flight.max_forward_speed_mps) * shape_scale;
        motion_ = makeShapeProbeMotion(flight, target_, orbit_direction, vx, center_yaw);
        const int next_direction = trend_.update(
            result.ellipse_axis_ratio, now, motion_.angular_speed_radps > 0.0f);
        if (next_direction != orbit_direction)
            motion_ = makeShapeProbeMotion(flight, target_, next_direction, vx, center_yaw);
    }

    std::string direction() const {
        if (target_.valid && target_.ellipse_axis_ratio >= preferredRatio())
            return "RATIO OK: no orbit correction";
        if (!target_.valid) return "WAIT: no valid orbit observation";
        char text[160];
        std::snprintf(text, sizeof(text), "ORBIT %s w=%.3f vy=%+.3f yawRate=%+.3f",
                      trend_.direction() > 0 ? "L" : "R", motion_.angular_speed_radps,
                      motion_.command.vy, motion_.command.vyaw);
        return text;
    }

    float preferredRatio() const { return config_.flight.preferred_ellipse_axis_ratio; }

private:
    RuntimeConfig config_;
    VisionTarget target_;
    ShapeProbeMotion motion_;
    AxisRatioProbe trend_;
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
    const bool valid = ::loadArmorParams("config/armor_config.yaml", params);
    if (!valid) std::cerr << "[配置] armor_config.yaml 中的识别参数缺失或无效。\n";
    return valid;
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

void drawPreview(const cv::Mat& frame, cv::Mat& preview, const LightResult& light,
                 const ArmorResult& armor, double area, const ArmorParams& params,
                 const ShapeProbePreview& shape_probe, const FcState& fc, double fps, bool show_details) {
    // 识别使用原始画面，文字只绘制在下方独立区域。
    cv::copyMakeBorder(frame, preview, 0, show_details ? 116 : 52, 0, 0,
                       cv::BORDER_CONSTANT, cv::Scalar(30, 23, 18));
    cv::Mat image = preview.rowRange(0, frame.rows);
    cv::Mat panel = preview.rowRange(frame.rows, preview.rows);
    const cv::Point center(frame.cols / 2, frame.rows / 2);
    cv::drawMarker(image, center, cv::Scalar(255, 255, 0), cv::MARKER_CROSS, 18, 1);
    if (light.found) {
        cv::rectangle(image, light.bounding_box, cv::Scalar(0, 255, 0), 2);
        cv::drawMarker(image, light.center, cv::Scalar(0, 0, 255), cv::MARKER_CROSS, 18, 2);
    }
    const bool found = armor.found && armor.corners.size() == 4;
    if (found) {
        for (std::size_t i = 0; i < armor.corners.size(); ++i) {
            cv::line(image, armor.corners[i], armor.corners[(i + 1) % armor.corners.size()],
                     cv::Scalar(0, 165, 255), 2, cv::LINE_AA);
            cv::circle(image, armor.corners[i], 3, cv::Scalar(255, 255, 0), -1, cv::LINE_AA);
        }
        cv::drawMarker(image, armor.pixel_center, cv::Scalar(0, 0, 255), cv::MARKER_CROSS, 12, 2);
    }

    const auto row = [&](const std::string& text, int y, double scale, const cv::Scalar& color) {
        const int width = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, scale, 1, nullptr).width;
        if (width > panel.cols - 16) scale *= (panel.cols - 16.0) / width;
        cv::putText(panel, text, {8, y}, cv::FONT_HERSHEY_SIMPLEX, scale, color, 1, cv::LINE_AA);
    };
    const cv::Scalar amber(105, 211, 255), white(247, 242, 234), muted(179, 166, 153);
    if (found) {
        const double ratio = area / frame.total();
        row(cv::format("ARMOR AREA   %.0f px^2   %.2f%%  (%.4f)", area, ratio * 100.0, ratio),
            19, 0.43, amber);
    } else {
        row("ARMOR AREA   --", 19, 0.43, muted);
    }
    if (fc.heading_valid) {
        // 航向取到 0.1 度，北向边界的 360.0 度显示为 0.0 度。
        const long tenths = std::lround(fc.heading_rad * (1800.0 / CV_PI)) % 3600;
        row(cv::format("FC YAW   %.1f deg", tenths / 10.0), 43, 0.55, cv::Scalar(255, 225, 130));
    } else {
        row("FC YAW   --", 43, 0.55, muted);
    }
    if (!show_details) return;
    cv::line(panel, {8, 51}, {panel.cols - 9, 51}, cv::Scalar(72, 61, 51));
    const std::string armor_center = found
        ? cv::format("(%.1f,%.1f)", armor.pixel_center.x, armor.pixel_center.y) : "--";
    row(cv::format("ARMOR %s  %s    FPS %.1f", params.color.c_str(), armor_center.c_str(), fps),
        68, 0.40, white);
    if (light.found) {
        row(cv::format("GREEN  (%.0f,%.0f)   ratio %.3f / %.3f", light.center.x, light.center.y,
                       light.ellipse_axis_ratio, shape_probe.preferredRatio()), 87, 0.40, cv::Scalar(160, 235, 137));
    } else {
        row("GREEN  --", 87, 0.40, muted);
    }
    row(shape_probe.direction(), 106, 0.38, white);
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
    RuntimeConfig config;
    if (!loadPreviewConfig(config)) return 2;
    ShapeProbePreview shape_probe(config, armor_camera_matrix, armor_dist_coeffs,
                                  cv::Size(width, height));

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
    Communicate fc;
    if (!fc.init(config.communication, &g_running))
        std::cerr << "[测试] 飞控串口不可用，航向显示为 --，继续图像预览。\n";
    std::cout << "[测试] 分辨率=" << width << 'x' << height
              << "，附加参数显示=" << (config.record_overlay ? "开启" : "关闭")
              << "，识别框、面积和飞控航向始终显示。\n";

    ArmorTracker armor_tracker;
    cv::Mat frame, preview;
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
        const auto observed_at = ArmorTracker::Clock::now();
        const LightResult result = detectLight(frame, params, kLightDiameterM, focal_px);
        const auto armor_result = armor_tracker.detect(frame, armor_params, observed_at, 4.0f / kStreamFps);
        double area = 0.0;
        if (armor_result.found) {
            area = armor_result.partial
                ? makeArmorTarget(armor_result, frame.size(), armor_camera_matrix,
                                  armor_dist_coeffs).area_ratio * frame.total()
                : cv::contourArea(armor_result.corners);
        }
        shape_probe.update(result, observed_at);
        const double elapsed = std::chrono::duration<double>(start - last_report).count();
        const double fps = elapsed > 0.0 ? 1.0 / elapsed : 0.0;
        const auto state = fc.isOpen() ? fc.readState() : FcState{};
        drawPreview(frame, preview, result, armor_result, area, armor_params, shape_probe,
                    state, fps, config.record_overlay);
        last_report = start;

        if (!encodeJpeg(preview, jpeg)) {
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
    fc.shutdown();
    camera.close();
    std::cout << "[测试] 已停止并释放相机及 VPSS 资源。\n";
    return 0;
}
