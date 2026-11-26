#pragma once

#include <memory>
#include <string>

namespace cv {
class Mat;
}

class Camera {
public:
    // VPSS 输出格式。默认 NV21；需要 YUV420P 时可显式选择平面格式。
    enum class OutputFormat {
        Nv21,
        Yuv420Planar,
    };

    Camera();
    ~Camera();

    Camera(const Camera&) = delete;
    Camera& operator=(const Camera&) = delete;

    // width/height 是传感器 VI 输入分辨率；output_width/output_height 是
    // 送给识别算法的图像分辨率。后两项为 0 时默认使用 1/2 尺寸。
    bool open(int device_id,
              int width,
              int height,
              int fps,
              int output_width = 0,
              int output_height = 0,
              OutputFormat output_format = OutputFormat::Nv21);
    // 相机打开后调用；读取曝光时间，缺省或 0 为自动，正整数为微秒。
    // 手动模式固定各级增益为 1 倍；参数或 ISP 设置失败时返回 false。
    bool configureExposureFromFile(const std::string& config_path);
    bool readGray(cv::Mat& out_gray, int timeout_ms = 1000);
    bool readBgr(cv::Mat& out_bgr, int timeout_ms = 1000);
    void close();
    void shutdown();
    bool isOpened() const;
    bool usesHardwareScaledOutput() const;
    const std::string& lastError() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
