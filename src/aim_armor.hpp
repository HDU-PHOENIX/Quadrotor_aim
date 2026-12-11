#pragma once

#include "communicate.hpp"
#include "armor_detector.hpp"

#include <chrono>
#include <deque>

struct ArmorAimConfig {
    float center_tolerance_px = 5.0f;
    float timeout_seconds = 12.0f;
    float loss_timeout_seconds = 2.0f;
    float filter_seconds = 0.10f;
    float response_seconds = 0.15f;
    float max_vertical_speed_mps = 0.10f;
    float max_yaw_radps = 0.08f;
    float max_sample_gap_seconds = 0.20f;
};

struct ArmorTarget {
    bool valid = false;
    float error_x_px = 0.0f;
    float error_y_px = 0.0f;
    float bearing_error_rad = 0.0f;
    float elevation_error_rad = 0.0f;
    // 两根灯条围成的四边形面积占整幅图像的比例。
    float area_ratio = 0.0f;
    // 端点定位误差扰动下的正面评分范围，方向信息独立于中心有效性。
    bool front_geometry_valid = false;
    float front_axis_ratio = 0.0f;
    float front_axis_ratio_upper = 1.0f;
};

struct ArmorAimDiagnostics {
    bool target_valid = false;
    bool centered = false;
    bool complete = false;
    bool timed_out = false;
    bool target_lost = false;
    float filtered_x_px = 0.0f;
    float filtered_y_px = 0.0f;
    float elapsed_seconds = 0.0f;
    float loss_seconds = 0.0f;
    float velocity_x_pxps = 0.0f;
    float velocity_y_pxps = 0.0f;
    float predicted_x_px = 0.0f;
    float predicted_y_px = 0.0f;
    bool motion_settled = false;
    unsigned int confirmation_count = 0;
};

bool loadArmorAimConfig(const cv::FileStorage& file, ArmorAimConfig& config);
ArmorTarget makeArmorTarget(const ArmorResult& result, cv::Size image_size,
                           const cv::Mat& camera_matrix,
                           const cv::Mat& dist_coeffs = {});

// 通过中心位置与移动速度控制 yaw 和高度，短窗口确认后完成。
class ArmorAiming {
public:
    explicit ArmorAiming(ArmorAimConfig config = {});
    void reset(std::chrono::steady_clock::time_point now);
    FcCommand update(const ArmorTarget& target,
                     std::chrono::steady_clock::time_point now,
                     bool guide_visible = false);
    // 跟踪阶段的高度反馈使用同一组滤波参数、增益和速度限制。
    float trackHeight(const ArmorTarget& target,
                      std::chrono::steady_clock::time_point now);
    FcCommand trackCenter(const ArmorTarget& target,
                          std::chrono::steady_clock::time_point now);
    const ArmorAimDiagnostics& diagnostics() const { return diagnostics_; }

private:
    struct CenterSample {
        std::chrono::steady_clock::time_point time;
        ArmorTarget target;
    };
    struct CenterVelocity {
        float x_pxps = 0.0f;
        float y_pxps = 0.0f;
        float bearing_radps = 0.0f;
        float elevation_radps = 0.0f;
    };

    bool updateFilter(const ArmorTarget& target, std::chrono::steady_clock::time_point now);
    void clearMotionHistory();
    FcCommand centerCommand(const ArmorTarget& target) const;
    ArmorAimConfig config_;
    ArmorAimDiagnostics diagnostics_{};
    std::chrono::steady_clock::time_point started_{};
    std::chrono::steady_clock::time_point last_seen_{};
    float filtered_x_px_ = 0.0f;
    float filtered_y_px_ = 0.0f;
    CenterVelocity velocity_;
    std::deque<CenterSample> samples_;
    std::deque<bool> confirmations_;
};
