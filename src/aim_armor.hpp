#pragma once

#include "communicate.hpp"
#include "armor_detector.hpp"

#include <chrono>
#include <deque>

struct ArmorAimConfig {
    float center_tolerance_px = 5.0f;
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
    // 单灯条完整横向范围去畸变后的射线，用于和引导灯判断左右关系。
    bool single_bar_valid = false;
    float single_bar_left_ray_x = 0.0f;
    float single_bar_right_ray_x = 0.0f;
    // 框口中心相对相机光轴的归一化射线，用于前飞时的平移补偿。
    cv::Point2f center_ray{};
    // 同高灯条的透视长度差给出的绕行方向，无法区分时为零。
    int orbit_hint = 0;
    // 部分端点出画后的受限恢复，只参与中心跟踪。
    bool partial = false;
    // 完整框口的单位法向量，按机体前、右、下排列，指向穿越方向。
    cv::Vec3d front_normal{};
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
    // 仅用于启程。接近、绕行和前飞面积确认仍使用各自的稳定条件。
    bool entry_ready = false;
};

bool loadArmorAimConfig(const cv::FileStorage& file, ArmorAimConfig& config);
// 前飞期间关闭方向评估，保留框口中心、视线和面积，跳过单灯条方向和正面评分。
ArmorTarget makeArmorTarget(const ArmorResult& result, cv::Size image_size,
                           const cv::Mat& camera_matrix,
                           const cv::Mat& dist_coeffs = {},
                           float armor_target_y_offset_ratio = 0.0f,
                           bool evaluate_front = true);

// 相机标定、图像尺寸及目标偏移量固定时，跨帧复用目标点的视线角。
class ArmorProjection {
public:
    ArmorProjection(cv::Size image_size, const cv::Mat& camera_matrix,
                    const cv::Mat& dist_coeffs = {}, float armor_target_y_offset_ratio = 0.0f);
    ArmorTarget makeTarget(const ArmorResult& result, bool evaluate_front = true) const;

private:
    cv::Size image_size_;
    cv::Mat camera_matrix_;
    cv::Mat dist_coeffs_;
    cv::Point2f target_pixel_;
    cv::Point2f target_angles_;
};

// 通过中心位置与移动速度控制 yaw 和高度，短窗口确认后完成。
class ArmorAiming {
public:
    // 垂直角度误差换算为升降速度，单位米/秒/弧度。
    static constexpr float kVerticalGain = 0.60f;
    explicit ArmorAiming(ArmorAimConfig config = {});
    void reset(std::chrono::steady_clock::time_point now);
    FcCommand update(const ArmorTarget& target,
                     std::chrono::steady_clock::time_point now,
                     bool guide_visible = false, bool flying_forward = false);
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
    FcCommand centerCommand(const ArmorTarget& target, float deadband_px) const;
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
