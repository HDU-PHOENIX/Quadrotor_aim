#pragma once

#include "communicate.hpp"
#include "armor_detector.hpp"

#include <chrono>

struct ArmorAimConfig {
    float center_tolerance_px = 5.0f;
    float hold_seconds = 0.5f;
    float timeout_seconds = 12.0f;
    float loss_timeout_seconds = 2.0f;
    float filter_seconds = 0.10f;
    float position_gain = 0.5f;
    float max_lateral_speed_mps = 0.05f;
    float max_vertical_speed_mps = 0.10f;
};

struct ArmorTarget {
    bool valid = false;
    float error_x_px = 0.0f;
    float error_y_px = 0.0f;
    float error_x_m = 0.0f;
    float error_y_m = 0.0f;
    float distance_m = 0.0f;
};

struct ArmorAimDiagnostics {
    bool target_valid = false;
    bool centered = false;
    bool complete = false;
    bool timed_out = false;
    bool target_lost = false;
    float filtered_x_px = 0.0f;
    float filtered_y_px = 0.0f;
    float stable_seconds = 0.0f;
    float elapsed_seconds = 0.0f;
    float loss_seconds = 0.0f;
};

bool loadArmorAimConfig(const cv::FileStorage& file, ArmorAimConfig& config);
ArmorTarget makeArmorTarget(const ArmorResult& result, cv::Size image_size,
                           const cv::Mat& camera_matrix);

// 仅调整画面中心偏差，前后速度和偏航速度始终保持零值。
class ArmorAiming {
public:
    explicit ArmorAiming(ArmorAimConfig config = {});
    void reset(std::chrono::steady_clock::time_point now);
    FcCommand update(const ArmorTarget& target,
                     std::chrono::steady_clock::time_point now);
    const ArmorAimDiagnostics& diagnostics() const { return diagnostics_; }

private:
    ArmorAimConfig config_;
    ArmorAimDiagnostics diagnostics_{};
    std::chrono::steady_clock::time_point started_{};
    std::chrono::steady_clock::time_point last_seen_{};
    std::chrono::steady_clock::time_point stable_started_{};
    bool initialized_ = false;
    float filtered_x_px_ = 0.0f;
    float filtered_y_px_ = 0.0f;
};
