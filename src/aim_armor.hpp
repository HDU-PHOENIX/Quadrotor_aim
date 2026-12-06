#pragma once

#include "armor_detector.hpp"
#include "communicate.hpp"

struct AimArmorConfig {
    int max_loss_frames = 3;
    int acquire_frames = 3;
    float smoothing_alpha = 0.45f;
};

struct AimArmorStatus {
    bool fresh = false;
    bool trackable = false;
    bool acquire_ready = false;
    int consecutive_valid_frames = 0;
    int lost_frames = 0;
    float x_m = 0.0f;
    float y_m = 0.0f;
    float z_m = 0.0f;
    float pixel_area_px2 = 0.0f;
    double reprojection_error_px = 0.0;
    bool has_last_valid = false;
};

class AimArmorController {
public:
    explicit AimArmorController(AimArmorConfig config = {});

    void reset();
    AimArmorStatus update(const ArmorResult& result);
    AimArmorStatus getStatus() const { return status_; }

private:
    AimArmorConfig config_;
    AimArmorStatus status_;
    int consecutive_valid_frames_ = 0;
    int lost_frames_ = 0;
    bool filter_initialized_ = false;
};
