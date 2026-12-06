#include "aim_armor.hpp"

#include <algorithm>
#include <cmath>

AimArmorController::AimArmorController(AimArmorConfig config) : config_(config) {}

void AimArmorController::reset() {
    status_ = {};
    consecutive_valid_frames_ = 0;
    lost_frames_ = 0;
    filter_initialized_ = false;
}

AimArmorStatus AimArmorController::update(
    const ArmorResult& result) {
    status_.fresh = result.found && result.pose_valid &&
                    std::isfinite(result.tvec[0]) && std::isfinite(result.tvec[1]) &&
                    std::isfinite(result.tvec[2]) && result.tvec[2] > 0.0;
    if (status_.fresh) {
        const float x = static_cast<float>(result.tvec[0]);
        const float y = static_cast<float>(result.tvec[1]);
        const float z = static_cast<float>(result.tvec[2]);
        if (!filter_initialized_) {
            status_.x_m = x;
            status_.y_m = y;
            status_.z_m = z;
            filter_initialized_ = true;
        } else {
            const float alpha = config_.smoothing_alpha;
            status_.x_m += alpha * (x - status_.x_m);
            status_.y_m += alpha * (y - status_.y_m);
            status_.z_m += alpha * (z - status_.z_m);
        }
        status_.reprojection_error_px = result.reproj_err;
        status_.pixel_area_px2 = result.pixel_area_px2;
        status_.has_last_valid = true;
        lost_frames_ = 0;
        ++consecutive_valid_frames_;
    } else {
        consecutive_valid_frames_ = 0;
        ++lost_frames_;
    }

    status_.consecutive_valid_frames = consecutive_valid_frames_;
    status_.lost_frames = lost_frames_;
    status_.trackable = filter_initialized_ && lost_frames_ <= config_.max_loss_frames;
    status_.acquire_ready = status_.fresh &&
                            consecutive_valid_frames_ >= config_.acquire_frames;
    return status_;
}
