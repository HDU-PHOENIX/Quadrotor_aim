#include "state_machine.hpp"

#include <opencv2/videoio.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
struct DetectionCounts {
    int detected_frames = 0;
    int segments = 0;
    int consecutive_frames = 0;
    int longest_segment = 0;

    void update(bool detected) {
        if (!detected) {
            consecutive_frames = 0;
            return;
        }
        if (consecutive_frames == 0) ++segments;
        ++detected_frames;
        ++consecutive_frames;
        longest_segment = std::max(longest_segment, consecutive_frames);
    }
};
}

int main(int argc, char** argv) {
    if (argc < 2) throw std::invalid_argument("需要提供已有录像路径");
    RuntimeConfig config;
    if (!loadRuntimeConfig("config/fly_config.yaml", "config/camera_config.yaml",
                            "config/armor_config.yaml", config))
        throw std::runtime_error("无法读取实际项目配置");
    for (int index = 1; index < argc; ++index) {
        cv::VideoCapture video(argv[index]);
        if (!video.isOpened()) {
            std::cerr << argv[index] << " 无法打开录像\n";
            return 1;
        }
        const double reported_frames = video.get(cv::CAP_PROP_FRAME_COUNT);
        const double fps = video.get(cv::CAP_PROP_FPS);
        if (!std::isfinite(fps) || fps <= 0.0)
            throw std::runtime_error("无法确定录像帧间隔");
        LightTracker tracker;
        ArmorTracker armor_tracker;
        cv::Mat frame;
        int frames = 0;
        DetectionCounts guide_counts, armor_counts;
        double maximum_center_change = 0.0, elapsed_ms = 0.0;
        cv::Point2f previous_center;
        while (video.read(frame)) {
            if (frame.size() != cv::Size(320, 180) || frame.type() != CV_8UC3)
                throw std::runtime_error("录像尺寸或图像类型与主程序不一致");
            const auto started = std::chrono::steady_clock::now();
            const auto light = tracker.detect(frame, config.light, config.light_diameter_m,
                                               config.focal_x_px);
            const auto guide = makeVisionTarget(light, config);
            const auto observed_at = ArmorTracker::Clock::time_point{} +
                std::chrono::duration_cast<ArmorTracker::Clock::duration>(std::chrono::duration<double>(frames / fps));
            const auto armor = armor_tracker.detect(frame, config.armor, observed_at,
                                                    config.flight.armor.max_sample_gap_seconds);
            elapsed_ms += std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - started).count();
            ++frames;
            guide_counts.update(guide.valid);
            armor_counts.update(armor.found);
            if (armor.found) {
                if (armor.corners.size() != 4 || !std::isfinite(armor.pixel_center.x) ||
                    !std::isfinite(armor.pixel_center.y) || armor.pixel_center.x < 0.0f ||
                    armor.pixel_center.x >= frame.cols || armor.pixel_center.y < 0.0f ||
                    armor.pixel_center.y >= frame.rows)
                    throw std::runtime_error("录像产生无效二维中心");
                int outside = 0;
                for (const auto& point : armor.corners) {
                    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
                        point.x < 0.0f || point.x >= frame.cols)
                        throw std::runtime_error("录像产生无效二维端点");
                    if (point.y < 0.0f || point.y >= frame.rows) ++outside;
                }
                if (outside != (armor.partial ? 1 : 0))
                    throw std::runtime_error("出画端点数量与框口观测类型不符");
                if (armor_counts.consecutive_frames > 1)
                    maximum_center_change = std::max(maximum_center_change,
                        cv::norm(armor.pixel_center - previous_center));
                previous_center = armor.pixel_center;
            }
        }
        const bool count_available = std::isfinite(reported_frames) && reported_frames > 0;
        if (frames == 0 || (count_available && frames != reported_frames)) {
            std::cerr << argv[index] << " 回放帧数异常，实读=" << frames
                      << "，视频接口报告=" << reported_frames << '\n';
            return 1;
        }
        if (!count_available)
            std::cerr << argv[index] << " 视频接口未提供总帧数，仅统计实际读取的帧\n";
        std::cout << argv[index] << " 总帧数=" << frames
                  << " 引导灯有效帧=" << guide_counts.detected_frames
                  << " 引导灯连续段数=" << guide_counts.segments
                  << " 引导灯最长连续=" << guide_counts.longest_segment
                  << " 帧，Armor二维中心有效帧=" << armor_counts.detected_frames
                  << " Armor连续段数=" << armor_counts.segments
                  << " Armor最长连续=" << armor_counts.longest_segment
                  << " 帧，连续帧最大中心变化=" << maximum_center_change
                  << " 像素，开发机平均处理时间=" << elapsed_ms / frames << " 毫秒\n";
    }
}
