#pragma once

#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

namespace cv {
class Mat;
}

class VideoRecorder {
public:
    VideoRecorder();
    ~VideoRecorder();

    VideoRecorder(const VideoRecorder&) = delete;
    VideoRecorder& operator=(const VideoRecorder&) = delete;

    bool start(const std::string& path, int width, int height, int fps);
    bool submit(const cv::Mat& annotated_bgr);
    void close();
    std::uint64_t encodedFrames() const;
    std::uint64_t droppedFrames() const;

private:
    void encodeLoop();
    bool initializeEncoder();
    void releaseEncoder();
    bool encodeFrame(const cv::Mat& bgr);

    std::string path_;
    int width_ = 0;
    int height_ = 0;
    int fps_ = 0;
    bool running_ = false;
    bool stopping_ = false;
    bool encoder_started_ = false;
    bool channel_created_ = false;
    bool failed_ = false;
    std::uint64_t encoded_frames_ = 0;
    std::uint64_t dropped_frames_ = 0;
    // 提交期间保持帧池有效，编码线程只使用队列锁。
    std::mutex submit_mutex_;
    mutable std::mutex mutex_;
    std::condition_variable condition_;
    std::thread worker_;
    struct EncoderBuffer;
    EncoderBuffer* buffer_ = nullptr;
};
