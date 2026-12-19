#include "video_recorder.hpp"

#include <array>
#include <chrono>
#include <cstring>
#include <fstream>
#include <iostream>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <cvi_buffer.h>
#include <cvi_sys.h>
#include <cvi_vb.h>
#include <cvi_venc.h>

namespace {
constexpr VENC_CHN kEncoderChannel = 1;
constexpr std::size_t kQueueCapacity = 4;
constexpr CVI_U32 kBitrateKbps = 1500;
constexpr CVI_U32 kGop = 20;
}

struct VideoRecorder::EncoderBuffer {
    EncoderBuffer(int width, int height) {
        for (auto& image : images) image.create(height, width, CV_8UC3);
    }

    // 队首出队后仍由编码线程独占，额外保留一帧避免环绕时覆盖。
    std::array<cv::Mat, kQueueCapacity + 1> images;
    std::size_t first = 0;
    std::size_t queued = 0;
    cv::Mat i420;
    VIDEO_FRAME_INFO_S frame{};
    VB_BLK block = VB_INVALID_HANDLE;
    std::ofstream output;
};

VideoRecorder::VideoRecorder() = default;

VideoRecorder::~VideoRecorder() {
    close();
}

bool VideoRecorder::start(const std::string& path, int width, int height, int fps) {
    std::lock_guard<std::mutex> submit_lock(submit_mutex_);
    if (running_ || width <= 0 || height <= 0 || fps <= 0 ||
        (width & 1) != 0 || (height & 1) != 0) {
        return false;
    }

    path_ = path;
    width_ = width;
    height_ = height;
    fps_ = fps;
    buffer_ = new EncoderBuffer(width, height);
    buffer_->output.open(path_, std::ios::binary | std::ios::trunc);
    if (!buffer_->output.is_open()) {
        std::cerr << "[内录] 无法创建文件：" << path_ << '\n';
        delete buffer_;
        buffer_ = nullptr;
        return false;
    }
    if (!initializeEncoder()) {
        releaseEncoder();
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_ = false;
        failed_ = false;
        encoded_frames_ = 0;
        dropped_frames_ = 0;
    }
    running_ = true;
    worker_ = std::thread(&VideoRecorder::encodeLoop, this);
    std::cout << "[内录] Nano H.264 硬件编码已启用，文件=" << path_
              << "，分辨率=" << width_ << "x" << height_
              << "，帧率=" << fps_ << " FPS\n";
    return true;
}

bool VideoRecorder::submit(const cv::Mat& annotated_bgr) {
    std::lock_guard<std::mutex> submit_lock(submit_mutex_);
    if (!running_ || annotated_bgr.empty() || annotated_bgr.cols != width_ ||
        annotated_bgr.rows != height_ || annotated_bgr.type() != CV_8UC3) {
        return false;
    }
    std::unique_lock<std::mutex> lock(mutex_);
    if (stopping_ || failed_) return false;
    if (buffer_->queued >= kQueueCapacity) {
        ++dropped_frames_;
        return false;
    }
    // 出队时队首前移且排队数量减少，复制期间队尾位置保持不变。
    const auto next = (buffer_->first + buffer_->queued) % buffer_->images.size();
    lock.unlock();
    annotated_bgr.copyTo(buffer_->images[next]);
    lock.lock();
    if (failed_) {
        ++dropped_frames_;
        return false;
    }
    ++buffer_->queued;
    lock.unlock();
    condition_.notify_one();
    return true;
}

void VideoRecorder::close() {
    std::lock_guard<std::mutex> submit_lock(submit_mutex_);
    if (!running_ && worker_.joinable() == false) return;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_ = true;
    }
    condition_.notify_all();
    if (worker_.joinable()) worker_.join();
    running_ = false;
    if (buffer_ != nullptr && buffer_->output.is_open()) {
        buffer_->output.flush();
        if (!buffer_->output.good()) {
            failed_ = true;
            std::cerr << "[内录] 刷新录像文件失败\n";
        }
    }
    releaseEncoder();
    std::cout << "[内录] 已保存 " << encoded_frames_ << " 帧，队列满丢弃 "
              << dropped_frames_ << " 帧，编码状态=" << (failed_ ? "异常" : "正常")
              << "，文件=" << path_ << '\n';
}

std::uint64_t VideoRecorder::encodedFrames() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return encoded_frames_;
}

std::uint64_t VideoRecorder::droppedFrames() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return dropped_frames_;
}

bool VideoRecorder::initializeEncoder() {
    VENC_CHN_ATTR_S attributes{};
    attributes.stVencAttr.enType = PT_H264;
    attributes.stVencAttr.u32MaxPicWidth = static_cast<CVI_U32>(width_);
    attributes.stVencAttr.u32MaxPicHeight = static_cast<CVI_U32>(height_);
    attributes.stVencAttr.u32BufSize = 1024 * 1024;
    attributes.stVencAttr.bByFrame = CVI_TRUE;
    attributes.stVencAttr.u32PicWidth = static_cast<CVI_U32>(width_);
    attributes.stVencAttr.u32PicHeight = static_cast<CVI_U32>(height_);
    attributes.stVencAttr.bEsBufQueueEn = CVI_TRUE;
    attributes.stVencAttr.bIsoSendFrmEn = CVI_TRUE;
    attributes.stGopAttr.enGopMode = VENC_GOPMODE_NORMALP;
    attributes.stGopAttr.stNormalP.s32IPQpDelta = 2;
    attributes.stRcAttr.enRcMode = VENC_RC_MODE_H264CBR;
    attributes.stRcAttr.stH264Cbr.u32Gop = kGop;
    attributes.stRcAttr.stH264Cbr.u32StatTime = 2;
    attributes.stRcAttr.stH264Cbr.u32SrcFrameRate = static_cast<CVI_U32>(fps_);
    attributes.stRcAttr.stH264Cbr.fr32DstFrameRate = static_cast<CVI_FR32>(fps_);
    attributes.stRcAttr.stH264Cbr.u32BitRate = kBitrateKbps;
    attributes.stRcAttr.stH264Cbr.bVariFpsEn = CVI_FALSE;

    CVI_S32 rc = CVI_VENC_CreateChn(kEncoderChannel, &attributes);
    if (rc != CVI_SUCCESS) {
        std::cerr << "[内录] CVI_VENC_CreateChn 失败：" << rc << '\n';
        return false;
    }
    channel_created_ = true;

    VENC_RECV_PIC_PARAM_S receive{};
    receive.s32RecvPicNum = -1;
    rc = CVI_VENC_StartRecvFrame(kEncoderChannel, &receive);
    if (rc != CVI_SUCCESS) {
        std::cerr << "[内录] CVI_VENC_StartRecvFrame 失败：" << rc << '\n';
        return false;
    }
    encoder_started_ = true;

    VB_CAL_CONFIG_S layout{};
    VENC_GetPicBufferConfig(static_cast<CVI_U32>(width_),
                            static_cast<CVI_U32>(height_), PIXEL_FORMAT_NV21,
                            DATA_BITWIDTH_8, COMPRESS_MODE_NONE, &layout);
    VIDEO_FRAME_S& frame = buffer_->frame.stVFrame;
    frame.enCompressMode = COMPRESS_MODE_NONE;
    frame.enPixelFormat = PIXEL_FORMAT_NV21;
    frame.enVideoFormat = VIDEO_FORMAT_LINEAR;
    frame.enColorGamut = COLOR_GAMUT_BT709;
    frame.u32Width = static_cast<CVI_U32>(width_);
    frame.u32Height = static_cast<CVI_U32>(height_);
    frame.enDynamicRange = DYNAMIC_RANGE_SDR8;
    buffer_->block = CVI_VB_GetBlock(VB_INVALID_POOLID, layout.u32VBSize);
    if (buffer_->block == VB_INVALID_HANDLE) {
        std::cerr << "[内录] 无法从 VB 获取编码输入帧\n";
        return false;
    }
    buffer_->frame.u32PoolId = CVI_VB_Handle2PoolId(buffer_->block);
    frame.u64PhyAddr[0] = CVI_VB_Handle2PhysAddr(buffer_->block);
    frame.u32Stride[0] = layout.u32MainStride;
    frame.u32Length[0] = layout.u32MainYSize;
    frame.pu8VirAddr[0] = static_cast<CVI_U8*>(
        CVI_SYS_MmapCache(frame.u64PhyAddr[0], frame.u32Length[0]));
    if (frame.pu8VirAddr[0] == nullptr) {
        std::cerr << "[内录] 映射编码亮度平面失败\n";
        return false;
    }
    frame.u64PhyAddr[1] = ALIGN(frame.u64PhyAddr[0] + layout.u32MainYSize, layout.u16AddrAlign);
    frame.u32Stride[1] = layout.u32CStride;
    frame.u32Length[1] = layout.u32MainCSize;
    frame.pu8VirAddr[1] = static_cast<CVI_U8*>(
        CVI_SYS_MmapCache(frame.u64PhyAddr[1], frame.u32Length[1]));
    if (frame.pu8VirAddr[1] == nullptr) {
        std::cerr << "[内录] 映射编码色度平面失败\n";
        return false;
    }
    return true;
}

void VideoRecorder::releaseEncoder() {
    if (encoder_started_) {
        const CVI_S32 rc = CVI_VENC_StopRecvFrame(kEncoderChannel);
        if (rc != CVI_SUCCESS) std::cerr << "[内录] 停止编码通道失败：" << rc << '\n';
        encoder_started_ = false;
    }
    if (channel_created_) {
        const CVI_S32 rc = CVI_VENC_DestroyChn(kEncoderChannel);
        if (rc != CVI_SUCCESS) std::cerr << "[内录] 销毁编码通道失败：" << rc << '\n';
        channel_created_ = false;
    }
    if (buffer_ != nullptr) {
        VIDEO_FRAME_S& frame = buffer_->frame.stVFrame;
        for (int plane = 0; plane < 2; ++plane) {
            if (frame.pu8VirAddr[plane] != nullptr) {
                CVI_SYS_Munmap(frame.pu8VirAddr[plane], frame.u32Length[plane]);
                frame.pu8VirAddr[plane] = nullptr;
            }
        }
        if (buffer_->block != VB_INVALID_HANDLE) {
            CVI_VB_ReleaseBlock(buffer_->block);
            buffer_->block = VB_INVALID_HANDLE;
        }
        buffer_->output.close();
        delete buffer_;
        buffer_ = nullptr;
    }
}

bool VideoRecorder::encodeFrame(const cv::Mat& bgr) {
    cv::cvtColor(bgr, buffer_->i420, cv::COLOR_BGR2YUV_I420);
    VIDEO_FRAME_S& frame = buffer_->frame.stVFrame;
    const CVI_U8* source = buffer_->i420.ptr<CVI_U8>();
    for (int row = 0; row < height_; ++row) {
        std::memcpy(frame.pu8VirAddr[0] + static_cast<std::size_t>(row) * frame.u32Stride[0],
                    source + static_cast<std::size_t>(row) * width_, width_);
    }
    const CVI_U8* u_plane = source + static_cast<std::size_t>(width_) * height_;
    const CVI_U8* v_plane = u_plane + static_cast<std::size_t>(width_ / 2) * (height_ / 2);
    for (int row = 0; row < height_ / 2; ++row) {
        CVI_U8* destination = frame.pu8VirAddr[1] +
                              static_cast<std::size_t>(row) * frame.u32Stride[1];
        for (int column = 0; column < width_ / 2; ++column) {
            destination[column * 2] = v_plane[static_cast<std::size_t>(row) * (width_ / 2) + column];
            destination[column * 2 + 1] = u_plane[static_cast<std::size_t>(row) * (width_ / 2) + column];
        }
    }
    const CVI_S32 flush_rc = CVI_SYS_IonFlushCache(frame.u64PhyAddr[0],
                                                   frame.pu8VirAddr[0],
                                                   frame.u32Length[0]);
    if (flush_rc != CVI_SUCCESS) {
        std::cerr << "[内录] 刷新编码帧亮度缓存失败：" << flush_rc << '\n';
        return false;
    }
    const CVI_S32 chroma_flush_rc = CVI_SYS_IonFlushCache(frame.u64PhyAddr[1],
                                                          frame.pu8VirAddr[1],
                                                          frame.u32Length[1]);
    if (chroma_flush_rc != CVI_SUCCESS) {
        std::cerr << "[内录] 刷新编码帧色度缓存失败：" << chroma_flush_rc << '\n';
        return false;
    }
    const auto timestamp = std::chrono::steady_clock::now().time_since_epoch();
    frame.u64PTS = static_cast<CVI_U64>(
        std::chrono::duration_cast<std::chrono::microseconds>(timestamp).count());
    const CVI_S32 send_rc = CVI_VENC_SendFrame(kEncoderChannel, &buffer_->frame, 1000);
    if (send_rc != CVI_SUCCESS) {
        std::cerr << "[内录] 提交编码帧失败：" << send_rc << '\n';
        return false;
    }

    VENC_PACK_S packs[8]{};
    VENC_STREAM_S stream{};
    stream.pstPack = packs;
    const CVI_S32 stream_rc = CVI_VENC_GetStream(kEncoderChannel, &stream, 1000);
    if (stream_rc != CVI_SUCCESS) {
        std::cerr << "[内录] 获取 H.264 码流失败：" << stream_rc << '\n';
        return false;
    }
    bool write_ok = true;
    for (CVI_U32 index = 0; index < stream.u32PackCount; ++index) {
        const VENC_PACK_S& pack = stream.pstPack[index];
        if (pack.u32Offset > pack.u32Len) {
            write_ok = false;
            break;
        }
        const CVI_U32 length = pack.u32Len - pack.u32Offset;
        buffer_->output.write(reinterpret_cast<const char*>(pack.pu8Addr + pack.u32Offset),
                              length);
    }
    if (!write_ok || !buffer_->output.good()) {
        std::cerr << "[内录] 写入 H.264 文件失败\n";
    }
    const CVI_S32 release_rc = CVI_VENC_ReleaseStream(kEncoderChannel, &stream);
    if (release_rc != CVI_SUCCESS) {
        std::cerr << "[内录] 释放编码码流失败：" << release_rc << '\n';
        return false;
    }
    return write_ok && buffer_->output.good();
}

void VideoRecorder::encodeLoop() {
    for (;;) {
        std::unique_lock<std::mutex> lock(mutex_);
        condition_.wait(lock, [this] { return stopping_ || buffer_->queued != 0; });
        if (buffer_->queued == 0) break;
        const cv::Mat& frame = buffer_->images[buffer_->first];
        buffer_->first = (buffer_->first + 1) % buffer_->images.size();
        --buffer_->queued;
        lock.unlock();
        const bool encoded = encodeFrame(frame);
        lock.lock();
        if (!encoded) {
            failed_ = true;
            dropped_frames_ += buffer_->queued;
            buffer_->queued = 0;
            stopping_ = true;
            break;
        }
        ++encoded_frames_;
    }
}
