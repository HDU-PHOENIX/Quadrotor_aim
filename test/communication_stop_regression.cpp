#include "communicate.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fcntl.h>
#include <future>
#include <iostream>
#include <poll.h>
#include <termios.h>
#include <thread>
#include <unistd.h>

namespace {
int fail(const char* message) {
    std::cerr << message << '\n';
    return 1;
}

bool receiveOutput(int master) {
    pollfd descriptor{master, POLLIN, 0};
    if (::poll(&descriptor, 1, 1000) <= 0 || !(descriptor.revents & POLLIN)) return false;
    unsigned char bytes[256];
    return ::read(master, bytes, sizeof(bytes)) > 0;
}

template <size_t N>
bool receiveAttitude(int master, const Communicate& fc, const uint8_t (&packet)[N], FcState& state) {
    using namespace std::chrono_literals;
    const auto previous = fc.readState().heading_received_at;
    if (::write(master, packet, N) != static_cast<ssize_t>(N)) return false;
    const auto deadline = std::chrono::steady_clock::now() + 1s;
    do {
        state = fc.readState();
        if (state.heading_received_at > previous) return state.heading_valid;
        std::this_thread::sleep_for(1ms);
    } while (std::chrono::steady_clock::now() < deadline);
    return false;
}
}  // namespace

int main() {
    using namespace std::chrono_literals;
    const int master = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (master < 0 || ::grantpt(master) != 0 || ::unlockpt(master) != 0)
        return fail("无法打开 Linux 伪终端");
    const char* device = ::ptsname(master);
    if (!device) return fail("无法读取伪终端设备名称");

    CommunicateConfig config;
    config.device = device;
    config.send_rate_hz = 200;
    config.command_timeout_ms = 6000;
    std::atomic<bool> keep_running{false};
    Communicate fc;
    if (fc.init(config, &keep_running) || fc.isOpen())
        return fail("收到退出请求后仍打开了通信设备");
    keep_running.store(true);
    if (!fc.init(config, &keep_running) || !receiveOutput(master))
        return fail("通信启动后未收到串口输出");

    // 只读取生产通信线程写出的数据，伪终端对端不发送心跳。
    auto heartbeat = std::async(std::launch::async, [&fc] { return fc.waitForHeartbeat(5000); });
    if (heartbeat.wait_for(100ms) != std::future_status::timeout)
        return fail("未收到心跳时等待提前结束");
    keep_running.store(false);
    if (heartbeat.wait_for(1s) != std::future_status::ready || heartbeat.get())
        return fail("退出请求未能取消心跳等待");
    if (fc.isOpen()) return fail("心跳等待取消后通信仍在运行");
    fc.shutdown();

    // 丢弃上次关闭设备时写入的零速度指令，重新检查周期输出。
    if (::tcflush(master, TCIFLUSH) != 0) return fail("清除伪终端残留数据失败");
    config.send_rate_hz = 1;
    config.command_timeout_ms = 1;
    if (!fc.init(config) || !receiveOutput(master)) return fail("通信重新启动后未收到串口输出");
    fc.shutdown();

    // 在没有飞控心跳的串口上，航向预览从启动到退出都不应写出数据。
    if (::tcflush(master, TCIFLUSH) != 0) return fail("清除伪终端残留数据失败");
    config.heading_preview_only = true;
    config.send_rate_hz = 20;
    keep_running.store(true);
    if (!fc.init(config, &keep_running)) return fail("航向预览启动失败");
    pollfd descriptor{master, POLLIN, 0};
    if (::poll(&descriptor, 1, 150) != 0 || !fc.isOpen() ||
        fc.readState().heading_valid || fc.readState().attitude_valid)
        return fail("没有遥测时预览应保持串口静默且航向无效");

    // 使用 MAVLink C 库的 mavlink_msg_attitude_pack 生成的协议向量，经过生产串口线程解码。
    constexpr uint8_t tilted[] = {
        0xfd, 0x10, 0, 0, 0, 1, 1, 0x1e, 0, 0, 0x64, 0, 0, 0,
        0, 0, 0x80, 0x3e, 0, 0, 0, 0xbe, 0, 0, 0, 0xbf, 0xfa, 0xd5};
    constexpr uint8_t invalid_roll[] = {
        0xfd, 0x10, 0, 0, 1, 1, 1, 0x1e, 0, 0, 0x65, 0, 0, 0,
        0, 0, 0x80, 0x40, 0, 0, 0, 0, 0, 0, 0x80, 0x3e, 0x73, 0x80};
    constexpr uint8_t invalid_pitch[] = {
        0xfd, 0x10, 0, 0, 2, 1, 1, 0x1e, 0, 0, 0x66, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0xc0, 0x7f, 0, 0, 0, 0x3f, 0xef, 0x4d};
    constexpr uint8_t level[] = {0xfd, 1, 0, 0, 3, 1, 1, 0x1e, 0, 0, 0x67, 0x8c, 0x1c};
    FcState state;
    if (!receiveAttitude(master, fc, tilted, state) || !state.attitude_valid ||
        state.roll_rad != 0.25f || state.pitch_rad != -0.125f ||
        std::abs(state.heading_rad - (2.0 * std::acos(-1.0) - 0.5)) > 1e-6)
        return fail("串口接收的横滚、俯仰和航向与 ATTITUDE 不符");
    if (!receiveAttitude(master, fc, invalid_roll, state) || state.attitude_valid || state.heading_rad != 0.25f ||
        !receiveAttitude(master, fc, invalid_pitch, state) || state.attitude_valid || state.heading_rad != 0.5f)
        return fail("横滚超出范围或俯仰为 NaN 时应保留当前航向并禁用姿态补偿");
    if (!receiveAttitude(master, fc, level, state) || !state.attitude_valid ||
        state.roll_rad != 0.0f || state.pitch_rad != 0.0f || state.heading_rad != 0.0f)
        return fail("MAVLink 2 省略尾部零字节后仍应恢复水平姿态");
    std::this_thread::sleep_until(state.heading_received_at + 1010ms);
    const auto expired = fc.readState();
    if (expired.attitude_valid || expired.heading_valid || expired.heading_received_at != state.heading_received_at)
        return fail("同一条 ATTITUDE 的姿态和航向应同时过期");
    keep_running.store(false);
    fc.shutdown();
    if (::poll(&descriptor, 1, 100) < 0 || (descriptor.revents & POLLIN))
        return fail("航向预览退出时不应补发速度指令");
    ::close(master);
    return 0;
}
