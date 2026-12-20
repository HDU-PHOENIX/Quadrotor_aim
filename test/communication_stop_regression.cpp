#include "communicate.hpp"

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <fcntl.h>
#include <future>
#include <iostream>
#include <poll.h>
#include <termios.h>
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
    if (::poll(&descriptor, 1, 150) != 0 || !fc.isOpen() || fc.readState().heading_valid)
        return fail("没有遥测时预览应保持串口静默且航向无效");
    keep_running.store(false);
    fc.shutdown();
    if (::poll(&descriptor, 1, 100) < 0 || (descriptor.revents & POLLIN))
        return fail("航向预览退出时不应补发速度指令");
    ::close(master);
    return 0;
}
