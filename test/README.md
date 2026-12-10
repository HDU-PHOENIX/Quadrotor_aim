# 测试程序

## 开发机回归验证

需要系统 OpenCV 的 core、imgproc、calib3d 和 videoio 模块。在项目根目录执行：

```bash
cmake -S . -B build-nano/host-tests -DBUILD_HOST_TESTS=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build-nano/host-tests --parallel 4
ctest --test-dir build-nano/host-tests --output-on-failure
```

| 程序 | 验证内容 |
| --- | --- |
| `flight_regression` | 起飞高度、搜索、视觉切换、遥测失效与相机内参 |
| `communication_stop_regression` | 使用 Linux 伪终端验证串口输出、退出请求中断心跳等待，以及关闭后重新打开通信设备 |
| `track_control_regression` | 接近制动、轴比反向、不同距离及限幅下的圆周速度对应关系 |
| `armor_aim_regression` | 二维中心输入校验、yaw 与升降修正、原始中心单帧到位、边界容差与丢失保护 |
| `target_pose_regression` | 引导灯圆周闭环、像素射线换算、二维 Armor 中心与控制运动学 |
| `motion_sequence_regression` | 前飞计时、后退位移投影、接近减速、航向与路径保持、位置突变和降落衔接 |

几何与控制运动学测试使用实际项目配置和相机标定，加入透视投影及速度响应延迟。测试范围限于软件与所列运动学关系。

## 已有录像回放

```bash
build-nano/host-tests/vision_replay video/armor_flight{5,6,7,8}.mp4
```

程序使用当前项目配置，对每一帧分别运行引导灯和 Armor 检测。每段录像开始时重置引导灯跟踪历史。输出包含两类检测各自的有效帧数、连续检出段数和最长连续帧数。某一帧没有检出时，对应的连续段结束。视频接口提供总帧数时，程序核对实读数量，发现差异就报告文件名和两项计数。

统计采用全部录像帧作为分母，其中包含目标尚未出现的画面。内录画面还包含录制时绘制的检测框和中心标记。判定识别准确率需要独立的逐帧标注。

## Nano 独立程序

在项目根目录运行 `./build_nano.sh`，生成 Nano 主程序、测试程序及配套 `build-nano/lib/`。根目录 `CMakeLists.txt` 统一管理 Nano 构建与开发机测试，共用实现通过静态库复用。

`aim_light_test` 提供视觉 MJPEG 预览，TCP 端口 5000；`camera_compressed_stream_test` 提供灰度相机采集传输，端口 5001；`camera_calibration_stream` 提供原始标定画面，端口 5002。这些程序均独占相机。

`main_test` 与正式程序共用配置读取、检测器及状态机，默认使用 `--test`，发送速度设定值。`--normal` 切换 Offboard 并解锁。预检要求心跳、光流测距、本地位置和航向连续有效，时间由 `preflight_stable_seconds` 指定。预检总等待上限为 `preflight_stable_seconds + message_timeout_ms / 1000` 秒，当前为 6 秒；超时或串口通信停止时结束启动。诊断包含引导灯距离和轴比、Armor 二维中心、水平与垂直角误差、当前中心到位标记、前飞计时、后退进度及速度指令。

串口与飞控配置保持一致，当前为 `/dev/ttyS1`、230400 baud。程序按 `send_rate_hz` 请求 `OPTICAL_FLOW_RAD`（106）、`LOCAL_POSITION_NED`（32）和 `ATTITUDE`（30）并等待确认，航向使用 `ATTITUDE.yaw`。本地位置有效期为 500 毫秒，航向有效期为 1 秒。`GLOBAL_POSITION_INT` 的相对高度为可选观测，缺少该数据时起飞和搜索使用光流测距高度。心跳和光流失效时停止运动；前飞与后退期间，本地位置或航向无效、时间倒退或位置突变会进入 `FAILSAFE`。

完整任务执行 `TAKEOFF → TRACK/SEARCH → ARMOR_ALIGN → FLY_FORWARD → FLY_BACKWARD → LAND`。`TRACK` 每帧同时检测引导灯与 Armor，高度优先将有效气球灯条中心调整到画面垂直中央，未检测到时使用引导灯下移目标控制高度。引导灯距离处于 `0.40±0.10` 米、当前及平均轴比达到 `0.87`、形状稳定达到 `0.15` 秒要求且当前 Armor 可见时进入 `ARMOR_ALIGN`。该状态在气球有效时通过 yaw 和升降修正中心，气球丢失时使用当前有效引导灯修正位置、距离、朝向和高度，重新识别气球的当帧恢复中心控制。两种视觉参考同时丢失时输出零速度，连续丢失或整个调整超时后进入降落。

当前有效二维 Armor 观测的原始水平、垂直中心误差均不超过 `center_tolerance_px` 时，当帧进入前飞；5 像素容差包含 `x=155..165、y=85..95` 的边界。`advance_speed_mps` 和 `advance_duration_seconds` 控制前飞，`retreat_distance_m` 控制后退距离。后退使用飞控本地位置沿固定航向的位移投影，接近目标时减速；实际定位精度和飞行响应需要通过硬件验证。开发机运动学及交叉编译验证范围限于软件和构建结果。
