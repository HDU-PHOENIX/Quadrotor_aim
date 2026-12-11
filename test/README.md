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
| `armor_aim_regression` | 透视中心与无 PnP 正面区间、真实灯条连续关联、速度制动、短窗口确认和超时 |
| `target_pose_regression` | 提前正面判定、正面证据连续性、真实透视与检测、含响应延迟的穿框后退降落闭环 |
| `motion_sequence_regression` | 面积触发后持续视觉、短时重获及出画交接、计时边界参考、后退与异常保护 |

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

完整任务执行 `TAKEOFF → TRACK/SEARCH → ARMOR_ALIGN → FLY_FORWARD → FLY_BACKWARD → LAND`。提前识别框口时，guide 轴比或可靠灯条的正面评分达到 `0.87` 即可进入中心调整，无需等待 `0.40±0.10` 米；未正面时保持圆周修正，框口高度和 yaw 居中反馈仍参与控制。投影测试覆盖正面、斜视、光轴外目标、短条未知、评分区间跨门槛及缺失证明时不得放行。

中心运动使用最近至多四个连续有效观测的实际时间戳进行最小二乘估计，至少取得三个观测后才判断运动是否满足切换条件。当前中心和 `e + armor_response_seconds * velocity` 预测中心均需进入 `center_tolerance_px`，并要求每个方向在响应时间内的预测移动量不超过半个容差。最近四次确认至少三次通过、最新一次也通过后进入前飞。当前容差为 10 像素，包含 `x=150..170、y=80..100` 的边界。20 Hz 下，从首帧静止居中到最早完成约 `0.20` 秒。观测丢失、过长间隔、时间倒退和中心跳变会重新建立估计和确认历史，重复时间戳不会重复确认。位置进入容差后仍保留速度制动。

`armor_response_seconds` 当前为 `0.20` 秒，控制预测制动及起步加速。`armor_pass_area_ratio=0.18` 为面积门槛，连续面积增长、实际前进与中心确认通过后启动 `advance_duration_seconds`。当前计时 `0.5` 秒，目标速度 `1.0` 米/秒，输出上限 `0.60` 米/秒。计时后框仍可见时继续修正 yaw 和高度；短暂漏检可重获，超出观测有效间隔后永久转导航保持，计时不重置。回归覆盖整个循环中断后的晚观测、计时到期当帧参考更新、后退 `0.40` 米及降落。

穿框闭环回归使用明示的测试框几何、正式检测器、相机标定和 `0.15` 秒速度响应。测试分别验证足够持续时间下通过后退再降落，以及持续时间不足时未通过的情况。测试几何和持续时间属于软件验证场景，飞行配置中的面积门槛和穿越时间由实际场景调节。
