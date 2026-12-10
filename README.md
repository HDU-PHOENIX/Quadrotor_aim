# 无人机引导灯接近、Armor 调整与往返飞行

## 1. 项目目标

本项目使用 LicheeRV Nano（SG2002）、GC4653 前视相机和 PX4 飞控。无人机完成起飞后，通过绿色引导灯接近目标并修正观察角度，将引导灯保持在画面下方。引导灯距离和轴比满足要求、当前 Armor 可见时，切换到 Armor 二维中心控制，通过偏航和升降使中心进入画面中央区域，当帧开始前飞，再根据飞控本地位置后退指定距离，最后降落。

当前功能范围：

1. 从相机图像中检测绿色圆形引导灯，计算目标中心、椭圆轴比和基于成像尺寸的距离估计。
2. 跟踪阶段同时控制前后、左右、垂直速度和偏航角速度；根据距离逐步提高正面观察所需的椭圆轴比，并通过圆弧横移与偏航修正观察方向。
3. `TRACK` 每帧同时检测引导灯和 Armor。引导灯达到配置距离、正面观察通过轴比判定且当前 Armor 可见时，进入 Armor 调整阶段；使用二维中心的水平角误差控制偏航，垂直角误差控制升降。
4. 当前有效 Armor 的原始水平、垂直中心误差均不超过 `center_tolerance_px` 时，当帧进入 `FLY_FORWARD`，按配置速度和时间前飞，再进入 `FLY_BACKWARD`，按本地 NED 位置反馈控制后退距离，完成后进入 `LAND`。往返期间保持进入前飞时的航向、高度和直线路径。

`target_distance_m` 表示无人机与引导灯之间的前向距离目标。Armor 图像中心取两根灯条中心的中点，等价于四个端点的均值。二维检测阈值配置在 `config/armor_config.yaml`，中心调整参数配置在 `config/fly_config.yaml`。

`advance_speed_mps`、`advance_duration_seconds` 和 `retreat_distance_m` 分别设置前飞速度、前飞时间与后退距离。后退以同一速度作为上限，接近目标时按剩余距离减速。后退完成判定使用飞控位置沿固定航向的位移投影。

## 2. 硬件与软件基线

当前构建和主程序使用以下平台配置：

- 板卡：LicheeRV Nano（SG2002，RISC-V 64 位，Linux/musl）。
- 图像传感器：GC4653 MIPI，记录配置为 1280×720 @ 60 FPS。
- 图像链路：VI/ISP → VPSS 硬件缩放 → 320×180 → OpenCV。
- 飞控串口：板端 `/dev/ttyS1`，MAVLink 2，记录波特率 230400。
- 速度设定值：使用 `SET_POSITION_TARGET_LOCAL_NED`，默认发送频率 20 Hz。

传感器模式、相机标定、波特率、串口映射和目标架构运行库都可能随镜像、SDK 或板端配置变化。以源码、当前板端配置和实测结果为准，不要仅凭此处记录直接飞行。

## 3. 状态流程与控制实现

### 3.1 相机采集

主程序复用 Nano 原生 VI/ISP 与 VPSS 数据通路，使用 `config/camera_config.yaml` 设置处理分辨率和引导灯识别参数。当前主程序要求 VPSS 输出 320×180 图像；相机内参按处理图像尺寸缩放后用于目标位置换算。相机通常只能由一个进程占用。

### 3.2 引导灯检测

`src/light_detector.cpp` 输出目标有效状态、相机平面内的位置、估计距离、椭圆轴比及成像特征。椭圆轴比用于评估引导灯平面相对相机的观察角度；距离估计主要依赖成像尺寸，会受灯体光晕、曝光、阈值和视角影响。

### 3.3 相对位置估计

当前距离估计由识别到的灯体成像尺寸及相机内参换算，主程序再乘以椭圆轴比的平方根，补偿斜视时投影面积缩小带来的估距偏差。椭圆轴比同时参与正面观察质量判定和圆弧修正。曝光、识别边界和斜视会影响成像尺寸，因此需通过已知距离和不同观察角度标定误差。

### 3.4 状态逻辑

`src/state_machine.cpp` 使用以下状态：

- `TAKEOFF`：按设定速度上升至搜索高度；
- `SEARCH`：旋转搜索引导灯，并按高度误差控制垂直速度；
- `TRACK`：同时检测引导灯和 Armor，通过引导灯接近目标并修正观察角度；
- `ARMOR_ALIGN`：气球有效时使用其二维中心控制偏航和升降，气球丢失时用当前引导灯修正位置和高度；
- `FLY_FORWARD`：保持航向、高度和直线路径，前飞至配置时间；
- `FLY_BACKWARD`：使用本地位置测量后退距离，接近目标时减速；
- `LAND`：按现有降落流程下降；异常状态会进入 `FAILSAFE`。

`TRACK` 使用引导灯轴比判断正面观察质量。当前轴比或窗口平均轴比低于要求时，立即进行圆周修正，平移与偏航共同保持机头朝向引导灯。`shape_probe_angular_speed_radps` 设置圆周角速度，切向速度为当前水平距离乘以有效角速度，前后、横向切向分量和 yaw 前馈共同计算与限幅。程序按 `shape_probe_interval_seconds` 统计当前圆周方向的轴比窗口均值；相对该方向的最佳窗口均值下降超过 `shape_probe_min_improvement` 时，在当前窗口结束时反转方向。轴比改善或保持时继续当前方向，暂停修正或观测中断后重新建立比较基准。

### 3.5 飞控通信

飞控消息由现有 `Communicate` 层处理，主程序通过 `FcState` 获取遥测并以 `FcCommand` 发送速度设定值。应用层速度方向、MAVLink 坐标转换、发送周期和故障处理以当前 `src/communicate.cpp` 实现为准；飞行前应逐轴确认方向，并验证 PX4 的 Offboard 失联保护和人工接管流程。

## 4. 验证路线

1. **工程与配置核对**：盘点从上一项目复制来的文件和依赖；核对当前相机、SDK、构建入口、配置默认值。先确保运动输出关闭。
2. **相机独立验证**：确认传感器初始化、VI→VPSS 输出分辨率、稳定帧率、超时和资源释放。
3. **离线识别验证**：使用保存图像/视频覆盖不同距离、背景、曝光和遮挡情况，统计误检、漏检、中心误差和处理耗时；先只显示/记录结果。
4. **距离标定**：用实测距离数据验证 `target_distance_m` 设定位置的估距误差及重复性；检查相机内参是否与处理分辨率匹配。
5. **拆桨台架验证**：确认 MAVLink 心跳、遥测新鲜度、零指令、命令超时、状态切换和人工停止路径；不以“收到设定值”代替飞控行为验证。
6. **受控飞行评估**：只有前述环节通过、飞控 failsafe 与遥控接管已验证后，才由有经验的操作者在空旷安全场地逐步评估。先低速、短时、可随时接管；每次只改变一个因素。

## 5. 验收指标（测试前填写）

- 引导灯实际特征尺寸及安装位置：待实测记录。
- 识别距离范围、误检/漏检率、目标丢失恢复时间：待测试定义。
- 目标中心误差及处理时延：待测试定义。
- `target_distance_m` 位置的测距误差、重复性与允许范围：待标定定义。
- Armor 完成条件：当前有效二维观测的原始水平、垂直中心偏差均不超过 5 像素，当帧进入前飞；实际识别精度及飞行响应待实测。
- 相机/飞控通信故障时的预期行为、人工接管方式及 PX4 failsafe：须在测试前验证。

默认 `--test` 仍会发送状态机速度设定值；正常模式会进一步执行 Offboard 切换、解锁及降落后的解除武装。开发机回归、板端通信与真实飞行分别验证各自范围。

## 6. 引导灯识别实现

主程序 `main` 通过共用的 `vision_control` 静态库调用 `src/light_detector.cpp`，获取绿色圆形引导灯的检测结果。识别阈值及相机参数读取 `config/camera_config.yaml`，飞行参数读取 `config/fly_config.yaml`。主程序要求 VPSS 成功输出 320×180 图像；若 VPSS 初始化失败会打印错误并退出。退出时会分步禁用 VPSS 通道、停止并销毁 group，再释放 VB pool。

## 7. 引导灯识别实时预览测试

`aim_light_test` 是独立视觉测试程序，不连接飞控、不发送飞行指令。程序读取 `config/camera_config.yaml` 中的处理分辨率和绿色引导灯识别阈值，直接调用与主程序相同的 `src/light_detector.cpp`，在图像上叠加检测框、中心点、置信度和帧率，再以 MJPEG over TCP 传输。程序要求 VPSS 成功提供配置分辨率，VPSS 不可用时会退出，避免静默使用高负载 CPU 回退路径。

在项目目录交叉编译后，将 `build-nano/aim_light_test`、`build-nano/lib/` 和 `config/camera_config.yaml` 部署到小电脑同一项目目录。小电脑上运行：

```bash
LD_LIBRARY_PATH="$PWD/lib:$LD_LIBRARY_PATH" ./aim_light_test
```

程序默认监听 TCP 5000 端口。在笔记本电脑上运行以下命令查看（替换为小电脑 IP）：

```bash
ffplay -fflags nobuffer -flags low_delay -framedrop \
  -f mjpeg tcp://小电脑IP:5000
```

该预览使用有损 JPEG；画面帧率受 VPSS、检测、JPEG 编码和网络共同影响。退出时按 `Ctrl-C`，程序会关闭连接并释放相机与 VPSS 资源。请勿与主程序或其他相机测试程序同时运行。

### 相机曝光调整

`main` 和 `aim_light_test` 在相机 ISP 初始化、预热完成后，统一调用相机节点读取
`config/camera_config.yaml` 中的 `exposure_time_us`：

- `0`：自动曝光（默认值；旧配置缺少此项时也使用自动曝光）。
- 正整数：手动曝光时间，单位为微秒。例如 `2000` 表示 2 毫秒。
  手动模式固定模拟增益、数字增益和 ISP 数字增益为 1 倍，避免自动增益重新提亮灯芯。
- 参数不是整数、为负数、超过 ISP 传感器单帧时间，或 ISP 接口调用失败时，
  程序会报错、释放相机资源并退出；主程序不会继续连接飞控执行任务。

灯芯过曝时，先只运行 `aim_light_test`，可从 `2000` 微秒开始，逐步试 `1000`、`500`；
若画面过暗或绿色外圈消失则增大。数值是调试起点，并非当前灯具的标定结果。
GC4653 的 60 帧/秒模式下上限为 16666 微秒，即使 VPSS 输出帧率较低也不能据此放宽；
传感器可能按曝光行数对请求值取整。修改板端配置后重启程序即可，不需重新编译。

曝光设置不会修改白平衡或绿色识别算法。其它独立采集/标定及 ArUco 测试程序维持原行为，
未接入此配置。曝光调整也可能改变光晕和检测直径，正式使用前应在已知距离重新核验识别和估距结果。

### 相机节点的资源生命周期与已知问题

相机实现集中在 `src/camera.hpp` 和 `src/camera.cpp`。VI/VPSS 返回的帧必须在本次读取中释放，物理内存映射必须在转换结束时解除映射；当前代码使用作用域资源管理，读取超时、格式校验失败或 OpenCV 转换异常时也会释放帧和映射。关闭顺序为：解除 VI→VPSS 绑定、禁用 VPSS 通道、停止 VPSS group、分离并销毁 VPSS 专属 VB pool、销毁 group，最后释放 VI/ISP 和系统资源。

已知问题及排查方式：

- 相机/VI/VPSS 是板端全局资源，同一时刻只能由一个程序占用；请勿同时启动 `main`、`aim_light_test`、相机采集/标定程序。
- 过去在 VPSS 初始化部分失败或停止通道失败后，SDK 示例封装可能提前返回，未销毁 group；再次启动会出现 VPSS group 创建失败，或退回 VI 原始帧后帧率明显下降。现在初始化和停止改为逐步调用并跟踪资源状态；若 SDK 资源释放接口本身报错，程序会保留未释放状态并拒绝同一对象再次打开，而不是假报成功。查看 `[camera]` 日志中的首个失败 API。
- VPSS 因固件、分辨率或内存池设置不可用时，`Camera` 仍可回退到 VI 原始分辨率。调用方必须检查 `usesHardwareScaledOutput()` 并核对实际图像尺寸；主飞行程序和引导灯预览会拒绝此回退，以免 CPU 缩放造成低帧率或尺度不匹配。
- 即使程序发出关闭请求，如果驱动/SDK 的 `UnBind`、`StopGrp`、`DestroyGrp` 或 VB pool 释放失败，软件无法强制清除内核中的占用。此时不要立即重复启动；先保存完整日志，确认进程已退出，必要时按板端维护流程重启设备。相机正常关闭后再次启动应能重新创建 VPSS group。
- `main` 和 `main_test` 在相机 SDK 初始化完成后注册 SIGINT 和 SIGTERM 处理函数。收到退出请求时，通信线程停止发起运动和解锁指令，尝试发送零速度，并唤醒正在等待遥测或应答的调用。主程序关闭飞控通信后才等待录像写入。任务完成返回状态码 0，任务中断、飞控保护退出或正常模式下停桨未获确认均返回非零状态码。

相机关闭后若日志出现资源释放失败，不能仅凭进程退出认定硬件资源已释放。应确认日志无 `cleanup`/`失败` 信息，并在安全条件下重新运行相机测试验证二次启动。

## 8. 原始采集与软件 MJPEG 传输测试

`camera_compressed_stream_test` 是独立的相机传输测试程序：它不读取
`config/camera_config.yaml`，也不执行绿色识别、画框、滤波或飞控控制。当前测试程序直接读取相机
Y 平面并传输灰度图，不做 BGR 转换，以减少 CPU 负担。测试专用参数直接写在
`test/camera_compressed_stream.cpp` 的常量中；修改参数后必须重新交叉编译。当前默认值为：

```cpp
kOutputWidth  = 360;
kOutputHeight = 180;
kStreamPort   = 5001;
kStreamFps    = 30;
kJpegQuality  = 80;
```

`config/camera_config.yaml` 中的 `input_width` / `input_height` 仍属于主识别程序的处理分辨率，
测试程序会忽略它们。这样修改测试输出尺寸、端口、帧率或 JPEG 质量时，不会污染识别程序的配置。

当前测试路径不再依赖 Nano 的 VENC 硬件编码器，而是：

```text
VI/ISP → VPSS（可用时硬件缩放）→ Y 平面灰度图 → SDK 内置 stb 灰度 JPEG → TCP MJPEG
```

这样可以绕开板端 VENC 没有输出 JPEG 的问题，先验证“相机采集—灰度软件编码—网络—笔记本
ffplay”链路和实际发送帧率。灰度 JPEG 比彩色 JPEG 少一次 YUV→BGR 转换，通常能降低 CPU 占用和网络带宽；软件 JPEG 仍会占用 CPU；后续如果需要降低 CPU 占用，再单独恢复
硬件 VENC 测试，不让它阻塞当前功能验证。

重新构建后，部署以下内容：

- `build-nano/camera_compressed_stream_test`
- `build-nano/lib/`

测试程序不需要部署 `config/camera_config.yaml`；运行主程序 `main` 时需部署 `config/camera_config.yaml`。

小电脑上运行：

```bash
cd /root/aim_light
LD_LIBRARY_PATH="$PWD/lib:$LD_LIBRARY_PATH" \
  ./camera_compressed_stream_test
```

默认监听 TCP `5001` 端口。笔记本电脑上使用 `ffplay` 观看：

```bash
ffplay -fflags nobuffer -flags low_delay -framedrop \
  -f mjpeg -framerate 30 \
  tcp://小电脑IP:5001
```

注意：这个端口发送的是连续 JPEG 帧，必须使用 `-f mjpeg`，不能使用
`-f rawvideo -pixel_format bgr24`。`rawvideo` 会把 JPEG 压缩字节误当成 BGR 像素，因此画面会花屏。

`kOutputWidth` / `kOutputHeight` 使用 `360×180` 等偶数尺寸时会先尝试由 VPSS 硬件缩放；若日志出现
`VPSS output ... unavailable`，表示 VPSS 的缩放通道没有成功建立；相机采集测试程序仍会从 VI
读取 `1280×720`，再在 CPU 中缩放到代码中指定的输出尺寸，继续软件 JPEG 和 TCP 测试。随后日志会给出
`VPSS init request`、VB pool、`SAMPLE_COMM_VPSS_Start` 和 VI-to-VPSS bind 的具体返回结果，便于定位
板端的 VPSS 失败阶段。

`kStreamFps` 控制编码和发送节拍，`kJpegQuality` 控制软件 JPEG 质量。程序每 5 秒打印：采集帧率、
编码帧率、完整发送帧率、平均 JPEG 大小以及读取/编码/发送失败次数；其中 `sent` 才是已经完整写入
TCP 的帧率，更适合和笔记本端的显示效果对照。修改上述常量后，在开发机重新运行 `./build_nano.sh`
并重新部署测试程序即可。

客户端断开后，程序会释放连接并等待下一次连接；收到 `Ctrl-C` 后会停止 TCP、停止 VPSS、释放 VPSS
输出池、关闭 VI/ISP 和系统资源。测试程序不能与主程序 `main` 同时运行，因为两者都会占用 GC4653 相机。

如果笔记本仍然没有画面，先确认小电脑日志中出现 `[stream] laptop connected`，并确认笔记本可以访问
小电脑的 `5001` 端口。若 `encoded` 大于 0 但 `sent` 为 0，重点检查网络或客户端；若 `read_failures`
持续增加，重点检查相机占用、传感器配置和 VI/VPSS 初始化。

### 与飞控通信的注意事项

- 程序默认使用 `/dev/ttyS1`、230400 baud、8N1；板端必须确认 UART 设备、波特率、A28/A29 交叉接线和共地与飞控配置一致。一个串口只能由一个进程独占，先停止 `landing`、心跳监听器等占用同一 UART 的程序。
- 收到 PX4 心跳后，程序通过该 UART 发送 `MAV_CMD_SET_MESSAGE_INTERVAL`（command 511），按 `send_rate_hz` 请求 `OPTICAL_FLOW_RAD`（106）、`LOCAL_POSITION_NED`（32）和 `ATTITUDE`（30），每项请求均等待 `COMMAND_ACK`。当前频率为 20 Hz。
- 程序每次启动都会请求这些消息。请求被拒绝或超时时结束启动。`OPTICAL_FLOW_RAD.distance` 提供离地测距，`LOCAL_POSITION_NED` 提供本地位置和速度，`ATTITUDE.yaw` 提供本地 NED 航向；飞控需要提供有效的本地定位估计。`GLOBAL_POSITION_INT` 的相对高度可选，收到时用于起飞和搜索高度控制，该数据不可用时使用光流测距高度。
- **降落解除武装注意：** 正常飞行模式到达配置的 `landing_stop_height_m` 时，程序会发送 `MAV_CMD_COMPONENT_ARM_DISARM`，其中 `param1=0` 表示解除武装，`param2=21196` 是 PX4 的强制解除武装标记。该指令会绕过部分解除武装检查，可能在仍有离地高度时立即停止电机并导致坠落。阈值必须依据实测光流离地距离设置；先拆桨验证命令链路，再由遥控器接管人员在空旷场地、极低高度测试。测试模式不会发送解除武装命令。
- 进入动作前要求心跳、光流测距、本地位置和航向连续有效，持续时间由 `preflight_stable_seconds` 指定。预检总等待上限为 `preflight_stable_seconds + message_timeout_ms / 1000` 秒，当前为 6 秒；超时或串口通信停止时结束启动。本地位置有效期为 500 毫秒，航向有效期为 1 秒。移动期间本地位置或航向无效会进入 `FAILSAFE` 并发送零速度；心跳、光流以及正常模式下的 Offboard 和解锁状态也持续接受检查。
- 可在 NSH 通过 `listener trajectory_setpoint 5` 核对垂直速度和 yaw 速度设定。MAVLink `SET_POSITION_TARGET_LOCAL_NED` 的 `yaw_rate` 单位为 rad/s；程序命令行则用度/秒。

### 引导灯飞行主程序

飞行主程序源文件为 `src/main.cpp`，构建产物为 `build-nano/main`。默认从 `config/` 目录读取
`fly_config.yaml`、`camera_config.yaml` 和 `armor_config.yaml`。可使用 `--config-dir` 指定同时包含这三个文件的配置目录；
旧参数 `--config` 仍可单独指定飞行配置文件。运行前需部署 `main`、完整的 `lib/` 和三个配置文件，
并确保当前没有其他程序占用相机或 UART。例如：

```bash
./main --test --config-dir /mnt/data/Quadrotor_aim/config
./main --normal --config-dir /mnt/data/Quadrotor_aim/config
```

`fly_config.yaml` 中的 `record_video` 控制飞行内录，`0` 表示关闭，`1` 表示启用。启用后，程序使用 LicheeRV Nano 的 `CVI_VENC` H.264 硬件编码器保存目标检测框与目标像素标记。`record_overlay` 控制状态、引导灯距离、Armor 中心偏差、高度及速度指令的文字显示，默认关闭。编码分辨率为 320×180，帧率与控制循环及通信共用 `send_rate_hz`，当前为 20 FPS。输出文件为程序当前目录下的 `armor_flight.h264`；启动编码器失败时停止飞行任务启动。编码由独立线程执行，队列达到上限时丢弃新帧，并在退出日志中报告数量。正常退出或收到终止信号后，等待编码队列写完并释放 VENC 与 VB 资源。

飞行结束后，将 `armor_flight.h264` 从小电脑复制到电脑。可用 VLC 直接打开 H.264 裸码流；也可使用 FFmpeg 按配置帧率封装成 MP4，便于逐帧查看：

```bash
ffmpeg -framerate 20 -i armor_flight.h264 -c:v copy armor_flight.mp4
```

视频没有音频轨道。H.264 裸码流不包含可靠的墙上时钟信息，播放器按 20 FPS 显示；若运行期间发生编码队列丢帧，视频时长会短于实际飞行时间。

起飞和搜索阶段优先使用飞控相对高度，该数据无效时使用有效光流距离。跟踪阶段同时控制前后、左右、垂直与偏航速度。引导灯目标像素由 `light_target_y_offset_ratio` 指定，当前为 `0.40`，对应画面中心向下偏移 72 像素，即 `(160,162)`；允许配置范围为 `0.00..0.40`。检测器通过轮廓二阶矩估计椭圆轴比，用于正面观察质量判定。短暂丢失期间的位置保持时间由 `target_loss_hold_seconds` 控制，超时后返回搜索。

跟踪位置增益与阻尼固定在程序中，位置容差通过共用的 `center_tolerance_px`、当前深度及焦距计算。椭圆轴比要求从 `front_observe_far_ellipse_ratio` 随距离提高到 `track_min_ellipse_ratio`；观察期间前后速度受 `front_observe_forward_speed_mps` 限制。圆周设定角速度使用 `shape_probe_angular_speed_radps`，当前为 `0.50` 弧度/秒。根据当前水平距离计算切向速度，平移和圆周 yaw 使用共同限幅后的角速度；遥测输出有效角速度、切向速度及 yaw 前馈。详细公式及趋势判定见 [飞行控制说明](control.md)。

默认 `--test` 模式只发送速度设定值，不切换 Offboard、不解锁，也不发送停桨命令；只有明确使用
`--normal` 才执行切换 Offboard、解锁，并在光流高度达到 `landing_stop_height_m` 时发送强制解除武装命令。建议先用测试模式核对识别方向与设定值，正常模式必须由具备遥控器接管能力的人员在空旷场地测试。

起飞和搜索共同使用 `flight_height_m` 与 `height_tolerance_m`。起飞发送 `-takeoff_speed_mps`，达到高度后再进入引导灯跟踪或搜索。搜索高度处于容差内时发送零垂直速度，低于目标范围时上升，高于目标范围时下降，速度使用 `vertical_speed_mps`。`TRACK` 当前帧有有效气球灯条观测时，优先根据其垂直中心偏差修正高度，进入画面中央的像素容差后停止升降。当前帧没有有效观测时，使用引导灯下移目标的垂直误差和接近补偿控制高度。

注意：强制解除武装会绕过飞控部分检查，阈值过高可能造成空中停桨和坠落。必须根据实测离地距离校准 `landing_stop_height_m`，先拆桨验证通信，再在极低高度受控测试。测试模式不会执行停桨。搜索超时后状态机按既有逻辑转入降落；若任务场景不允许盲目降落，应先调整状态机策略。

### Armor 中心调整

`TRACK` 每帧检测引导灯和 Armor。切换条件为：当前引导灯有效，距离处于 `target_distance_m ± distance_tolerance_m`，正面观察已满足 `front_stable_seconds`，当前及平均轴比达到 `track_min_ellipse_ratio`，并且当前 Armor 二维观测有效。当前距离要求为 `0.40±0.10` 米，轴比下限为 `0.87`，正面观察时间为 `0.15` 秒。引导灯像素位置由跟踪反馈持续调整，切换判定使用距离、轴比、正面观察状态和当前 Armor 可见性。

Armor 图像中心取两根灯条中心的中点，等价于四个端点的均值，目标像素为 `(160,90)`。检测中心与目标中心分别通过相机模型去畸变并换算为射线，再计算水平和垂直角误差。`ARMOR_ALIGN` 在气球有效时使用水平角误差控制 yaw、垂直角误差控制升降，此时 `vx` 和 `vy` 为零。中心尚未到位时，使用滤波后的观测计算修正速度，完成判定使用当前原始中心像素误差。

配置中的主要参数为：

- `center_tolerance_px`：Armor 原始中心的水平、垂直到位容差，当前为 `5.0` 像素。
- `target_distance_m`、`distance_tolerance_m`：引导灯接近的距离目标及容差，当前为 `0.40`、`0.10` 米。
- `armor_center_filter_seconds`：Armor 中心反馈的 EMA 时间常数，当前为 `0.10` 秒。
- `vertical_speed_mps`、`yaw_max_radps`：Armor 垂直速度和偏航角速度上限，分别为 `0.10` 米/秒、`0.50` 弧度/秒。
- `armor_loss_timeout_seconds`：气球和引导灯同时连续不可见的最长时间，当前为 `2.0` 秒。
- `armor_align_timeout_seconds`：整个调整阶段的最长时间；当前默认 `12.0` 秒。

`ARMOR_ALIGN` 每帧检测气球和引导灯。气球有效时，通过它的二维中心控制 yaw 和升降。气球不可见但当前引导灯有效时，复用引导灯的位置、距离、轴比和高度反馈，修正前后、横向、升降及 yaw，继续等待气球出现。重新识别气球的当帧恢复其中心控制。两者都不可见时输出零速度，连续达到 `armor_loss_timeout_seconds` 后进入 `LAND`。整个阶段持续受 `armor_align_timeout_seconds` 限制，观测来源切换时从当前观测重新建立反馈滤波。

当前有效 `ArmorTarget` 的原始水平、垂直中心误差分别满足 `abs(error_x_px) <= center_tolerance_px` 和 `abs(error_y_px) <= center_tolerance_px` 时，立即完成 Armor 调整，当帧进入 `FLY_FORWARD` 并输出前飞指令。当前 5 像素容差对应包含边界的矩形区域 `x=155..165、y=85..95`。中心滤波用于调整反馈，完成条件直接取当前有效观测的原始中心。

灯条中心线通过轮廓直线拟合提取，原始亮度剖面用于亚像素端点定位，再按二维形状与配对条件选择有效四边形。检测阈值位于 `config/armor_config.yaml`，实际检测质量通过保存录像和实体目标验证。

遥测输出 Armor 二维检测结果、原始及滤波中心偏差、水平和垂直角误差与中心到位标记。内录显示目标框与目标像素标记，`record_overlay` 控制文字显示。构建与验证入口见 [测试说明](test/README.md)。

### 前飞、后退与降落

`FLY_FORWARD` 记录进入时的航向、本地高度与水平直线位置，按照 `advance_speed_mps` 前飞 `advance_duration_seconds`，到时进入 `FLY_BACKWARD`。两个状态均通过航向误差、本地高度误差和横向路径误差修正运动方向。

| 参数 | 当前值 | 含义 |
| --- | --- | --- |
| `advance_speed_mps` | `0.20` 米/秒 | 前飞速度，同时作为后退速度上限 |
| `advance_duration_seconds` | `1.0` 秒 | 前飞持续时间 |
| `retreat_distance_m` | `0.40` 米 | 从后退起点沿固定航向退回的距离 |

进入后退时记录当前位置，将本地 NED 水平位移投影到进入前飞时的航向，计算已经后退的距离。后退速度随剩余距离按比例减小，并受 `advance_speed_mps` 限制。剩余距离不超过 `tolerance = min(distance_tolerance_m, 0.10 * retreat_distance_m)` 时进入 `LAND`。后退超时为 `max(5.0, 2 * (retreat_distance_m / advance_speed_mps + ln(retreat_distance_m / tolerance) / 0.55))` 秒，包含匀速行程与比例减速时间；超时仍未完成时进入 `LAND`。

移动期间发现本地位置或航向无效、时间倒退或者位置发生超出运动范围的突变时，进入 `FAILSAFE` 并输出零速度。后退距离的精度取决于飞控本地定位质量。`LAND` 先保持 `landing_guard_seconds`，再按下降速度降落，光流离地距离达到 `landing_stop_height_m` 时完成降落。

### 相机标定参数

`config/camera_config.yaml` 中的 `camera_matrix` 保存 GC4653 在原始标定分辨率 `1280x720` 下的内参，`calibration_image_width` / `calibration_image_height` 明确记录该矩阵对应的分辨率。主程序及视觉测试程序共用内参缩放函数，按实际算法图像尺寸自动缩放焦距和主点；当前处理 `320x180` 图像，缩放比例为 0.25。`input_width` / `input_height` 是处理尺寸；畸变系数保持标定原值。

引导灯位置换算与 Armor 中心角误差计算，均对检测中心和目标像素执行射线去畸变。预览和内录保持原始画面，图像无需整体重映射。
