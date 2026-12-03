# 无人机引导灯辅助撞击 Armor

## 1. 项目目标

本项目使用 LicheeRV Nano（SG2002）、GC4653 前视相机和 PX4 飞控。无人机通过视觉识别绿色引导灯，调整相对位置与观察方向，抵达预设起攻位置后上升并俯冲撞击 Armor。引导灯用于估计目标相对位置；Armor 位于引导灯后方，其固定相对位置由配置参数描述。

当前功能范围：

1. 从相机图像中检测绿色圆形引导灯，计算目标中心、椭圆轴比和基于成像尺寸的距离估计。
2. 跟踪阶段同时控制前后、左右、垂直速度和偏航角速度；根据距离逐步提高正面观察所需的椭圆轴比，并通过圆弧横移与偏航修正观察方向。
3. 到达引导灯前方的预设位置并满足稳定条件后，依次进入 Armor 准备、上升、撞击和后退状态，随后进入降落流程。

`target_distance_m` 表示无人机与引导灯之间的前向距离目标，Armor 的前后、高度偏移由 `armor_forward_offset_m` 和 `armor_upward_offset_m` 描述。具体数值须按实际安装位置和相机测距标定确认。

撞击阶段按配置的前进速度、攻击持续时间和俯冲速度开环执行，不会在倾斜飞行期间依据引导灯视觉误差或光流高度重新规划轨迹。目标撞击结果没有传感器确认。程序能够输出飞行设定值不代表飞行行为已通过安全验证；测试时须保留人工接管能力，并先确认场地、设备保护和飞控失联保护。

## 2. 硬件与软件基线

以下配置来自 `PROJECT_HANDOFF.md` 的上一功能记录，是开发参考，部署前需在当前板端重新核实：

- 板卡：LicheeRV Nano（SG2002，RISC-V 64 位，Linux/musl）。
- 图像传感器：GC4653 MIPI，记录配置为 1280×720 @ 60 FPS。
- 图像链路：VI/ISP → VPSS 硬件缩放 → 当前配置通常为 640×360 → OpenCV。
- 飞控串口：板端 `/dev/ttyS1`，MAVLink 2，记录波特率 230400。
- 速度设定值：上一项目使用 `SET_POSITION_TARGET_LOCAL_NED`，默认发送频率 20 Hz；新功能接入前应核实实际代码、飞控配置和坐标方向。

传感器模式、相机标定、波特率、串口映射和目标架构运行库都可能随镜像、SDK 或板端配置变化。以源码、当前板端配置和实测结果为准，不要仅凭此处记录直接飞行。

## 3. 状态流程与控制实现

### 3.1 相机采集

主程序复用 Nano 原生 VI/ISP 与 VPSS 数据通路，使用 `config/camera_config.yaml` 设置处理分辨率和引导灯识别参数。当前主程序要求 VPSS 输出 320×180 图像；相机内参按处理图像尺寸缩放后用于目标位置换算。相机通常只能由一个进程占用。

### 3.2 引导灯检测

`src/light_detector.cpp` 输出目标有效状态、相机平面内的位置、估计距离、椭圆轴比及成像特征。椭圆轴比用于评估引导灯平面相对相机的观察角度；距离估计主要依赖成像尺寸，会受灯体光晕、曝光、阈值和视角影响。

### 3.3 相对位置估计

当前距离估计由识别到的灯体成像尺寸及相机内参换算。椭圆轴比参与正面观察质量判定和圆弧修正，不直接作为额外的距离乘数。曝光、识别边界和斜视会影响成像尺寸，因此需通过已知距离和不同观察角度标定误差。

### 3.4 降落状态逻辑

`src/state_machine.cpp` 使用以下状态：

- `TAKEOFF`：按设定速度上升至搜索高度；
- `SEARCH`：旋转搜索引导灯，并按高度误差控制垂直速度；
- `TRACK`：同时进行位置控制、正面观察修正和目标接近；
- `ARMOR_PREPARE`：在起攻位置确认目标中心和距离稳定；
- `ARMOR_ASCENT`：上升至设定高度；
- `ARMOR_ATTACK`：按设定速度和持续时间向前俯冲；
- `ARMOR_RETREAT`：后退至保护距离，随后进入 `LAND`；
- `LAND`：按现有降落流程下降；异常状态会进入 `FAILSAFE`。

`TRACK` 中的轴比样本按 `shape_probe_interval_seconds` 分窗计算均值；连续观察到两个窗口均值明显下降时反转圆弧方向，单帧波动不会直接触发反向。首次在近距离识别到目标时，只要轴比或中心位置尚未达到要求，正面观察修正仍会启动。轴比低于要求时，程序使用 `shape_probe_speed_mps` 设定圆弧横移速度；轴比达到要求后停止横移修正。圆弧偏航前馈根据目标相对位置和实际横向/前向速度计算，并受配置上限约束。到达正面观察要求后，若观察质量持续变差，会重新启动修正。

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
- 进入降落前的目标连续有效时长、位置稳定条件和高度条件：待定义。
- 相机/飞控通信故障时的预期行为、人工接管方式及 PX4 failsafe：须在测试前验证。

在这些指标明确并完成验证前，程序应保持为视觉与状态验证工具，不应默认启用自主运动输出。

## 6. 引导灯识别实现

主程序 `main` 在构建时直接编译 `src/light_detector.cpp`，通过 `detectLight()` 获取绿色圆形引导灯的检测结果。识别阈值及相机参数读取 `config/camera_config.yaml`，飞行参数读取 `config/fly_config.yaml`。主程序要求 VPSS 成功输出 320×180 图像；若 VPSS 初始化失败会打印错误并退出，不再静默回退到 1280×720 的 CPU 转换/缩放，以免处理帧率骤降或使用错误图像尺度。退出时会分步禁用 VPSS 通道、停止并销毁 group，再释放 VB pool。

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
- SDK 的系统初始化会安装 SIGINT/SIGTERM 处理器；应用应优先使用正常退出路径（Ctrl-C 后等待清理日志完成），避免强制杀进程，否则来不及执行用户态的帧、VPSS 和 VB pool 清理。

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
- 收到 PX4 心跳后，程序通过该 UART 发送 `MAV_CMD_SET_MESSAGE_INTERVAL`（command 511），请求 `OPTICAL_FLOW_RAD`（message ID 106）以 20 Hz 输出，并等待 `COMMAND_ACK`。只有收到接受确认后才继续预检；飞控端还需允许该命令、该串口 MAVLink 实例需正常收发。
- 光流消息请求是按当前 MAVLink 链路发出的，不等于永久修改飞控参数；重启程序后会再次请求。若请求被拒绝或超时，程序会停止，不会切模式或解锁。可在 PX4 NSH 用 `mavlink status` 确认对应 serial instance，并用 `listener vehicle_optical_flow` 检查飞控内部光流；本程序实际订阅的是 MAVLink `OPTICAL_FLOW_RAD.distance`，不是直接读取 UORB。
- **降落解除武装注意：** 正常飞行模式到达配置的 `landing_stop_height_m` 时，程序会发送 `MAV_CMD_COMPONENT_ARM_DISARM`，其中 `param1=0` 表示解除武装，`param2=21196` 是 PX4 的强制解除武装标记。该指令会绕过部分解除武装检查，可能在仍有离地高度时立即停止电机并导致坠落。阈值必须依据实测光流离地距离设置；先拆桨验证命令链路，再由遥控器接管人员在空旷场地、极低高度测试。测试模式不会发送解除武装命令。
- 进入动作前要求心跳与有效光流连续 5 秒。运行中若心跳、光流、Offboard 或解锁状态失效，程序停止发送非零运动设定并持续发零速度；零速度并不等同于位置/高度锁定，遥控器必须随时可接管。
- 可在 NSH 通过 `listener trajectory_setpoint 5` 核对垂直速度和 yaw 速度设定。MAVLink `SET_POSITION_TARGET_LOCAL_NED` 的 `yaw_rate` 单位为 rad/s；程序命令行则用度/秒。

### 引导灯飞行主程序

飞行主程序源文件为 `src/main.cpp`，构建产物为 `build-nano/main`。默认从 `config/` 目录读取
`fly_config.yaml` 和 `camera_config.yaml`。可使用 `--config-dir` 指定同时包含这两个文件的配置目录；
旧参数 `--config` 仍可单独指定飞行配置文件。运行前需部署 `main`、完整的 `lib/` 和两个配置文件，
并确保当前没有其他程序占用相机或 UART。例如：

```bash
./main --test --config-dir /mnt/data/Quadrotor_aim/config
./main --normal --config-dir /mnt/data/Quadrotor_aim/config
```

`fly_config.yaml` 中的 `record_video` 控制飞行内录，`0` 表示关闭，`1` 表示启用。启用后，程序使用 LicheeRV Nano 的 `CVI_VENC` H.264 硬件编码器保存带引导灯检测框的画面。`record_overlay` 控制是否叠加状态、距离、轴比、目标偏差、高度及速度指令，默认关闭；启用后，参数以小字和半透明底色显示在画面底部。编码分辨率为 320×180，帧率为 20 FPS，输出文件固定为程序当前目录下的 `armor_flight.h264`；启动编码器失败时程序会停止启动飞行任务。编码工作由独立线程完成，队列达到上限时会丢弃新帧并在退出日志中报告丢帧数量。正常退出或收到终止信号后，程序会等待编码队列写完并释放 VENC 与 VB 资源。

飞行结束后，将 `armor_flight.h264` 从小电脑复制到电脑。可用 VLC 直接打开 H.264 裸码流；也可使用 FFmpeg 按配置帧率封装成 MP4，便于逐帧查看：

```bash
ffmpeg -framerate 20 -i armor_flight.h264 -c:v copy armor_flight.mp4
```

视频没有音频轨道。H.264 裸码流不包含可靠的墙上时钟信息，播放器按 20 FPS 显示；若运行期间发生编码队列丢帧，视频时长会短于实际飞行时间。

搜索阶段优先以飞控相对高度反馈稳高，只有该高度暂不可用时才回退到光流测距值。跟踪阶段同时控制前后速度、左右速度、垂直速度和偏航角速度，使引导灯保持在相机视线中心附近。检测器通过轮廓二阶矩估计椭圆长短轴比例；比例越小，表示目标外观越扁，程序会降低前进速度，并按目标水平视线误差修正偏航。`camera_config.yaml` 中的 `light_max_aspect_ratio_diff` 限制可接受的椭圆程度。短暂丢失目标时会沿用最近一次目标估计继续跟踪，最长时间由 `fly_config.yaml` 的 `target_loss_hold_seconds` 控制；超时后返回搜索。椭圆比例反映引导灯所在平面相对相机的观察角度，水平视线误差用于确定偏航修正方向。

跟踪偏航控制由 `track_yaw_gain` 和 `track_yaw_max_radps` 设置。远距离进入正面观察后，椭圆轴比要求从 `front_observe_far_ellipse_ratio` 随距离逐渐提高到 `track_min_ellipse_ratio`；观察期间前进速度限制在 `front_observe_forward_speed_mps` 以内，横向位置修正、偏航修正和圆弧观察仍同时工作。轴比的时间窗口均值和目标中心误差连续满足对应距离的要求达到 `front_stable_seconds` 后，程序恢复正常接近速度。目标轴比低于当前要求时，程序使用 `shape_probe_speed_mps` 设定圆弧横移速度，并依据目标相对坐标和实际平移速度计算偏航前馈；偏航前馈受 `shape_probe_yaw_radps` 限制。轴比满足要求后停止形状修正。程序使用 `shape_probe_interval_seconds` 对轴比变化进行时间窗口平均，并以 `shape_probe_min_improvement` 作为趋势变化的迟滞量；连续观察到轴比均值下降时反转圆弧方向。近距离首次识别时，如果轴比或目标中心位置未满足要求，也会启动正面观察修正。达到正面观察要求后，若观察质量持续变差，程序重新启动修正。目标位置修正、视线偏航修正、圆弧观察和前进控制可以在同一周期同时输出。横向位置控制使用 `track_lateral_deadband_m` 抑制小误差换向，使用 `track_lateral_reverse_threshold_m` 形成方向滞回，并根据横向误差变化速度施加 `track_lateral_damping_seconds` 阻尼。跟踪阶段根据引导灯垂直误差控制 `vz`；误差进入 `vertical_tolerance_m` 后将 `vz` 设为零。日志中的“椭圆轴比”范围为 0–1，越接近 1 表示目标外观越接近圆形。

默认 `--test` 模式只发送速度设定值，不切换 Offboard、不解锁，也不发送停桨命令；只有明确使用
`--normal` 才执行切换 Offboard、解锁，并在光流高度达到 `landing_stop_height_m` 时发送强制解除武装命令。建议先用测试模式核对识别方向与设定值，正常模式必须由具备遥控器接管能力的人员在空旷场地测试。

高度控制使用两个速度参数（均填写正值，单位米/秒）和一个高度阈值：起飞发送 `-takeoff_speed_mps`；搜索高度处于 `search_height_m ± height_tolerance_m` 容差内时，垂直速度设为 `0`；低于容差下限时发送 `-vertical_speed_mps`，高于容差上限时发送 `+vertical_speed_mps`。`height_tolerance_m` 控制搜索阶段高度阈值，`vertical_tolerance_m` 控制引导灯上下位置误差。跟踪阶段根据引导灯垂直误差和 `vertical_gain` 输出垂直速度，误差进入 `vertical_tolerance_m` 后发送 `vz=0`。垂直速度为 `0` 时无人机可能因自身动力状态缓慢下降，需依据飞控实测状态调整高度阈值并在受控环境验证。

注意：强制解除武装会绕过飞控部分检查，阈值过高可能造成空中停桨和坠落。必须根据实测离地距离校准 `landing_stop_height_m`，先拆桨验证通信，再在极低高度受控测试。测试模式不会执行停桨。搜索超时后状态机按既有逻辑转入降落；若任务场景不允许盲目降落，应先调整状态机策略。

### Armor 攻击流程

框体只作为 Armor 的固定参考物，任务目标为撞击框中心的 Armor。`fly_config.yaml` 中的
`armor_enabled` 设置为 `1` 后，状态机在引导灯前方目标位置连续稳定后执行 Armor 攻击流程：

1. `ARMOR_PREPARE` 继续保持引导灯前后、左右和上下位置，确认撞击前的姿态稳定。
2. `ARMOR_ASCENT` 使用光流高度增量确认爬升量，按 `armor_ascent_speed_mps` 上升到 `armor_ascent_height_m`；超过 `armor_ascent_timeout_seconds` 仍未达到高度时立即后退并降落。
3. `ARMOR_ATTACK` 同时向前飞行并向下俯冲。按照当前结构尺寸，Armor 中心默认位于引导灯后方 0.10 米、上方 0.07 米；下降距离由预升高度减去 Armor 上方偏移得到，下降速度与前进速度按下降距离和总前进距离的比例计算。攻击过程中不根据倾斜状态下的视觉误差或光流高度调整运动轨迹。
4. 攻击从引导灯前方 `target_distance_m` 米处开始，计划前进距离为
   `target_distance_m + armor_forward_offset_m`。攻击阶段持续
   `armor_attack_duration_seconds` 后进入 `ARMOR_RETREAT`；
   `armor_attack_timeout_seconds` 是最长时间保护。状态机向后移动
   `armor_retreat_distance_m`，随后进入 `LAND`。实际撞击结果没有传感器确认。
5. `LAND` 使用光流高度判断最后高度。光流高度达到 `landing_stop_height_m` 后，正常模式发送强制停桨命令，测试模式只结束状态机。

攻击阶段不会根据框的倾角计算飞行轨迹，也不会执行穿过框体后的继续前进动作。攻击速度、攻击持续时间、最长保护时间、Armor 相对引导灯的位置和后退保护距离都可以在 `fly_config.yaml` 中调整。攻击持续时间需要根据实际飞行速度和响应延迟设定。

预升阶段只发送垂直上升速度，并使用水平飞行时的光流高度增量确认上升距离；达到预设高度后，俯冲阶段同时发送前进速度和向下速度。俯冲角度由 `armor_ascent_height_m`、`armor_upward_offset_m`、目标距离和 `armor_attack_speed_mps` 共同决定。测试模式只观察状态机输出，正常模式才执行飞控模式切换、解锁和停桨动作。正式测试前需要在拆桨条件下核对 Armor 相对引导灯的前后高度偏移、预升高度、速度方向、俯冲轨迹、攻击超时和后退保护。

### 相机标定参数

`config/camera_config.yaml` 中的 `camera_matrix` 保存 GC4653 在原始标定分辨率 `1280x720` 下的内参，`calibration_image_width` / `calibration_image_height` 明确记录该矩阵对应的分辨率。引导灯主程序及 ArUco 测试程序共用内参缩放函数，按实际算法图像尺寸自动缩放焦距和主点；当前两者均处理 `320x180` 图像，缩放比例为 0.25。`input_width` / `input_height` 是处理尺寸，不是内参的参考尺寸；修改处理尺寸时不要手动改写原始内参。畸变系数保持标定原值。程序与此配置文件必须一起更新，避免新旧缩放规则混用。

注意：引导灯主程序已读取缩放后的内参，用于灯直径测距和目标位置换算，但尚未在引导灯图像链路中执行畸变校正；ArUco 测试程序会把缩放内参及畸变系数传给位姿解算。改变这些数据不会自动改变预览画面。
