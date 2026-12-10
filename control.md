# 飞行控制说明

## 状态流程

```mermaid
flowchart LR
    TAKEOFF -->|达到起飞高度，发现引导灯| TRACK
    TAKEOFF -->|达到起飞高度，等待引导灯| SEARCH
    SEARCH -->|识别引导灯| TRACK
    TRACK -->|引导灯距离与正面观察满足要求且Armor可见| ARMOR_ALIGN
    TRACK -->|目标丢失超时| SEARCH
    ARMOR_ALIGN -->|当前有效Armor原始中心进入容差| FLY_FORWARD
    ARMOR_ALIGN -->|气球丢失且引导灯有效时修正位置和高度| ARMOR_ALIGN
    FLY_FORWARD -->|前飞时间达到配置值| FLY_BACKWARD
    FLY_BACKWARD -->|实测后退距离满足要求或后退超时| LAND
    LAND -->|光流达到停桨高度| FINISHED
    SEARCH -->|搜索超时| LAND
    ARMOR_ALIGN -->|两种视觉参考同时丢失超时或调整总超时| LAND
```

各状态持续检查飞控心跳及光流距离有效性，失效进入 `FAILSAFE`。前飞与后退额外检查本地位置和航向，任一无效时立即发送零速度并进入 `FAILSAFE`。

## 坐标与单位

引导灯位置使用相机坐标系，`x_m` 向右，`y_m` 向下，`z_m` 向前，单位米。Armor 使用二维中心像素和去畸变射线对应的水平、垂直角误差。

| 指令 | 负值 | 正值 | 单位 |
| --- | --- | --- | --- |
| `vx` | 向前 | 向后 | 米/秒 |
| `vy` | 向右 | 向左 | 米/秒 |
| `vz` | 向上 | 向下 | 米/秒 |
| `vyaw` | 顺时针 | 逆时针 | 弧度/秒 |

通信层将 `vx`、`vy`、`vyaw` 变换符号后发送 PX4 `BODY_NED` 速度设定值，`vz` 保持符号。`search_yaw_speed_deg_s` 使用度/秒，`yaw_max_radps` 和 Armor 角误差使用弧度制。

## 起飞与搜索

`TAKEOFF` 优先完成 `flight_height_m` 高度目标，容差使用 `height_tolerance_m`。起飞过程中即使发现引导灯，也继续完成起飞高度。达到高度后，有有效引导灯则进入 `TRACK`，其余情况进入 `SEARCH`。

`SEARCH` 按配置偏航速度搜索目标，并根据高度误差发送 `vertical_speed_mps` 限定的升降速度。高度优先使用有效的飞控相对高度，其余情况使用有效光流距离。搜索达到 `search_timeout_seconds` 后进入 `LAND`。

## 引导灯接近

引导灯目标像素为 `(image_width / 2, image_height * (0.5 + light_target_y_offset_ratio))`。当前下移比例为 `0.40`，目标像素为 `(160,162)`，为上方 Armor 留出画面空间。允许比例为 `0..0.40`。相机内参根据实际处理尺寸缩放，目标像素与检测中心均通过 OpenCV 去畸变，得到相机坐标射线。控制误差为目标三维位置减去目标射线乘以当前深度。

`TRACK` 同时计算前后、左右、上下与偏航速度。距离控制使用比例项、距离变化阻尼及到位积分项，水平位置控制使用滤波、方向滞回、阻尼及积分项。当前帧有有效气球灯条观测时，高度优先跟随其垂直中心误差，复用 Armor 的 EMA、垂直增益和速度上限，垂直中心进入 `center_tolerance_px` 后输出零升降速度。当前帧没有有效气球观测时，高度使用引导灯下移目标射线的误差和接近补偿。引导灯的位置容差由 `center_tolerance_px`、当前深度和焦距计算。距离误差进入 `distance_tolerance_m` 后停止径向距离修正，圆周切向运动与水平居中补偿仍按几何关系计算。

椭圆轴比要求随距离从 `front_observe_far_ellipse_ratio` 提高到 `track_min_ellipse_ratio`。轴比不足时进行圆周观察。`shape_probe_angular_speed_radps` 设置圆周角速度，单位弧度/秒，配置位置在 `front_stable_seconds` 后、轴比趋势参数前。当前设定为 `0.50`。

圆周半径为目标在水平面内的距离 `R = hypot(x_m, z_m)`，切向速度为 `R * omega`。方向 `d` 为 `+1` 或 `-1`，使用同一个有效角速度计算各分量：

```text
vx_tangent = -d * omega * x_m
vy_tangent =  d * omega * z_m
yaw_feedforward = -d * omega
```

目标位于相机水平光轴上时，切向平移表现为横向速度 `R * omega`，圆周 yaw 前馈为反向的同一角速度。目标偏离光轴时，前后与横向分量共同形成切向速度。

水平位置修正换算为视线角速度反馈。偏航上限扣除该反馈需要的余量后，再与前后、横向速度上限共同限制有效圆周角速度。前后切向分量受 `min(forward_speed_mps, front_observe_forward_speed_mps)` 限制，横向切向分量受 `lateral_speed_mps` 限制。

径向接近与圆周切向运动叠加，径向分量按剩余平移速度余量整体缩放，保持切向速度和圆周 yaw 的对应关系。叠加后的平移满足 `(z_m * vy - x_m * vx) / R² = d * omega`，与圆周 yaw 前馈相加为零；水平视线变化由居中反馈控制。圆周方向反转时，前后、横向切向分量及 yaw 前馈同时反转。居中反馈用尽偏航余量时暂停圆周与轴比方向比较，恢复圆周运动后重新建立比较基准。

例如目标位于水平光轴上、距离 `0.40` 米、角速度 `0.50` 弧度/秒，且速度上限允许时，横向切向速度为 `0.20` 米/秒，配套 yaw 前馈为反向的 `0.50` 弧度/秒。角速度高于上限或距离较远触及平移上限时，平移与圆周 yaw 同时减小。

当前轴比或窗口平均轴比低于要求时立即进行圆周修正，正面观察完成后同样持续检查。轴比使用 `shape_probe_interval_seconds` 时间窗口计算均值；当前方向的窗口均值相对该方向的最佳窗口下降超过 `shape_probe_min_improvement` 时，在当前窗口结束时反转圆周方向。小幅改善、保持或下降尚未超过阈值时继续当前方向。反向后更新比较基准，暂停修正或观测中断后清空基准。主程序和视觉预览共用 `AxisRatioProbe` 的趋势判定实现。

轴比连续满足对应距离的要求达到 `front_stable_seconds` 后，完成正面观察。轴比不足时立即重新启动修正，位置偏移由原有位置控制持续修正。

切换 `ARMOR_ALIGN` 需要当前引导灯有效、距离处于 `target_distance_m ± distance_tolerance_m`、正面观察已通过、当前轴比和窗口平均轴比均达到 `track_min_ellipse_ratio`，并且当前 Armor 二维观测有效。当前距离为 `0.40±0.10` 米，轴比下限为 `0.87`，形状稳定时间为 `0.15` 秒。引导灯中心由位置反馈持续调整；切换判定使用距离、轴比、正面观察状态和当前 Armor 可见性。满足条件的当帧立即运行 Armor 中心控制。短暂丢失的历史引导灯观测只参与 `target_loss_hold_seconds` 内的位置保持。

## Armor 二维中心控制

`TRACK` 每帧同时检测引导灯与 Armor，使状态机可以使用当前图像中的 Armor 观测完成切换。检测器提取灯条四个端点，检查配对形状和四边形有效性，以两根灯条中心的中点作为 Armor 图像中心，等价于四个端点的均值。

目标像素为 `(160,90)`。检测中心与目标中心通过缩放后的相机内参及畸变系数转换成去畸变射线，再计算水平、垂直方向的角误差。气球观测有效且中心尚未到位时，水平角误差用于 yaw 负反馈，垂直角误差用于升降反馈，此时 `vx=vy=0`。两个速度分别受 `yaw_max_radps` 和 `vertical_speed_mps` 限制。

中心反馈采用 `armor_center_filter_seconds` 指定时间常数的 EMA，当前为 `0.10` 秒。反馈采样间隔限制为 `4 / send_rate_hz`，超出后以当前观测重新初始化滤波。单个方向进入像素容差后，该方向停止修正；越过目标中心时采用当前误差方向。

当前有效二维 `ArmorTarget` 的原始中心误差满足 `abs(error_x_px) <= center_tolerance_px` 且 `abs(error_y_px) <= center_tolerance_px` 时，该帧标记 `centered` 和 `complete`，状态机立即进入 `FLY_FORWARD` 并输出前飞指令。当前容差为 5 像素，到位区域包含 `x=155..165、y=85..95` 的边界。

`ARMOR_ALIGN` 每帧检测两种视觉参考。气球不可见而引导灯有效时，使用共用的引导灯控制函数修正前后、横向、升降和 yaw，并保持当前状态。引导灯的高度目标使用配置的下移位置。恢复引导灯控制时重新建立其滤波和积分历史，重新识别气球后从当前中心建立气球反馈。两种参考同时不可见时输出零速度，连续达到 `armor_loss_timeout_seconds`（当前 2 秒）后进入 `LAND`。整个阶段仍受 `armor_align_timeout_seconds`（当前 12 秒）约束，视觉来源切换不会重新开始该计时。

## 前飞、后退与降落

`advance_speed_mps` 指定前飞速度及后退速度上限，当前为 `0.20` 米/秒；`advance_duration_seconds` 指定前飞时间，当前为 `1.0` 秒；`retreat_distance_m` 指定从后退开始位置计算的后退距离，当前为 `0.40` 米。三项必须为正值，运动速度不得超过 `forward_speed_mps`。

进入前飞时记录本地 NED 位置、高度及航向。平移速度先在固定航向的直线路径中计算，再转换到当前机体方向；偏航反馈保持进入时的航向，横向与垂直反馈保持路径和高度。平移速度共同限幅，视觉观测不再参与这两个状态的运动控制。前飞时间使用单调时钟，到期当帧记录后退起点并进入 `FLY_BACKWARD`。

后退完成距离为本地位置相对后退起点的位移，在原航向反方向上的投影。接近目标时按每秒 `0.55` 的比例增益减速，速度上限复用 `advance_speed_mps`。剩余距离进入 `tolerance = min(distance_tolerance_m, 0.10 * retreat_distance_m)` 后发送零速度并进入 `LAND`。后退超时由匀速行程和比例减速时间共同计算：`max(5秒, 2 * (retreat_distance_m / advance_speed_mps + ln(retreat_distance_m / tolerance) / 0.55))`。达到超时时间后进入 `LAND`，遥测同时标记超时。

前飞和后退期间，位置变化超出配置平移速度所允许的两倍位移，加上两倍距离容差时进入 `FAILSAFE`；计算采用位置实际变化之间的时间，并将时间上限限制为 `4 / send_rate_hz`，避免长时间位置不变扩大跳变许可。时间倒退同样进入 `FAILSAFE`。指令的时间切换精度受实际控制循环周期限制。

`LAND` 先保持零速度 `landing_guard_seconds`，随后按 `landing_speed_mps` 下降。光流测距达到 `landing_stop_height_m` 时进入 `FINISHED`，正常模式请求强制解除武装。

## 配置与验证

正式程序与 `main_test` 共用 `state_machine.cpp` 中的配置读取函数读取三个配置文件，参数缺失、类型错误或范围无效会在初始化硬件前终止启动。轴比趋势判断及目标射线换算也集中在 `state_machine.hpp/.cpp`。主控制循环、MAVLink 发送频率及录像帧率使用 `send_rate_hz`。

启动时请求 `OPTICAL_FLOW_RAD`、`LOCAL_POSITION_NED` 与 `ATTITUDE`，并要求心跳、光流、本地位置及航向连续有效达到预检时间。航向使用 `ATTITUDE.yaw`，本地运动控制无需全局 GPS 位置；`GLOBAL_POSITION_INT` 仅在有效时提供相对高度。本地位置有效期为 `500` 毫秒，航向有效期为 `1` 秒；预检总等待上限为 `preflight_stable_seconds + message_timeout_ms / 1000` 秒，超时或串口通信停止时结束启动。预检完成后才能切换 Offboard 并解锁。

遥测和内录显示引导灯距离、轴比、Armor 二维检测结果、原始及滤波中心偏差、水平和垂直角误差及中心到位标记。圆周调整还输出半径、有效角速度、切向速度及配套 yaw 前馈，便于核查设定角速度与速度上限的关系。`record_overlay` 控制内录文字显示，目标框和目标像素标记始终显示。

开发机验证入口及录像回放命令见 [测试说明](test/README.md)。控制运动学验证包含相机标定、二维中心投影和速度响应延迟；实际中心控制效果受灯条端点、曝光、标定、相机安装和飞控响应影响。当前环境未连接 Nano 相机及 PX4，板端帧率与真实飞行行为尚未验证。
