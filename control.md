# 飞行控制说明

本文说明当前主程序的状态机控制方式、跟踪阶段四个速度分量的计算关系，以及圆弧探测速度的调节方法。配置参数以 `/home/mafei/Desktop/QuadrotorPilot/Quadrotor_aim/config/fly_config.yaml` 当前内容为准。

## 坐标、方向与单位

视觉目标使用相机坐标系：`x_m` 向右、`y_m` 向下、`z_m` 向前，距离单位为米。`ellipse_axis_ratio` 为引导灯拟合椭圆的短轴与长轴比例，范围通常为 0 到 1，越接近 1 表示越接近正面观察。

状态机输出的 `FcCommand` 使用以下方向约定：

| 指令 | 负值 | 正值 | 单位 |
| --- | --- | --- | --- |
| `vx` | 向前接近目标 | 向后远离目标 | 米/秒 |
| `vy` | 向右 | 向左 | 米/秒 |
| `vz` | 向上 | 向下 | 米/秒 |
| `vyaw` | 顺时针方向 | 逆时针方向 | 弧度/秒 |

通信层会把应用层速度转换到 PX4 `BODY_NED`：前向和右向分量需要变换符号，垂直速度保持符号，偏航角速度也会变换符号。`search_yaw_speed_deg_s` 在配置中使用度/秒，主程序读取后转换成弧度/秒；`track_yaw_max_radps`、`shape_probe_yaw_radps` 和 `FcCommand::vyaw` 均使用弧度/秒。

## 状态阶段

### 起飞 `TAKEOFF`

若识别到目标，状态机直接进入 `TRACK`。否则使用有效高度信息比较 `takeoff_height_m`：低于目标高度时发送 `vz = -takeoff_speed_mps`，达到目标高度后进入 `SEARCH`。起飞阶段的 `vx`、`vy` 和 `vyaw` 为零。

### 搜索 `SEARCH`

搜索阶段持续检查目标。目标有效时进入 `TRACK`；超过 `search_timeout_seconds` 后进入 `LAND`。高度使用飞控相对高度，无法使用时读取光流测距高度。高度误差超过 `height_tolerance_m` 时，状态机按 `vertical_speed_mps` 的大小发送上升或下降速度；误差处于容差内时 `vz` 为零。没有目标时，状态机发送 `vyaw` 搜索旋转速度。

### 跟踪 `TRACK`

跟踪时，状态机每个控制周期独立计算前后、左右、上下和偏航速度，并将四个分量放在同一条速度设定值消息中发送。四个方向可以同时运动。各分量有各自的速度限制；它们之间的直接计算耦合主要发生在圆弧探测的偏航前馈中，飞行器本身的动力学也会让多方向同时运动时的实际响应互相影响。

短暂丢失目标时，状态机在 `target_loss_hold_seconds` 内继续使用最近一次目标位置计算控制量。超过保持时间仍未重新识别时，状态机回到 `SEARCH`。

### 降落 `LAND`

降落阶段发送 `vz = landing_speed_mps`，持续下降。光流高度达到 `landing_stop_height_m` 后，状态机设置 `land_done`，由主程序发送强制停桨指令。

## 跟踪阶段的速度计算

### 前后速度 `vx`

距离误差定义为：

```text
distance_error = 目标当前距离 - target_distance_m
```

基础控制由距离误差和距离变化阻尼组成：

```text
vx = clamp(
    -position_gain * distance_error * shape_scale
    - track_forward_damping_seconds * filtered_distance_rate,
    max_forward_speed_mps)
```

`clamp(value, limit)` 将结果限制在 `-limit` 到 `+limit`。当前方向约定下，目标距离大于设定距离时误差为正，第一项通常令 `vx` 为负，推动无人机前进；距离接近目标且误差缩小时，前进速度随之降低。距离变化阻尼根据距离近期变化率提前减速，减轻速度指令延迟造成的越过目标。

`shape_scale` 根据椭圆轴比的平均值与当前要求值计算，范围为 0.25 到 1。椭圆轴比明显低于要求时，前进控制会减弱。到位保持积分项也会修正 `vx`，限制由 `track_hold_integral_limit_mps` 和 `track_hold_integral_gain` 共同决定。

当正面观察或重新调整阶段激活时，最终 `vx` 还会被限制在 `front_observe_forward_speed_mps` 以内。当前配置为 `0.30 m/s`；普通跟踪的最大前进速度为 `0.60 m/s`。

### 左右速度 `vy`

横向位置控制使用目标横向误差的滤波值。误差在 `track_lateral_deadband_m` 内时，不因位置误差产生横向修正；误差方向跨过 `track_lateral_reverse_threshold_m` 后，控制器才切换修正方向，以减少识别抖动造成的左右反复。横向误差变化率会通过 `track_lateral_damping_seconds` 形成阻尼，接近目标横向位置时减小速度。进入到位保持区域后，横向积分项会继续修正长期残余偏差。

最终位置修正速度会受 `lateral_speed_mps` 限制。圆弧探测启用时，还会叠加探测速度：

```text
shape_probe_speed = shape_probe_direction
                    * min(shape_probe_speed_mps, max_lateral_speed_mps)
vy = clamp(shape_probe_speed + bounded_lateral_correction,
           max_lateral_speed_mps)
```

圆弧探测期间，位置修正幅度最多为探测速度绝对值的 35%，避免位置修正完全抵消探测方向。探测方向根据椭圆轴比在连续时间窗口内的整体变化进行保留或反向；单帧波动不会直接决定方向。

### 上下速度 `vz`

跟踪阶段根据引导灯上下位置误差控制垂直速度：

```text
若 abs(target.y_m) > vertical_tolerance_m：
    vz = clamp(vertical_gain * target.y_m, vertical_speed_mps)
否则：
    vz = -vertical_speed_mps
```

`target.y_m` 是相机坐标系中向下为正的误差。状态机根据该误差的正负决定上升或下降修正；误差进入 `vertical_tolerance_m` 后，仍持续发送配置的上升补偿速度，因为飞行测试显示 `vz = 0` 时无人机会缓慢下降。`vertical_speed_mps` 同时限定跟踪阶段视觉垂直修正的最大速度。

进入降落稳定计时时，垂直误差采用独立的 `landing_vertical_tolerance_m`。该参数只影响是否开始累计降落稳定时间，不改变上面的跟踪垂直速度控制范围 `vertical_tolerance_m`。

### 偏航速度 `vyaw`

基础偏航控制根据目标水平视线角计算：

```text
bearing_rad = atan2(target.x_m, target.z_m)
vyaw = clamp(-track_yaw_gain * bearing_rad,
             track_yaw_max_radps)
```

目标偏离图像中心时，偏航速度使机头朝向目标。基础偏航输出受 `track_yaw_max_radps` 限制。

圆弧探测时，状态机会根据目标相对位置和当前平移速度计算偏航前馈：

```text
range_squared = target.x_m² + target.z_m²
shape_yaw_feedforward = clamp(
    (target.x_m * vx - target.z_m * vy) / max(range_squared, 0.01),
    min(shape_probe_yaw_radps, track_yaw_max_radps))
vyaw = clamp(vyaw + shape_yaw_feedforward,
             track_yaw_max_radps)
```

该前馈用于配合前后、左右平移，让机头在横向探测过程中继续朝向目标。公式使用 `vx` 和最终 `vy`，所以偏航前馈会随前后速度、横向探测速度和横向位置修正一起变化。前馈受 `shape_probe_yaw_radps` 限制，叠加后的最终偏航速度还会再次受 `track_yaw_max_radps` 限制。

## 圆弧探测何时工作

圆弧探测速度只有在以下条件同时满足时才会产生：

1. 当前帧识别到了引导灯。
2. 正面观察或重新调整阶段处于激活状态。
3. 当前椭圆轴比平均值低于按距离计算的要求值。

因此，单独提高角速度配置不会让探测始终变快。若正面观察阶段已完成，椭圆轴比也满足要求，`shape_probe_speed` 为零，圆弧偏航前馈也为零。若目标距离已经较近且椭圆轴比仍满足要求，探测同样不会启动。

## 当前配置下的角速度与调节方法

当前配置为：

```yaml
shape_probe_speed_mps: 0.06
shape_probe_yaw_radps: 0.20
track_yaw_max_radps: 0.25
```

`0.20 rad/s` 约等于 `11.46°/s`；`0.25 rad/s` 约等于 `14.32°/s`。圆弧偏航前馈上限取两项中较小值，因此当前前馈上限为 `0.20 rad/s`。总偏航指令最终限制为 `±0.25 rad/s`。

要提高圆弧探测速度，需要按控制分量分别调整：

- 提高横向探测速度：增加 `shape_probe_speed_mps`。实际横向探测速度还受 `lateral_speed_mps` 上限约束。
- 提高圆弧偏航前馈上限：增加 `shape_probe_yaw_radps`。
- 提高最终偏航速度上限：必要时同时增加 `track_yaw_max_radps`。否则最终偏航指令会被该参数截断。
- 提高前进速度：增加 `front_observe_forward_speed_mps`，同时检查 `forward_speed_mps` 的上限。

圆弧探测期间前进速度仍按距离误差持续计算，状态机没有把前进运动与横向探测拆成两个串行阶段。实际偏航前馈由目标的横向/前向相对坐标以及 `vx`、`vy` 计算，所以仅提高 `shape_probe_yaw_radps` 不保证整段轨迹的横向位移或绕行角速度按相同比例增长。横向速度和偏航速度都提高后，飞行器的横向加速度、偏航响应延迟、目标检测波动和速度限幅也会共同影响实际轨迹。

## 正面观察与引导灯到位条件

当目标距离大于等于 `front_observe_distance_m` 时进入远距离正面观察范围。正面观察要求的椭圆轴比会随距离逐步从 `front_observe_far_ellipse_ratio` 提升到 `track_min_ellipse_ratio`。正面观察期间，`vx` 受 `front_observe_forward_speed_mps` 限制；若椭圆轴比不足且圆弧探测条件满足，状态机会同时输出前进、横向探测和偏航指令。

满足椭圆轴比要求并且目标中心误差处于 `lateral_tolerance_m`、`vertical_tolerance_m` 范围内后，连续保持 `front_stable_seconds`，正面观察阶段完成。完成后若椭圆轴比或目标中心误差持续恶化，状态机会重新开始调整。

进入引导灯到位稳定计时需要同时满足：

- 距离误差在 `target_distance_tolerance_m` 范围内。
- 横向误差在 `lateral_tolerance_m` 范围内。
- 垂直误差在 `landing_vertical_tolerance_m` 范围内。
- 平均椭圆轴比达到当前距离对应的要求。
- 正面观察阶段已经完成。
- 目标持续有效，并保持以上条件达到 `target_hold_seconds`。

稳定计时期间只要条件不满足或目标识别失效，计时就会清零。达到稳定时间后进入 `ARMOR_ALIGN`，切换当帧四个速度分量均设为零。

## Armor 中心调整

```mermaid
flowchart LR
    TRACK -->|引导灯到位并稳定| ARMOR_ALIGN
    ARMOR_ALIGN -->|中心重合并稳定| ARMOR_READY
    ARMOR_ALIGN -->|丢失超时或调整超时| LAND
```

### 检测阶段

`TRACK` 仅运行引导灯检测。`ARMOR_ALIGN` 和 `ARMOR_READY` 仅运行 Armor 灯条检测，读取 `armor_config.yaml` 的颜色、轮廓、灯条配对和 PnP 参数。

PnP 模型采用两条灯条的中心线端点，外侧间距减去单条宽度得到中心线间距。模型原点投影后的像素作为 Armor 中心。目标像素使用相机画面的几何中心，当前处理尺寸 `320x180` 时为 `(160, 90)`。

### 修正速度

```text
error_x_px = armor_center_x - image_width / 2
error_y_px = armor_center_y - image_height / 2
error_x_m = error_x_px * pnp_depth_m / fx
error_y_m = error_y_px * pnp_depth_m / fy
vy = -armor_center_gain * error_x_m
vz = armor_center_gain * error_y_m
vx = 0
vyaw = 0
```

像素偏差使用时间常数为 `armor_center_filter_seconds` 的 EMA 滤波。修正幅度同时受当前与滤波偏差限制，跨过中心后立即采用当前偏差方向。左右和垂直速度分别受 `armor_lateral_speed_mps` 和 `armor_vertical_speed_mps` 限制。

原始水平偏差进入 `armor_center_tolerance_px` 后，横向速度立即为零；原始垂直偏差进入容差后，垂直速度立即为零。原始和滤波偏差均满足两个方向的容差时，连续累计 `armor_center_hold_seconds` 后进入 `ARMOR_READY`。

### 丢失与完成状态

灯条识别或 PnP 无效时，当帧四个速度分量为零，稳定计时清空。重新获得有效目标后重新计时。连续丢失达到 `armor_loss_timeout_seconds`，或调整累计时间达到 `armor_align_timeout_seconds`，进入原有 `LAND` 保护流程。

`ARMOR_READY` 为后续预留状态，持续发送零速度，正常飞行情况下保持该状态。飞控心跳或光流有效性检查持续执行，失效时进入 `FAILSAFE`。零速度指令的实际悬停效果依赖飞控的位置保持能力。
