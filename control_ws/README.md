# PX4 定点与多边形控制

本工作空间提供实验报告要求的 `px4_hold_test` 包。机载原始程序已通过 SSH 读取，
本机副本位于 `output/onboard_reference/`。原路径为
`/home/khadas/d435i_vins_px4_uav/IARC_dev/ros2_ws/src/px4_hold_test/src/`。
该目录下的 `px4_position_hold_guarded.cpp` 和 `square.cpp` 用于核对实验行为。

当前实现保留相对起点的 NED 高度、初始航向和方形前/左/后/右顺序，
使用 PX4 回传的模式、解锁及着陆状态推进流程，并扩展三角形与五边形。
退出键 `q` 在控制中请求 PX4 自动降落，落地确认后才请求正常上锁。
Ctrl+C 使用同一退出流程。遥控切出 Offboard 后程序结束。

## 构建与预览

先构建 `../docs/PX4_VINS.md` 所述的 px4_msgs 工作空间，再执行下面的命令。

```bash
./control_ws/build.sh
./control_ws/start.sh px4_position_hold_guarded
./control_ws/start.sh square -p vertices:=4
```

每次选择一个控制程序运行。默认 `enable_commands=false`，预览目标点和状态机。
`s` 开始，`r` 在未解锁且尚未开始控制时重新捕获起点，`q` 结束。
预览模式输出 `/px4_experiment/plan_ned` 和 `/px4_experiment/target_ned`，
坐标系为 `px4_local_ned`，Z 朝下。机体静止时锁定起点，目标高度为 `z0-height`。
两种模式均记录 CSV 和参数快照至本工作空间 `output/control_*/`。

```bash
./control_ws/start.sh square -p vertices:=3
./control_ws/start.sh square -p vertices:=5
```

## 控制流程

稳定位置与有效状态 → 等待按 s → 在起点预发送设定值至少 1.1 秒、至少 20 次 →
请求 Offboard → 确认飞控已进入 Offboard → 请求解锁 → 确认已解锁 →
爬升 → 悬停或逐顶点运行 → 请求自动降落 → 确认落地 → 正常上锁 → 结束。

设定值以 20 Hz 发布。未控制的速度、加速度及偏航角速度字段置 NaN。
位置样本必须时间递增，采样时间与接收时间均需新鲜，xy/z 有效且非航位推算。
位置或航向重置、超时、超出范围、命令拒绝会结束当前任务或请求降落。
程序等待飞控的模式和解锁回报，阶段超时后结束任务。
着陆状态必须在请求降落之后更新并连续保持至少一秒，才会发送普通上锁命令。
定位失效或链路中断后的实际处置仍受 PX4 的失控保护与着陆控制条件影响。

当前手持测试桥接的 `disarmed_only=true` 会在解锁后停发视觉位姿。
正式控制前需要结束该桥接实例，按下面的参数启动持续发送模式。
控制程序需要读回桥接参数，确认持续发送已启用；台架参数或无法读取桥接状态时会拒绝开始。

```bash
export ROS_DOMAIN_ID=32
./vins_ws/start_px4_bridge.sh --ros-args \
  --params-file vins_ws/config/d435i/px4.example.yaml \
  -p send_to_px4:=true -p disarmed_only:=false -p ground_pose_continuity:=false
```

示例安装外参来自约 10 cm 后移和 1 cm 高差，实际使用前按本机安装复核。
仿真或拆桨验证完成后，由教师或授权操作员启动实际控制并准备遥控接管。
启用命令的参数如下，按 s 后会请求切换模式和解锁。

```bash
./control_ws/start.sh px4_position_hold_guarded -p enable_commands:=true
./control_ws/start.sh square -p vertices:=4 -p enable_commands:=true
```

| 参数 | 默认值 | 用途 |
| --- | --- | --- |
| target_height_m | 悬停 0.5，轨迹 0.4 | 相对起点高度，米 |
| vertices | 悬停 0，轨迹 4 | 支持 0、3、4、5 |
| leg_length_m | 0.4 | 正多边形边长，米 |
| arrival_tolerance_m | 0.10 | 到点三维距离，米 |
| phase_hold_cycles | 10 | 到点连续控制周期，每周期需要新位置样本 |
| hold_duration_sec | 15.0 | 到达悬停点后持续保持的时长 |
| required_stable_samples | 40 | 起点连续稳定样本数 |
| stable_radius_m | 0.05 | 起点样本相对稳定窗口首样本的距离 |
| required_prearm_setpoints | 20 | 最少预发送次数，同时要求不少于 1.1 秒 |
| max_position_age_sec | 0.30 | 最大位置年龄和接收间隔，秒 |
| phase_timeout_sec | 60.0 | 轨迹与着陆阶段超时，秒 |
| max_horizontal_radius_m | 2.0 | 相对起点的水平范围，米 |
| max_relative_height_m | 1.5 | 相对起点的最高高度，米 |
| target_system | 1 | MAVLink 目标 system ID |
| local_position_topic | /fmu/out/vehicle_local_position_v1 | 本机 PX4 的位置话题 |

起点要求静止速度低于 0.2 m/s、窗口内航向变化不超过 0.1 rad。
本机配套消息为 `px4_msgs release/1.17`，状态使用 `vehicle_status_v1`，
着陆状态使用 `vehicle_land_detected`。换固件时核对消息类型与版本后缀。

## 验证

```bash
source /opt/ros/humble/setup.bash
source vins_ws/build/px4_msgs_overlay/install/local_setup.bash
python3 control_ws/src/px4_hold_test/test/integration.py
```

测试固定使用隔离域 87 和 localhost，启动真实 C++ 可执行文件并模拟 PX4 消息。
覆盖定点和三种多边形、NED 高度与航向、预发送、模式确认、着陆后上锁、
退出、位置超时、估计器重置、遥控接管、重复样本、台架桥接拦截与预览模式。
这些测试验证 ROS 接口和控制流程，动力学仿真与真机动态响应仍需验证。

CSV 每行包含时间、阶段、航段、目标/实际 NED、误差、速度、航向、位置有效性、
消息年龄、飞行模式及解锁状态。PID 对比另保存 QGC 参数基线、实验变量和视频。

实现参考 [PX4 ROS 2 Offboard 示例](https://docs.px4.io/main/en/ros2/offboard_control) 与
[Offboard 模式要求](https://docs.px4.io/main/en/flight_modes/offboard)。

## AprilTag 视觉跟踪

`./start.sh apriltag_follow_pid` 为报告3入口，默认预览；`./start_tuner.sh` 打开 Qt 调参。
配置、机载检测启动和数据分析说明见 [视觉跟踪实验](../docs/APRILTAG_TRACKING.md)。
