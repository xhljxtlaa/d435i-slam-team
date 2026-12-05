# D435i VINS-Fusion 接入 PX4

本机飞控的串口会话已确认使用 uXRCE-DDS 和 DDS 域 `32`。CH340 串口为 `/dev/ttyUSB0`，波特率为 `921600`。飞控在 `/fmu/in/vehicle_visual_odometry` 订阅 `px4_msgs/msg/VehicleOdometry`。桥接按这条链路处理 VINS 位姿。 [参考文章](https://blog.csdn.net/sinat_16643223/article/details/161806318) [PX4 uXRCE-DDS](https://docs.px4.io/v1.17/en/middleware/uxrce_dds)

## 启动

以下命令在仓库根目录执行。Agent 和 ROS 2 消息包已在本机构建，换机安装方法见下文。启动相机、VINS、桥接的终端都设置 `ROS_DOMAIN_ID=32`，与飞控的 DDS 域一致。

```bash
./vins_ws/start_px4_agent.sh /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 921600
```

在相机终端启动 D435i。

```bash
export ROS_DOMAIN_ID=32
./vins_ws/start_camera.sh
```

在 VINS 终端加载消息包，使 rosbag 同时保存 PX4 原始消息。

```bash
export ROS_DOMAIN_ID=32
source /opt/ros/humble/setup.bash
source vins_ws/build/px4_msgs_overlay/install/local_setup.bash
./vins_ws/start.sh
```

在桥接终端用示例文件预览。按当前安装描述，D435i 镜头/红外光轴水平指向机头前方，摄像头顶部朝无人机顶部（镜头不朝天空）。此姿态下相机光学坐标为右、下、前；机体 FRD 的前、右、下单位向量在相机光学系中分别为 `(0,0,1)`、`(1,0,0)`、`(0,1,0)`。平移暂按提供的估算设置为 `[0.0, 0.01, -0.10]` 米（飞控比相机低约 1 cm、靠后约 10 cm，左右对齐）；启用发送前建议用尺复核相机 IMU 原点到飞控参考原点的偏移。

```bash
export ROS_DOMAIN_ID=32
./vins_ws/start_px4_bridge.sh --ros-args --params-file vins_ws/config/d435i/px4.example.yaml
```

填写实测外参后，使用这份配置启用发送。

```bash
./vins_ws/start_px4_bridge.sh --ros-args --params-file /实际配置/px4_mount.yaml -p send_to_px4:=true
```

## 位姿和台架验证

- `fcu_position_imu_m` 是从 D435i IMU 原点指向 PX4 机体参考原点的偏移，以 D435i IMU 光学轴表示，单位米。相机在机头、飞控在机体中心，且镜头光轴水平朝前、摄像头顶部朝上的安装可用示例旋转；若相机 IMU 原点比飞控中心靠前距离 `d`，偏移形式为 `[0.0, 0.0, -d]`。当前值 `[0.0, 0.01, -0.10]` 米来自用户提供的约数，应在启用发送前复核。
- `world_yaw_offset_deg` 是将 VINS 世界系转为 Z 朝下后施加的固定航向。位姿发布为 `POSE_FRAME_FRD`，世界航向可有固定偏移。检查前后、左右和上下移动时的对应方向，上移应使 Z 减小。 [PX4 外部视觉坐标系](https://docs.px4.io/main/en/ros/external_position_estimation)
- 桥接使用图像采样时间作为 `timestamp_sample`，发送时的主机时间作为 `timestamp`，由 DDS Client 转到飞控时间。消息格式哈希、PX4 DDS 时钟和有效 VINS 位姿都满足时才发位姿。超时和重复帧会跳过，估计重置或 VINS 源重启后恢复时递增 `reset_counter`。 [PX4 uXRCE-DDS 时间同步](https://docs.px4.io/v1.17/en/middleware/uxrce_dds)
- `/vins/px4/body_odometry` 可预览转换后的位姿，`/vins/px4/sent_odometry` 和 `/vins/px4/reset_counter` 可查发送状态。这些话题会进入 VINS rosbag。实机收到消息可在飞控控制台用 `listener vehicle_visual_odometry` 验证，EKF2 是否融合可检查 `estimator_status_flags` 的视觉辅助状态。
- 当前发送位姿，速度字段为未知。台架首先检查水平视觉位置，`EKF2_EV_CTRL` 的 bit 0 对应水平位置，bit 2 对应速度。若发出的位置已由桥接换算到设定的 EKF 机体原点，`EKF2_EV_POS_X/Y/Z` 应与该参考点一致，避免重复应用相机偏移。按实测延迟和噪声设置 `EKF2_EV_DELAY` 与视觉噪声参数。 [PX4 EKF2 参数](https://docs.px4.io/v1.17/en/advanced_config/parameter_reference#ekf2_ev_ctrl)

## 手持测试实时观测

在相机、VINS、PX4 Agent 和桥接已启动后，从仓库根目录分别打开监控终端和 RViz。

```bash
./vins_ws/start_px4_observer.sh
```

```bash
./vins_ws/view_px4.sh
```

`view_px4.sh` 默认在 ROS 域 `32` 打开 3D 轨迹配置。普通 `rviz2` 继承启动终端的 `ROS_DOMAIN_ID`，未设置时使用域 `0`，因此看不到域 `32` 的话题。两条 `Path` 由观测节点发布，查看时也要运行 `start_px4_observer.sh`。

手持测试需要用下面的桥接实例替换预览实例。`disarmed_only` 在飞控解锁或未解锁状态消息超时后暂停发送，本机使用 `/fmu/out/vehicle_status_v1`。

```bash
export ROS_DOMAIN_ID=32
./vins_ws/start_px4_bridge.sh --ros-args \
  --params-file vins_ws/config/d435i/px4.example.yaml \
  -p send_to_px4:=true -p disarmed_only:=true -p ground_pose_continuity:=true
```

- 红线 `/px4/path` 使用飞控融合后的本地位置。监控节点兼容 `/fmu/out/vehicle_local_position` 和当前 Mini6C 的 `_v1` 话题，将位置 `(北, 东, 下)` 映射为 `(东, 北, 上)`。节点只绘制 `xy_valid` 和 `z_valid` 都为真的样本。
- 蓝线 `/vins/path_enu` 使用桥接换算到飞控机体原点的 VINS 位姿。两条线都发布到 `flight_enu`。短时中断时保留最后一段，恢复时把旧段变淡，新的轨迹段单独显示。VINS 重置本身只让蓝线分段，红线按 PX4 的本地位置状态和重置幅度判断。重合比较以 VINS 和 EKF2 使用相同原点及航向为前提。 [PX4 坐标系说明](https://docs.px4.io/main/en/ros/external_position_estimation#reference-frames)
- 终端每秒显示 `/fmu/in/vehicle_visual_odometry` 在 ROS 侧的发送频率、`xy_valid`、`z_valid` 和视觉融合状态。相机 USB 速率每 100 ms 检查一次。低于 `5000 Mb/s` 或枚举消失时，终端另起一行标红报警。观测节点可与桥接的预览和发送模式一起使用。

台架选项 `ground_pose_continuity` 在 VINS 重置后等待有效位姿。若 2 秒内有可信且时间相差不超过 120 ms 的 PX4 本地位姿，桥接用固定的平移和航向变换对齐新段，并保留 `reset_counter` 通知。

若原坐标无法对齐，桥接等待 PX4 回传水平定位失效、各项视觉融合关闭，并确认新的 VINS 位姿在至少 400 ms 内保持连续。满足这些条件后，桥接递增 `reset_counter`，以独立的新段恢复发送。未声明的突跳使用同样的恢复条件。RViz 会保留旧段，断开两段之间的连线。新旧段的坐标可能不同。 [参考文章](https://blog.csdn.net/sinat_16643223/article/details/161806318)

## 换机时构建依赖

本机使用 ROS 2 Humble 的 Fast DDS 构建 Agent 2.4.2，PX4 的两个消息格式已通过实机哈希校验。此处使用的 `px4_msgs` 分支为 `release/1.17`。 [PX4 消息与固件兼容说明](https://github.com/PX4/px4_msgs)

```bash
source /opt/ros/humble/setup.bash
mkdir -p vins_ws/build/px4_msgs_overlay/src
git clone --branch v2.4.2 --depth 1 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git \
  vins_ws/build/ardupilot_agent_src
cmake -S vins_ws/build/ardupilot_agent_src -B vins_ws/build/ardupilot_agent \
  -DCMAKE_BUILD_TYPE=Release -DUAGENT_SUPERBUILD=OFF \
  -DUAGENT_USE_SYSTEM_FASTDDS=ON -DUAGENT_USE_SYSTEM_FASTCDR=ON \
  -DUAGENT_USE_SYSTEM_LOGGER=ON -DUAGENT_P2P_PROFILE=OFF -DUAGENT_SOCKETCAN_PROFILE=OFF
cmake --build vins_ws/build/ardupilot_agent --parallel 4
git clone --branch release/1.17 --depth 1 https://github.com/PX4/px4_msgs.git \
  vins_ws/build/px4_msgs_overlay/src/px4_msgs
(cd vins_ws/build/px4_msgs_overlay && colcon build --packages-select px4_msgs)
```

若 Agent 已在系统路径中，`start_px4_agent.sh` 可直接使用。使用其它消息工作区时，将 `PX4_MSGS_SETUP` 指向对应的 `local_setup.bash`。
