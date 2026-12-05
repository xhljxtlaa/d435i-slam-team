# D435i VINS-Fusion 接入 ArduPilot

桥接订阅 VINS-Fusion 的 `/odometry`，将 D435i IMU 位姿换算为飞控机体位姿，再经 MAVLink 2 `ODOMETRY` 交给 ArduPilot EKF3。采样时间、机体与世界坐标和轨迹重置的处理参考用户提供的文章。ArduPilot 的传输接口使用 MAVLink 2。 [参考文章](https://blog.csdn.net/sinat_16643223/article/details/161806318) [ArduPilot 外部导航](https://ardupilot.org/dev/docs/mavlink-nongps-position-estimation.html)

## 安装与预览

以下命令在仓库根目录执行。ROS 2 Humble、NumPy 和 SciPy 沿用本机环境。串口或网络发送需要 pymavlink，串口还需要 pyserial。

```bash
/usr/bin/python3 -m pip install --target vins_ws/build/ardupilot_python \
  'pymavlink==2.4.50' 'pyserial==3.5'
cp vins_ws/config/d435i/ardupilot.example.yaml /tmp/ardupilot_mount.yaml
```

示例配置只用于预览，假设 D435i 平装朝前且两原点重合。按实际安装填写这三个值。

| 参数 | 含义 |
| --- | --- |
| `fcu_position_imu_m` | 从 D435i IMU 原点指向飞控机体原点的向量，以 VINS 的 D435i IMU 光学轴表示，单位米 |
| `fcu_to_imu_q_xyzw` | 将飞控机体 FRD 中的向量旋转到 D435i IMU 光学系的单位四元数，依次为 `x,y,z,w` |
| `world_yaw_offset_deg` | VINS 世界系转为 Z 朝下后绕正 Z 轴施加的固定偏航，单位度。若用罗盘航向，需将视觉水平轴与 EKF 水平轴对齐 |

例如，D435i 朝前平装且其 IMU 原点比飞控机体原点正前方 8 cm 时，`fcu_position_imu_m` 为 `[0.0, 0.0, -0.08]`。这个向量表达的是从 D435i IMU 指向飞控机体原点的方向。

分别启动相机、VINS 和桥接。启动桥接前保持 `connection` 为空可在 ROS 中预览。

```bash
./vins_ws/start_camera.sh
```

```bash
./vins_ws/start.sh
```

```bash
./vins_ws/start_ardupilot_bridge.sh --ros-args --params-file /tmp/ardupilot_mount.yaml
```

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /vins/ardupilot/body_odometry --once
ros2 topic hz /vins/ardupilot/body_odometry
```

在台架上举高设备，转换后 Z 应减小。检查机体向前、向右移动和转向时，输出与安装方向及选定的世界偏航一致。ArduPilot 建议外部导航消息至少达到 4 Hz。 [ArduPilot 外部导航](https://ardupilot.org/dev/docs/mavlink-nongps-position-estimation.html)

## 台架连接飞控

USB 连接可用 `ls -l /dev/serial/by-id/` 对照设备名。使用 TELEM 接口时，按飞控型号的引脚和电平说明接线，所选串口的 `SERIALn_PROTOCOL` 设为 `2`，波特率与桥接一致。桥接示例为 115200。串口交给单个 MAVLink 进程，地面站可通过另一接口或 MAVLink 路由器接入。 [ArduPilot 串口参数](https://ardupilot.org/copter/docs/common-serial-options.html)

```bash
./vins_ws/start_ardupilot_bridge.sh --ros-args --params-file /tmp/ardupilot_mount.yaml \
  -p connection:=/dev/serial/by-id/实际设备名 -p baud:=115200 -p system_id:=1
```

也支持给 SITL 的 `tcp:127.0.0.1:5760` 和专用 MAVLink 网络端点 `udpin:IP:PORT`、`udpout:IP:PORT`。`system_id` 填本机飞控的 MAVLink SYSID。收到对应 ArduPilot 的心跳后才开始发送，心跳超时会暂停。桥接发布机载组件 HEARTBEAT 和视觉 ODOMETRY。

对带 EKF3 和 Visual Odometry 的固件，可在台架上核对以下参数再测试融合。

- `VISO_TYPE=1` 选择通用 MAVLink 后端。外参已在桥接中处理，`VISO_POS_X/Y/Z` 使用零，`VISO_SCALE` 使用 1。VINS 当前输出的质量和协方差为未知，`VISO_QUAL_MIN=0` 接受这类样本，由 `VISO_POS_M_NSE` 和 `VISO_YAW_M_NSE` 提供噪声下限。 [ArduPilot MAVLink 后端源码](https://github.com/ArduPilot/ardupilot/blob/Copter-4.6.3/libraries/AP_VisualOdom/AP_VisualOdom_MAV.cpp) [Visual Odometry 参数](https://github.com/ArduPilot/ardupilot/blob/Copter-4.6.3/libraries/AP_VisualOdom/AP_VisualOdom.cpp)
- `EK3_SRC1_POSXY=6` 使用 ExternalNav 水平位置。`EK3_SRC1_VELXY=0`、`EK3_SRC1_VELZ=0` 适用于当前仅提供位姿的桥接。首次台架可保留气压高度和罗盘航向，切换融合源前核对视觉坐标轴、飞控实际使用的源集和安装外参。无 GPS 时按飞控文档设置真实 EKF 原点。 [EKF 源选择](https://ardupilot.org/copter/docs/common-ekf-sources.html) [ArduPilot 外部导航](https://ardupilot.org/dev/docs/mavlink-nongps-position-estimation.html)
- 在飞控日志 `VISP` 中核对收到的位置、角度和重置计数，再检查 EKF 状态和融合源。ROS 的 `/vins/ardupilot/sent_odometry` 表示已经交给 MAVLink 连接，飞控侧接收以飞控日志为准。

桥接沿用图像采样时间并换算为微秒，默认跳过超过 250 ms 或重复的样本。位姿源唯一时才输出。重置、位姿源重启或断流超过 500 ms 后，等待连续五个有效样本。只有重置或位姿源重启会在恢复时递增 `reset_counter`。启动桥接后，同轮 VINS rosbag 会记录预览位姿、交给 MAVLink 的位姿和重置计数。 [MAVLink ODOMETRY](https://mavlink.io/en/messages/common.html#ODOMETRY)
