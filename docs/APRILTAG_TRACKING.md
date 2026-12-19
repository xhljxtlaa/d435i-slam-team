# 实验报告3：AprilTag 视觉跟踪与三轴 PID

对应桌面 `实验报告3——视觉跟踪报告模版(1).docx`。算法参考 Host_10 原有
`IARC_dev/ros2_ws/src/px4_hold_test/src/apriltag_follow_pid.cpp` 的图像中心伺服，
Qt 界面基于该机原有 `scripts/apriltag_pid_tuner.py` 整理。原文件仍保留在机载原工程中。
新控制入口复用当前悬停/多边形程序的状态机、未解锁稳定检测、桥接参数检查和独占设定值检查。

## 已实现与待实测

- 左红外 `/detections` 与 CameraInfo 输入；筛选 family、ID、hamming、decision margin、时间戳及相机坐标系；拒绝过时或重复检测。
- 从标签四角和实测边长求 PnP 距离，检查正深度、有限数值和重投影误差。
- 三轴 PID、微分低通、积分限幅、速度限幅及围栏限制后的抗积分饱和。
- 默认 `enable_commands=false`，预览进程不创建任何 `/fmu/in/*` 命令发布器。
- 只有按 s 才开始预发送；启用命令后先等待 PX4 确认 Offboard，再请求解锁，确认解锁后发送起飞高度。
- 起飞到位后进入 HOLD；按 f 开始 TRACK，按 p 锁定当前位置回到 HOLD。
- 默认检测过期 0.5 s 后进入 TRACK_LOST_GRACE 并发送零速度，约 1 s 内重获自动恢复；持续丢失转 HOLD，之后重获需再次按 f。
- 位置/状态失效、EKF 坐标重置或手动退出 Offboard 时，本次跟踪任务终止并停止设定值，不自动重启。
- 跟踪入口 q/Ctrl+C 退出并停止设定值；**不代替降落与上锁**。原悬停/多边形入口保留原有 q 请求降落行为。
- Qt 显示三条 NED 曲线，PID 选择为前后/左右/上下；无新鲜控制器回读时禁止调参，断连标红。
- 保存控制 CSV、跟踪 CSV、实际增益回读和最终参数 JSON，提供独立画图程序。

已做软件模拟检查。真实 D435i 图像检测、安装方向、延迟、EKF 链路、跟踪稳定性和 PID 优化需要实测；模拟日志不能作为实验性能数据。

## 启动

机载端接回 D435i 和飞控后，先启动地面链路检查，再运行检测器。两个终端的示例：

```bash
~/d435i_deployed/deploy/host10/start_stack.sh start
# 下面 0.168 必须替换为标签外侧黑色正方形实测边长（米）
~/d435i_deployed/deploy/host10/start_tag_detector.sh 0.168
```

第三个终端启动预览。第一个参数是标签 ID，第二个参数是同一实测边长。

```bash
~/d435i_deployed/deploy/host10/start_tracking.sh 1 0.168
```

观察电脑连接 Host_10 后打开 Qt：

```bash
~/d435i-slam-team/control_ws/start_tuner.sh
```

手持预览 s→HOLD 需要实际本地位置接近预览目标高度；预览不会模拟实际位置运动。
拆桨/仿真检查与操作员准备完成后，真实控制应先结束 ground 链路、退出旧 tmux 会话，
使用 `start_stack.sh start flight` 保持解锁期间视觉定位发送，
再将跟踪入口加 `-p enable_commands:=true`。按 s 才会请求 Offboard 和解锁；按 f 才跟踪。
不得同时运行 square、悬停或其他设定值发布器。

## 误差和坐标

相机朝前，光学 z/x/y 对应机体 FRD 前/右/下。前后误差为 `PnP_z-follow_distance_m`，
左右/上下误差为去死区后的 `du/fx`、`dv/fy`，并非原始像素值。
默认 Kp 为 `[0.45,0.35,0.25]`，Ki 为 `[0,0,0]`，Kd 为 `[0.05,0.04,0.03]`。
速度按按下 f 时锁定的 yaw 转到 NED，保持该航向；与原报告算法一致，未补偿滚转、俯仰和相机安装角。
因此先在小姿态变化、低速条件下验证正向相机的纠偏符号；Host_10 原标定中的 6° 安装俯仰也需要在实测中评估影响。

标签偏右应输出机体向右速度；标签偏上应输出向上速度；标签太远应输出向前速度。
无人机旋转 90° 后，机体前向速度应转到 NED 的 East，不能把 PID 轴误认成 North/East。

## 记录和作图

每次控制日志位于 `control_ws/output/control_*`：

- `control_*.csv`：位置、状态、EKF 有效位和样本年龄；`.params.txt`：启动参数。
- `tracking_*.csv`：检测时间戳、decision margin、hamming、重投影误差、标签中心/距离、三轴误差、速度输出和9个实际增益。
- 速度为限幅、围栏之后的 NED 指令。`v_forward/right/down_mps` 为围栏之前、速度限幅之后的机体指令。
- TRACK 中没有位置目标，Qt 目标位置显示当前点；其重合不能当成跟踪误差为零。

Qt 日志在观察电脑 `control_ws/output/tuning_*`，`gains_readback.jsonl` 记录控制器实际增益；
点击“保存当前回读参数”生成 `final_gains.json`。该文件作为实验记录保存，不会在重启后自动应用。

```bash
python3 ~/d435i_deployed/control_ws/src/px4_hold_test/scripts/plot_tracking.py /实际路径/tracking_XXX.csv
```

图片包含标签误差、受限 NED 速度、NED 位置与状态变化。实验时另保存左红外画面/视频和标签遮挡动作证据。
`~/d435i_deployed/control_ws/record_tracking.sh` 可单独启动 rosbag 录制，保存原始红外图像序列、检测、PID 与 PX4 消息；Ctrl+C 正常结束。默认链路不自动录制。
一次只调一个轴的一个增益，保持相同标签动作；先调 Kp、再 Kd，有稳定偏差时再少量加 Ki。
不得用 QGC 的 PX4 底层 PID 替代本实验三轴视觉 PID。

## 隔离软件验证

只在 domain 87、localhost 模拟 PX4，禁止与真实飞控共域：

```bash
source ~/d435i_deployed/deploy/host10/setup.bash
python3 ~/d435i_deployed/control_ws/src/px4_hold_test/test/integration.py
python3 ~/d435i_deployed/control_ws/src/px4_hold_test/test/tracking_integration.py
```

前者覆盖原控制入口；后者运行真实 C++ 跟踪入口，验证预发送/模式/解锁顺序、PnP 合成输入、
方向、丢标、重新捕获、暂停、参数回读、失效停止、手动接管、默认预览与 ground 桥接拒绝。
