# 任务一：PX4 SITL / Gazebo / QGC 悬停与单参数对比

在本机执行课程原悬停控制器，目标相对高度 0.5 m，进入高度容差 0.12 m 后继续观察 20 s，再降落并等待自动上锁。每组基线与修改参数各一轮，默认三组。

唯一人为改变的控制增益：`MPC_Z_VEL_P_ACC`，Iris 默认 4.0 → 4.4（+10%）。该项由本次仿真选定；如果教师指定其他项，应重新实验。`COM_RC_IN_MODE=4`、本地 DDS 设置等在两组完全相同，保留飞控预飞检查。

```bash
cd /home/he/d435i-slam-team
bash simulation/task1/run_task1.sh
```

环境安装目录：`/home/he/px4-sitl-lab`，PX4 v1.17.0、Gazebo Classic 11、ROS 2 Humble、匹配的 px4_msgs。编译控制器需要已有 overlay，Gazebo 插件需要已编译。脚本适用于当前已配置电脑，不会自动从零安装系统依赖。它实际控制仿真机起飞，勿改为实体飞控通信端点。

`ROS_DOMAIN_ID=87`、`ROS_LOCALHOST_ONLY=1`，仿真 UDP 8888（Agent）、14550（QGC），Gazebo 11345；运行前不能有其他 PX4 SITL 或占用同一端口的 Agent。QGC 使用独立配置目录。若已有实体飞控 QGC，请先退出其连接；勿使用本脚本操作实体机。离开实验室时可用 Xvfb 的 DISPLAY=:99，当前已经配置运行。

- `course_hover.cpp`：课程原 `RelativeTakeoffTargetDryRun` 节点及必要的状态、时效、解锁确认修复，与本地 `control_ws/output/course_hover_fixed.cpp` 同源。
- `run_experiment.py`：启动独立 Gazebo/PX4、完整参数备份和读回校验、控制器 PTY 输入、采集轨迹、降落上锁、清理自身进程。途中离开 Offboard 或遥测失效将拒绝该轮。
- `analyze_results.py`：从 CSV / 原始 ULog 计算指标、导出电机输出并作图；只分析有完成标记的轮次。
- `hover.world`：相同动力学与地面模型，增加观察相机视角。
- `capture_views.py`：在 X11/Xvfb 把两个窗口排列、录制；录制依赖界面仍在运行。

运行结束后 PX4 与 Gazebo 退出，无持续悬停。下次启动采用全新 rootfs，不复用修改过的参数。仿真使用模型 GPS/IMU 与 PX4 EKF，不包含 D435i 图像、VINS 或 INS 外部视觉融合验证。

实际结果和报告：`/home/he/px4-sitl-lab/results/task1_final/`。前面的 run1～run4 是调试记录，不能混入最终统计。

结果核对会额外列出 PX4 启动时自动气压计零偏校准差异；它们不是人为调整的控制参数。最终报告已说明该限制。

## 单次悬停观察 QGC

```bash
cd /home/he/d435i-slam-team
bash simulation/task1/run_hover_once.sh
```

只运行一次基线悬停，不调整 PID：目标 0.5 m，进入高度容差后观察 60 s，自动降落上锁。无需在 QGC 手工解锁。可追加 `--hold-seconds 120` 改为观察 120 s。结果仍自动保存并作图；不执行六轮对比校验。请在当前桌面的终端启动，不使用 DISPLAY=:99。

单次入口默认不启动 gzclient 三维窗口，Gazebo gzserver 物理仿真与 PX4 仍正常运行，QGC 可观察响应。追加 `--gui` 开启三维窗口；此选项增加渲染负载。
