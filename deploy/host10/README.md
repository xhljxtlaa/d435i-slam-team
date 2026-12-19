# Host_10 课程实验入口

INS→PX4 融合继续使用部署版本的 Agent、D435i、VINS 与视觉定位桥接。接回 D435i 和飞控遥测线后，用下面的入口检查地面定位链路。

```bash
~/d435i_deployed/deploy/host10/start_stack.sh start
~/d435i_deployed/deploy/host10/start_stack.sh status
~/d435i_deployed/deploy/host10/start_stack.sh stop
```

课程控制、AprilTag 跟踪和调参使用 `~/d435i_vins_px4_uav` 中的原版程序。操作与退出方式以课程指导书为准。原版没有我们改写版的预览开关，正方形入口的 `q` 会请求上锁。

- 定点悬停入口为 `start_control.sh px4_position_hold_guarded`。
- 正方形入口为 `start_control.sh square`。
- 按课程步骤单独启动检测器，入口为 `start_tag_detector.sh 标签实测边长米`。
- 跟踪入口为 `start_tracking.sh 标签ID 标签实测边长米`，执行课程原版 `apriltag_follow_pid`。
- 机载 Qt 调参入口为 `start_tuner.sh`，执行原仓库的 Python 界面，需要图形会话。

定位融合栈与原仓库的一键启动脚本都包含定位链路，同一台飞机只启动一套。改写版控制源码和模拟测试仍在部署版本的 control_ws 中供对照。
