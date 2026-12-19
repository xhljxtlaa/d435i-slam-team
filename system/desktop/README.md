# 实验电脑桌面入口
这些桌面文件和启动器来自实验笔记本，路径按 `/home/he/d435i-slam-team` 配置。
在相同路径的电脑上，将 `launchers/` 中的文件安装到 `~/.local/bin/`，
将 `compare.rviz` 放到 `~/.config/d435i-rviz/`，再将桌面文件复制到桌面。
其他电脑使用前需调整路径、ROS 环境和 USB 串口的 `by-path` 路径。

- 本机融合入口运行相机、VINS、串口 Agent 和未解锁时的视觉桥接。
- 轨迹入口可独立观察本机或 Host10 的 ROS 域 32 数据。
- 悬停仿真入口运行单次 PX4 SITL，打开 Gazebo 三维窗口和 QGC。
