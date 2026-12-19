# SLAM 轨迹与场景重建数据

正常启动 ORB-SLAM3、VINS-Fusion 或 RTAB-Map 时，`start.sh` 自动录制。ORB-SLAM3 和 VINS-Fusion 请重启各自的 `start_camera.sh` 以启用彩色图和观测点云。VINS-Fusion 还需重新运行 `./vins_ws/build.sh`，以发布与当前红外帧对应的估计位姿。RTAB-Map 复用外部 D435i 驱动时，驱动也需开启 `pointcloud.enable`、彩色图和对齐深度。

按一次 `Ctrl+C` 正常结束，等待录制器写完缓存。`bag/` 和 `capture.json` 与算法原有输出放在同一次运行目录中。

| 方法 | 运行目录 | 录制的主要 SLAM 数据 |
| --- | --- | --- |
| ORB-SLAM3，支持 `rgbd` 与 `rgbd_imu` | `orb3_ws/logs/run_*/` | 相机位姿、轨迹分段、跟踪和 IMU 状态、稀疏地图 |
| VINS-Fusion | `vins_ws/output/run_*/` | 当前红外相机位姿、机体里程计、重置状态、特征点和关键帧 |
| RTAB-Map | `rtabmap_ws/output/run_*/` | RGB-D 里程计、优化轨迹、位姿图和地图点云，原有 `rtabmap.db` 同目录保存 |

rosbag 保存原始 ROS 消息，保留相机的每路时间戳、内参、静态外参和点云坐标系。初始化和跟踪丢失时也持续保存传感器消息。`capture.json` 列出话题消息数和缺项。`complete` 表示录制器正常退出且必要话题有消息，逐帧覆盖率可在导出后查看。

录制使用 ROS 2 Humble 的 `ros2 bag record` 和 SQLite3。观测点云和图像以原始分辨率录制，每分钟可达数 GB。用 `SLAM_RECORD=false ./vins_ws/start.sh` 等命令可临时关闭本轮录制，RTAB-Map 也支持 `record:=false`。

## 导出

```bash
source /opt/ros/humble/setup.bash
python3 scripts/export_slam.py /本轮输出目录
```

脚本依赖 ROS 2 的 `rosbag2_py`、`cv_bridge`、`tf2_geometry_msgs` 和 Python 的 OpenCV、NumPy。它默认创建 `reconstruction/`，也可用 `--output` 指定新的导出目录。

- `rgb/` 和 `tracking_ir/` 保存彩色和左红外 PNG。RTAB-Map 直接使用彩色图跟踪。
- `depth_raw/` 保存深度相机坐标系中的深度。RTAB-Map 另有 `depth_aligned/`，与彩色图使用同一光学坐标系。16 位 PNG 的单位是毫米，零表示无测量。浮点深度若有则写为米单位的 `.npy`。
- `cloud/` 保存 D435i 按帧观测到的 PLY，含有颜色时保留 RGB。点坐标以米计，坐标系由 `frames.csv` 的 `cloud_frame` 标明。
- `frames.csv` 每行对应一张彩色图，附带深度、观测点云、标定编号和估计位姿。传感器消息按原始时间戳配对，最大容差为 20 ms。位姿按对应的跟踪帧时间戳匹配，缺失的列留空。
- `tracking_poses.csv` 保存估计器的有效原始位姿。`calibration.json` 保存相机内参、畸变、静态 TF，以及各项逐帧匹配数。

用作 3DGS 输入时，可从 `frames.csv` 选取同一 `world_frame` 和 `segment` 内同时有 RGB 标定和位姿的帧。该表的平移和 `qx,qy,qz,qw` 表示彩色光学相机到世界的变换，光学轴为右、下、前。按训练器要求转换坐标轴、图像畸变和位姿格式。原始深度和点云可用 `calibration.json` 里的静态外参转换到彩色相机系。

导出表使用在线估计。RTAB-Map 的回环优化轨迹还可从 `rtabmap.db` 导出，方法见 [RTAB-Map 运行说明](../rtabmap_ws/README.md)。ORB-SLAM3 的优化轨迹和关键帧仍在同一运行目录。
