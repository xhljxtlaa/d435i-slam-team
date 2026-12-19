"""Record the sensor and estimator topics for one D435i SLAM run."""

import argparse
import json
from pathlib import Path
import sys

CAMERA = "/camera/camera/"
RGB = CAMERA + "color/image_raw"
RGB_INFO = CAMERA + "color/camera_info"
IR = CAMERA + "infra1/image_rect_raw"
IR_INFO = CAMERA + "infra1/camera_info"
DEPTH = CAMERA + "depth/image_rect_raw"
DEPTH_INFO = CAMERA + "depth/camera_info"
ALIGNED_DEPTH = CAMERA + "aligned_depth_to_color/image_raw"
ALIGNED_INFO = CAMERA + "aligned_depth_to_color/camera_info"
CLOUD = CAMERA + "depth/color/points"
POSE = {
    "orb3": "/orb3/pose",
    "vins": "/vins/current_camera_pose",
    "rtabmap": "/rtabmap/odom",
}
PATH = {"orb3": "/orb3/path", "vins": "/path", "rtabmap": "/rtabmap/mapPath"}


def recording_action(method, run):
    import yaml
    from ament_index_python.packages import PackageNotFoundError, get_package_prefix
    from launch.actions import EmitEvent, ExecuteProcess
    from launch.events import Shutdown
    from launch.logging import get_logger

    bag = run / "bag"
    manifest = run / "capture.json"
    required = [RGB, RGB_INFO, CLOUD, "/tf_static", POSE[method]]
    common = ["/tf", DEPTH, DEPTH_INFO, PATH[method]]
    if method == "rtabmap":
        required += [ALIGNED_DEPTH]
        extra = [ALIGNED_INFO, "/rtabmap/odom_info", "/rtabmap/mapGraph", "/rtabmap/cloud_map"]
    else:
        required += [IR, IR_INFO, DEPTH, DEPTH_INFO]
        extra = [CAMERA + "imu"]
        if method == "orb3":
            extra += ["/orb3/tracking_state", "/orb3/imu_initialized",
                      "/orb3/trajectory_segment", "/orb3/map_points", "/orb3/depth_points"]
        else:
            extra += ["/odometry", "/camera_pose", "/point_cloud", "/keyframe_pose",
                      "/keyframe_point", "/vins_estimator_reset", "/vins_restart",
                      "/vins/ardupilot/body_odometry",
                      "/vins/ardupilot/sent_odometry", "/vins/ardupilot/reset_counter",
                      "/vins/px4/body_odometry", "/vins/px4/sent_odometry",
                      "/vins/px4/reset_counter"]
            try:
                get_package_prefix("px4_msgs")
            except PackageNotFoundError:
                pass
            else:
                extra += ["/fmu/in/vehicle_visual_odometry", "/fmu/out/timesync_status"]
    topics = list(dict.fromkeys(required + common + extra))
    report = {"method": method, "status": "recording", "required_topics": required}

    def save_report():
        temporary = manifest.with_suffix(".tmp")
        temporary.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        temporary.replace(manifest)

    def finished(event, context):
        logger = get_logger("slam_recording")
        failed = event.returncode != 0
        try:
            metadata = yaml.safe_load((bag / "metadata.yaml").read_text(encoding="utf-8"))
            entries = metadata["rosbag2_bagfile_information"]["topics_with_message_count"]
            counts = {entry["topic_metadata"]["name"]: entry["message_count"] for entry in entries}
            missing = [topic for topic in required if counts.get(topic, 0) == 0]
            report.update(status="incomplete" if missing or failed else "complete",
                          topic_message_counts=counts, missing_topics=missing)
            if missing:
                logger.warning("录制缺少消息 " + ", ".join(missing))
        except (OSError, KeyError, TypeError, yaml.YAMLError) as error:
            report.update(status="incomplete", metadata_error=str(error))
        report["recorder_exit_code"] = event.returncode
        try:
            save_report()
        except OSError as error:
            logger.error(f"无法更新采集报告 {manifest} · {error}")
        if report["status"] == "complete":
            logger.info(f"录制已保存至 {bag}")
        else:
            logger.warning(f"录制未完整结束，详见 {manifest}")
        if not context.is_shutdown:
            logger.error("录制器提前退出")
            return [EmitEvent(event=Shutdown(reason="SLAM recorder exited"))]
        return []

    save_report()
    return ExecuteProcess(
        cmd=["ros2", "bag", "record", "--storage", "sqlite3", "--polling-interval", "100",
             "--max-bag-size", "1073741824", "--max-cache-size", "134217728",
             "--node-name", f"{method}_slam_recorder", "--output", str(bag), *topics],
        name=f"{method}_slam_recorder", output="screen", on_exit=finished,
        sigterm_timeout="20",
    )


def generate_launch_description():
    from launch import LaunchDescription
    from launch.actions import OpaqueFunction
    from launch.substitutions import LaunchConfiguration

    def start_recording(context):
        run = Path(LaunchConfiguration("capture_run").perform(context))
        return [recording_action("rtabmap", run)]

    return LaunchDescription([OpaqueFunction(function=start_recording)])


def main():
    from ament_index_python.packages import PackageNotFoundError
    from launch import LaunchDescription, LaunchService
    from launch.actions import EmitEvent, ExecuteProcess
    from launch.events import Shutdown
    from ros2run.api import MultipleExecutables, get_executable_path

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("method", choices=("orb3", "vins"))
    parser.add_argument("run", type=Path)
    parser.add_argument("package")
    parser.add_argument("executable")
    parser.add_argument("arguments", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    try:
        executable = get_executable_path(package_name=args.package, executable_name=args.executable)
    except (PackageNotFoundError, MultipleExecutables) as error:
        parser.error(str(error))
    if executable is None:
        parser.error(f"找不到 {args.package}/{args.executable}")

    exit_code = 0

    def estimator_exited(event, context):
        nonlocal exit_code
        if not context.is_shutdown:
            exit_code = event.returncode
            return [EmitEvent(event=Shutdown(reason="SLAM estimator exited"))]
        return []

    recorder = recording_action(args.method, args.run)
    estimator = ExecuteProcess(cmd=[executable, *args.arguments], output="screen", on_exit=estimator_exited,
                               sigterm_timeout="20")
    service = LaunchService(noninteractive=not sys.stdin.isatty())
    service.include_launch_description(LaunchDescription([recorder, estimator]))
    print(f"录制目录 {args.run / 'bag'}", flush=True)
    result = service.run()
    report = json.loads((args.run / "capture.json").read_text(encoding="utf-8"))
    return result or exit_code or (report.get("recorder_exit_code", 1) != 0)


if __name__ == "__main__":
    raise SystemExit(main())
