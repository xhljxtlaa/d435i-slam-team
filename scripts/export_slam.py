"""Export a D435i SLAM recording to images, PLY and timestamped CSV files."""

import argparse
from bisect import bisect_left, bisect_right
from collections import defaultdict
import csv
from dataclasses import dataclass
from decimal import Decimal, InvalidOperation
import json
import math
from pathlib import Path

import cv2
import numpy as np
import rosbag2_py
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose, TransformStamped
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import PointField
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformException

from slam_recording import (ALIGNED_DEPTH, ALIGNED_INFO, CLOUD, DEPTH, DEPTH_INFO, IR,
                            IR_INFO, PATH, POSE, RGB, RGB_INFO)

SENSOR_SLOP_NS = 20_000_000
CAMERA_INFO_TOPICS = (RGB_INFO, IR_INFO, DEPTH_INFO, ALIGNED_INFO)
POSE_FIELDS = ("x", "y", "z", "qx", "qy", "qz", "qw")


@dataclass
class Sample:
    stamp: int
    received: int
    frame: str
    value: object


class TimeIndex:
    def __init__(self, samples):
        self.samples = sorted(samples, key=lambda sample: sample.stamp)
        self.stamps = [sample.stamp for sample in self.samples]

    def nearest(self, stamp, received, tolerance, frame=None):
        first = bisect_left(self.stamps, stamp - tolerance)
        last = bisect_right(self.stamps, stamp + tolerance)
        candidates = (sample for sample in self.samples[first:last]
                      if frame is None or sample.frame == frame)
        return min(candidates, default=None,
                   key=lambda sample: (abs(sample.stamp - stamp), abs(sample.received - received)))


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def save_image(path, msg, topic, bridge):
    image = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8" if topic == RGB else "passthrough")
    if topic in (DEPTH, ALIGNED_DEPTH):
        if msg.encoding == "32FC1":
            path = path.with_suffix(".npy")
            np.save(path, image.astype(np.float32, copy=False), allow_pickle=False)
            return path
        if msg.encoding != "16UC1":
            raise ValueError(f"Unsupported depth encoding {msg.encoding}")
    path = path.with_suffix(".png")
    if not cv2.imwrite(str(path), image, [cv2.IMWRITE_PNG_COMPRESSION, 1]):
        raise OSError(f"Unable to write {path}")
    return path


def save_cloud(path, msg):
    fields = {field.name: field for field in msg.fields}
    endian = ">" if msg.is_bigendian else "<"
    xyz = ("x", "y", "z")
    float_types = {PointField.FLOAT32: "f4", PointField.FLOAT64: "f8"}
    color = next((name for name in ("rgb", "rgba") if name in fields), None)
    names = (*xyz, color) if color else xyz
    formats = [endian + float_types[fields[name].datatype] for name in xyz]
    if color:
        formats.append(endian + "u4")  # PointCloud2 packs RGB into four bytes.
    dtype = np.dtype({"names": names, "formats": formats, "itemsize": msg.point_step,
                      "offsets": [fields[name].offset for name in names]})
    source = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                        strides=(msg.row_step, msg.point_step))
    valid = np.isfinite(source["x"]) & np.isfinite(source["y"]) & np.isfinite(source["z"])
    valid &= source["z"] > 0
    source = source[valid]
    channels = ("red", "green", "blue") if color else ()
    vertices = np.empty(len(source),
                        dtype=[(name, "<f4") for name in xyz] + [(name, "u1") for name in channels])
    for name in xyz:
        vertices[name] = source[name]
    for name, shift in zip(channels, (16, 8, 0)):
        vertices[name] = (source[color] >> shift) & 255
    header = ["ply", "format binary_little_endian 1.0", f"element vertex {len(vertices)}",
              *(f"property float {name}" for name in xyz),
              *(f"property uchar {name}" for name in channels), "end_header", ""]
    with path.open("wb") as stream:
        stream.write("\n".join(header).encode("ascii"))
        vertices.tofile(stream)
    return path


def pose_values(pose):
    p, q = pose.position, pose.orientation
    return (p.x, p.y, p.z, q.x, q.y, q.z, q.w)


def valid_pose(pose):
    values = pose_values(pose)
    return all(map(math.isfinite, values)) and math.isclose(math.hypot(*values[3:]), 1, abs_tol=1e-3)


def color_pose(sample, source_frame, color_frame, transforms):
    pose, _ = sample.value
    if source_frame == color_frame:
        return pose
    try:
        extrinsics = transforms.lookup_transform_core(source_frame, color_frame, Time())
    except TransformException:
        return None
    world_from_source = TransformStamped()
    world_from_source.transform.translation.x = pose.position.x
    world_from_source.transform.translation.y = pose.position.y
    world_from_source.transform.translation.z = pose.position.z
    world_from_source.transform.rotation = pose.orientation
    source_from_color = Pose()
    source_from_color.position.x = extrinsics.transform.translation.x
    source_from_color.position.y = extrinsics.transform.translation.y
    source_from_color.position.z = extrinsics.transform.translation.z
    source_from_color.orientation = extrinsics.transform.rotation
    return do_transform_pose(source_from_color, world_from_source)


def read_recording(bag, output, method):
    stream_dirs = {RGB: "rgb", DEPTH: "depth_raw", ALIGNED_DEPTH: "depth_aligned", CLOUD: "cloud"}
    if method != "rtabmap":
        stream_dirs[IR] = "tracking_ir"
    for name in stream_dirs.values():
        (output / name).mkdir()

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("", ""))
    selected = set(stream_dirs) | set(CAMERA_INFO_TOPICS) | {POSE[method], PATH[method], "/tf_static"}
    types = {topic.name: get_message(topic.type) for topic in reader.get_all_topics_and_types()
             if topic.name in selected}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    bridge = CvBridge()
    samples = defaultdict(list)
    calibrations = {}
    calibration_ids = {}
    static_tf = {}
    resets = set()
    last_rtabmap_identity = True
    while reader.has_next():
        topic, raw, received = reader.read_next()
        if topic not in types:
            continue
        msg = deserialize_message(raw, types[topic])
        if topic == "/tf_static":
            static_tf.update((tf.child_frame_id, tf) for tf in msg.transforms)
            continue

        stamp = stamp_ns(msg.header)
        frame = msg.header.frame_id
        if topic in stream_dirs:
            stem = output / stream_dirs[topic] / f"{stamp}_{len(samples[topic]):08d}"
            path = (save_cloud(stem.with_suffix(".ply"), msg) if topic == CLOUD
                    else save_image(stem, msg, topic, bridge))
            value = str(path.relative_to(output))
        elif topic in CAMERA_INFO_TOPICS:
            info = message_to_ordereddict(msg)
            del info["header"]
            info.update(topic=topic, frame_id=frame)
            key = json.dumps(info, sort_keys=True)
            value = calibration_ids.setdefault(key, str(len(calibration_ids)))
            calibrations[value] = info
        elif topic == POSE[method]:
            if method == "rtabmap":
                pose, child = msg.pose.pose, msg.child_frame_id
            else:
                pose, child = msg.pose, "camera_infra1_optical_frame"
            if not frame or not valid_pose(pose):
                continue
            if method == "rtabmap":
                # RTAB-Map detects a new map on a return to identity or a valid high-variance pose.
                values = pose_values(pose)
                identity = not any(values[:6]) and abs(values[6]) == 1.0
                high_variance = min(msg.pose.covariance[0], msg.twist.covariance[0]) >= 9999
                if not last_rtabmap_identity and (identity or high_variance):
                    resets.add(stamp)
                last_rtabmap_identity = identity
            value = (pose, child)
        else:
            if method != "rtabmap" and not msg.poses:
                resets.add(stamp)
            continue
        samples[topic].append(Sample(stamp, received, frame, value))
    return samples, calibrations, static_tf, sorted(resets)


def orb3_reset_times(run, samples, path_resets):
    trajectory = run / "camera_pose.tum"
    if not trajectory.is_file():
        return path_resets
    # The native trajectory also keeps resets when the path publisher replaces
    # its empty snapshot with a new pose before the recorder sees it.
    image_times = TimeIndex(samples[IR])
    resets = set(path_resets)
    with trajectory.open(encoding="utf-8") as stream:
        for line in stream:
            if not line.startswith("# segment "):
                continue
            try:
                stamp = int(Decimal(line.split()[4]) * 1_000_000_000)
            except (IndexError, InvalidOperation, ValueError):
                continue
            first = bisect_left(path_resets, stamp - 1_000)
            if first < len(path_resets) and path_resets[first] <= stamp + 1_000:
                continue
            image = image_times.nearest(stamp, 0, 1_000)
            resets.add(image.stamp if image else stamp)
    return sorted(resets)


def write_indexes(output, samples, static_tf, resets, method):
    index = {topic: TimeIndex(entries) for topic, entries in samples.items()}
    empty = TimeIndex([])
    transforms = Buffer()
    for tf in static_tf.values():
        transforms.set_transform_static(tf, "recording")

    depth_topic = ALIGNED_DEPTH if method == "rtabmap" else DEPTH
    depth_info_topic = ALIGNED_INFO if method == "rtabmap" else DEPTH_INFO
    pose_index = index.get(POSE[method], empty)
    fields = ["rgb", "rgb_stamp_ns", "rgb_frame", "rgb_calibration",
              "depth", "depth_stamp_ns", "depth_frame", "depth_calibration", "depth_unit_m",
              "cloud", "cloud_stamp_ns", "cloud_frame", "tracking_ir", "tracking_ir_stamp_ns",
              "pose_stamp_ns", "world_frame", "segment", *POSE_FIELDS]
    matched = {"depth": 0, "cloud": 0, "rgb_calibration": 0, "pose": 0}
    with (output / "frames.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for rgb in index.get(RGB, empty).samples:
            def near(topic, sample=rgb, *, tolerance=SENSOR_SLOP_NS, frame=None):
                return index.get(topic, empty).nearest(sample.stamp, sample.received, tolerance, frame)

            row = {"rgb": rgb.value, "rgb_stamp_ns": rgb.stamp, "rgb_frame": rgb.frame}
            info = near(RGB_INFO, frame=rgb.frame)
            if info:
                row["rgb_calibration"] = info.value
            depth = near(depth_topic, frame=rgb.frame if method == "rtabmap" else None)
            if depth:
                depth_info = near(depth_info_topic, depth, frame=depth.frame)
                if method == "rtabmap" and depth_info is None:
                    depth_info = info
                row.update(depth=depth.value, depth_stamp_ns=depth.stamp, depth_frame=depth.frame,
                           depth_calibration=depth_info.value if depth_info else "",
                           depth_unit_m=1 if depth.value.endswith(".npy") else 0.001)
            cloud = near(CLOUD, depth or rgb)
            if cloud:
                row.update(cloud=cloud.value, cloud_stamp_ns=cloud.stamp, cloud_frame=cloud.frame)
            if method == "rtabmap":
                # rgbd_odometry stamps the estimate with the later member of the input pair.
                pose_stamp = max(rgb.stamp, depth.stamp) if depth else rgb.stamp
                estimate = pose_index.nearest(pose_stamp, rgb.received, 0)
                source_frame = estimate.value[1] if estimate else None
            else:
                ir = near(IR)
                if ir:
                    row.update(tracking_ir=ir.value, tracking_ir_stamp_ns=ir.stamp)
                # VINS converts the ROS stamp through double seconds internally.
                estimate = near(POSE[method], ir, tolerance=1_000 if method == "vins" else 0) if ir else None
                source_frame = ir.frame if ir else None
            if estimate:
                pose = color_pose(estimate, source_frame, rgb.frame, transforms)
                if pose is not None:
                    row.update(pose_stamp_ns=estimate.stamp, world_frame=estimate.frame,
                               segment=bisect_right(resets, estimate.stamp))
                    row.update(zip(POSE_FIELDS, pose_values(pose)))
                    matched["pose"] += 1
            for key in ("depth", "cloud", "rgb_calibration"):
                matched[key] += key in row
            writer.writerow(row)

    with (output / "tracking_poses.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("stamp_ns", "world_frame", "pose_frame", "segment", *POSE_FIELDS))
        for sample in pose_index.samples:
            estimate, child = sample.value
            writer.writerow((sample.stamp, sample.frame, child, bisect_right(resets, sample.stamp),
                             *pose_values(estimate)))
    return matched


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="SLAM run directory containing capture.json and bag/")
    parser.add_argument("--output", type=Path, help="new output directory (default: RUN/reconstruction)")
    args = parser.parse_args()
    manifest = json.loads((args.run / "capture.json").read_text(encoding="utf-8"))
    if not (args.run / "bag" / "metadata.yaml").is_file():
        parser.error("bag/metadata.yaml is missing. Stop the recording before exporting.")
    if manifest["status"] != "complete":
        print("录制报告有缺项，将导出可用数据。")
    output = args.output or args.run / "reconstruction"
    if output.exists():
        parser.error(f"Output already exists: {output}")
    output.mkdir(parents=True)
    method = manifest["method"]
    samples, calibrations, static_tf, resets = read_recording(args.run / "bag", output, method)
    if method == "orb3":
        resets = orb3_reset_times(args.run, samples, resets)
    matched = write_indexes(output, samples, static_tf, resets, method)
    metadata = {
        "method": method,
        "tracking_pose_topic": POSE[method],
        "camera_info": calibrations,
        "static_tf": [message_to_ordereddict(tf) for tf in static_tf.values()],
        "exported_topic_counts": {topic: len(entries) for topic, entries in samples.items()},
        "rgb_frame_matches": matched,
    }
    (output / "calibration.json").write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
    print(f"导出目录 {output}")
    print(f"RGB {len(samples[RGB])} 帧，匹配深度 {matched['depth']}、点云 {matched['cloud']}、"
          f"相机内参 {matched['rgb_calibration']}、彩色相机位姿 {matched['pose']} 帧。")


if __name__ == "__main__":
    main()
