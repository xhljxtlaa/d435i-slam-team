"""Send timestamped VINS-Fusion body poses to PX4 via uXRCE-DDS."""

import math
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
from rclpy.qos import QoSProfile, ReliabilityPolicy

from flight_odometry import NAN, VinsOdometryBridge, run_bridge
from px4_continuity import FrameContinuity


ODOMETRY_TOPIC = "fmu/in/vehicle_visual_odometry"
TIMESYNC_TOPIC = "fmu/out/timesync_status"


def message_format_hash(path):
    # PX4 hashes the field declarations in source order, omitting comments and constants.
    value = 0x811C9DC5
    for line in path.read_text(encoding="utf-8").splitlines():
        declaration = line.partition("#")[0].strip()
        if not declaration or "=" in declaration:
            continue
        field_type, field_name, *_ = declaration.split()
        for byte in f"{field_type} {field_name}\n".encode("ascii"):
            value = ((value ^ byte) * 0x01000193) & 0xFFFFFFFF
    return value


def variance_parameter(node, name):
    values = node.declare_parameter(name, [NAN] * 3).value
    if len(values) != 3 or not all(math.isnan(x) or (math.isfinite(x) and x > 0) for x in values):
        raise ValueError(f"{name} 必须包含三个正值或 NaN")
    return list(values)


class Px4Link:
    def __init__(self, node):
        try:
            from px4_msgs.msg import (EstimatorStatusFlags, MessageFormatRequest, MessageFormatResponse,
                                      TimesyncStatus, VehicleLocalPosition, VehicleOdometry, VehicleStatus)
        except ImportError as error:
            raise ValueError("请按 docs/PX4_VINS.md 构建并加载 px4_msgs") from error

        self.node = node
        self.odom_type = VehicleOdometry
        self.request_type = MessageFormatRequest
        self.dds_protocol = TimesyncStatus.SOURCE_PROTOCOL_DDS
        self.pos_var = variance_parameter(node, "position_variance_m2")
        self.att_var = variance_parameter(node, "orientation_variance_rad2")
        namespace = node.declare_parameter("px4_namespace", "").value.strip("/")
        prefix = f"/{namespace}/" if namespace else "/"
        message_dir = Path(get_package_share_directory("px4_msgs")) / "msg"
        self.expected_hashes = {
            ODOMETRY_TOPIC: message_format_hash(message_dir / "VehicleOdometry.msg"),
            TIMESYNC_TOPIC: message_format_hash(message_dir / "TimesyncStatus.msg"),
        }
        self.compatible = set()
        self.last_sync = None
        self.link_ready = False
        self.last_request = 0.0
        self.disarmed_only = node.declare_parameter("disarmed_only", False).value
        continuity = node.declare_parameter("ground_pose_continuity", False).value
        if continuity and not self.disarmed_only:
            raise ValueError("ground_pose_continuity 需要 disarmed_only=true")
        self.continuity = FrameContinuity() if continuity else None
        self.recovery_notice = None
        self.last_disarmed = None
        self.disarmed_state = VehicleStatus.ARMING_STATE_DISARMED
        self.odometry = node.create_publisher(VehicleOdometry, prefix + ODOMETRY_TOPIC, 5)
        self.request = node.create_publisher(MessageFormatRequest,
                                             prefix + "fmu/in/message_format_request", 5)
        best_effort = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(MessageFormatResponse, prefix + "fmu/out/message_format_response",
                                 self.on_format, best_effort)
        node.create_subscription(TimesyncStatus, prefix + TIMESYNC_TOPIC, self.on_timesync, best_effort)
        if self.continuity is not None:
            node.create_subscription(VehicleLocalPosition, prefix + "fmu/out/vehicle_local_position_v1",
                                     self.on_local_position, best_effort)
            node.create_subscription(EstimatorStatusFlags, prefix + "fmu/out/estimator_status_flags",
                                     self.on_fusion_status, best_effort)
        if self.disarmed_only:
            node.create_subscription(VehicleStatus, prefix + "fmu/out/vehicle_status_v1",
                                     self.on_vehicle_status, best_effort)
            node.get_logger().info("台架模式：仅在收到 PX4 未解锁状态时发送")
        node.create_timer(0.5, self.poll)
        node.get_logger().info(f"等待 PX4 DDS 订阅、消息格式和时钟 · {self.odometry.topic_name}")

    def on_format(self, msg):
        name = bytes(msg.topic_name).split(b"\0", 1)[0].decode("ascii", errors="ignore").lstrip("/")
        if name not in self.expected_hashes:
            return
        if (msg.success and msg.protocol_version == self.request_type.LATEST_PROTOCOL_VERSION
                and msg.message_hash == self.expected_hashes[name]):
            if name not in self.compatible:
                self.node.get_logger().info(f"PX4 消息格式已匹配 · {name}")
                self.compatible.add(name)
        else:
            self.compatible.discard(name)
            self.node.get_logger().error(
                f"PX4 消息格式不匹配 · {name} · 本地 {self.expected_hashes[name]:08x} · "
                f"飞控 {msg.message_hash:08x}",
                throttle_duration_sec=5.0,
            )

    def on_timesync(self, msg):
        if msg.source_protocol != self.dds_protocol:
            return
        now_us = self.node.get_clock().now().nanoseconds // 1_000
        if (0 < msg.round_trip_time <= 50_000 and abs(now_us - msg.timestamp) <= 500_000
                and abs(now_us - msg.remote_timestamp) <= 500_000):
            self.last_sync = time.monotonic()
        else:
            if self.last_sync is not None:
                self.compatible.clear()
            self.last_sync = None

    def on_vehicle_status(self, msg):
        self.last_disarmed = time.monotonic() if msg.arming_state == self.disarmed_state else None

    def on_local_position(self, msg):
        self.continuity.observe_px4(msg, self.node.get_clock().now().nanoseconds)

    def on_fusion_status(self, msg):
        self.continuity.observe_fusion(msg, self.node.get_clock().now().nanoseconds)

    def prepare(self, stamp, position, quaternion, reset_pending, transmitting, reset_stamp):
        if self.continuity is None:
            return position, quaternion, False
        estimate = self.continuity.prepare(stamp, position, quaternion, reset_pending, transmitting, reset_stamp)
        state = self.continuity.recovery_state
        if state == 'aligned':
            self.node.get_logger().info('已将新 VINS 段对齐到当前 PX4 局部位姿，恢复发送')
        elif state == 'restarted':
            self.node.get_logger().info('PX4 旧水平定位和视觉融合已失效，VINS 已稳定，使用新轨迹段恢复发送')
        elif state is not None and state != self.recovery_notice:
            messages = {
                'waiting': 'VINS 重置：等待短时对齐参考或满足新段恢复条件',
                'jump': 'VINS 样本突跳，等待连续位姿或满足新段恢复条件',
            }
            self.node.get_logger().warning(messages[state])
        self.recovery_notice = state
        return None if estimate is None else (*estimate, state == 'restarted')

    def ready(self):
        if self.disarmed_only and (self.last_disarmed is None or time.monotonic() - self.last_disarmed > 3.0):
            return False
        return (self.compatible == self.expected_hashes.keys() and self.last_sync is not None
                and time.monotonic() - self.last_sync < 3.0
                and self.odometry.get_subscription_count() > 0)

    def poll(self):
        now = time.monotonic()
        if self.last_sync is not None and now - self.last_sync >= 3.0:
            self.last_sync = None
            self.compatible.clear()
        if self.request.get_subscription_count() and now - self.last_request >= 2.0:
            self.last_request = now
            for name in self.expected_hashes.keys() - self.compatible:
                msg = self.request_type()
                msg.protocol_version = self.request_type.LATEST_PROTOCOL_VERSION
                msg.topic_name = list(name.encode("ascii").ljust(50, b"\0"))
                self.request.publish(msg)
        ready = self.ready()
        if ready != self.link_ready:
            self.link_ready = ready
            message = ("PX4 已满足发送条件，等待 VINS 有效位姿" if ready
                       else "PX4 不再满足连接、同步或台架条件，暂停发送")
            self.node.get_logger().info(message)

    def send(self, stamp, position, quaternion, reset_counter):
        x, y, z, w = map(float, quaternion)
        msg = self.odom_type()
        msg.timestamp = self.node.get_clock().now().nanoseconds // 1_000
        msg.timestamp_sample = stamp // 1_000
        msg.pose_frame = msg.POSE_FRAME_FRD
        msg.position = list(map(float, position))
        msg.q = [w, x, y, z]
        msg.velocity_frame = msg.VELOCITY_FRAME_UNKNOWN
        msg.velocity = msg.angular_velocity = msg.velocity_variance = [NAN] * 3
        msg.position_variance = self.pos_var
        msg.orientation_variance = self.att_var
        msg.reset_counter = reset_counter
        msg.quality = 0
        self.odometry.publish(msg)
        if self.continuity is not None:
            self.continuity.sent(stamp, position, quaternion)


def make_link(node):
    if not node.declare_parameter("send_to_px4", False).value:
        return None
    if node.get_parameter("use_sim_time").value:
        raise ValueError("PX4 DDS 输出请使用主机时间，预览可使用 use_sim_time")
    return Px4Link(node)


if __name__ == "__main__":
    raise SystemExit(run_bridge(lambda: VinsOdometryBridge(
        "vins_px4_bridge", "/vins/px4", make_link, Px4Link.prepare)))
