"""Shared VINS body pose conversion, source validation and logging."""

import math
import sys

import rclpy
from nav_msgs.msg import Odometry, Path as RosPath
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from std_msgs.msg import Bool, UInt8


WORLD_TO_FRD = Rotation.from_euler("x", math.pi)
NAN = float("nan")
MAX_SAMPLE_GAP_NS = 500_000_000


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def unit_quaternion(values):
    return all(map(math.isfinite, values)) and math.isclose(math.hypot(*values), 1.0, abs_tol=1e-3)


def convert_pose(pose, imu_from_body, body_origin_in_imu, frd_from_world):
    p, q = pose.position, pose.orientation
    position = (p.x, p.y, p.z)
    quaternion = (q.x, q.y, q.z, q.w)
    if not all(map(math.isfinite, position)) or not unit_quaternion(quaternion):
        return None
    world_from_imu = Rotation.from_quat(quaternion)
    body_in_world = position + world_from_imu.apply(body_origin_in_imu)
    body_in_frd = frd_from_world.apply(body_in_world)
    frd_from_body = frd_from_world * world_from_imu * imu_from_body
    return body_in_frd, frd_from_body.as_quat()


class PoseStream:
    def __init__(self, max_age_ns):
        self.max_age_ns = max_age_ns
        self.last_stamp = 0
        self.reset_stamp = 0
        self.consecutive = 0
        self.reset_pending = False
        self.published = False
        self.counter = 0

    def reset(self, stamp):
        if stamp <= self.reset_stamp:
            return
        self.reset_stamp = stamp
        self.consecutive = 0
        self.reset_pending = self.published

    def is_fresh(self, stamp, now):
        return stamp > max(self.last_stamp, self.reset_stamp) and 0 <= now - stamp <= self.max_age_ns

    def observe(self, stamp):
        if stamp - self.last_stamp > MAX_SAMPLE_GAP_NS:
            self.consecutive = 0
        self.last_stamp = stamp
        self.consecutive += 1
        return self.consecutive >= 5

    def publish(self):
        if self.reset_pending:
            self.counter = (self.counter + 1) % 256
            self.reset_pending = False
        self.published = True
        return self.counter


class VinsOdometryBridge(Node):
    def __init__(self, node_name, topic_prefix, make_link, prepare_pose=None):
        super().__init__(node_name)
        self.offset = self.declare_parameter("fcu_position_imu_m", [NAN] * 3).value
        mount = self.declare_parameter("fcu_to_imu_q_xyzw", [NAN] * 4).value
        if len(self.offset) != 3 or not all(map(math.isfinite, self.offset)):
            raise ValueError("请填写 fcu_position_imu_m [x, y, z]，单位米")
        if len(mount) != 4 or not unit_quaternion(mount):
            raise ValueError("请填写 fcu_to_imu_q_xyzw [x, y, z, w] 单位四元数")
        self.imu_from_body = Rotation.from_quat(mount)
        yaw = self.declare_parameter("world_yaw_offset_deg", 0.0).value
        if not math.isfinite(yaw):
            raise ValueError("world_yaw_offset_deg 必须为有限值")
        self.frd_from_world = Rotation.from_euler("z", yaw, degrees=True) * WORLD_TO_FRD
        age = self.declare_parameter("max_sample_age_sec", 0.25).value
        if not math.isfinite(age) or age <= 0:
            raise ValueError("max_sample_age_sec 必须为正")
        self.stream = PoseStream(int(age * 1e9))
        self.link = make_link(self)
        self.prepare_pose = prepare_pose
        self.source_gid = None
        self.source_available = False

        self.preview = self.create_publisher(Odometry, topic_prefix + "/body_odometry", 10)
        self.sent = self.create_publisher(Odometry, topic_prefix + "/sent_odometry", 10) if self.link else None
        self.counter_msg = UInt8()
        self.counter_pub = self.create_publisher(UInt8, topic_prefix + "/reset_counter", 10)
        self.odom_input = self.create_subscription(Odometry, "/odometry", self.on_pose, 10)
        self.create_subscription(RosPath, "/path", self.on_path, 10)
        self.create_subscription(Bool, "/vins_restart", self.on_restart, 10)
        self.create_timer(0.2, self.update_source)
        if self.link is None:
            self.get_logger().info(f"预览已启动 · {self.preview.topic_name}")

    def update_source(self):
        publishers = self.get_publishers_info_by_topic(self.odom_input.topic_name)
        self.source_available = len(publishers) == 1
        if not self.source_available:
            self.stream.consecutive = 0
            return
        source = publishers[0].endpoint_gid
        if self.source_gid is not None and self.source_gid != source:
            self.stream.reset(self.get_clock().now().nanoseconds)
        self.source_gid = source

    def on_path(self, msg):
        stamp = stamp_ns(msg.header)
        if msg.header.frame_id == "world" and not msg.poses and 0 < stamp <= self.get_clock().now().nanoseconds:
            self.stream.reset(stamp)

    def on_restart(self, msg):
        if msg.data:
            self.stream.reset(self.get_clock().now().nanoseconds)

    def on_pose(self, msg):
        if not self.source_available or msg.header.frame_id != "world" or msg.child_frame_id != "world":
            return
        stamp = stamp_ns(msg.header)
        now = self.get_clock().now().nanoseconds
        if not self.stream.is_fresh(stamp, now):
            return
        estimate = convert_pose(msg.pose.pose, self.imu_from_body, self.offset, self.frd_from_world)
        if estimate is None:
            self.stream.last_stamp = stamp
            self.stream.consecutive = 0
            return
        if not self.stream.observe(stamp):
            return
        position, quaternion = estimate
        can_send = self.link is not None and self.link.ready()
        if self.link is not None and self.prepare_pose is not None:
            prepared = self.prepare_pose(self.link, stamp, position, quaternion, self.stream.reset_pending,
                                         can_send, self.stream.reset_stamp)
            if prepared is None:
                return
            position, quaternion, new_reference = prepared
            if new_reference and self.stream.published:
                self.stream.reset_pending = True
        if self.link is None or can_send:
            counter = self.stream.publish()
            self.counter_msg.data = counter
            self.counter_pub.publish(self.counter_msg)

        output = Odometry()
        output.header.stamp = msg.header.stamp
        output.header.frame_id = "vins_local_frd"
        output.child_frame_id = "fcu_body_frd"
        p, q = output.pose.pose.position, output.pose.pose.orientation
        p.x, p.y, p.z = map(float, position)
        q.x, q.y, q.z, q.w = map(float, quaternion)
        output.pose.covariance[0] = NAN
        output.twist.covariance[0] = NAN
        output.twist.twist.linear.x = output.twist.twist.linear.y = output.twist.twist.linear.z = NAN
        output.twist.twist.angular.x = output.twist.twist.angular.y = output.twist.twist.angular.z = NAN
        self.preview.publish(output)
        if can_send:
            self.link.send(stamp, position, quaternion, counter)
            self.sent.publish(output)



def run_bridge(factory):
    rclpy.init()
    node = None
    try:
        node = factory()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (OSError, ValueError) as error:
        print(f"飞控位姿桥接退出 · {error}", file=sys.stderr)
        return 1
    finally:
        if node is not None:
            if node.link and hasattr(node.link, "close"):
                node.link.close()
            node.destroy_node()
        rclpy.try_shutdown()
    return 0
