"""Display VINS and PX4 paths in ENU and report live link/camera health."""

from collections import deque
import math
from pathlib import Path
import sys
import time

from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path as PathMsg
from px4_msgs.msg import EstimatorStatusFlags, VehicleLocalPosition, VehicleOdometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray


FRAME = 'flight_enu'
LOCAL_POSITION = '/fmu/out/vehicle_local_position'
VINS_BODY = '/vins/px4/body_odometry'
VISUAL_ODOMETRY = '/fmu/in/vehicle_visual_odometry'
D435I_USB_ID = ('8086', '0b3a')
USB_DEVICES = Path('/sys/bus/usb/devices')
MAX_GAP_NS = 1_000_000_000
SAMPLE_PERIOD_NS = 100_000_000
RX_TIMEOUT_SEC = 2.0


def d435i_usb():
    devices = []
    for device in USB_DEVICES.glob('*'):
        if ':' in device.name:
            continue
        try:
            identity = tuple((device / key).read_text().strip() for key in ('idVendor', 'idProduct'))
            if identity == D435I_USB_ID:
                speed = float((device / 'speed').read_text().strip())
                version = (device / 'version').read_text().strip()
                devices.append((device.name, speed, version))
        except (OSError, ValueError):
            continue  # A device can disappear between sysfs reads.
    return tuple(sorted(devices))


class EnuPath:
    def __init__(self, publisher, history, color):
        self.publisher = publisher
        self.points = deque(maxlen=history)
        self.archived = deque(maxlen=6)
        self.color = color
        self.last_input_ns = 0
        self.last_point_ns = 0
        self.dirty = False
        self.history_dirty = False
        self.break_pending = False

    def suspend(self):
        self.break_pending = bool(self.points)

    def start_segment(self):
        if len(self.points) > 1:
            self.archived.append([sample.pose.position for sample in self.points])
            self.history_dirty = True
        self.points.clear()
        self.last_input_ns = self.last_point_ns = 0
        self.break_pending = False

    def append(self, stamp_ns, north, east, down, heading):
        if not all(map(math.isfinite, (north, east, down))):
            self.suspend()
            return
        if self.break_pending or (self.last_input_ns and
                                  (stamp_ns < self.last_input_ns or stamp_ns - self.last_input_ns > MAX_GAP_NS)):
            self.start_segment()
        self.last_input_ns = stamp_ns
        if stamp_ns - self.last_point_ns < SAMPLE_PERIOD_NS:
            return
        self.last_point_ns = stamp_ns
        point = PoseStamped()
        point.header.frame_id = FRAME
        point.header.stamp = Time(nanoseconds=stamp_ns).to_msg()
        point.pose.position.x, point.pose.position.y, point.pose.position.z = east, north, -down
        yaw = math.pi / 2 - heading if math.isfinite(heading) else 0.0
        point.pose.orientation.z, point.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.points.append(point)
        self.dirty = True

    def flush(self, now):
        if self.dirty:
            msg = PathMsg()
            msg.header.frame_id = FRAME
            msg.header.stamp = self.points[-1].header.stamp if self.points else now.to_msg()
            msg.poses = list(self.points)
            self.publisher.publish(msg)
            self.dirty = False

    def history_markers(self, name, stamp):
        for index, points in enumerate(self.archived):
            marker = Marker()
            marker.header.frame_id = FRAME
            marker.header.stamp = stamp.to_msg()
            marker.ns, marker.id = name, index
            marker.type, marker.action = Marker.LINE_STRIP, Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.009
            marker.color.r, marker.color.g, marker.color.b = self.color
            marker.color.a = 0.40
            marker.points = points
            yield marker


class Observer(Node):
    def __init__(self):
        super().__init__('px4_flight_observer')
        configured = self.declare_parameter('local_position_topic', '').value
        history = self.declare_parameter('history_samples', 3000).value
        if history < 2:
            raise ValueError('history_samples must be at least 2')
        path_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.px4 = EnuPath(self.create_publisher(PathMsg, '/px4/path', path_qos), history, (0.98, 0.31, 0.29))
        self.vins = EnuPath(self.create_publisher(PathMsg, '/vins/path_enu', path_qos), history, (0.18, 0.59, 1.))
        self.history_pub = self.create_publisher(MarkerArray, '/flight/path_history', path_qos)
        self.frame_broadcaster = StaticTransformBroadcaster(self)
        origin = TransformStamped()
        origin.header.stamp = self.get_clock().now().to_msg()
        origin.header.frame_id = FRAME
        origin.child_frame_id = FRAME + '_origin'
        origin.transform.rotation.w = 1.0
        self.frame_broadcaster.sendTransform(origin)
        self.position_info = None
        self.position_topic = None
        self.reset_counters = None
        self.fusion_info = None
        self.last_vins_rx = None
        self.sends = deque()
        self.usb = None
        self.terminal = sys.stdout.isatty()

        for topic in (configured,) if configured else (LOCAL_POSITION, LOCAL_POSITION + '_v1'):
            self.create_subscription(VehicleLocalPosition, topic,
                                     lambda msg, name=topic: self.on_px4(msg, name), qos_profile_sensor_data)
        self.create_subscription(EstimatorStatusFlags, '/fmu/out/estimator_status_flags',
                                 self.on_fusion, qos_profile_sensor_data)
        self.create_subscription(Odometry, VINS_BODY, self.on_vins, 10)
        self.create_subscription(VehicleOdometry, VISUAL_ODOMETRY, self.on_send, qos_profile_sensor_data)
        for topic in ('/vins_restart', '/vins_estimator_reset'):
            self.create_subscription(Bool, topic, self.on_vins_reset, 10)
        self.create_timer(0.25, self.publish_paths)
        self.create_timer(0.1, self.check_usb)
        self.create_timer(1.0, self.refresh)
        self.print_line('监控 PX4 本地位置、DDS 位姿和 D435i USB  ·  Ctrl+C 退出')

    def on_px4(self, msg, topic):
        now = time.monotonic()
        if self.position_topic != topic:
            if self.position_info is not None and now - self.position_info[0] < RX_TIMEOUT_SEC:
                return
            self.px4.suspend()
            self.position_topic = topic
            self.reset_counters = None
        self.position_info = (now, msg.xy_valid, msg.z_valid)
        counters = (msg.xy_reset_counter, msg.z_reset_counter, msg.heading_reset_counter)
        if self.reset_counters is not None:
            changed = [n for n, (old, new) in enumerate(zip(self.reset_counters, counters)) if old != new]
            single_step = all((counters[n] - self.reset_counters[n]) % 256 == 1 for n in changed)
            deltas = (math.hypot(*msg.delta_xy), abs(msg.delta_z), abs(msg.delta_heading))
            limits = (0.10, 0.10, math.radians(5))
            if not single_step or any(not deltas[n] <= limits[n] for n in changed):
                self.px4.suspend()
        self.reset_counters = counters
        if not (msg.xy_valid and msg.z_valid):
            self.px4.suspend()
            return
        now_ns = self.get_clock().now().nanoseconds
        sample_ns = (msg.timestamp_sample or msg.timestamp) * 1000
        if abs(now_ns - sample_ns) > 5_000_000_000:
            sample_ns = now_ns  # Some clients report boot time instead of ROS time.
        self.px4.append(sample_ns, msg.x, msg.y, msg.z, msg.heading)

    def on_vins(self, msg):
        if msg.header.frame_id != 'vins_local_frd' or msg.child_frame_id != 'fcu_body_frd':
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        self.last_vins_rx = time.monotonic()
        self.vins.append(stamp, p.x, p.y, p.z, yaw)

    def on_vins_reset(self, msg):
        if msg.data:
            self.vins.suspend()

    def on_fusion(self, msg):
        self.fusion_info = (time.monotonic(), msg.cs_ev_pos, msg.cs_ev_hgt, msg.cs_ev_yaw)

    def on_send(self, _msg):
        now = time.monotonic()
        self.sends.append(now)
        self.prune_sends(now)

    def prune_sends(self, now):
        while self.sends and self.sends[0] <= now - 1:
            self.sends.popleft()

    def publish_paths(self):
        now = time.monotonic()
        if self.last_vins_rx is not None and now - self.last_vins_rx > RX_TIMEOUT_SEC and self.vins.points:
            self.vins.suspend()
        if self.position_info is not None and now - self.position_info[0] > RX_TIMEOUT_SEC and self.px4.points:
            self.px4.suspend()
        stamp = self.get_clock().now()
        for path in (self.vins, self.px4):
            path.flush(stamp)
        if self.vins.history_dirty or self.px4.history_dirty:
            markers = [*self.vins.history_markers('vins', stamp), *self.px4.history_markers('px4', stamp)]
            self.history_pub.publish(MarkerArray(markers=markers))
            self.vins.history_dirty = self.px4.history_dirty = False

    def red(self, value):
        return f'\033[1;31m{value}\033[0m' if self.terminal else value

    def usb_text(self):
        if not self.usb:
            return self.red('D435i 已断连')
        return ' · '.join(f'D435i USB {version} {speed:g} Mb/s ({port})'
                          if speed >= 5000 else self.red(f'D435i USB {version} {speed:g} Mb/s ({port}) · 降速')
                          for port, speed, version in self.usb)

    def print_line(self, text, refresh=False):
        prefix = '\r\033[2K' if self.terminal else ''
        print(prefix + text, end='' if self.terminal and refresh else '\n', flush=True)

    def check_usb(self):
        devices = d435i_usb()
        if devices != self.usb:
            self.usb = devices
            label = self.red('报警') if not devices or any(speed < 5000 for _, speed, _ in devices) else '相机已连接'
            self.print_line(f'{time.strftime("%H:%M:%S")}  {label}  {self.usb_text()}')

    def refresh(self):
        now = time.monotonic()
        self.prune_sends(now)
        pos = self.position_info
        xy = str(pos[1]) if pos and now - pos[0] <= RX_TIMEOUT_SEC else '--'
        z = str(pos[2]) if pos and now - pos[0] <= RX_TIMEOUT_SEC else '--'
        info = self.fusion_info
        fusion = '/'.join('1' if x else '0' for x in info[1:]) if info and now - info[0] <= RX_TIMEOUT_SEC else '--'
        held = ','.join(name for name, path in (('VINS', self.vins), ('PX4', self.px4)) if path.break_pending)
        frozen = f'  |  {held} 轨迹保留，等待新段' if held else ''
        self.print_line(f'DDS {len(self.sends):2d} Hz  |  xy_valid={xy}  z_valid={z}  |  '
                        f'融合 XY/Z/Yaw={fusion}  |  {self.usb_text()}{frozen}', refresh=True)


def main():
    rclpy.init()
    node = None
    try:
        node = Observer()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        if sys.stdout.isatty():
            print()


if __name__ == '__main__':
    main()
