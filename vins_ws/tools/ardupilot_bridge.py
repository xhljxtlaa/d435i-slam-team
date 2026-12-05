"""Send VINS-Fusion body poses to ArduPilot as MAVLink 2 ODOMETRY."""

import os
from pathlib import Path
import time

from flight_odometry import NAN, VinsOdometryBridge, run_bridge


class ArduPilotLink:
    def __init__(self, node, uri, baud, system_id):
        if uri.startswith("/dev/"):
            if not Path(uri).is_char_device():
                raise ValueError(f"串口不存在或不是字符设备 {uri}")
        elif not uri.startswith(("tcp:", "udpin:", "udpout:")):
            raise ValueError("connection 必须是 /dev/ 串口、tcp:、udpin: 或 udpout:")
        os.environ["MAVLINK20"] = "1"
        try:
            from pymavlink import mavutil
        except ImportError as error:
            raise ValueError("请按 docs/ARDUPILOT_VINS.md 安装 pymavlink") from error
        mavutil.set_dialect("ardupilotmega")
        self.types = mavutil.mavlink
        self.system_id = system_id
        self.connection = mavutil.mavlink_connection(
            uri, baud=baud, source_system=system_id,
            source_component=self.types.MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY, retries=1,
        )
        if uri.startswith("/dev/"):
            self.connection.port.write_timeout = 0.05
        self.last_heartbeat = None
        self.node = node
        self.link_ready = False
        node.create_timer(0.05, self.poll)
        node.create_timer(1.0, self.heartbeat)
        node.get_logger().info(f"等待 ArduPilot HEARTBEAT · {uri} · SYSID {system_id}")

    def poll(self):
        self.receive()
        ready = self.ready()
        if ready != self.link_ready:
            message = "识别到 ArduPilot HEARTBEAT，允许发送新位姿" if ready else "飞控心跳超时，暂停发送"
            self.node.get_logger().info(message)
            self.link_ready = ready

    def close(self):
        self.connection.close()

    def receive(self):
        for _ in range(64):
            msg = self.connection.recv_msg()
            if msg is None:
                break
            if (msg.get_type() == "HEARTBEAT" and msg.get_srcSystem() == self.system_id
                    and msg.get_srcComponent() == self.types.MAV_COMP_ID_AUTOPILOT1
                    and msg.autopilot == self.types.MAV_AUTOPILOT_ARDUPILOTMEGA):
                self.last_heartbeat = time.monotonic()

    def heartbeat(self):
        self.connection.mav.heartbeat_send(self.types.MAV_TYPE_ONBOARD_CONTROLLER,
                                           self.types.MAV_AUTOPILOT_INVALID, 0, 0,
                                           self.types.MAV_STATE_ACTIVE)

    def ready(self):
        return self.last_heartbeat is not None and time.monotonic() - self.last_heartbeat < 3.0

    def send(self, stamp, position, quaternion, reset_counter):
        x, y, z, w = quaternion
        self.connection.mav.odometry_send(
            stamp // 1000, self.types.MAV_FRAME_LOCAL_FRD, self.types.MAV_FRAME_BODY_FRD,
            *position, [w, x, y, z], NAN, NAN, NAN, NAN, NAN, NAN,
            [NAN] * 21, [NAN] * 21, reset_counter, self.types.MAV_ESTIMATOR_TYPE_VIO, 0,
        )


def make_link(node):
    uri = node.declare_parameter("connection", "").value
    baud = node.declare_parameter("baud", 115200).value
    system_id = node.declare_parameter("system_id", 1).value
    if baud <= 0 or not 1 <= system_id <= 255:
        raise ValueError("baud 或 system_id 超出范围")
    if uri and node.get_parameter("use_sim_time").value:
        raise ValueError("MAVLink 输出请使用主机时间，预览可使用 use_sim_time")
    return ArduPilotLink(node, uri, baud, system_id) if uri else None


if __name__ == "__main__":
    raise SystemExit(run_bridge(lambda: VinsOdometryBridge(
        "vins_ardupilot_bridge", "/vins/ardupilot", make_link,
    )))
