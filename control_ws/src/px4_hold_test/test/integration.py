#!/usr/bin/env python3
"""Exercise the real C++ executables against mock PX4 topics in an isolated domain."""
import math
import os
from pathlib import Path
import subprocess
import tempfile
import time

# Never allow this command-producing test to discover the lab flight controller.
os.environ['ROS_DOMAIN_ID'] = '87'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as RosPath
from px4_msgs.msg import (VehicleLocalPosition, VehicleStatus, VehicleLandDetected,
                          VehicleCommand, TrajectorySetpoint, OffboardControlMode)


def scenario(binary, folder, vertices, fault=None, enabled=True):
    node = rclpy.create_node('mock_px4')
    bridge = rclpy.create_node('vins_px4_bridge')
    bridge.declare_parameter('send_to_px4', True)
    bridge.declare_parameter('disarmed_only', fault == 'ground_bridge')
    bridge.declare_parameter('ground_pose_continuity', False)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(bridge)
    local_pub = node.create_publisher(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', 10)
    status_pub = node.create_publisher(VehicleStatus, '/fmu/out/vehicle_status_v1', 10)
    land_pub = node.create_publisher(VehicleLandDetected, '/fmu/out/vehicle_land_detected', 10)
    state = {'armed': False, 'nav': 0, 'landed': True, 'target': [2., 3., -1.],
             'commands': [], 'setpoints': 0, 'heartbeats': 0, 'plan': None,
             'airborne': False, 'faulted': False, 'land_at': None, 'start': None,
             'positions': [], 'disarm_airborne': False}

    def command(m):
        state['commands'].append(m.command)
        if m.command == VehicleCommand.VEHICLE_CMD_DO_SET_MODE:
            assert state['heartbeats'] >= 20
            assert time.monotonic() - state['start'] >= 1.0
            state['nav'] = VehicleStatus.NAVIGATION_STATE_OFFBOARD
        elif m.command == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM:
            if m.param1 == 1:
                assert state['nav'] == VehicleStatus.NAVIGATION_STATE_OFFBOARD
                state['armed'] = True
            else:
                state['disarm_airborne'] |= not state['landed']
                state['armed'] = False
        elif m.command == VehicleCommand.VEHICLE_CMD_NAV_LAND:
            state['nav'] = VehicleStatus.NAVIGATION_STATE_AUTO_LAND
            state['land_at'] = time.monotonic()

    def target(m):
        state['target'] = [float(v) for v in m.position]
        state['positions'].append(list(m.position))
        state['setpoints'] += 1
        assert all(math.isnan(v) for v in m.velocity)

    def heartbeat(_):
        state['heartbeats'] += 1

    def preview(m):
        if not enabled:
            state['target'] = [m.pose.position.x, m.pose.position.y, m.pose.position.z]

    subs = [
        node.create_subscription(VehicleCommand, '/fmu/in/vehicle_command', command, qos_profile_sensor_data),
        node.create_subscription(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', target, qos_profile_sensor_data),
        node.create_subscription(OffboardControlMode, '/fmu/in/offboard_control_mode', heartbeat, qos_profile_sensor_data),
        node.create_subscription(PoseStamped, '/px4_experiment/target_ned', preview, 10),
        node.create_subscription(RosPath, '/px4_experiment/plan_ned',
                                 lambda m: state.update(plan=m),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
    ]
    label = f'vertices_{vertices}_{fault or "normal"}_{enabled}'
    output = open(folder / (label + '.log'), 'w')
    proc = subprocess.Popen([str(binary), '--ros-args', '-p', f'vertices:={vertices}',
        '-p', f'enable_commands:={str(enabled).lower()}', '-p', 'required_stable_samples:=10',
        '-p', 'phase_hold_cycles:=3', '-p', 'hold_duration_sec:=0.3',
        '-p', f'log_directory:={folder}'], stdin=subprocess.PIPE, stdout=output, stderr=output)
    began = time.monotonic()
    fixed_stamp = node.get_clock().now().nanoseconds // 1000
    try:
        while proc.poll() is None and time.monotonic() - began < 12:
            now = time.monotonic()
            if state['plan'] is not None and state['start'] is None and now - began > 2:
                points = [p.pose.position for p in state['plan'].poses]
                assert abs(points[0].z - (-1.5 if vertices == 0 else -1.4)) < 1e-5
                if vertices:
                    assert len(points) == vertices + 1
                    assert math.dist([points[0].x, points[0].y], [points[-1].x, points[-1].y]) < 1e-8
                    # Initial yaw is pi/2: first edge travels east and second turns left.
                    assert abs(points[1].x - points[0].x) < 1e-5
                    assert points[1].y > points[0].y
                proc.stdin.write(b's'); proc.stdin.flush(); state['start'] = now
            if state['target'][2] < -1.2 and (state['armed'] or not enabled):
                state['airborne'] = True; state['landed'] = False
            if state['airborne'] and fault and not state['faulted']:
                state['faulted'] = True
                if fault == 'takeover': state['nav'] = VehicleStatus.NAVIGATION_STATE_POSCTL
                if fault == 'quit': proc.stdin.write(b'q'); proc.stdin.flush()
            if state['land_at'] and now - state['land_at'] > 0.3:
                state['landed'] = True
            stamp = node.get_clock().now().nanoseconds // 1000
            local = VehicleLocalPosition()
            local.timestamp = stamp
            local.timestamp_sample = fixed_stamp if fault == 'duplicates' else stamp
            local.x, local.y, local.z = state['target']
            local.heading = math.pi / 2
            local.xy_valid = local.z_valid = local.v_xy_valid = local.v_z_valid = True
            local.heading_good_for_control = True
            local.xy_reset_counter = int(fault == 'reset' and state['faulted'])
            if not (fault == 'stale' and state['faulted']): local_pub.publish(local)
            status = VehicleStatus(); status.timestamp = stamp
            status.arming_state = 2 if state['armed'] else 1; status.nav_state = state['nav']
            status_pub.publish(status)
            land = VehicleLandDetected(); land.timestamp = stamp; land.landed = state['landed']
            land_pub.publish(land)
            executor.spin_once(timeout_sec=0.01)
            if fault == 'duplicates' and now - began > 2 and not state['faulted']:
                assert state['plan'] is None and not state['commands']
                state['faulted'] = True
                proc.stdin.write(b'q'); proc.stdin.flush()
            if fault == 'ground_bridge' and state['start'] and now - state['start'] > 1 and not state['faulted']:
                assert not state['commands'] and state['setpoints'] == 0
                state['faulted'] = True
                proc.stdin.write(b'q'); proc.stdin.flush()
            time.sleep(.01)
        proc.wait(timeout=1)
        assert proc.returncode == 0, (label, proc.returncode)
        assert not state['disarm_airborne']
        if fault in ('duplicates', 'ground_bridge'): pass
        elif not enabled:
            assert not state['commands'] and state['setpoints'] == 0 and state['heartbeats'] == 0
            assert state['airborne']
        elif fault == 'takeover':
            assert VehicleCommand.VEHICLE_CMD_NAV_LAND not in state['commands']
        else:
            assert VehicleCommand.VEHICLE_CMD_NAV_LAND in state['commands']
            assert not state['armed']
            assert state['commands'].count(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM) == 2
        print('PASS', label, flush=True)
    finally:
        if proc.poll() is None:
            proc.kill(); proc.wait()
        proc.stdin.close(); output.close()
        executor.shutdown(); node.destroy_node(); bridge.destroy_node()


if __name__ == '__main__':
    ws = Path(__file__).resolve().parents[3]
    folder = Path(tempfile.mkdtemp(prefix='px4-control-test-'))
    rclpy.init()
    try:
        for vertices in (0, 3, 4, 5):
            binary = ws / 'install/px4_hold_test/lib/px4_hold_test' / ('square' if vertices else 'px4_position_hold_guarded')
            scenario(binary, folder, vertices)
        for fault in ('quit', 'stale', 'reset', 'takeover', 'duplicates', 'ground_bridge'):
            scenario(binary, folder, 4, fault)
        scenario(binary, folder, 3, enabled=False)
    finally:
        rclpy.shutdown()
        print('Logs', folder)
