#!/usr/bin/env python3
"""Real C++ tracking controller with synthetic PnP tags and mock PX4, domain 87 only."""
import math
import os
os.environ['ROS_DOMAIN_ID'] = '87'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
import subprocess
import tempfile
import time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from apriltag_msgs.msg import AprilTagDetection, AprilTagDetectionArray
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String, Float64MultiArray
from geometry_msgs.msg import PointStamped
from px4_msgs.msg import (VehicleLocalPosition, VehicleStatus, VehicleLandDetected,
                          VehicleCommand, TrajectorySetpoint, OffboardControlMode)


def scenario(folder, fault=None, enabled=True):
    node = rclpy.create_node('mock_tracking_px4')
    bridge = rclpy.create_node('vins_px4_bridge')
    bridge.declare_parameter('send_to_px4', True)
    bridge.declare_parameter('disarmed_only', fault == 'ground_bridge')
    bridge.declare_parameter('ground_pose_continuity', False)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node); executor.add_node(bridge)
    local_pub = node.create_publisher(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', 10)
    status_pub = node.create_publisher(VehicleStatus, '/fmu/out/vehicle_status_v1', 10)
    land_pub = node.create_publisher(VehicleLandDetected, '/fmu/out/vehicle_land_detected', 10)
    info_pub = node.create_publisher(CameraInfo, '/camera/camera/infra1/camera_info', 10)
    tag_pub = node.create_publisher(AprilTagDetectionArray, '/detections', 10)
    gain_pub = node.create_publisher(Float64MultiArray, '/apriltag_pid/gains_command', 10)
    state = dict(stage='', armed=False, nav=0, landed=True, actual=[2.,3.,-1.],
                 target=[2.,3.,-1.], heartbeat=0, commands=[], velocities=[], gains=None,
                 sent_start=False, last_setpoint=0., tracking_seen=False)
    def command(m):
        state['commands'].append(m.command)
        if m.command == VehicleCommand.VEHICLE_CMD_DO_SET_MODE:
            assert state['heartbeat'] >= 20
            assert time.monotonic() - state['start_at'] >= 1.0
            state['nav'] = VehicleStatus.NAVIGATION_STATE_OFFBOARD
        elif m.command == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM:
            assert state['nav'] == VehicleStatus.NAVIGATION_STATE_OFFBOARD and m.param1 == 1
            state['armed'] = True
        else:
            raise AssertionError(f'Unexpected command {m.command}')
    def target(m):
        state['last_setpoint'] = time.monotonic()
        if math.isfinite(m.position[0]):
            assert all(math.isnan(v) for v in m.velocity)
            state['target'] = [float(v) for v in m.position]
        else:
            assert all(math.isnan(v) for v in m.position)
            assert all(math.isfinite(v) for v in m.velocity)
            assert math.hypot(*m.velocity[:2]) <= .30001 and abs(m.velocity[2]) <= .20001
            state['velocities'].append((time.monotonic(),list(m.velocity)))
    def preview(m):
        if not enabled: state['target'] = [m.point.x,m.point.y,m.point.z]
    subs = [node.create_subscription(VehicleCommand,'/fmu/in/vehicle_command',command,qos_profile_sensor_data),
            node.create_subscription(TrajectorySetpoint,'/fmu/in/trajectory_setpoint',target,qos_profile_sensor_data),
            node.create_subscription(OffboardControlMode,'/fmu/in/offboard_control_mode',lambda _: state.update(heartbeat=state['heartbeat']+1),qos_profile_sensor_data),
            node.create_subscription(String,'/apriltag_pid/state',lambda m:state.update(stage=m.data.split(' |')[0]),10),
            node.create_subscription(Float64MultiArray,'/apriltag_pid/gains_state',lambda m:state.update(gains=list(m.data)),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)),
            node.create_subscription(PointStamped,'/apriltag_pid/target_position',preview,10)]
    ws=Path(__file__).resolve().parents[3]
    label=f'tracking_{fault or "normal"}_{enabled}'
    output=(folder/(label+'.log')).open('w')
    proc=subprocess.Popen([str(ws/'install/px4_hold_test/lib/px4_hold_test/apriltag_follow_pid'),
        '--ros-args','-p',f'enable_commands:={str(enabled).lower()}',
        '-p','required_stable_samples:=10','-p','phase_hold_cycles:=3',
        '-p','tag_timeout_s:=0.15','-p','tag_loss_grace_s:=0.4',
        '-p','tag_filter_alpha:=1.0','-p',f'log_directory:={folder}'],stdin=subprocess.PIPE,stdout=output,stderr=output)
    begin=time.monotonic(); phase=0; phase_at=begin; send_tag=True; tag_mode='valid'; fault_at=None
    invalid_modes=['wrong_id','stale','nan_corner','duplicate']; invalid_index=0; frozen_stamp=None
    def key(k): proc.stdin.write(k.encode()); proc.stdin.flush()
    try:
        while proc.poll() is None and time.monotonic()-begin<20:
            now=time.monotonic(); stamp=node.get_clock().now().nanoseconds//1000
            if phase==0 and now-begin>1.5:
                key('s'); state['start_at']=now; state['sent_start']=True; phase=1; phase_at=now
            if fault=='ground_bridge' and phase==1 and now-phase_at>1:
                assert state['heartbeat']==0 and not state['commands']; key('q'); phase=99
            if phase==1 and state['stage']=='HOLD':
                # A wrong target ID must not permit f.
                tag_mode='wrong_id'; phase=2; phase_at=now
            if phase==2 and now-phase_at>.3:
                key('f'); phase=3; phase_at=now
            if phase==3 and now-phase_at>.25:
                assert state['stage']=='HOLD'
                invalid_index+=1
                if invalid_index<len(invalid_modes):
                    tag_mode=invalid_modes[invalid_index]; phase=2; phase_at=now; frozen_stamp=None
                else:
                    tag_mode='valid'; phase=4; phase_at=now
            if phase==4 and now-phase_at>.25:
                key('f'); phase=5; phase_at=now
            if phase==5 and state['stage']=='TRACK' and now-phase_at>.25:
                state['tracking_seen']=True
                if enabled:
                    assert state['velocities']
                    v=state['velocities'][-1][1]
                    # yaw pi/2: forward->east, right->south, up->negative down.
                    assert v[0]<0 and v[1]>0 and v[2]<0, v
                if fault:
                    fault_at=now; phase=90
                    if fault=='quit': key('q')
                else:
                    send_tag=False; phase=6; phase_at=now
            if phase==6 and state['stage']=='TRACK_LOST_GRACE':
                if enabled: assert max(abs(v) for v in state['velocities'][-1][1])==0
                send_tag=True; phase=7; phase_at=now
            if phase==7 and state['stage']=='TRACK':
                send_tag=False; phase=8; phase_at=now
            if phase==8 and state['stage']=='HOLD':
                send_tag=True; phase=9; phase_at=now
            if phase==9 and now-phase_at>.3:
                assert state['stage']=='HOLD'  # late reacquisition requires f.
                # Clamped readback; NaN command afterwards must preserve accepted gains.
                gain_pub.publish(Float64MultiArray(data=[9.,-1.,3.]*3)); phase=10; phase_at=now
            if phase==10 and now-phase_at>.2:
                assert state['gains']==[5.,0.,2.]*3,state['gains']
                gain_pub.publish(Float64MultiArray(data=[float('nan')]*9)); phase=11; phase_at=now
            if phase==11 and now-phase_at>.2:
                assert state['gains']==[5.,0.,2.]*3
                key('f'); phase=12; phase_at=now
            if phase==12 and state['stage']=='TRACK':
                key('p'); phase=13; phase_at=now
            if phase==13 and state['stage']=='HOLD':
                key('q'); phase=99
            if fault_at and fault=='takeover': state['nav']=VehicleStatus.NAVIGATION_STATE_POSCTL
            state['actual']=list(state['target'])
            state['landed']=state['actual'][2]>-1.1
            local=VehicleLocalPosition(); local.timestamp=stamp; local.timestamp_sample=stamp
            local.x,local.y,local.z=state['actual']; local.heading=math.pi/2
            local.xy_valid=local.z_valid=local.v_xy_valid=local.v_z_valid=local.heading_good_for_control=True
            local.xy_reset_counter=int(bool(fault_at) and fault=='reset')
            if not(fault_at and fault=='stale_position'): local_pub.publish(local)
            status=VehicleStatus(); status.timestamp=stamp; status.arming_state=2 if state['armed'] else 1; status.nav_state=state['nav']
            if not(fault_at and fault=='stale_status'): status_pub.publish(status)
            land=VehicleLandDetected(); land.timestamp=stamp; land.landed=state['landed']; land_pub.publish(land)
            info=CameraInfo(); info.header.stamp=node.get_clock().now().to_msg(); info.header.frame_id='camera_infra1_optical_frame'; info.width=640; info.height=480
            info.p=[400.,0.,320.,0.,0.,400.,240.,0.,0.,0.,1.,0.]; info_pub.publish(info)
            if send_tag:
                tags=AprilTagDetectionArray(); tags.header=info.header
                tag=AprilTagDetection(); tag.family='tag36h11'; tag.id=2 if tag_mode=='wrong_id' else 1; tag.decision_margin=50.
                tag.centre.x=380.; tag.centre.y=200.
                # Square at z=1.5 m; fx=fy=400, true size=.168.
                half=400*.168/1.5/2
                for c,(x,y) in zip(tag.corners,[(-1,-1),(1,-1),(1,1),(-1,1)]): c.x=380.+x*half; c.y=200.+y*half
                if tag_mode=='stale': tags.header.stamp.sec-=1
                if tag_mode=='nan_corner': tag.corners[0].x=float('nan')
                if tag_mode=='duplicate':
                    if frozen_stamp is None: frozen_stamp=tags.header.stamp
                    tags.header.stamp=frozen_stamp
                tags.detections=[tag]; tag_pub.publish(tags)
            # Drain callbacks so the mock does not react to queued old states.
            for _ in range(20): executor.spin_once(timeout_sec=0.0)
            time.sleep(.01)
        assert proc.poll()==0,(label,phase,state['stage'])
        if fault!='ground_bridge': assert state['tracking_seen'],label
        if not enabled: assert state['heartbeat']==0 and not state['commands'] and not state['velocities']
        if fault_at and fault!='quit': assert state['last_setpoint']-fault_at<1.2
        assert VehicleCommand.VEHICLE_CMD_NAV_LAND not in state['commands']
        print('PASS',label,flush=True)
    finally:
        if proc.poll() is None: proc.kill(); proc.wait()
        output.close(); executor.shutdown(); node.destroy_node(); bridge.destroy_node()


def main():
    rclpy.init()
    folder=Path(tempfile.mkdtemp(prefix='apriltag-tracking-test-'))
    print('Logs',folder,flush=True)
    try:
        scenario(folder)
        for fault in ['reset','takeover','stale_position','stale_status','quit','ground_bridge']:
            scenario(folder,fault)
        scenario(folder,enabled=False)
    finally: rclpy.shutdown()

if __name__=='__main__': main()
