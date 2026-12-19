"""Regression checks for the patched course node, using an isolated mock PX4."""
import os
os.environ['ROS_DOMAIN_ID']='87'
os.environ['ROS_LOCALHOST_ONLY']='1'
import argparse,math,pty,signal,subprocess,tempfile,time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import (VehicleLocalPosition,VehicleStatus,VehicleLandDetected,
                          VehicleCommand,TrajectorySetpoint,OffboardControlMode)

def scenario(binary,folder,fault):
    node=rclpy.create_node('mock_'+fault)
    local_pub=node.create_publisher(VehicleLocalPosition,'/fmu/out/vehicle_local_position_v1',10)
    status_pub=node.create_publisher(VehicleStatus,'/fmu/out/vehicle_status_v1',10)
    land_pub=node.create_publisher(VehicleLandDetected,'/fmu/out/vehicle_land_detected',10)
    state={'nav':0,'armed':fault=='airborne_start','landed':fault!='airborne_start',
           'commands':[],'setpoints':[],'heartbeats':0,'mode_at':None,'arm_at':None,
           'start':None,'airborne':False}
    def command(m):
        now=time.monotonic();state['commands'].append((m.command,m.param1,now))
        if m.command==VehicleCommand.VEHICLE_CMD_DO_SET_MODE:
            assert state['heartbeats']>=20
            assert now-state['start']>=1.05
            state['mode_at']=now
        elif m.command==VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM:
            assert m.param1==1 and state['nav']==VehicleStatus.NAVIGATION_STATE_OFFBOARD
            assert state['mode_at'] and now-state['mode_at']>=.2
            state['arm_at']=now
        else: raise AssertionError(('Unexpected command',m.command))
    def target(m):
        xyz=[float(x) for x in m.position]
        assert all(math.isfinite(x) for x in xyz)
        assert all(math.isnan(v) for v in m.velocity)
        state['setpoints'].append((time.monotonic(),xyz))
        assert abs(xyz[0]-2)<1e-5 and abs(xyz[1]-3)<1e-5,xyz
        if xyz[2]<-1.1:
            assert state['armed'] and state['nav']==VehicleStatus.NAVIGATION_STATE_OFFBOARD
            assert abs(xyz[2]+1.6)<1e-5
            state['airborne']=True
    subscriptions=[
        node.create_subscription(VehicleCommand,'/fmu/in/vehicle_command',command,qos_profile_sensor_data),
        node.create_subscription(TrajectorySetpoint,'/fmu/in/trajectory_setpoint',target,qos_profile_sensor_data),
        node.create_subscription(OffboardControlMode,'/fmu/in/offboard_control_mode',lambda _:state.update(heartbeats=state['heartbeats']+1),qos_profile_sensor_data)]
    conflict=None
    if fault=='publisher_conflict':conflict=node.create_publisher(TrajectorySetpoint,'/fmu/in/trajectory_setpoint',10)
    master,slave=pty.openpty();log=(folder/(fault+'.log')).open('w')
    proc=subprocess.Popen([str(binary),'--ros-args','-p','required_stable_samples:=5'],stdin=slave,stdout=log,stderr=log)
    began=time.monotonic();fault_at=None;early_key=False;quit_sent=False;fixed_stamp=None;last_land_sent=0
    def key(c):os.write(master,c.encode())
    try:
        deadline=10 if fault in ['mode_no_feedback','arm_no_feedback','preflight_failed'] else 6
        while proc.poll() is None and time.monotonic()-began<deadline:
            now=time.monotonic();age=now-began
            if age>1.1 and not early_key:
                assert not state['commands'] and not state['setpoints']
                key('s');state['start']=now;early_key=True
            if state['mode_at'] and now-state['mode_at']>.25 and fault!='mode_no_feedback':
                state['nav']=VehicleStatus.NAVIGATION_STATE_OFFBOARD
            if state['arm_at'] and now-state['arm_at']>.25 and fault!='arm_no_feedback':
                state['armed']=True;state['landed']=False
            if state['airborne'] and not fault_at:
                fault_at=now
                if fault=='takeover':state['nav']=VehicleStatus.NAVIGATION_STATE_POSCTL
                if fault=='recapture_airborne':key('r')
                if fault=='quit':key('q');quit_sent=True
                if fault=='signal':proc.send_signal(signal.SIGINT);quit_sent=True
            if fault_at and fault=='takeover':state['nav']=VehicleStatus.NAVIGATION_STATE_POSCTL
            stamp=node.get_clock().now().nanoseconds//1000
            local=VehicleLocalPosition();local.timestamp=stamp;local.timestamp_sample=stamp
            local.x,local.y,local.z=2.,3.,-1.;local.heading=0.
            local.xy_valid=local.z_valid=local.v_xy_valid=local.v_z_valid=True
            local.heading_good_for_control=fault!='prearm_heading_flag_false'
            if fault=='stale_data':local.timestamp_sample=1
            if fault=='duplicate_data':
                if fixed_stamp is None:fixed_stamp=stamp
                local.timestamp_sample=fixed_stamp
            if fault=='invalid_samples':
                if .55<age<.62:local.x=10.
                if age<=.55 or .62<=age<.75:local.xy_valid=False
            if fault_at and fault=='position_jump':local.x=5.
            if fault_at and fault=='ekf_reset':local.xy_reset_counter=1
            if not(fault_at and fault=='stale_position'):local_pub.publish(local)
            status=VehicleStatus();status.timestamp=1 if fault=='stale_status_stamp' else stamp
            status.arming_state=2 if state['armed'] else 1;status.nav_state=state['nav']
            status.pre_flight_checks_pass=fault!='preflight_failed'
            if not(fault_at and fault=='stale_status'):status_pub.publish(status)
            land=VehicleLandDetected();land.timestamp=1 if fault=='stale_land' else stamp;land.landed=state['landed']
            if fault!='slow_land' or age<.6 or now-last_land_sent>=1.1:
                land_pub.publish(land);last_land_sent=now
            for _ in range(20):rclpy.spin_once(node,timeout_sec=0)
            if fault in ['stale_data','duplicate_data','airborne_start','publisher_conflict','stale_land','stale_status_stamp'] and age>2.5:
                assert not state['commands'];key('q');quit_sent=True
            if fault in ['mode_no_feedback','arm_no_feedback','preflight_failed'] and state['mode_at'] and now-state['mode_at']>6.3:
                if fault in ['mode_no_feedback','preflight_failed']:assert not state['arm_at']
                assert state['setpoints'][-1][0]<now-.3
                key('q');quit_sent=True
            if fault_at and now-fault_at>1.5 and not quit_sent:
                if fault in ['position_jump','ekf_reset','takeover','stale_status','stale_position']:
                    assert state['setpoints'][-1][0]-fault_at<1.2
                else:assert state['setpoints'][-1][0]>now-.3
                key('q');quit_sent=True
            time.sleep(.02)
        assert proc.poll()==0,(fault,proc.poll())
        if fault not in ['stale_data','duplicate_data','airborne_start','publisher_conflict','stale_land','stale_status_stamp','mode_no_feedback','arm_no_feedback','preflight_failed']:
            assert state['airborne'],(fault,'did not reach hover')
        print('PASS',fault,flush=True)
    finally:
        if proc.poll() is None:proc.kill();proc.wait()
        os.close(master);os.close(slave);log.close();node.destroy_node()

def main():
    p=argparse.ArgumentParser();p.add_argument('binary',type=Path);args=p.parse_args()
    folder=Path(tempfile.mkdtemp(prefix='course-hover-regression-'));print('LOGS',folder,flush=True)
    rclpy.init()
    try:
        for fault in ['normal','invalid_samples','stale_data','duplicate_data','mode_no_feedback','arm_no_feedback',
                      'position_jump','ekf_reset','takeover','stale_status','stale_position','airborne_start',
                      'publisher_conflict','recapture_airborne','quit','signal','slow_land','stale_land','stale_status_stamp','prearm_heading_flag_false','preflight_failed']:
            scenario(args.binary,folder,fault)
    finally:rclpy.shutdown()
if __name__=='__main__':main()
