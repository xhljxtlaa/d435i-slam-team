#!/usr/bin/env python3
"""Run the course hover controller against real PX4 SITL and Gazebo dynamics."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import pty
import re
import signal
import socket
import subprocess
import time

# These settings apply before importing ROS and all controller children inherit them.
os.environ['ROS_DOMAIN_ID'] = '87'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
import rclpy
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import VehicleLandDetected, VehicleLocalPosition, VehicleStatus, TrajectorySetpoint


class Observer:
    def __init__(self, folder):
        self.node = rclpy.create_node('task1_sitl_observer')
        self.position = self.status = self.land = self.setpoint = None
        self.phase = 'initializing'
        self.started = time.monotonic()
        self.rows = []
        self.subscriptions = [
            self.node.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.on_position, qos_profile_sensor_data),
            self.node.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', self.on_status, qos_profile_sensor_data),
            self.node.create_subscription(VehicleLandDetected, '/fmu/out/vehicle_land_detected', self.on_land, qos_profile_sensor_data),
            self.node.create_subscription(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', self.on_setpoint, qos_profile_sensor_data),
        ]
        self.file = (folder / 'trajectory.csv').open('w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(['wall_elapsed_s', 'timestamp_sample_us', 'phase', 'x', 'y', 'z', 'vx', 'vy', 'vz',
                              'heading', 'xy_valid', 'z_valid', 'nav_state', 'arming_state', 'target_x', 'target_y', 'target_z'])

    def on_position(self, msg):
        self.position = msg
        target = list(self.setpoint.position) if self.setpoint else [math.nan] * 3
        row = [time.monotonic() - self.started, msg.timestamp_sample, self.phase,
               msg.x, msg.y, msg.z, msg.vx, msg.vy, msg.vz, msg.heading, msg.xy_valid, msg.z_valid,
               self.status.nav_state if self.status else -1, self.status.arming_state if self.status else -1, *target]
        self.writer.writerow(row)
        self.rows.append(row)

    def on_status(self, msg):
        self.status = msg

    def on_land(self, msg):
        self.land = msg

    def on_setpoint(self, msg):
        self.setpoint = msg

    def pump(self, duration):
        until = time.monotonic() + duration
        while time.monotonic() < until:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def wait(self, condition, timeout, label):
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            self.pump(0.05)
            if condition():
                return
        details = {key: str(value) for key, value in [('status', self.status), ('land', self.land), ('position', self.position)]}
        raise RuntimeError(f'{label} timed out: {details}')

    def close(self):
        self.file.close()
        self.node.destroy_node()


class Simulation:
    def __init__(self, px4, folder, gui, world=None):
        self.px4 = px4
        self.folder = folder
        self.build = px4 / 'build/px4_sitl_default'
        self.models = px4 / 'Tools/simulation/gazebo-classic/sitl_gazebo-classic'
        self.env = os.environ.copy()
        self.env.update(PX4_SIM_MODEL='gazebo-classic_iris', PX4_SIM_SPEED_FACTOR='1', PX4_UXRCE_DDS_PORT='8888',
                        GAZEBO_MASTER_URI='http://127.0.0.1:11345', GAZEBO_MODEL_DATABASE_URI='', GAZEBO_IP='127.0.0.1',
                        LIBGL_ALWAYS_SOFTWARE='1', LP_NUM_THREADS='2',
                        PX4_PARAM_UXRCE_DDS_PTCFG='1', PX4_PARAM_COM_RC_IN_MODE='4')
        self.env['PATH'] = str(self.build / 'bin') + ':' + self.env['PATH']
        self.env['GAZEBO_MODEL_PATH'] = str(self.models / 'models') + ':/usr/share/gazebo-11/models'
        self.env['GAZEBO_PLUGIN_PATH'] = str(self.build / 'build_gazebo-classic')
        self.env['LD_LIBRARY_PATH'] = str(self.build / 'build_gazebo-classic') + ':' + self.env.get('LD_LIBRARY_PATH', '')
        self.processes = []
        self.logs = []
        self.gui = gui
        self.world = world or self.models / "worlds/empty.world"
        self.flight_process = None

    def launch(self, args, name, cwd=None, env=None):
        log = (self.folder / (name + '.log')).open('w')
        self.logs.append(log)
        proc = subprocess.Popen(args, cwd=cwd, env=env or self.env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self.processes.append(proc)
        return proc

    def start(self):
        expected_binary = (self.build / 'bin/px4').resolve()
        for entry in Path('/proc').glob('[0-9]*'):
            try:
                if (entry / 'exe').resolve() == expected_binary:
                    raise RuntimeError(f'PX4 SITL is already running (PID {entry.name}). Stop the previous simulation first.')
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                continue
        with socket.socket() as probe:
            if probe.connect_ex(('127.0.0.1', 11345)) == 0:
                raise RuntimeError('Gazebo port 11345 is occupied. Stop the previous simulation before restarting.')
        server = self.launch(['gzserver', '--verbose', '--seed', '42', str(self.world)], 'gazebo')
        time.sleep(2)
        for attempt in range(15):
            if server.poll() is not None:
                raise RuntimeError('Gazebo server exited; see gazebo.log')
            try:
                result = subprocess.run(['gz', 'model', '--spawn-file=' + str(self.models / 'models/iris/iris.sdf'),
                                         '--model-name=iris', '-x', '1.01', '-y', '0.98', '-z', '0.83'],
                                        env=self.env, capture_output=True, text=True, timeout=8)
                if result.returncode == 0 and 'not running' not in result.stderr:
                    break
            except subprocess.TimeoutExpired:
                pass
            time.sleep(1)
        else:
            raise RuntimeError('Could not spawn Gazebo Iris')
        rootfs = self.folder / 'rootfs'
        rootfs.mkdir()
        self.flight_process = self.launch([str(self.build / 'bin/px4'), '-d', str(self.build / 'etc'), '-w', str(rootfs)], 'px4', cwd=rootfs)
        time.sleep(.5)
        if self.flight_process.poll() is not None:
            raise RuntimeError('PX4 failed to stay running; see px4.log: ' + (self.folder / 'px4.log').read_text(errors='replace')[-2000:])
        if self.gui:
            gui_env = dict(self.env, QT_QPA_PLATFORM='xcb')
            self.launch(['gzclient', '--verbose'], 'gazebo_gui', env=gui_env)

    def command(self, module, *args):
        if self.flight_process is None or self.flight_process.poll() is not None:
            raise RuntimeError('Owned SITL process has exited')
        result = subprocess.run([str(self.build / ('bin/px4-' + module)), *map(str, args)],
                                env=self.env, cwd=self.folder, text=True, capture_output=True, timeout=15)
        with (self.folder / 'commands.log').open('a') as log:
            log.write(' '.join([module, *map(str, args)]) + '\n' + result.stdout + result.stderr)
        if result.returncode:
            raise RuntimeError(result.stdout + result.stderr)
        return result.stdout

    def parameter(self, name):
        output = self.command('param', 'show', name)
        match = re.search(re.escape(name) + r'[^\n]*:\s*([-+0-9.eE]+)', output)
        if not match:
            raise RuntimeError('Cannot read parameter: ' + output)
        return float(match[1])

    def close(self):
        for proc in reversed(self.processes):
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGTERM)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
        for log in self.logs:
            log.close()


def trial(args, folder, variant, baseline):
    folder.mkdir(parents=True)
    observer = Observer(folder)
    sim = Simulation(args.px4, folder, args.gui, args.world)
    controller = None
    terminal = None
    controller_log = None
    try:
        sim.start()
        observer.wait(lambda: observer.status is not None, 45, 'DDS status')
        # The experiment uses no manual RC input. This execution setting is identical in all rounds.
        sim.command('param', 'set', 'COM_RC_IN_MODE', 4)
        observer.wait(lambda: observer.position is not None and observer.land is not None
                      and observer.position.xy_valid and observer.position.z_valid and observer.land.landed
                      and observer.status.pre_flight_checks_pass, 60, 'Ground flight readiness')
        original = sim.parameter('MPC_Z_VEL_P_ACC')
        baseline = original if baseline is None else baseline
        value = baseline if variant == 'baseline' else baseline * 1.10
        sim.command('param', 'set', 'MPC_Z_VEL_P_ACC', value)
        actual = sim.parameter('MPC_Z_VEL_P_ACC')
        if abs(actual - value) > 1e-5:
            raise RuntimeError('PID readback mismatch')
        (folder / 'parameters.txt').write_text(sim.command('param', 'show', '-a'))
        sim.command('param', 'save', folder / 'parameters.bson')
        observer.pump(2)
        observer.phase = 'capture'
        master, slave = pty.openpty()
        terminal = (master, slave)
        controller_log = (folder / 'controller.log').open('w')
        controller = subprocess.Popen([str(args.controller), '--ros-args', '-p', f'target_height_m:={args.height}'],
                                      stdin=slave, stdout=controller_log, stderr=subprocess.STDOUT, env=os.environ.copy())
        observer.pump(3)
        if '目标锁定' not in (folder / 'controller.log').read_text():
            raise RuntimeError('Course hover did not lock initial position')
        initial_z = float(observer.position.z)
        observer.phase = 'takeoff_and_hold'
        os.write(master, b's')
        observer.wait(lambda: observer.status.arming_state == VehicleStatus.ARMING_STATE_ARMED, 15, 'Offboard arming')
        observer.wait(lambda: observer.setpoint is not None and observer.setpoint.position[2] < initial_z - args.height * .9
                      and abs(observer.position.z - observer.setpoint.position[2]) < 0.12,
                      20, 'Hover height')
        hold_until = time.monotonic() + args.hold_seconds
        while time.monotonic() < hold_until:
            observer.pump(.05)
            if observer.status.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD or observer.status.arming_state != VehicleStatus.ARMING_STATE_ARMED:
                raise RuntimeError('Hover interrupted: Offboard/armed status lost; trial rejected')
            if controller.poll() is not None or '位置或飞控状态失效' in (folder / 'controller.log').read_text():
                raise RuntimeError('Hover controller stopped or stale telemetry; trial rejected')
        if observer.position.z > initial_z - args.height + .12:
            raise RuntimeError('Height tracking lost; trial rejected')
        observer.phase = 'landing'
        sim.command('commander', 'land')
        observer.wait(lambda: observer.land.landed and observer.status.arming_state == VehicleStatus.ARMING_STATE_DISARMED,
                      35, 'Landing and automatic disarm')
        os.write(master, b'q')
        controller.wait(timeout=4)
        observer.pump(1)
        result = {'variant': variant, 'gain_parameter': 'MPC_Z_VEL_P_ACC', 'baseline': baseline,
                  'actual_gain': actual, 'height_m': args.height, 'hover_seconds': args.hold_seconds,
                  'samples': len(observer.rows), 'completed': True}
        (folder / 'result.json').write_text(json.dumps(result, indent=2))
        print('TRIAL_COMPLETE', folder.name, json.dumps(result), flush=True)
        return baseline
    finally:
        if controller is not None and controller.poll() is None:
            controller.terminate()
            try:
                controller.wait(timeout=3)
            except subprocess.TimeoutExpired:
                controller.kill()
                controller.wait()
        if terminal:
            for fd in terminal:
                os.close(fd)
        if controller_log:
            controller_log.close()
        observer.close()
        sim.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--px4', type=Path, default=Path('/home/he/px4-sitl-lab/PX4-Autopilot'))
    parser.add_argument('--controller', type=Path, default=Path('/home/he/px4-sitl-lab/hover-build/px4_position_hold_guarded'))
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--repeats', type=int, default=3)
    parser.add_argument('--variants', nargs='+', choices=['baseline','modified'], default=['baseline','modified'])
    parser.add_argument('--hold-seconds', type=float, default=20)
    parser.add_argument('--height', type=float, default=0.5)
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--no-gazebo-gui', dest='gui', action='store_false')
    parser.set_defaults(gui=False)
    parser.add_argument('--world', type=Path, default=Path(__file__).parent / 'hover.world')
    args = parser.parse_args()
    args.output = args.output.resolve()
    def stop_requested(signum, frame):
        raise KeyboardInterrupt('Simulation termination requested')
    for stop_signal in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(stop_signal, stop_requested)
    rclpy.init()
    baseline = None
    try:
        for index in range(1, args.repeats + 1):
            for variant in args.variants:
                baseline = trial(args, args.output / f'{index:02d}_{variant}', variant, baseline)
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
