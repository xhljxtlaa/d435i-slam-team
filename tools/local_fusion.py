#!/usr/bin/env python3
"""Manage only this computer's disarmed D435i/PX4 observation stack."""
import fcntl,json,os,signal,subprocess,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
STATE=Path.home()/'.local/state/d435i-local-fusion'
STATE.mkdir(parents=True,exist_ok=True)
RECORD=STATE/'session.json'
DEVICE=Path('/dev/serial/by-path/pci-0000:00:14.0-usb-0:4:1.0-port0')

def ticks(pid):
    try:return Path(f'/proc/{pid}/stat').read_text().rsplit(')',1)[1].split()[19]
    except (OSError,IndexError):return None

def session():
    try:
        data=json.loads(RECORD.read_text())
        return data if ticks(data['pid'])==data['ticks'] else None
    except (OSError,ValueError,KeyError):return None

def recover_previous_run():
    """Remove process groups left by this launcher after its manager exited."""
    try:
        run = Path(json.loads(RECORD.read_text())['logs']).resolve()
    except (OSError, ValueError, KeyError):
        return
    if session() or run.parent != STATE.resolve() or not run.name.startswith('run_'):
        return
    owned_logs = {str(run / (name + '.log')) for name in ('agent', 'camera', 'vins', 'bridge', 'rviz')}
    groups = []
    for entry in Path('/proc').glob('[0-9]*'):
        pid = int(entry.name)
        try:
            if os.getsid(pid) == pid and os.readlink(entry / 'fd/1') in owned_logs:
                groups.append(pid)
        except OSError:
            continue
    for sig in (signal.SIGINT, signal.SIGTERM):
        for group in groups:
            try:
                os.killpg(group, sig)
            except ProcessLookupError:
                pass
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline and any(ticks(group) for group in groups):
            time.sleep(.1)
        if not any(ticks(group) for group in groups):
            RECORD.unlink(missing_ok=True)
            return
    raise RuntimeError('上次融合的残留进程未退出，请查看日志：' + str(run))


def start():
    lock=(STATE/'lock').open('w')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:raise RuntimeError('本机融合已在运行，请使用“本机融合状态”。')
    recover_previous_run()
    if not DEVICE.exists():raise RuntimeError(f'没有找到飞控串口：{DEVICE}。请接上飞控数据线。')
    if not os.access(DEVICE,os.R_OK|os.W_OK):raise RuntimeError(f'没有串口读写权限：{DEVICE}')
    cameras=[]
    for usb in Path('/sys/bus/usb/devices').glob('*'):
        try:
            if (usb/'idVendor').read_text().strip()=='8086' and (usb/'idProduct').read_text().strip()=='0b3a':cameras.append(usb)
        except OSError:pass
    if not cameras:raise RuntimeError('没有识别到 D435i，请检查 USB 连接和供电。')
    for usb in cameras:
        speed=(usb/'speed').read_text().strip()
        if float(speed)<5000:raise RuntimeError(f'D435i 当前只有 {speed} Mb/s；请恢复 USB 3 连接后启动。')
    for entry in Path('/proc').glob('[0-9]*'):
        try:
            argv=(entry/'cmdline').read_bytes().split(b'\0');name=Path(os.fsdecode(argv[0])).name
            if name in ('px4','vins_node','realsense2_camera_node') or any(b'/tools/px4_bridge.py' in a for a in argv):
                raise RuntimeError(f'已有仿真/定位程序运行：PID {entry.name}，{name}。请先正常停止原程序，避免重复启动。')
        except (FileNotFoundError,PermissionError,ProcessLookupError):pass
    run=STATE/time.strftime('run_%Y%m%d_%H%M%S');run.mkdir()
    env=os.environ.copy();env.update(ROS_DOMAIN_ID='32',ROS_LOCALHOST_ONLY='0',SLAM_RECORD='false',PYTHONUNBUFFERED='1')
    children=[];logs=[]
    def stop(signum,frame):raise KeyboardInterrupt
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):signal.signal(sig,stop)
    def launch(name,args):
        log=(run/(name+'.log')).open('w');logs.append(log)
        p=subprocess.Popen(args,cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        children.append((name,p))
    try:
        RECORD.write_text(json.dumps({'pid':os.getpid(),'ticks':ticks(os.getpid()),'logs':str(run)},ensure_ascii=False))
        commands=[('agent',[str(ROOT/'vins_ws/start_px4_agent.sh'),str(DEVICE),'921600']),
                  ('camera',[str(ROOT/'vins_ws/start_camera.sh')]),
                  ('vins',[str(ROOT/'vins_ws/start.sh')]),
                  ('bridge',[str(ROOT/'vins_ws/start_px4_bridge.sh'),'--ros-args','--params-file',str(ROOT/'vins_ws/config/d435i/px4.example.yaml'),'-p','send_to_px4:=true','-p','disarmed_only:=true','-p','ground_pose_continuity:=true'])]
        for name,args in commands:
            launch(name,args);time.sleep(.8)
            failed=[n for n,p in children if p.poll() is not None]
            if failed:raise RuntimeError('启动失败：'+','.join(failed)+'。日志目录：'+str(run))
        print('四个程序已启动，正在打开融合轨迹窗口。',flush=True)
        print('ROS 域 32；地面未解锁模式；不启动飞行控制；不录制原始数据。',flush=True)
        print('进程存在不等于定位有效，请观察 RViz 和状态消息。',flush=True)
        print('日志：'+str(run)+'\n关闭此终端或按 Ctrl+C 将停止本次链路。',flush=True)
        launch('rviz',['/home/he/.local/bin/d435i-px4-rviz'])
        while True:
            for name,p in children:
                if name!='rviz' and p.poll() is not None:
                    tail='\n'.join((run/(name+'.log')).read_text(errors='replace').splitlines()[-12:])
                    raise RuntimeError(f'{name} 已退出，停止本次链路。\n{tail}\n日志：{run}')
            time.sleep(1)
    finally:
        for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):
            signal.signal(sig, signal.SIG_IGN)
        for name,p in reversed(children):
            if p.poll() is None:
                try:os.killpg(p.pid,signal.SIGINT);p.wait(timeout=6)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid,signal.SIGTERM)
                    try:p.wait(timeout=3)
                    except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
                except ProcessLookupError:pass
        for log in logs:log.close()
        RECORD.unlink(missing_ok=True)
        print('本次融合链路已停止。',flush=True)

def main():
    mode=sys.argv[1] if len(sys.argv)>1 else 'start'
    if mode=='start':start()
    elif mode in ('stop','status'):
        data=session()
        if not data:
            if mode == 'stop':
                with (STATE/'lock').open('a') as lock:
                    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    recover_previous_run()
            print('本机一键融合管理进程未运行。')
            return
        if mode=='stop':os.kill(data['pid'],signal.SIGTERM);print('已请求停止本次融合链路。')
        else:print(f"本机融合管理进程运行中，PID {data['pid']}\n日志：{data['logs']}\n定位有效性请查看轨迹窗口和日志。")
    else:raise RuntimeError('用法：start / stop / status')
if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:pass
    except Exception as error:
        print('错误：'+str(error),flush=True)
        if sys.stdin.isatty():
            try:input('按回车关闭窗口。')
            except (EOFError,KeyboardInterrupt):pass
        sys.exit(1)
