"""Host_2 bench supervisor. Replace the course session with a temporary camera and VINS pair."""
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess as sp
import sys
import time

import yaml

HERE = Path(__file__).resolve().parent
COURSE = Path.home() / 'd435i_vins_px4_uav'
VINS = COURSE / 'vins_ws_clean'
CONFIG = VINS / 'src/VINS-Fusion-ROS2-Humble/config/realsense_d435i/realsense_stereo_imu_config.yaml'


def local_config(config, dest):
    # Keep calibration files and all VINS output away from the course directory.
    text = config.read_text()
    dest.mkdir()
    for name in ('cam0_calib', 'cam1_calib'):
        pattern = rf'^{name}:\s*["\x27]?([^"\x27#\s]+).*$'
        match = re.search(pattern, text, flags=re.M)
        if not match:
            raise ValueError(f'Missing {name} in {config}')
        copy = dest / f'{name}.yaml'
        shutil.copyfile(config.parent / match[1], copy)
        text = re.sub(pattern, f'{name}: "{copy.name}"', text, flags=re.M)
    text, count = re.subn(r'^output_path:.*$', f'output_path: "{dest}/"', text, flags=re.M)
    if count != 1:
        raise ValueError('Cannot isolate VINS output_path')
    path = dest / config.name
    path.write_text(text)
    return path


def run_ros(setup, command, log):
    # Each child gets its own workspace, without the benchmark Python wheels.
    env = os.environ.copy()
    env.pop('PYTHONPATH', None)
    env.pop('PYTHONNOUSERSITE', None)
    with open(log, 'w') as stream:
        return sp.Popen(['bash', '-ec', 'source /opt/ros/humble/setup.bash; source "$1"; shift; exec "$@"',
                         'joint', str(setup), *map(str, command)], env=env, stdout=stream,
                        stderr=sp.STDOUT, start_new_session=True)


def stop_owned(process):
    for sig, seconds in ((signal.SIGINT, 5), (signal.SIGTERM, 2), (signal.SIGKILL, 1)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            break
        until = time.monotonic()+seconds
        while time.monotonic() < until:
            process.poll()
            try:
                os.killpg(process.pid, 0)
            except ProcessLookupError:
                return
            time.sleep(.1)
    process.poll()


def existing():
    for path in Path('/proc').glob('[0-9]*/comm'):
        try:
            if path.read_text().strip().startswith(('realsense2_cam','vins_node','vins_px4_odom','component_conta')):
                return True
        except OSError:
            pass
    return False


def camera_command(settings):
    args = ['ros2', 'launch', 'realsense2_camera', 'rs_launch.py']
    for name, value in settings.items():
        # The course driver exposes this sensor option after startup.
        if name == 'depth_module.emitter_enabled':
            continue
        arg = str(value).lower() if isinstance(value, bool) else str(value)
        args.append(f'{name}:={arg}')
    return args


def test():
    os.chdir(HERE)
    owned = {}
    # Limit the transport experiment to this benchmark and its child nodes.
    from rclpy.utilities import get_rmw_implementation_identifier
    middleware = get_rmw_implementation_identifier()
    print('ROS middleware:', middleware)
    if middleware.startswith('rmw_fastrtps') and not os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE'):
        if shutil.disk_usage('/dev/shm').free >= 96 * 1024**2:
            os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'] = str(HERE / 'fastdds.xml')
            print('Testing 16 MiB Fast DDS shared memory segments')
    from stop_course import stop_course
    from ros_meter import Streams, run_test, stream_baseline
    from rknnlite.api import RKNNLite
    try:
        rs_setup = COURSE/'rs_ws/install/setup.bash'
        vins_setup = VINS/'install/setup.bash'
        for path in (rs_setup, vins_setup, CONFIG):
            if not path.is_file():
                raise FileNotFoundError(path)
        cfg = local_config(CONFIG, HERE/'vins-output')
        settings = yaml.safe_load((HERE / 'd435i_joint.yaml').read_text())
        command = camera_command(settings)
        if os.getenv('METER_PRESERVE_COURSE') != '1':
            stop_course(COURSE)
        if existing():
            raise RuntimeError('Another camera or VINS instance remains. Run --probe before retrying.')
        print('Starting one D435i ROS driver. Domain 32. No PX4 bridge.')
        print('Camera launch:', ' '.join(command))
        owned['camera'] = run_ros(rs_setup, command, 'camera.log')

        def check_children():
            for name, p in owned.items():
                if p.poll() is not None:
                    raise RuntimeError(f'{name} exited, see {name}.log')

        with Streams() as streams:
            try:
                streams.wait_ready(45, check_children)
            except Exception:
                try:
                    streams.diagnose(settings)
                except Exception as exc:
                    print('Camera diagnostic error:', exc)
                raise
            streams.confirm_projector_off()
            print('RGB-D + stereo + IMU present, starting VINS with copied calibration.')
            owned['vins'] = run_ros(vins_setup, ['taskset','-c','4-7','ros2','run','vins',
                                                'vins_node',cfg], 'vins.log')
            stream_baseline(streams, check_children)
            run_test(streams, check_children)
    except Exception:
        for name in owned:
            lines = Path(name+'.log').read_text(errors='replace').splitlines()
            if name == 'camera':
                transfers = [line for line in lines if 'control_transfer' in line]
                if transfers:
                    print('USB control_transfer messages:', len(transfers), transfers[0])
                lines = [line for line in lines if 'control_transfer' not in line]
                print('--- camera.log startup ---')
                print('\n'.join(lines[:80]))
                lines = lines[80:]
            if lines:
                print(f'--- {name}.log (last lines) ---')
                print('\n'.join(lines[-12:]))
        raise
    finally:
        for p in reversed(list(owned.values())):
            stop_owned(p)


if __name__ == '__main__':
    def interrupt(*args):
        raise KeyboardInterrupt
    for sig in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, interrupt)
    try:
        test()
    except KeyboardInterrupt:
        sys.exit(130)
