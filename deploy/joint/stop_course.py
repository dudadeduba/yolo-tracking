"""Release only the named course session and the user's D435i VINS processes."""
import os
from pathlib import Path
import signal
import subprocess as sp
import time

SESSION = 'd435i_vins_apriltag'
WINDOWS = ('apriltag','bridge','vins','d435i','microagent')


def course_node(exe, argv, root):
    # Do not match shells or arbitrary command lines containing keywords.
    if exe == 'realsense2_camera_node':
        return str(root/'rs_ws') in argv[0]
    if exe == 'vins_node':
        return any(s.startswith(str(root/'vins_ws_clean')+'/') and
                   s.endswith('/realsense_stereo_imu_config.yaml') for s in argv)
    if exe == 'vins_px4_odometry_bridge':
        return str(root/'IARC_dev') in argv[0]
    return False


def nodes(root):
    for path in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            if path.stat().st_uid != os.getuid():
                continue
            argv = path.read_bytes().decode(errors='replace').split('\0')
            exe = Path(argv[0]).name
            if course_node(exe,argv,root):
                yield int(path.parent.name),exe
        except OSError:
            continue


def tmux(*args):
    result = sp.run(['tmux',*args],capture_output=True,text=True)
    return result.stdout.splitlines() if result.returncode == 0 else []


def stop_course(root):
    # Send Ctrl-C only to known, single-pane course windows. Do not kill tmux.
    if SESSION in tmux('list-sessions','-F','#{session_name}'):
        windows=tmux('list-windows','-t',SESSION,'-F','#{window_name}')
        for name in WINDOWS:
            if name not in windows:
                continue
            target=f'{SESSION}:{name}'
            if tmux('list-panes','-t',target,'-F','#{pane_dead}')==['0']:
                print('Stopping course pane',target)
                tmux('send-keys','-t',target,'C-c')
        time.sleep(4)
        # The course script sets remain-on-exit. Remove only exited course panes.
        for name in windows:
            target=f'{SESSION}:{name}'
            if name in WINDOWS and tmux('list-panes','-t',target,'-F','#{pane_dead}')==['1']:
                tmux('kill-pane','-t',target)
    for pid,name in nodes(root):
        print('Stopping remaining course process',name,pid)
        try:
            os.kill(pid,signal.SIGINT)
        except ProcessLookupError:
            pass
    for _ in range(40):
        if not list(nodes(root)):
            return
        time.sleep(.2)
    raise RuntimeError(f'Unable to release course processes: {list(nodes(root))}')
