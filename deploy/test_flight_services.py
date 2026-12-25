"""Local systemd lifecycle smoke test. All launch payloads are inert stand-ins."""
import os
from pathlib import Path
import shutil
import subprocess as sp
import tempfile
import time


def main():
    with tempfile.TemporaryDirectory() as tmp:
        home=Path(tmp)
        base=home/'yolo_tracking'
        root=base/'release'
        root.mkdir(parents=True)
        src=Path(__file__).resolve().parent/'host2'
        tag='fixture-'+home.name+'-'
        units=[tag+k for k in ('navigation','relay','control','tracking')]
        script=(src/'flight.sh').read_text().replace('meter-',tag)
        (root/'flight.sh').write_text(script)
        shutil.copyfile(src/'flight_request.py',root/'flight_request.py')
        (home/'loginctl').write_text('#!/bin/sh\necho yes\n')
        (home/'loginctl').chmod(0o700)
        (root/'field_probe.py').write_text('pass\n')
        (root/'px4_readonly.sh').write_text('test ! -e "$HOME/airborne"\n')
        planner=root/'guarded/install/ego_planner/lib/ego_planner/traj_server'
        planner.parent.mkdir(parents=True)
        planner.touch(mode=0o700)
        for sh in ('board.sh','flight_process.sh'):
            (root/sh).write_text('echo "$@" > "$FIELD_SESSION_FILE"; exec sleep 60\n')
        (root/'SHA256SUMS').write_bytes(sp.check_output(['sha256sum','flight.sh'],cwd=root))
        env=dict(os.environ,HOME=tmp,PATH=tmp+':'+os.environ['PATH'])
        def action(*args,ok=True):
            r=sp.run(['bash','flight.sh',*args],cwd=root,env=env,capture_output=True,text=True)
            assert (r.returncode==0)==ok,(args,r.stdout,r.stderr)
        def system(*args):
            return sp.run(['systemctl','--user',*args],capture_output=True).returncode
        def lock():
            return sp.run(['flock','-n',base/'.ground.lock','true']).returncode==0
        try:
            action('start','follow')
            session=base/'flight-current'
            for _ in range(25):
                if len(list(session.glob('*.path')))==4:
                    break
                time.sleep(.1)
            for name,command in [('control','follow'),('navigation','stack navigation'),
                                 ('tracking','stack tracking'),('relay','relay')]:
                assert (session/(name+'.path')).read_text().strip()==command
            assert not lock()
            action('start','hold',ok=False)
            action('auto',ok=False)
            (home/'airborne').touch()
            action('stop',ok=False)
            assert system('stop',units[3])==0
            assert all(system('is-active','--quiet',u)==0 for u in units[:3])
            assert not lock()
            (home/'airborne').unlink()
            action('stop')
            assert lock()
            print('PASS independent user services, exclusive ground lock and guarded stop')
        finally:
            system('stop',*units)


if __name__=='__main__':
    main()
