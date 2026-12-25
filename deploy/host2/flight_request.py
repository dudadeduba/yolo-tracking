"""Local, session-scoped operator commands. Never queue a future handover."""
import json
import os
from pathlib import Path
import sys
import time
import secrets
import select


def read_status(role):
    path = Path(role+'.json')
    if not path.exists():
        return {'state':'NOT_STARTED'}
    data = json.loads(path.read_text())
    if not 0 <= time.monotonic()-data['monotonic'] < 1.5:
        return {'state':'STALE','last':data}
    return data


def issue(command):
    tmp = Path(f'.request-{os.getpid()}')
    tmp.write_text(str(time.monotonic()))
    try:
        os.link(tmp,command)
    except FileExistsError:
        raise SystemExit('Already requested')
    finally:
        tmp.unlink()


def monitor(mode):
    last = None
    first = True
    entered = False
    while True:
        nonce = secrets.token_hex(8)
        start = time.monotonic()
        print('CHECK', nonce, flush=True)
        if not select.select([sys.stdin],[],[],.75)[0]:
            raise SystemExit('SSH response timeout')
        parts = sys.stdin.readline().split()
        if len(parts)!=2 or parts[0]!=nonce or time.monotonic()-start>.75:
            raise SystemExit('SSH response invalid')
        cmd = parts[1]
        if cmd in ('manual','cancel') and not Path(cmd).exists():
            issue(cmd)
        info = read_status(mode)
        state = info['state']
        if state!=last or cmd=='status':
            print('control',info,flush=True)
            last = state
        if state in ('STALE','TAKEOVER_REQUIRED','NOT_STARTED'):
            raise SystemExit('Mode not confirmed. Pilot takeover required.')
        if state=='EXIT':
            if entered and info.get('nav')==2:
                print('PX4 confirmed Position, controller retired',flush=True)
                return
            raise SystemExit('Control exited. Check PX4 mode.')
        if first:
            if state!='READY' or cmd!='alive':
                raise SystemExit('Not ready for automatic control')
            issue('auto')
            first = False
        elif not entered and info.get('nav')==14 and state in ('WAIT','TRACK','HOLD'):
            entered = True
            print('PX4 confirmed Offboard',flush=True)
        tmp = Path('.operator.tmp')
        tmp.write_text(str(time.monotonic()))
        tmp.replace('operator')
        time.sleep(.2)


def main(command):
    mode = Path('mode').read_text().strip()
    info = read_status(mode)
    relay = read_status('relay')
    print('relay', relay)
    print('control', info)
    if command=='status':
        return
    if command=='auto':
        if info['state']!='READY' or relay['state']!='FORWARDING' or Path('cancel').exists() or Path('manual').exists():
            raise SystemExit('Handover unavailable')
    elif command not in ('cancel','manual'):
        raise SystemExit('Unexpected command')
    if command=='auto':
        if Path('auto').exists():
            raise SystemExit('Session already consumed')
        monitor(mode)
        return
    issue(command)
    if command=='cancel':
        print('Cancel recorded. Check status for acknowledgement.')
        return
    end = time.monotonic()+7
    while time.monotonic()<end:
        info = read_status(mode)
        state = info['state']
        if command=='manual' and info.get('nav')==2 and state=='EXIT':
            print('PX4 confirmed Position, controller retired',info)
            return
        if state in ('STALE','TAKEOVER_REQUIRED'):
            break
        time.sleep(.08)
    print(info)
    raise SystemExit('Mode not confirmed. Pilot must check actual mode and take over.')


if __name__=='__main__':
    try:
        main(sys.argv[1])
    except BrokenPipeError:
        raise SystemExit('SSH channel closed')
