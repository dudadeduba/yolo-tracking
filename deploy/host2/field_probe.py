"""Host_2 ground check. Optional SIGINT only for recognized course-owned processes."""
from pathlib import Path
import os
import signal
import sys
import time
from start_joint import COURSE, existing
from stop_course import nodes

def check(release=False):
    devices=[]
    for p in Path('/sys/bus/usb/devices').glob('*'):
        try:
            if (p/'idVendor').read_text().strip()!='8086' or (p/'idProduct').read_text().strip()!='0b3a':
                continue
            bus,num=[int((p/k).read_text()) for k in ('busnum','devnum')]
            usb=f'/dev/bus/usb/{bus:03}/{num:03}'
            speed=float((p/'speed').read_text())
            devices.append((usb,speed,os.access(usb,os.R_OK|os.W_OK)))
        except FileNotFoundError:
            continue
    print('D435i (USB, Mb/s, rw)',devices)
    print('Serial (informational)',list(map(str,Path('/dev/serial/by-id').glob('*'))))
    if len(devices)!=1 or devices[0][1]<5000 or not devices[0][2]:
        raise SystemExit('FAIL D435i 请检查 Host_2 USB 3 接口、线缆和访问权限')
    print('Course processes',list(nodes(COURSE)))
    if release:
        for pid,name in nodes(COURSE):
            print('SIGINT',pid,name)
            try:
                os.kill(pid,signal.SIGINT)
            except ProcessLookupError:
                pass
        for _ in range(40):
            time.sleep(.25)
            if not existing():
                break
    if existing():
        raise SystemExit('BUSY 课程相机、VINS、桥或组件仍在运行')
    print('PASS probe')

if __name__=='__main__':
    check(sys.argv[1:] == ['release'])
