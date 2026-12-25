"""Maintain a round-trip operator link and allow typed mode changes during auto."""
import subprocess
import sys
import threading
from queue import SimpleQueue


def main(argv):
    proc = subprocess.Popen(argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                            text=True, bufsize=1)
    commands = {'manual','cancel','status'}
    pending = SimpleQueue()
    def keyboard():
        for line in sys.stdin:
            cmd = line.strip()
            if cmd in commands:
                pending.put(cmd)
            else:
                print('输入 manual 返回 Position，cancel 保持位置，status 查看状态。', flush=True)
    threading.Thread(target=keyboard, daemon=True).start()
    print('保持本终端开启。输入 manual 回到 Position，cancel 保持位置，status 查看状态。',flush=True)
    try:
        for line in proc.stdout:
            if line.startswith('CHECK '):
                cmd = pending.get() if not pending.empty() else 'alive'
                print(line.split()[1], cmd, file=proc.stdin, flush=True)
            else:
                print(line,end='',flush=True)
        return proc.wait()
    except (KeyboardInterrupt,BrokenPipeError):
        print('连接中断。请飞手核实实际模式并接管。',file=sys.stderr)
        return 1
    finally:
        if proc.poll() is None:
            proc.terminate()


if __name__=='__main__':
    sys.exit(main(sys.argv[1:]))
