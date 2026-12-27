#!/usr/bin/env python3
"""Hold-to-drive the car from a Mac terminal.   python3 scripts/drive.py

    hold W      forward at cruise speed        hold S   reverse slowly
    hold A / D  steer left / right             let go   = stop / straighten
    1-5         cruise 0.3 / 0.5 / 0.7 / 1.0 / 1.3 m/s
    SPACE or Q  stop and quit

A terminal never hears a key being released, so this reads the Mac's real keyboard state
(CoreGraphics). Keys only count while THIS terminal window is in front.
Commands go over ssh to teleop_rx.py on the car (/teleop, ranked above /drive). Deadmen: this
script sends zero if keys are released; the car sends zero if this link goes quiet for 0.25 s.
The car also refuses to go forward with something within 0.45 m in its path.
"""
import ctypes, ctypes.util, os, select, subprocess, sys, termios, threading, time, tty

HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
env = {}
for line in open(os.path.join(ROOT, 'car.env')):
    line = line.split('#', 1)[0].strip()
    if '=' in line:
        k, v = line.split('=', 1); env[k] = v.strip().strip('"\'')
CAR = f"{env['CAR_USER']}@{env['CAR_HOST']}"

cg = ctypes.cdll.LoadLibrary(ctypes.util.find_library('ApplicationServices'))
cg.CGEventSourceKeyState.argtypes = [ctypes.c_int32, ctypes.c_uint16]
cg.CGEventSourceKeyState.restype = ctypes.c_bool
KEY = {'a': 0, 's': 1, 'd': 2, 'w': 13, 'q': 12, 'space': 49,
       '1': 18, '2': 19, '3': 20, '4': 21, '5': 23}
held = lambda k: cg.CGEventSourceKeyState(1, KEY[k])     # 1 = HID system state
PRESET = {'1': 0.3, '2': 0.5, '3': 0.7, '4': 1.0, '5': 1.3}

# Which app is in front: only drive while it is the terminal we started in.
def front_pid():
    try:
        asn = subprocess.run(['lsappinfo', 'front'], capture_output=True, text=True, timeout=0.5).stdout.strip()
        out = subprocess.run(['lsappinfo', 'info', '-only', 'pid', asn],
                             capture_output=True, text=True, timeout=0.5).stdout
        return out.strip().split('=')[-1] or None
    except Exception:
        return None
FRONT0 = front_pid()
st = {'front_ok': True}
def watch_front():
    while True:
        st['front_ok'] = (FRONT0 is None) or (front_pid() == FRONT0); time.sleep(0.25)
threading.Thread(target=watch_front, daemon=True).start()

REMOTE = ('export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; source /opt/ros/foxy/setup.bash; '
          'source ~/swat_ws/install/setup.bash; exec python3 -u ~/profiles/ben/teleop_rx.py')
proc = subprocess.Popen(['ssh', '-o', 'ConnectTimeout=5', CAR, REMOTE], stdin=subprocess.PIPE,
                        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0)
car = {'ahead': None}
def reader():
    for line in proc.stdout:
        p = line.decode().split()
        if len(p) == 2 and p[0] == 'ahead':
            car['ahead'] = float(p[1])
threading.Thread(target=reader, daemon=True).start()

fd = sys.stdin.fileno(); old = termios.tcgetattr(fd)
cruise, steer = 0.5, 0.0
print(__doc__.split('\n\n')[1])
print('\nPermission check: HOLD W now for a second (the car will not move yet)...')
t0 = time.time(); seen = False
while time.time() - t0 < 6 and not seen:
    seen = held('w'); time.sleep(0.02)
if not seen:
    proc.terminate()
    sys.exit('\nCould not read the keyboard. Give your terminal app Input Monitoring:\n'
             'System Settings > Privacy & Security > Input Monitoring, then reopen the terminal.')
while held('w'):
    time.sleep(0.02)
print('OK. Driving is live.\n')
try:
    tty.setcbreak(fd)
    while proc.poll() is None:
        while select.select([sys.stdin], [], [], 0)[0]:
            os.read(fd, 64)                               # swallow typed characters
        live = st['front_ok']
        if live and (held('q') or held('space')):
            break
        for k, v in PRESET.items():
            if live and held(k):
                cruise = v
        v = 0.0
        if live and held('w'): v = cruise
        elif live and held('s'): v = -0.4
        target = 0.0
        if live and held('a'): target += 0.35
        if live and held('d'): target -= 0.35
        steer += max(-0.06, min(0.06, target - steer))   # smooth steering
        proc.stdin.write(f'{v:.3f} {steer:.3f}\n'.encode())
        a = car['ahead']; ah = '-' if a is None else ('far' if a > 29 else f'{a:.2f} m')
        sys.stdout.write(f'\r{"LIVE " if live else "PAUSED (terminal not in front)"}  cruise {cruise:.1f}  '
                         f'sending {v:+.2f} m/s steer {steer:+.2f}  clear ahead {ah}      ')
        sys.stdout.flush()
        time.sleep(0.05)
except (KeyboardInterrupt, BrokenPipeError):
    pass
finally:
    try:
        for _ in range(5):
            proc.stdin.write(b'0 0\n'); time.sleep(0.03)
    except Exception:
        pass
    termios.tcsetattr(fd, termios.TCSADRAIN, old)
    proc.terminate()
    print('\nstopped')
