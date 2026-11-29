#!/usr/bin/env python3
"""Пульт одной ноги для sesame-motor-tester. Одно нажатие = один шаг,
зажатая клавиша в очередь не копится.
  a / d  — бедро (серва 0)  -5 / +5 градусов
  s / w  — лапа  (серва 5)  -5 / +5 градусов
  A D S W (с Shift) — шаг 1 градус
  r      — обе плавно на 90
  t      — «стоять» плавно: лапа 180, бедро 135
  пробел — отпустить сервы (стоп)
  q      — выход
Всё пишется в tools/leg.log."""
import os, sys, time, termios, select, tty, glob

LOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'leg.log')
port = sys.argv[1] if len(sys.argv) > 1 else (glob.glob('/dev/cu.usbmodem*') or [None])[0]
if not port:
    sys.exit('Плата не найдена: воткни C3 в USB')

fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
a = termios.tcgetattr(fd)
a[0] = 0; a[1] = 0; a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL; a[3] = 0
a[4] = a[5] = termios.B115200
termios.tcsetattr(fd, termios.TCSANOW, a)
log = open(LOG, 'a', buffering=1)
IN = sys.stdin.fileno()

def say(msg):
    line = time.strftime('%H:%M:%S ') + msg
    log.write(line + '\n'); print(line)

def read(t):
    out = b''; end = time.time() + t
    while time.time() < end:
        if select.select([fd], [], [], 0.03)[0]:
            try: out += os.read(fd, 4096)
            except BlockingIOError: pass
    return out.decode(errors='replace')

def flush_keys():
    termios.tcflush(IN, termios.TCIFLUSH)

ang = {0: None, 5: None}   # None = серва отпущена, положение неизвестно
NAME = {0: 'бедро', 5: 'лапа'}

def send(sid, deg):
    """True — серва встала, False — плата перезагрузилась."""
    os.write(fd, f'{sid},{deg}\n'.encode())
    resp = read(0.25)
    if 'boot:' in resp or 'Brownout' in resp or 'Limp' in resp:
        ang[0] = ang[5] = None
        read(1.0)
        say(f'{NAME[sid]} {deg}: ПЕРЕЗАГРУЗКА платы, сервы отпущены. Жми r')
        return False
    ang[sid] = deg
    return True

def status():
    say(f'бедро={ang[0]} лапа={ang[5]}')

def smooth(sid, target):
    cur = ang[sid]
    if cur is None:                      # после отпускания — сразу в цель, без рывков туда-обратно
        return send(sid, target)
    step = 3 if target > cur else -3
    for d in list(range(cur + step, target, step)) + [target]:
        if not send(sid, d):
            return False
        time.sleep(0.03)
    return True

read(0.3)
say(f'--- старт, порт {port}. Сервы отпущены, жми r')
print(__doc__)
old = termios.tcgetattr(IN)
tty.setcbreak(IN)
moves = {'a': (0, -5), 'd': (0, 5), 's': (5, -5), 'w': (5, 5),
         'A': (0, -1), 'D': (0, 1), 'S': (5, -1), 'W': (5, 1)}
try:
    while True:
        flush_keys()
        k = sys.stdin.read(1)
        if k in moves:
            sid, dd = moves[k]
            if ang[sid] is None:
                say('сервы отпущены — сначала r'); continue
            new = max(0, min(180, ang[sid] + dd))
            if new == ang[sid]:
                say(f'{NAME[sid]} уже на краю {new}'); continue
            if send(sid, new): status()
        elif k == 'r':
            smooth(5, 90) and smooth(0, 90); status()
        elif k == 't':
            smooth(5, 180) and smooth(0, 135); status()
        elif k == ' ':
            os.write(fd, b'stop\n'); read(0.3); ang[0] = ang[5] = None
            say('стоп — сервы отпущены')
        elif k == 'q':
            break
finally:
    termios.tcsetattr(IN, termios.TCSADRAIN, old)
    say('--- выход')
