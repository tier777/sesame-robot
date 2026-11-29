#!/usr/bin/env python3
"""Проверка позы «стоять» по одному суставу (прошивка sesame-center на DevKit).
Держи робота на весу. Каждый Enter: сустав едет из 90 в свой угол «стоять», ты отвечаешь цифрой,
сустав возвращается в 90. Ответы — в tools/stand_check.log."""
import os, sys, time, termios, select, glob

LOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'stand_check.log')
port = sys.argv[1] if len(sys.argv) > 1 else (glob.glob('/dev/cu.usbserial*') + glob.glob('/dev/cu.usbmodem*'))[0]
fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
a = termios.tcgetattr(fd)
a[0] = 0; a[1] = 0; a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL; a[3] = 0
a[4] = a[5] = termios.B115200
termios.tcsetattr(fd, termios.TCSANOW, a)
log = open(LOG, 'a', buffering=1)

def read(t):
    out = b''; end = time.time() + t
    while time.time() < end:
        if select.select([fd], [], [], 0.05)[0]:
            try: out += os.read(fd, 4096)
            except BlockingIOError: pass
    return out.decode(errors='replace')

def cmd(c, wait=1.5):
    os.write(fd, (c + '\n').encode())
    r = read(wait)
    if 'boot:' in r or 'Brownout' in r:
        print('  !! плата перезагрузилась'); log.write(f'{c}: ПЕРЕЗАГРУЗКА\n')

# канал, имя, угол «стоять», куда должен пойти из 90
J = [(0, 'R1', 135, 'бедро перед справа — повернуться ВПЕРЁД, по диагонали 45°'),
     (1, 'R2', 45,  'бедро зад справа — повернуться НАЗАД, по диагонали 45°'),
     (2, 'L1', 45,  'бедро перед слева — повернуться ВПЕРЁД, по диагонали 45°'),
     (3, 'L2', 135, 'бедро зад слева — повернуться НАЗАД, по диагонали 45°'),
     (5, 'R3', 180, 'лапа перед справа — из «вбок горизонтально» опуститься СТРОГО ВНИЗ'),
     (4, 'R4', 0,   'лапа зад справа — опуститься СТРОГО ВНИЗ'),
     (6, 'L3', 0,   'лапа перед слева — опуститься СТРОГО ВНИЗ'),
     (7, 'L4', 180, 'лапа зад слева — опуститься СТРОГО ВНИЗ')]

read(0.5)
log.write(time.strftime('--- %Y-%m-%d %H:%M:%S\n'))
print('Держи робота на весу. Сначала все на 90.')
cmd('all,90', 3)
print('Ответ: 1 — правильно, 2 — пошёл в обратную сторону, 3 — в ту сторону, но не туда/упёрся, 0 — не шевельнулся.\n')
for ch, name, ang, where in J:
    input(f'{name}: должно {where}. Enter = поехали ')
    cmd(f'{ch},{ang}', 2.5)
    ans = input('    1 / 2 / 3 / 0 (можно дописать словами): ').strip() or '1'
    log.write(f'{name} канал {ch} -> {ang}: {ans}\n')
    cmd(f'{ch},90', 2.5)
print('\nГотово, все на 90. Лог: tools/stand_check.log')
