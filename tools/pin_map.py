#!/usr/bin/env python3
"""Какая серва на каком пине. Качает по одному пину (D13, D12, D14, D27, D26, D25, D33, D32)
на ±15° и обратно в 90. Ты обязательно пишешь, что шевельнулось: r1 r2 l1 l2 (бёдра),
r3 r4 l3 l4 (лапы), 0 — ничего, Enter без ответа — качнуть ещё раз.
Итог — в tools/pin_map.log и на экране."""
import os, sys, time, termios, select, glob

LOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'pin_map.log')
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

def cmd(c, wait=1.0):
    os.write(fd, (c + '\n').encode()); read(wait)

PINS = [13, 26, 14, 33, 25, 12, 27, 32]   # каналы 0..7 в прошитой прошивке
OK = {'r1', 'r2', 'l1', 'l2', 'r3', 'r4', 'l3', 'l4', '0'}
read(0.5)
print('Все на 90...'); cmd('all,90', 3)
log.write(time.strftime('--- %Y-%m-%d %H:%M:%S\n'))
res = {}
for ch, pin in enumerate(PINS):
    while True:
        print(f'\nПин D{pin}: качаю...')
        for ang in (105, 75, 105, 90):
            cmd(f'{ch},{ang}', 0.9)
        ans = input('Что шевельнулось? r1 r2 l1 l2 r3 r4 l3 l4, 0 = ничего, Enter = ещё раз: ').strip().lower()
        if ans in OK: break
    res[pin] = ans
    log.write(f'D{pin} -> {ans}\n')
print('\nИтог:')
for pin, ans in res.items(): print(f'  D{pin} -> {ans}')
