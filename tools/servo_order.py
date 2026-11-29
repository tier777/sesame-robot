#!/usr/bin/env python3
"""Проверка порядка серв: по Enter качает следующую серву на ±15° и возвращает в 90.
Ответ (что шевельнулось) пишешь прямо сюда, всё уходит в tools/servo_order.log."""
import os, sys, time, termios, select, glob

LOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'servo_order.log')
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

def cmd(c):
    os.write(fd, (c + '\n').encode())
    r = read(1.2)
    if 'boot:' in r or 'Brownout' in r:
        print('  !! плата перезагрузилась (не хватило питания)'); log.write(f'{c}: ПЕРЕЗАГРУЗКА\n')
    return r

CH = [('R1', 'бедро, перед справа', 13), ('R2', 'бедро, зад справа', 12),
      ('L1', 'бедро, перед слева', 14), ('L2', 'бедро, зад слева', 27),
      ('R4', 'лапа, зад справа', 26), ('R3', 'лапа, перед справа', 25),
      ('L3', 'лапа, перед слева', 33), ('L4', 'лапа, зад слева', 32)]

read(0.5)
log.write(time.strftime('--- %Y-%m-%d %H:%M:%S ') + f'порт {port}\n')
print('Каждый Enter — качнётся следующая серва. Потом напиши, что шевельнулось, и Enter.\n')
for i, (name, where, pin) in enumerate(CH):
    input(f'[{i}] сейчас должна шевельнуться {name} — {where} (пин {pin}). Enter = качнуть ')
    for ang in (105, 75, 105, 90):
        cmd(f'{i},{ang}')
    ans = input('    что шевельнулось? (Enter = как написано): ').strip() or 'как написано'
    log.write(f'канал {i} пин {pin} ждали {name} ({where}) -> {ans}\n')
print('\nГотово. Лог: tools/servo_order.log')
