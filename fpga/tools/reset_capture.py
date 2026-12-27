#!/usr/bin/env python3
"""Reset the FPGA (optionally reprogramming the bitstream) and capture the
boot console on a CH340 port with per-chunk timestamps."""
import os
import select
import subprocess
import sys
import termios
import time

dev = sys.argv[1]
out_prefix = sys.argv[2]
secs = float(sys.argv[3])
prog = sys.argv[4] if len(sys.argv) > 4 else None

fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
tio = termios.tcgetattr(fd)
tio[0] = 0
tio[1] = 0
tio[2] = (tio[2] & ~(termios.CSIZE | termios.CSTOPB | termios.PARENB |
                     getattr(termios, 'CRTSCTS', 0))) \
         | termios.CS8 | termios.CREAD | termios.CLOCAL
tio[3] = 0
tio[4] = termios.B115200
tio[5] = termios.B115200
tio[6][termios.VMIN] = 0
tio[6][termios.VTIME] = 0
termios.tcsetattr(fd, termios.TCSANOW, tio)
termios.tcflush(fd, termios.TCIOFLUSH)

p = None
if prog:
    p = subprocess.Popen(
        ['programmer_cli', '-d', 'GW5AT-138B', '--fsFile', os.path.abspath(prog),
         '-r', '2'],
        stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)

out = open(out_prefix + '.log', 'wb')
ts = open(out_prefix + '.ts', 'w')
t0 = time.time()
while time.time() - t0 < secs:
    r, _, _ = select.select([fd], [], [], 0.1)
    if r:
        try:
            d = os.read(fd, 4096)
        except BlockingIOError:
            d = b''
        if d:
            out.write(d)
            out.flush()
            ts.write(f"{time.time()-t0:8.3f} {len(d):5d} {d[:60]!r}\n")
            ts.flush()
if p:
    p.wait()
out.close()
ts.close()
os.close(fd)
