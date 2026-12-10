#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""uart_listen.py -- is anything coming from the Tang board on this COM port?

The player sends a STATUS frame on its own every ~7 ms, so a working link shows bytes without the PC sending anything.
For each rate, the script listens for 1 s and prints how many bytes arrived and the first few. At the right rate the frames
are readable (they start with the same bytes each time); at a wrong rate you still see bytes, but different ones, which at
least proves the wire from the FPGA to the BL616 is alive.
  python tang\\m5\\uart_listen.py COM5 [COM6 ...]          (needs pyserial: pip install pyserial)
"""
import sys, time
import serial

RATES = [2000000, 3000000, 1000000, 115200]

def listen(port, rate):
    try:
        s = serial.Serial(port, rate, timeout=0.05)
    except Exception as e:
        return f"cannot open: {e}"
    s.reset_input_buffer()
    t0 = time.time()                     # the BL616 holds data sent while the port was closed: drop the first 0.2 s
    while time.time() - t0 < 0.2:
        s.read(4096)
    t0 = time.time(); buf = b""
    while time.time() - t0 < 1.0:
        buf += s.read(4096)
    s.close()
    text = buf[:40].decode('ascii', 'replace') if buf and all(32 <= b < 127 or b in (10, 13) for b in buf[:40]) else None
    shown = repr(text) if text else (buf[:24].hex(' ') if buf else '-')
    return f"{len(buf):6d} bytes   first: {shown}"

if len(sys.argv) < 2:
    sys.exit(__doc__)
for port in sys.argv[1:]:
    for r in RATES:
        print(f"{port} at {r:>8} baud: {listen(port, r)}", flush=True)
