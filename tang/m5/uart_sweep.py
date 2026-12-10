#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""uart_sweep.py -- which baud rates does the Tang Console's BL616 bridge pass?  Use with a DEFINES=UART_SWEEP bitstream,
which sends "BAUD <n> <rate>" lines at eight rates in turn (0.5 s each, a 4 s cycle). For each rate the PC listens 4.5 s
and counts the lines it reads correctly at that rate.
  python tang\\m5\\uart_sweep.py COM8          (needs pyserial)
"""
import sys, time, serial

RATES = [115200, 230400, 460800, 921600, 1000000, 1500000, 2000000, 3000000]

if len(sys.argv) < 2:
    sys.exit(__doc__)
port = sys.argv[1]
for n, r in enumerate(RATES):
    try:
        s = serial.Serial(port, r, timeout=0.05)
    except Exception as e:
        print(f"{r:>8} baud: cannot open: {e}"); continue
    t0 = time.time()
    while time.time() - t0 < 0.2:            # the bridge holds data sent while the port was closed
        s.read(4096)
    buf = b""; t0 = time.time()
    while time.time() - t0 < 4.5:
        buf += s.read(4096)
    s.close()
    want = f"BAUD {n} {r:07d}".encode()
    good = buf.count(want)
    other = [l for l in buf.split(b"\r\n") if l.startswith(b"BAUD ") and l != want]
    print(f"{r:>8} baud: {good:4d} correct lines" + (f", {len(other)} other BAUD lines" if other else "") +
          f"   ({len(buf)} bytes)", flush=True)
