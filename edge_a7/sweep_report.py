#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""Read the output of sdram_sweep_top.v (Edge Artix-7 SDRAM chip-clock phase sweep) and suggest SD_PHASE for edge_a7_top.v.

  python sweep_report.py COM5                 read the board (115200 baud, needs pyserial); press btn[0] to restart a sweep
  python sweep_report.py COM5 --baud 1500000  if the sweep bitstream was built with BAUD=1500000
  python sweep_report.py sweep.txt            analyse a saved capture

The phase is periodic, so the widest passing run may wrap from the end of the table to the start; that is handled.
SD_PHASE is rounded to the 2.8125-degree steps a static MMCM phase allows on a /16 output (360 / (8 * 16)).
"""
import argparse, os, re, sys

STEP_NS = 1000.0 / 600.0 / 8      # one phase step = 1/8 VCO cycle (VCO 600 MHz), the same for the 37.5 and 75 MHz sweeps
PERIOD_NS = 1000.0 / 37.5          # replaced from the header's steps per period below (128 at 37.5 MHz, 64 at 75 MHz)


def is_port(src):
    # A serial port by name. Not os.path.exists(): on Windows "COM5" is a reserved device name, so exists() is True for it
    # and the port would be opened as a plain file and block forever.
    return re.match(r"(?i)^(\\\\\.\\)?COM\d+$", src) is not None or src.startswith("/dev/")


def read_lines(src, baud):
    if not is_port(src):
        if not os.path.isfile(src):
            sys.exit(f"'{src}' is neither a serial port (COMn, /dev/...) nor an existing file")
        return open(src, errors="replace").read().splitlines()
    try:
        import serial
    except ImportError:
        sys.exit("pyserial is needed to read the port: pip install pyserial")
    lines, cap = [], []
    with serial.Serial(src, baud, timeout=30) as p:
        print(f"listening on {src} at {baud} baud; press btn[0] (reset) on the board to start a sweep ...", flush=True)
        while True:
            raw = p.readline()
            if not raw:
                sys.exit("timeout: no data for 30 s (wrong port / baud, or the sweep bitstream is not loaded)")
            l = raw.decode(errors="replace").strip()
            if l.startswith("#S"):
                lines = []
            lines.append(l); cap.append(l)
            if not l.startswith("#"):
                print("  " + l, flush=True)
            if l.startswith("#E"):
                break
    with open("sweep_capture.txt", "w") as f:
        f.write("\n".join(cap) + "\n")
    return lines


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("src", help="serial port (COM5, /dev/ttyUSB1) or a saved text file")
    ap.add_argument("--baud", type=int, default=115200)
    a = ap.parse_args()
    lines = read_lines(a.src, a.baud)
    hdr = [l for l in lines if l.startswith("#S")]
    if not hdr:
        sys.exit("no '#S' header found")
    steps_per_period = int(hdr[-1].split()[1], 16)
    PERIOD_NS = steps_per_period * STEP_NS
    stride = int(hdr[-1].split()[2], 16)
    words = 1 << int(hdr[-1].split()[3], 16)
    pts = []
    for l in lines[lines.index(hdr[-1]) + 1:]:
        if l.startswith("#"):
            break
        f = l.split()
        if len(f) >= 2:
            pts.append((int(f[0], 16), int(f[1], 16)))
    if not pts:
        sys.exit("no data points")
    n = len(pts)
    print(f"\n{n} points, {stride} fine steps each ({stride * 360 / steps_per_period:.3f} deg, "
          f"{stride * PERIOD_NS / steps_per_period:.3f} ns), {words} words per point\n")
    print("  steps   phase(deg)  delay(ns)   errors")
    for s, e in pts:
        print(f"  {s:5d}   {s * 360 / steps_per_period:9.3f}  {s * PERIOD_NS / steps_per_period:8.3f}   {e:8d}  {'PASS' if e == 0 else ''}")
    ok = [e == 0 for _, e in pts]
    if not any(ok):
        print("\nNo phase passed. Check the SDRAM pin assignments in the XDC first (a swapped address or data line fails everywhere),\n"
              "then CAS_WAIT_TOTAL (reference 15.1): with the I/O-register capture it may need to change by one.")
        return 1
    if all(ok):
        print("\nEvery phase passed: the window is wider than the sweep resolution can show; keep the default SD_PHASE (157.5).")
        return 0
    # widest circular run of passes
    best_len, best_start = 0, 0
    for i in range(n):
        if ok[i] and not ok[i - 1]:
            j = 0
            while ok[(i + j) % n] and j < n:
                j += 1
            if j > best_len:
                best_len, best_start = j, i
    first = pts[best_start][0]
    centre_steps = first + (best_len - 1) * stride / 2.0
    centre_deg = (centre_steps * 360.0 / steps_per_period) % 360.0
    sd_phase = round(centre_deg / 2.8125) * 2.8125 % 360.0
    width_ns = best_len * stride * PERIOD_NS / steps_per_period
    print(f"\nwidest passing window: {best_len} points = {width_ns:.2f} ns of {PERIOD_NS:.2f} ns "
          f"({100 * width_ns / PERIOD_NS:.0f} %), from {pts[best_start][0] * 360 / steps_per_period:.2f} deg")
    print(f"centre: {centre_deg:.3f} deg = {centre_deg / 360 * PERIOD_NS:.2f} ns")
    print(f"\n  => build the player with SD_PHASE = {sd_phase:.4f}:")
    print(f"       python edge_a7\\build_oss_a7.py any phase:{sd_phase:.4f}       (open-source toolchain)")
    print(f"       edge_a7\\build_edge_a7.bat any phase:{sd_phase:.4f}          (Vivado)")
    if width_ns < 8.0:
        print("  note: the window is narrow (the ULX3S had about 16 ns); check the SDRAM I/O standard / drive in the XDC.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
