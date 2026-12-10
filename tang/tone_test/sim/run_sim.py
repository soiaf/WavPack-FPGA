#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""Tang tone test in simulation (iverilog): python tang/tone_test/sim/run_sim.py  -> ALL PASS"""
import os, subprocess, sys
here = os.path.dirname(os.path.abspath(__file__)); top = os.path.dirname(here); root = os.path.dirname(os.path.dirname(top))
out = os.path.join(root, "build_tang", "tone_tb.vvp"); os.makedirs(os.path.dirname(out), exist_ok=True)
src = [os.path.join(here, "tb_tang_tone.v"), os.path.join(here, "pll_sim.v"), os.path.join(top, "tang_tone_top.v"),
       os.path.join(top, "tone_gen.v"), os.path.join(root, "common", "rtl", "i2s_tx_ce.v")]
subprocess.check_call(["iverilog", "-g2005", "-Wall", "-s", "tb_tang_tone", "-o", out] + src)
r = subprocess.run(["vvp", "-n", out], capture_output=True, text=True)
print(r.stdout[-5000:])
sys.exit(0 if "ALL PASS" in r.stdout else 1)
