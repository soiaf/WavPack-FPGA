#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""US2 link test: simulate us2_test_top with the upstream USB host model (enumeration, then the soak commands).
Run from anywhere: python ulx3s/us2_test/sim/run_sim.py   (needs iverilog / vvp; prints ALL PASS)"""
import glob, os, subprocess, sys
here = os.path.dirname(os.path.abspath(__file__))
top = os.path.dirname(here)
out = os.path.join(os.path.dirname(os.path.dirname(top)), "build_ulx3s", "us2_tb.vvp")
os.makedirs(os.path.dirname(out), exist_ok=True)
src = [os.path.join(here, "tb_us2_test.v"), os.path.join(top, "us2_test_top.v"), os.path.join(top, "us2_soak_app.v")]
src += sorted(glob.glob(os.path.join(top, "usb_cdc", "*.v")))
subprocess.check_call(["iverilog", "-g2005", "-DSIM", "-I", here, "-s", "tb_us2_test", "-o", out] + src)
r = subprocess.run(["vvp", "-n", out], capture_output=True, text=True)
print(r.stdout[-int(os.environ.get("TAIL", "4000")):])
sys.exit(0 if "ALL PASS" in r.stdout else 1)
