#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""Tang USB link test: simulate tang_usb_test_top with the upstream USB host model (ulx3s/us2_test/sim: enumeration, then the
soak commands). Run from anywhere: python tang/usb_test/sim/run_sim.py   (needs iverilog / vvp; prints ALL PASS)"""
import glob, os, subprocess, sys
here = os.path.dirname(os.path.abspath(__file__))
top = os.path.dirname(here)
repo = os.path.dirname(os.path.dirname(top))
us2 = os.path.join(repo, "ulx3s", "us2_test")
out = os.path.join(repo, "build_tang", "usb_tb.vvp")
os.makedirs(os.path.dirname(out), exist_ok=True)
src = [os.path.join(here, "tb_tang_usb_test.v"), os.path.join(top, "tang_usb_test_top.v"), os.path.join(us2, "us2_soak_app.v")]
src += sorted(glob.glob(os.path.join(us2, "usb_cdc", "*.v")))
subprocess.check_call(["iverilog", "-g2005", "-DSIM", "-I", os.path.join(us2, "sim"), "-s", "tb_us2_test", "-o", out] + src)
r = subprocess.run(["vvp", "-n", out], capture_output=True, text=True)
print(r.stdout[-int(os.environ.get("TAIL", "4000")):])
sys.exit(0 if "ALL PASS" in r.stdout else 1)
