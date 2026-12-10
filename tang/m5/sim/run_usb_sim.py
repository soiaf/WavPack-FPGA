#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""The Tang player's USB link at the pins: tang_m5_top (LINK_USB = 1) with the upstream USB host model
(sim/tb_tang_m5_usb.v). Run from anywhere: python tang/m5/sim/run_usb_sim.py [--ddr3]   (needs iverilog / vvp; prints ALL PASS)
--ddr3: the BUF_DDR3 build (stream buffers in DDR3: ddr_phys_bridge and the DDR3 stand-ins of sim/ddr3_ip_sim.v)."""
import os, re, subprocess, sys
here = os.path.dirname(os.path.abspath(__file__))
m5 = os.path.dirname(here)
repo = os.path.dirname(os.path.dirname(m5))
tcl = open(os.path.join(m5, "build.tcl")).read()
src = []
for f in re.findall(r'add_file -type verilog "([^"]+)"', tcl):
    if "extra_defines" in f or f.endswith("pll_main.v") or f.endswith("pll_aud44.v") or f.endswith("pll_aud45.v") or f.endswith("pll_aud49.v"):
        continue
    src.append(os.path.normpath(os.path.join(m5, f)))
for f in re.findall(r'foreach f \{([^}]*)\} \{\s*add_file -type verilog "([^"]+)"', tcl):
    names, pat = f
    for n in names.split():
        src.append(os.path.normpath(os.path.join(m5, pat.replace("$f", n))))
src = [s for s in src if "$f" not in s]
src += [os.path.join(here, "pll_sim.v"), os.path.join(here, "tb_tang_m5_usb.v")]
ddr3 = "--ddr3" in sys.argv[1:]
if ddr3:
    src += [os.path.join(repo, "common", "rtl", "ddr_phys_bridge.v"), os.path.join(repo, "common", "sim", "ddr3_ui_model.v"),
            os.path.join(here, "ddr3_ip_sim.v")]
out = os.path.join(repo, "build_tang", "m5_usb_tb%s.vvp" % ("_ddr3" if ddr3 else ""))
os.makedirs(os.path.dirname(out), exist_ok=True)
subprocess.check_call(["iverilog", "-g2005", "-Wno-timescale", "-DUSB_HOST_SIM", ] + (["-DBUF_DDR3"] if ddr3 else []) + ["-I", os.path.join(repo, "ulx3s", "us2_test", "sim"),
                       "-s", "tb_tang_m5_usb", "-o", out] + src)
r = subprocess.run(["vvp", "-n", out], capture_output=True, text=True)
print(r.stdout[-int(os.environ.get("TAIL", "4000")):])
sys.exit(0 if "ALL PASS" in r.stdout else 1)
