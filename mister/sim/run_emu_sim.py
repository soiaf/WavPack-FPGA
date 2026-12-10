#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""The MiSTer core (mister/WavPack.sv) end to end with a DDR3 model and a Linux-side model (sim/tb_emu.v), on the ULX3S test
streams (p/<case>.*, made by common/sim/gen_m5_cases.py). Run from anywhere: python mister/sim/run_emu_sim.py [case ...]
(default: lucky gh_b24 d64; prints ALL PASS per case)"""
import os, re, subprocess, sys
here = os.path.dirname(os.path.abspath(__file__))
mi = os.path.dirname(here)
repo = os.path.dirname(mi)
qip = open(os.path.join(mi, "files.qip")).read()
src = [os.path.join(mi, "rtl", f) for f in ("ddr_link.v", "i2s_rx.v", "video_640.v", "kbd_pad.v", "ddr_arb.v", "cover_ddr.v")]
for names, sub in re.findall(r'foreach f \{([^}]*)\} \{\s*set_global_assignment -name VERILOG_FILE\s+([^$\s]+)\$f\.v', qip):
    src += [os.path.normpath(os.path.join(mi, sub + n + ".v")) for n in names.split()]
src += [os.path.normpath(os.path.join(mi, f)) for f in re.findall(r'VERILOG_FILE\s+(\.\./tang/\S+\.v)', qip)]
src += [os.path.join(mi, "WavPack.sv"), os.path.join(here, "sim_stubs.v"), os.path.join(here, "tb_emu.v")]
out = os.path.join(repo, "build_gen", "mister_emu_tb.vvp")
os.makedirs(os.path.dirname(out), exist_ok=True)
if '--compile-only' in sys.argv: print(len(src), 'files'); 
subprocess.check_call(["iverilog", "-g2012", "-Wno-timescale", "-I", mi, "-I", here, "-s", "tb", "-o", out] + src)
fails = 0
for case in [a for a in sys.argv[1:] if not a.startswith("+")] or ["lucky", "gh_b24", "d64"]:
    pre = os.path.join(repo, "p", case)
    info = dict(l.strip().split("=") for l in open(pre + ".info") if "=" in l)
    r = subprocess.run(["vvp", "-n", out, "+pre=" + pre, f"+len={info['len']}", f"+nout={info['nout']}", f"+nblk={info['nblk']}",
                        f"+frames={info['frames']}", f"+bits={info['bits']}", f"+wpf={info['wpf']}"] + [a for a in sys.argv[1:] if a.startswith("+")],
                       capture_output=True, text=True)
    open(pre + ".mistersim.log", "w").write(r.stdout + r.stderr)
    print(case + ":\n" + "\n".join(l for l in r.stdout.splitlines() if l.startswith(("  ", "MiSTer", "link", "ERROR", "ALL", "FAILED"))))
    fails += "ALL PASS" not in r.stdout
print("ALL PASS" if not fails else f"{fails} case(s) failing")
sys.exit(1 if fails else 0)
