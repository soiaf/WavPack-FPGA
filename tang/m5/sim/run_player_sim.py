#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""The Tang standalone player (tang_m5_top, STANDALONE + BUF_DDR3) at its pins with a BL616 stand-in on the 10 Mbit/s UART and
the card model (sim/tb_tang_player.v). Plays a reference stream made by common/sim/sim_ref_tests.py (p_ref/<case>.*; run that
first). Run from anywhere: python tang/m5/sim/run_player_sim.py [case ...]   (default r_mono r_wvc; prints ALL PASS per case)"""
import os, re, subprocess, sys
here = os.path.dirname(os.path.abspath(__file__))
m5 = os.path.dirname(here)
repo = os.path.dirname(os.path.dirname(m5))
tcl = open(os.path.join(m5, "build.tcl")).read()
src = []
for f in re.findall(r'add_file -type verilog "([^"]+)"', tcl):
    if "extra_defines" in f or f.endswith(("pll_main.v", "pll_aud44.v", "pll_aud45.v", "pll_aud49.v")):
        continue
    src.append(os.path.normpath(os.path.join(m5, f)))
for f in re.findall(r'foreach f \{([^}]*)\} \{\s*add_file -type verilog "([^"]+)"', tcl):
    names, pat = f
    for n in names.split():
        src.append(os.path.normpath(os.path.join(m5, pat.replace("$f", n))))
src = [s for s in src if "$f" not in s]
bl = os.path.join(repo, "tang", "bl616_link")
src += [os.path.join(m5, "text_frames.v"), os.path.join(m5, "cover_frames.v"), os.path.join(m5, "ddc_edid.v")] + [os.path.join(bl, f) for f in ("text_term.v", "font8x16.v", "dvi_tx.v", "hdmi_tx.v", "hdmi_dec.v", "sim/pll_sim.v", "sim/clkdiv_sim.v")]
src += [os.path.join(repo, "common", "rtl", "usb_hid_host", f) for f in ("usb_pads.v", "usb_hid_host.v", "usb_hid_host_rom.v")]
src += [os.path.join(repo, "common", "rtl", "ddr_phys_bridge.v"), os.path.join(repo, "common", "sim", "ddr3_ui_model.v"),
        os.path.join(here, "ddr3_ip_sim.v"), os.path.join(repo, "common", "sim", "sd_card_model.v"),
        os.path.join(here, "pll_sim.v"), os.path.join(here, "tb_tang_player.v")]
out = os.path.join(repo, "build_tang", "tang_player_tb.vvp")
os.makedirs(os.path.dirname(out), exist_ok=True)
subprocess.check_call(["iverilog", "-g2012", "-Wno-timescale", "-DSTANDALONE", "-DBUF_DDR3", "-DSIM_DVI", "-s", "tb_tang_player", "-o", out] + src)
fails = 0
extra = [a for a in sys.argv[1:] if a.startswith("+")]   # plusargs for the testbench, e.g. +padflood
for case in ([a for a in sys.argv[1:] if not a.startswith("+")] or ["r_mono", "r_wvc"]):
    pre = os.path.join(repo, "p_ref", case)
    info = dict(l.strip().split("=") for l in open(pre + ".info") if "=" in l)
    log = open(pre + ".ref.log").read()
    kv = dict(t.split("=") for t in log.split() if "=" in t and t.split("=")[0] in ("reflen", "sectors"))
    r = subprocess.run(["vvp", "-n", out, "+pre=" + pre, f"+len={kv['reflen']}", f"+nout={info['nout']}", f"+nblk={info['nblk']}",
                        f"+frames={info['frames']}", f"+bits={info['bits']}", f"+wpf={info['wpf']}", f"+exp_sectors={kv['sectors']}"]
                       + [a for a in extra],
                       capture_output=True, text=True)
    open(pre + ".playersim.log", "w").write(r.stdout)
    lines = [l for l in r.stdout.splitlines() if l.startswith("  ") or "ERROR" in l or "PASS" in l or "FAILED" in l]
    print(case + ":\n" + "\n".join(lines[-12:]))
    fails += "ALL PASS" not in r.stdout
print("ALL PASS" if not fails else f"{fails} case(s) failing")
sys.exit(1 if fails else 0)
