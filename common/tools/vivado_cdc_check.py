#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""vivado_cdc_check.py REPORT [--all] -- sorts a Vivado `report_cdc -details` report into the crossings reviewed as safe and the rest.

Vivado cannot recognise the design's hand-written CDC structures: the Gray-code async FIFO (common/rtl/async_fifo.v) reads
its LUT RAM in the other clock domain, and quasi-static values (held stable until a synchronised level qualifies them) look
like plain unsynchronised paths. Every row of the report is matched against KNOWN below: (rule ids, source pattern,
destination pattern, the reason). The script prints the rows that match nothing, plus a count per rule.
Exit code 0 = no unexplained Critical rows. The reasons follow the project's CDC review (common/tools/cdc_check.py's inventory).
Waivers in Vivado itself would do the same, but their syntax cannot be checked without Vivado, and a waiver that matches too
much hides the next real problem; this keeps the review visible and versioned.
  python common/tools/vivado_cdc_check.py build_a7/m5_a7_192_75_rpt/routed_cdc.rpt
Used by edge_a7/build_edge_a7.sh / .bat after a build (the Game Bub's report the same way, by hand)."""
import re, sys
from collections import Counter

# (ids, source regex, destination regex, reason): searched in the From / To cell pin names of each row
KNOWN = [
    ({"CDC-1", "CDC-15", "CDC-26"}, r"(u_fifo_[ab]|u_afifo|u_nfifo|u_rx_x|u_tx_y)/mem_reg", r".",
     "async FIFO data: LUT RAM written in one domain, read in the other only after the Gray write pointer has crossed"),
    ({"CDC-1", "CDC-13", "CDC-15"}, r"u_play/total_r_reg", r".",
     "total_frames: quasi-static, written once; used only after the 2-flop synchronised total_known (max delay bounded)"),
    ({"CDC-1", "CDC-15"}, r"(u_sink|u_nsink)/snap_(done|crc|frames|under)_reg", r"u_play/m_(done|crc|frames|under)_reg",
     "sink snapshot: held stable by the toggle handshake (snap_ack_tgl, 2-flop synchronised) before it is captured"),
    ({"CDC-1"}, r"^sdram_d\[", r"u_sdram/captured_data_reg",
     "SDRAM read data at the pins: captured in the IOB at the swept phase (sdram_ctrl.v, sweep_report.py); no CDC"),
    ({"CDC-7", "CDC-9", "CDC-16", "CDC-17"}, r"rst_async_q_reg", r"rst_(m|mh|u|a|d)_reg",
     "board reset: one flip-flop (clk_24) into each domain's reset synchroniser (asserted asynchronously, released in step)"),
    ({"CDC-3", "CDC-6"}, r".", r".", "recognised synchroniser with ASYNC_REG (information)"),
    ({"CDC-15"}, r".", r".", "clock-enable controlled capture (Vivado recognises the structure; a warning only)"),
]


def rows(path):
    src = dst = None
    for line in open(path, errors="replace"):
        m = re.match(r"Source Clock: (\S+)", line)
        if m: src = m.group(1); continue
        m = re.match(r"Destination Clock: (\S+)", line)
        if m: dst = m.group(1); continue
        m = re.match(r"\s*\d+\s+(CDC-\d+)\s+(\w+)\s+(.*?)\s{2,}(\d+)\s+(.*?)\s{2,}(\S+)\s+(\S+)\s*$", line)
        if m:
            yield dict(src_clk=src, dst_clk=dst, id=m.group(1), sev=m.group(2), desc=m.group(3).strip(), frm=m.group(6), to=m.group(7))


def main():
    if len(sys.argv) < 2: sys.exit(__doc__)
    show_all = "--all" in sys.argv
    used, unknown = Counter(), []
    for r in rows(sys.argv[1]):
        for k, (ids, fs, ts, why) in enumerate(KNOWN):
            if r["id"] in ids and re.search(fs, r["frm"]) and re.search(ts, r["to"]):
                used[k] += 1; break
        else:
            unknown.append(r)
    for k, (ids, fs, ts, why) in enumerate(KNOWN):
        if used[k]: print(f"  {used[k]:5d}  reviewed: {why}")
    crit = [r for r in unknown if r["sev"] == "Critical"]
    print(f"\n{len(unknown)} row(s) not covered by the review ({len(crit)} Critical):")
    for r in (unknown if show_all else unknown[:60]):
        print(f"  {r['id']:7s} {r['sev']:8s} {r['src_clk']} -> {r['dst_clk']}: {r['frm']} -> {r['to']}  ({r['desc']})")
    if len(unknown) > 60 and not show_all: print(f"  ... {len(unknown) - 60} more (--all)")
    print("CDC CHECK: " + ("no unexplained Critical crossings" if not crit else f"{len(crit)} UNEXPLAINED CRITICAL CROSSING(S): review them"))
    return 1 if crit else 0


if __name__ == "__main__":
    sys.exit(main())
