#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""cdc_check.py edge|gamebub|gbpk|ulx3s [--json FILE] -- clock-domain crossing inventory of a top level.

Elaborates the design with yosys (prep -flatten, no technology mapping), finds every flip-flop's clock domain (the roots of its
clock net: MMCM / PLL outputs, top-level inputs, or a register used as a clock) and, for every flip-flop and memory write
port, which domains its data, enable and synchronous-reset inputs come from (through any combinational logic). A path from
another domain is a crossing; each one is classified:
  sync      the first flip-flop of a synchroniser: fed directly by one source register, no logic in between, marked
            ASYNC_REG, and followed by a second flip-flop in its own domain (the safe single-bit crossing)
  sync?     looks like a synchroniser but misses ASYNC_REG or the second stage (to review)
  gray      a synchroniser whose source is a Gray-code pointer (async_fifo): safe as a bus, given bounded skew
  mem       data read asynchronously from a memory written in another domain (async_fifo's storage): safe when the pointer
            protocol guarantees the word is stable, given bounded delay
  logic     anything else: a multi-bit value or logic sampled directly from another domain. Each must be justified (a value
            held stable by a handshake / qualifying signal, or quasi-static); the report lists them for review.
Asynchronous resets are listed separately (reset synchronisers release them in their own domain).
The ULX3S top uses ECP5 primitives that this script does not model; edge and gamebub are the Xilinx tops."""
import json, os, re, subprocess, sys, tempfile
from collections import defaultdict

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
CORE = sorted("common/rtl/core/" + f for f in os.listdir(os.path.join(ROOT, "common/rtl/core")) if f.endswith(".v"))
PLAYER = ["common/rtl/" + f for f in ("m5_core.v m5_play.v audio_sink5.v audio_jack.v audio_ring.v crc32_frame.v i2s_tx_ce.v "
          "stream_decoder.v stream_frame_rx.v stream_byte_fifo3.v stream_byte_fifo_sd.v sdram_byte_port.v stream_desc_q.v "
          "cfg_queue.v stream_status_tx.v stream_sample_fifo.v stream_samples_tx.v stream_bd_tx.v async_fifo.v uart_cdc_bridge.v "
          "sdram_ctrl.v uart.v").split()] + ["common/rtl/dsd/" + f for f in ("stream_dsd.v dsd_core.v dsd_hfilt.v dsd_pcm.v "
          "dsd_pcm_rom.v dsd_sink.v").split()]
TOPS = {
    "edge": ("edge_a7_top", PLAYER + CORE + ["edge_a7/btn_polarity.v", "edge_a7/clocks_a7.v", "edge_a7/edge_a7_top.v"],
             "-DEDGE_SD_PHASE=157.5 -DRST_BUFG", "chparam -set FAMILY 192 -set MAIN37 2 -set SD_FIFO 1 -set NS_LOG2 5 edge_a7_top"),
    "gamebub": ("gbwv_core", PLAYER + CORE + ["gamebub/fpga/rtl/gbwv_core.v", "gamebub/fpga/rtl/gbwv_video.v", "gamebub/fpga/rtl/gbwv_fifo.v", "gamebub/fpga/rtl/gbwv_sdcal.v"],
                "-DRST_BUFG", ""),
    "gbpk": ("gbpk_core", PLAYER + CORE + ["gamebub/pack/rtl/" + f for f in ("gbpk_core.v gbpk_reader.v gbpk_gate.v gbpk_wfifo.v "
             "gbpk_src48.v gbpk_src48_tab.v gbpk_i2s_rx.v gbpk_video.v gbpk_font.v gbpk_menu.v gbpk_menu_ram.v picorv32.v").split()]
             + ["gamebub/fpga/rtl/gbwv_sdcal.v"], "-DRST_BUFG", ""),
}
PRIMS = """
module BUFG(output O, input I); assign O = I; endmodule
module BUFGCE(output O, input I, input CE); assign O = I; endmodule
module BUFGMUX_CTRL(output O, input I0, input I1, input S); assign O = S ? I1 : I0; endmodule
"""


def elaborate(which, out_json):
    top, files, defs, chp = TOPS[which]
    tmp = tempfile.mkdtemp()
    prims = os.path.join(tmp, "prims.v"); open(prims, "w").write(PRIMS)
    xtra = subprocess.run(["yosys-config", "--datdir"], capture_output=True, text=True).stdout.strip() + "/xilinx/cells_xtra.v"
    ys = (f"read_verilog -lib {xtra}; read_verilog -overwrite {prims}; read_verilog {defs} " + " ".join(files) + "; " + (chp + "; " if chp else "") +
          f"hierarchy -top {top}; proc; flatten; opt_clean; memory_collect; opt -fast; opt_dff; opt_clean; write_json {out_json}")
    r = subprocess.run(["yosys", "-q", "-p", ys], cwd=ROOT, capture_output=True, text=True)
    if r.returncode:
        sys.exit("yosys failed:\n" + r.stderr[-3000:] + r.stdout[-2000:])


FF_TYPES = {"$dff", "$dffe", "$adff", "$adffe", "$sdff", "$sdffe", "$sdffce", "$aldff", "$aldffe", "$dffsr", "$dffsre"}


def main():
    which = sys.argv[1] if len(sys.argv) > 1 else "edge"
    if which not in TOPS: sys.exit(__doc__)
    js = os.path.join(tempfile.mkdtemp(), "net.json")
    if "--json" in sys.argv: js = sys.argv[sys.argv.index("--json") + 1]
    if not os.path.exists(js) or "--json" not in sys.argv:
        elaborate(which, js)
    d = json.load(open(js))
    mod = d["modules"][TOPS[which][0]]
    cells, ports, nets = mod["cells"], mod["ports"], mod["netnames"]

    # names of bits (for the report), and attributes per bit (ASYNC_REG)
    bitname, bitattr = {}, defaultdict(set)
    for n, info in nets.items():
        hide = info.get("hide_name", 0)
        for i, b in enumerate(info["bits"]):
            if isinstance(b, int) and (b not in bitname or (not hide and bitname[b][1])):
                bitname[b] = (f"{n}[{i}]" if len(info["bits"]) > 1 else n, hide)
            a = info.get("attributes", {})
            if isinstance(b, int) and str(a.get("ASYNC_REG", "")).upper() in ("TRUE", "1", "00000000000000000000000000000001"):
                bitattr[b].add("ASYNC_REG")
    name = lambda b: bitname.get(b, (str(b), 1))[0]

    # drivers: bit -> (cell, port) ; top inputs are roots
    driver = {}
    for cn, c in cells.items():
        for p, bits in c["connections"].items():
            if c.get("port_directions", {}).get(p) == "output":
                for i, b in enumerate(bits):
                    if isinstance(b, int): driver[b] = (cn, p, i)
    top_in = {b for p, info in ports.items() if info["direction"] == "input" for b in info["bits"] if isinstance(b, int)}

    def is_ff(c): return c["type"] in FF_TYPES
    def is_mem(c): return c["type"] in ("$mem_v2", "$mem")

    # combinational cone of a bit: the set of source points (('ff', cell) | ('mem', cell) | ('in', bit) | ('bb', cell, port))
    memo = {}
    def cone(b, stack=None):
        if not isinstance(b, int): return frozenset()
        if b in memo: return memo[b]
        memo[b] = frozenset()                                  # (loops through logic: cut)
        if b in top_in: res = frozenset([("in", b)])
        elif b not in driver: res = frozenset()
        else:
            cn, p, _ = driver[b]; c = cells[cn]
            if is_ff(c): res = frozenset([("ff", cn)])
            elif is_mem(c):
                rd_async = not all(int(x, 2) if isinstance(x, str) else x for x in [c["parameters"].get("RD_CLK_ENABLE", "0")]) \
                    if isinstance(c["parameters"].get("RD_CLK_ENABLE", "0"), str) and "1" not in c["parameters"].get("RD_CLK_ENABLE", "0") else False
                res = frozenset([("mem", cn)])
                if rd_async:                                    # the read address's own cone counts too
                    s = set(res)
                    for ab in c["connections"].get("RD_ADDR", []): s |= cone(ab)
                    res = frozenset(s)
            elif c["type"].startswith("$"):
                s = set()
                for q, bits in c["connections"].items():
                    if c.get("port_directions", {}).get(q) == "input":
                        for x in bits: s |= cone(x)
                res = frozenset(s)
            else:                                               # a black box (MMCM, ODDR ...): a root
                res = frozenset([("bb", cn, p)])
        memo[b] = res
        return res

    # clock domain of a clock bit: the roots of its net (black-box outputs, inputs, registers)
    def domain(b):
        roots = set()
        for r in cone(b):
            if r[0] == "bb": roots.add(f"{r[1].split('.')[-1]}.{r[2]}")
            elif r[0] == "in": roots.add("pin " + name(r[1]))
            elif r[0] == "ff": roots.add("reg " + name(cells[r[1]]["connections"]["Q"][0]))
        # a clock mux's select does not make it a different domain: keep only clock-like roots when there are several
        clk = {x for x in roots if ".CLKOUT" in x or x.startswith("pin ")}
        return "+".join(sorted(clk or roots)) or "const"

    ffdom = {}
    for cn, c in cells.items():
        if is_ff(c): ffdom[cn] = domain(c["connections"]["CLK"][0])
    memdom = {}
    for cn, c in cells.items():
        if is_mem(c):
            wclk = c["connections"].get("WR_CLK", [])
            memdom[cn] = domain(wclk[0]) if wclk and isinstance(wclk[0], int) else "const"

    def src_dom(r):
        if r[0] == "ff": return ffdom[r[1]]
        if r[0] == "mem": return memdom[r[1]]
        if r[0] == "in": return "pin " + name(r[1])
        return "bb " + r[1].split(".")[-1] + "." + r[2]

    # fan-out of FF outputs (for the second synchroniser stage)
    readers = defaultdict(list)
    for cn, c in cells.items():
        if is_ff(c):
            for b in c["connections"]["D"]:
                if isinstance(b, int) and b in driver and is_ff(cells[driver[b][0]]): readers[driver[b][0]].append(cn)

    crossings = []         # (kind, dst domain, dst name, src domain, src name)
    resets = []
    for cn, c in cells.items():
        if not is_ff(c): continue
        dd = ffdom[cn]
        dname = name(c["connections"]["Q"][0]).rsplit("[", 1)[0]
        for p in ("D", "EN", "SRST", "CE"):
            for b in c["connections"].get(p, []):
                for r in cone(b):
                    sd = src_dom(r)
                    if sd == dd or r[0] == "in" and sd.startswith("pin "): pass
                    if sd == dd or sd == "const": continue
                    if r[0] == "in": crossings.append(("input", dd, dname, sd, name(r[1]))); continue
                    if r[0] == "bb": crossings.append(("bbox", dd, dname, sd, r[1])); continue
                    sname = name(cells[r[1]]["connections"]["Q" if r[0] == "ff" else "RD_DATA"][0]).rsplit("[", 1)[0] \
                        if r[0] == "ff" else r[1].split(".")[-1]
                    direct = p == "D" and b in driver and driver[b][0] == r[1]
                    if r[0] == "mem": kind = "mem"
                    elif direct:
                        qb = c["connections"]["Q"][0]
                        second = any(ffdom[x] == dd for x in readers[cn])
                        tagged = "ASYNC_REG" in bitattr[qb]
                        kind = ("gray" if "gray" in sname.lower() else "sync") if (tagged and second) else "sync?"
                    else: kind = "logic"
                    crossings.append((kind, dd, dname, sd, sname))
        for p in ("ARST", "CLR", "SET", "AD"):
            for b in c["connections"].get(p, []):
                for r in cone(b):
                    sd = src_dom(r)
                    if sd != dd: resets.append((dd, dname, sd, name(cells[r[1]]["connections"]["Q"][0]).rsplit("[", 1)[0] if r[0] == "ff" else str(r[1:])))
    for cn, c in cells.items():                                 # memory write ports from another domain
        if is_mem(c):
            for p in ("WR_DATA", "WR_ADDR", "WR_EN"):
                for b in c["connections"].get(p, []):
                    for r in cone(b):
                        sd = src_dom(r)
                        if sd != memdom[cn] and sd != "const" and r[0] == "ff":
                            crossings.append(("logic", memdom[cn], cn.split(".")[-1] + "(write)", sd,
                                              name(cells[r[1]]["connections"]["Q"][0]).rsplit("[", 1)[0]))

    # report, grouped
    doms = sorted(set(ffdom.values()))
    print(f"== {which}: {len(ffdom)} flip-flop cells, {len(memdom)} memories, clock domains:")
    for x in doms: print(f"   {sum(1 for v in ffdom.values() if v == x):6d}  {x}")
    groups = defaultdict(set)
    for k, dd, dn, sd, sn in crossings: groups[(k, sd, dd)].add((sn, dn))
    order = ["logic", "sync?", "input", "bbox", "mem", "gray", "sync"]
    for k in order:
        keys = sorted(x for x in groups if x[0] == k)
        if not keys: continue
        print(f"\n-- {k}")
        for key in keys:
            print(f"   {key[1]}  ->  {key[2]}")
            for sn, dn in sorted(groups[key]): print(f"        {sn}  ->  {dn}")
    rg = defaultdict(set)
    for dd, dn, sd, sn in resets: rg[(sd, dd)].add((sn, dn))
    print("\n-- asynchronous resets from another domain")
    for key in sorted(rg):
        print(f"   {key[0]}  ->  {key[1]}")
        for sn, dn in sorted(rg[key]): print(f"        {sn}  ->  {dn}")


if __name__ == "__main__":
    main()
