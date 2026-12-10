# SPDX-License-Identifier: BSD-3-Clause
"""Fail a build whose router carried a net through an unplaced BUFGCTRL (build_oss_a7.py runs this after place and route).

The bug (nextpnr-xilinx c68c135): the router may use the CLK_BUFG_BUFGCTRLn_I0 -> _O pseudo
pip of a BUFGCTRL slot that has no cell, to reach the global clock spine as general routing. The FASM writer does not configure
that slot (no IN_USE / ZINV_CE0 / ZINV_S0), so the buffer passes nothing and every sink fed through it sees a constant. Which nets
are hit depends on the placement: it broke the PCM decoder (dec_error, FIFO read data) in the DSD-era builds, and made BRAM sweep
modes 1 and 3 report failures that were not BRAM faults. Fixed upstream by openXC7/nextpnr PR #81.

  python edge_a7/check_bufg_passthrough.py <routed.json>      # the json written by nextpnr --write; exit 1 if any net is hit
"""
import json, re, sys


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    d = json.load(open(sys.argv[1]))
    top = max(d["modules"].values(), key=lambda m: len(m.get("cells", {})))
    placed = sorted(c["attributes"].get("NEXTPNR_BEL", "?").split("/")[0] for c in top["cells"].values() if c["type"] == "BUFGCTRL")
    hits = []
    for name, v in top["netnames"].items():
        for m in re.finditer(r"X(\d+)Y(\d+)/CLK_BUFG_BUFGCTRL(\d+)_O/CLK_BUFG_BUFGCTRL\3_I[01]", v["attributes"].get("ROUTING", "")):
            n = int(m.group(3))     # slot n of a CLK_BUFG tile is BUFGCTRL_X0Y<n> (bottom tile) or _X0Y<n+16> (top tile)
            if f"BUFGCTRL_X0Y{n}" in placed or f"BUFGCTRL_X0Y{n + 16}" in placed:
                continue            # a placed buffer (not expected to appear as a pseudo pip, but never flag it)
            hits.append(f"{name} (through BUFGCTRL{m.group(3)} of tile X{m.group(1)}Y{m.group(2)})")
    print(f"BUFGCTRL cells: {', '.join(placed)}; nets routed through an unplaced BUFGCTRL: {len(hits)}")
    for h in hits:
        print("  " + h)
    sys.exit(1 if hits else 0)


if __name__ == "__main__":
    main()
