#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""verify.py -- lint and code coverage of the player RTL with Verilator.
The lint warning counts are kept as a baseline, so a change that adds warnings shows.

  python common/sim/verify.py lint [--update]          lint the ULX3S, Edge (75 MHz) and Game Bub designs; compare the warning counts per class
                                                       with common/sim/lint_baseline.json (--update rewrites it)
  python common/sim/verify.py cov build                Verilator coverage models of the pin-level testbenches (ULX3S families
                                                       44 / 48 / 96, Edge 75 MHz) into build_cov/
  python common/sim/verify.py cov run [--jobs N] [--board u|e] [case ...]
                                                       run cases (default: every generated case of common/sim/cases.py the
                                                       board can play) with coverage; results in build_cov/results_<board>.txt
  python common/sim/verify.py cov report [--gaps FILE_SUBSTRING]
                                                       merge the runs and print branch / line coverage per module (and the
                                                       unreached points of one file)
  python common/sim/verify.py faults [--jobs N]         make the fault cases (common/tools/mk_faults.py: bad descriptors, link
                                                       errors, a hung core, RESET mid-playback) and run them on the ULX3S
                                                       coverage models; results in build_cov/results_f.txt
Needs Verilator 5.05x on PATH (OSS CAD Suite) and the cases generated in p/ (common/sim/gen_m5_cases.py).
"""
import argparse, ast, collections, glob, json, os, re, shutil, subprocess, sys
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
BUILD = os.path.join(ROOT, "build_cov")
CORE = sorted(os.path.relpath(f, ROOT) for f in glob.glob(os.path.join(ROOT, "common/rtl/core/*.v")))

def rtl_list(script):
    """the RTL = [...] list of a simulation script (read, not imported: the scripts parse arguments when imported)"""
    tree = ast.parse(open(os.path.join(ROOT, script)).read())
    for n in tree.body:
        if isinstance(n, ast.Assign) and any(getattr(t, "id", "") == "RTL" for t in n.targets):
            return ast.literal_eval(n.value)
    sys.exit(f"{script}: no RTL list")

def run(cmd, cwd=ROOT, timeout=None):
    r = subprocess.run(cmd, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=timeout)
    return r.returncode, r.stdout

# ------------------------------------------------------------------------------------------------------------------------------
# lint
DESIGNS = {
    # name: (top module, files (testbenches dropped), parameters / defines)
    "edge75": ("edge_a7_top", "edge_a7/sim_edge_tests.py", ["-GMAIN37=2"]),
    "ulx3s": ("m5_top", "ulx3s/sim_m5_tests.py", []),
    "gamebub": ("gbwv_core", "gamebub/fpga/sim/sim_gbwv.py", []),
}

def lint_one(name):
    top, script, extra = DESIGNS[name]
    files = [f for f in rtl_list(script) if not f.endswith("_tb.v") and "sdram_model" not in f] + CORE
    if name == "ulx3s":     # the real PLL wrappers, with lint-only stand-ins for the ECP5 primitives (the simulation uses a stub)
        files = [f for f in files if "pll_stub" not in f] + ["ulx3s/pll_25_24_37p5.v", "ulx3s/pll_25_24_37p5_sd.v",
                                                              "ulx3s/pll_audio_fam.v", "common/sim/ecp5_lint_stubs.v"]
    if name == "gamebub":
        files = [f for f in files if f != "gamebub/fpga/sim/gbwv_tb.v"]
    rc, out = run(["verilator", "--lint-only", "-Wall", "--top-module", top] + extra + files)
    counts = collections.Counter(m.group(1) for m in re.finditer(r"^%Warning-([A-Z0-9_]+):", out, re.M))
    errors = len(re.findall(r"^%Error(?!: Exiting due to)", out, re.M))
    return counts, errors, out

def cmd_lint(a):
    base_f = os.path.join(ROOT, "common/sim/lint_baseline.json")
    base = json.load(open(base_f)) if os.path.exists(base_f) else {}
    new, worse = {}, 0
    os.makedirs(BUILD, exist_ok=True)
    for name in DESIGNS:
        counts, errors, out = lint_one(name)
        open(os.path.join(BUILD, f"lint_{name}.txt"), "w").write(out)
        new[name] = dict(sorted(counts.items()), ERRORS=errors)
        b = base.get(name, {})
        print(f"{name}: {sum(counts.values())} warnings, {errors} errors" + (f"  (baseline {sum(v for k, v in b.items() if k != 'ERRORS')})" if b else ""))
        for k in sorted(set(counts) | set(b) - {"ERRORS"}):
            d = counts.get(k, 0) - b.get(k, 0)
            if b and d:
                print(f"    {k}: {counts.get(k, 0)} ({d:+d})")
                worse += d > 0
        if errors:
            print("    " + "\n    ".join(l for l in out.splitlines() if l.startswith("%Error"))[:2000])
            worse += 1
    if a.update or not base:
        json.dump(new, open(base_f, "w"), indent=1); print(f"wrote {os.path.relpath(base_f, ROOT)}")
    elif worse:
        print(f"{worse} warning class(es) grew or errors: see build_cov/lint_*.txt"); return 1
    return 0

# ------------------------------------------------------------------------------------------------------------------------------
# coverage
sys.path.insert(0, os.path.join(ROOT, "common", "sim"))

def all_cases():
    import cases as C
    return [c[0] for k in ("CASES", "DSD_CASES", "RETRY_CASES", "DSD256_CASES", "COVER_CASES", "FUZZ_CASES", "WVC_CASES") for c in getattr(C, k, [])]

def info_of(name):
    f = os.path.join(ROOT, "p", name + ".info")
    return dict(l.strip().split("=", 1) for l in open(f) if "=" in l) if os.path.exists(f) else None

def family(rate):
    if rate % 11025 == 0 and rate <= 88200: return 44
    if rate in (8000, 12000, 16000, 24000, 48000): return 48
    return 96

VFLAGS = ["--binary", "--timing", "--coverage", "-Wno-fatal", "-Wno-lint", "-Wno-style", "-Wno-TIMESCALEMOD", "-Wno-ZERODLY", "-O2",
          "-j", "2", "--x-assign", "unique", "--x-initial", "unique"]

def cmd_cov_build(a):
    os.makedirs(BUILD, exist_ok=True)
    u = rtl_list("ulx3s/sim_m5_tests.py") + CORE
    e = rtl_list("edge_a7/sim_edge_tests.py") + CORE
    jobs = [(f"u{fam}", ["--top-module", "m5_top_tb", f"-GFAMILY={fam}", "-GMAIN37=1"] + u) for fam in (44, 48, 96)]
    jobs.append(("e75", ["--top-module", "edge_a7_top_tb", "-DRST_BUFG", "-GFAMILY=192", "-GMAIN37=2"] + e))
    for tag, args in jobs:
        if a.only and tag not in a.only: continue
        print(f"building {tag} ...", flush=True)
        rc, out = run(["verilator"] + VFLAGS + ["--Mdir", os.path.join(BUILD, "obj_" + tag)] + args)
        open(os.path.join(BUILD, f"build_{tag}.log"), "w").write(out)
        if rc: print(out[-3000:]); sys.exit(f"{tag}: build failed")
    return 0

# cases for what only the Edge build (75 MHz) has: 192 kHz with the chunk retry, gapless / silence handling, DSD256, native DSD
# (Edge-only paths); run with --board e
EDGE_ONLY = {"rt192", "tdn", "d64n", "d64mn", "g_a", "g_b", "g_c", "s12k", "d64n_sil", "d256h", "d256n", "d256m", "d128n",
             "dgapn", "g_m8", "g_sil", "d256raw", "d256mn", "d256r88",
             "wvc_24cc"}   # wvc_24cc: 24-bit 96 kHz + .wvc needs ~0.52 MB/s, the ULX3S testbench's link is 3 Mbaud

def run_case(board, name):
    info = info_of(name)
    if not info: return f"{name}: NOT GENERATED"
    rate = int(info["rate"])
    if board == "u":
        if info.get("native") == "1": return f"{name}: SKIPPED (native DSD: Edge build only)"
        if name in EDGE_ONLY: return f"{name}: SKIPPED (Edge build only)"
        if "d256" in name: return f"{name}: SKIPPED (DSD256: Edge build only)"
        exe = os.path.join(BUILD, f"obj_u{family(rate)}", "Vm5_top_tb")
    else:
        exe = os.path.join(BUILD, "obj_e75", "Vedge_a7_top_tb")
    pre = os.path.join(ROOT, "p", name)
    args = [exe, "+pre=" + pre] + [f"+{k}={info[k]}" for k in ("len", "nout", "nblk", "bits", "wpf", "frames")]
    for k in ("exp_bad", "exp_dseq", "fault_hang", "replay", "skip_at"):
        if k in info: args.append(f"+{k}={info[k]}")
    if board == "e":
        args += (["+voltest=1"] if name == "st16" else []) + (["+native=1", "+rate=" + info["rate"]] if info.get("native") == "1" else []) \
                + (["+pcm=1"] if "gapless" in info else [])
    dat = os.path.join(BUILD, f"cov_{board}_{name}.dat")
    args.append("+verilator+coverage+file+" + dat)
    try:
        rc, out = run(args, timeout=4 * 3600)
    except subprocess.TimeoutExpired:
        return f"{name}: TIMEOUT"
    open(os.path.join(BUILD, f"cov_{board}_{name}.log"), "w").write(out)
    if "ALL M5 CHECKS PASSED" in out:
        r = [l.strip() for l in out.splitlines() if "consumer:" in l]
        return f"{name}: PASS  {r[-1][:80] if r else ''}"
    bad = [l.strip() for l in out.splitlines() if "ERROR" in l][:2]
    return f"{name}: FAIL  " + " | ".join(bad)

# fault cases: (name, base case, faults, extra testbench settings). Bases: odd (PCM, partial blocks), wvc_c160 (hybrid + .wvc,
# lossless), d64n (native DSD64), d128 (DSD128 to PCM).
FAULTS = [
    ("f_short",  "odd",      ["short@1"], []),
    ("f_first",  "odd",      ["short@0"], []),
    ("f_nterms", "odd",      ["nterms@2"], []),
    ("f_wvcext", "odd",      ["wvcext@1"], []),
    ("f_sil",    "odd",      ["silzero@0", "silmark@3"], []),
    ("f_zero",   "odd",      ["zeroframes@2"], []),
    ("f_link",   "odd",      ["badcrc@1", "noise@1", "dupseq@2", "biglen@3"], []),
    ("f_wvc",    "wvc_c160", ["badcrc@1", "nterms@1", "dupseq@2", "zeroframes@3"], []),
    ("f_hang",   "odd",      ["short@1", "hang@2"], []),
    ("f_hang0",  "odd",      ["hang@0"], []),
    ("f_hangw",  "wvc_c160", ["hang@1"], []),
    ("f_dsdn",   "d64n",     ["short@1", "badcrc@0", "silmark@1"], ["board=e"]),   # native DSD: the Edge build
    ("f_dsd",    "d128",     ["short@0", "biglen@1", "dupseq@1"], []),
    ("f_reset",  "wvc_c160", [], ["replay=1", "skip_at=200"]),
    ("f_resetd", "d128",     [], ["replay=1", "skip_at=300"]),
]

def cmd_faults(a):
    made = []
    for name, base, faults, sets in FAULTS:
        if not info_of(base): print(f"{name}: base case {base} not generated"); continue
        cmd = [sys.executable, os.path.join(ROOT, "common/tools/mk_faults.py"), name, base] + faults
        for kv in sets: cmd += ["--set", kv]
        rc, out = run(cmd)
        print(out.strip())
        if rc: sys.exit(f"{name}: mk_faults failed")
        made.append(name)
    rc = 0
    for board in ("u", "e"):
        a.board = board
        a.cases = [n for n in made if ("board=e" in dict((f[0], f[3]) for f in FAULTS)[n]) == (board == "e")]
        if a.cases: rc |= cmd_cov_run(a, res_name=f"results_f{board}.txt")
    return rc

def cmd_cov_run(a, res_name=None):
    sel = a.cases or [c for c in all_cases() if info_of(c)]
    res_f = os.path.join(BUILD, res_name or f"results_{a.board}.txt")
    done = {}
    if os.path.exists(res_f) and not a.cases:
        for l in open(res_f):
            if ": " in l: done[l.split(":")[0]] = l.rstrip("\n")
    todo = [c for c in sel if c not in done or a.cases]
    fails = 0
    with ThreadPoolExecutor(a.jobs) as ex, open(res_f, "a") as rf:
        for line in ex.map(lambda c: run_case(a.board, c), todo):
            print(line, flush=True); rf.write(line + "\n"); rf.flush()
            fails += not (": PASS" in line or "SKIPPED" in line or "NOT GENERATED" in line)
    print("ALL PASS" if not fails else f"{fails} case(s) not passing")
    return 1 if fails else 0

def parse_dat(paths, want_types=("line", "branch")):
    """points per (file, line, column, type, comment) with their counts summed over instances and runs"""
    pts = collections.Counter()
    for p in paths:
        for line in open(p, errors="replace"):
            if not line.startswith("C '"): continue
            key, cnt = line.rsplit(" ", 1)
            f = dict(kv.split("\x02", 1) for kv in key[3:-1].split("\x01") if "\x02" in kv)
            if f.get("t") not in want_types: continue
            fn = f.get("f", "?").replace(ROOT + "/", "")
            pts[(fn, int(f.get("l", 0)), f.get("n", ""), f.get("t"), f.get("o", ""))] += int(cnt)
    return pts

def cmd_cov_report(a):
    dats = sorted(glob.glob(os.path.join(BUILD, "cov_*.dat")))
    if not dats: sys.exit("no coverage data (cov run first)")
    pts = parse_dat(dats)
    tot = collections.defaultdict(lambda: [0, 0])
    for (fn, l, n, t, o), c in pts.items():
        tot[(fn, t)][0] += 1; tot[(fn, t)][1] += c > 0
    files = sorted({k[0] for k in tot if "/sim/" not in k[0] and not k[0].endswith("_tb.v") and "sim_prims" not in k[0]})
    rows = []
    print(f"{'module':52s} {'branch':>16s} {'line':>16s}")
    for fn in files:
        cells = []
        for t in ("branch", "line"):
            n, h = tot[(fn, t)]
            cells.append(f"{h:5d}/{n:<5d} {100.0 * h / n:3.0f}%" if n else f"{'-':>16s}")
        print(f"{fn:52s} {cells[0]:>16s} {cells[1]:>16s}")
        rows.append((fn, tot[(fn, 'branch')], tot[(fn, 'line')]))
    json.dump({fn: {"branch": b, "line": l} for fn, b, l in rows}, open(os.path.join(BUILD, "coverage_summary.json"), "w"), indent=1)
    if a.gaps:
        src = {}
        print(f"\nunreached in *{a.gaps}*:")
        for (fn, l, n, t, o), c in sorted(pts.items(), key=lambda x: (x[0][0], x[0][1])):
            if c or a.gaps not in fn: continue
            if fn not in src: src[fn] = open(os.path.join(ROOT, fn), errors="replace").read().split("\n")
            s = src[fn][l - 1].strip() if 0 < l <= len(src[fn]) else ""
            print(f"  {fn}:{l}  [{t} {o[:24]}]  {s[:120]}")
    return 0

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest="cmd", required=True)
    l = sp.add_parser("lint"); l.add_argument("--update", action="store_true")
    f = sp.add_parser("faults"); f.add_argument("--jobs", type=int, default=2)
    c = sp.add_parser("cov"); c.add_argument("what", choices=("build", "run", "report"))
    c.add_argument("cases", nargs="*"); c.add_argument("--jobs", type=int, default=2); c.add_argument("--board", choices=("u", "e"), default="u")
    c.add_argument("--only", nargs="*"); c.add_argument("--gaps")
    a = ap.parse_args()
    if not shutil.which("verilator"): sys.exit("verilator not found on PATH (OSS CAD Suite)")
    if a.cmd == "lint": return cmd_lint(a)
    if a.cmd == "faults": return cmd_faults(a)
    return {"build": cmd_cov_build, "run": cmd_cov_run, "report": cmd_cov_report}[a.what](a)

if __name__ == "__main__":
    sys.exit(main())
