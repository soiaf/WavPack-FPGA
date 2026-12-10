# SPDX-License-Identifier: BSD-3-Clause
r"""Simulates the DSD block decoder RTL (common/rtl/dsd/dsd_core.v) against the C reference on blocks of real .wv files.
Run from the repository root:

    python common/sim/sim_dsd_core.py FILE_OR_FOLDER ... [--blocks 2] [--fuzz 4] [--stall] [--seed N] [--oss DIR]

It needs a C compiler (cl from a Visual Studio prompt, or gcc) once, to build build_dsd_sim/dsd_tv(.exe), and iverilog + vvp
(OSS CAD Suite) for the simulation. On Windows these are usually in different shells, so either
  * run it once in the Visual Studio prompt (builds dsd_tv.exe and writes the vectors), then the same command again in the
    OSS CAD shell (reuses dsd_tv.exe, simulates); or
  * run it in the Visual Studio prompt with --oss C:\path\to\oss-cad-suite (its bin and lib folders are added to PATH).

--blocks N: blocks taken per file (spread over it); --fuzz K: damaged variants per file; --stall: random input gaps and output
back-pressure. Every output byte, the result code, mode, multiplier and CRC must match; prints clocks per output byte per block.
Simulation runs at roughly 70,000 clocks per second, so a full DSD128 block takes 10-20 s.
"""
import argparse, glob, os, shutil, subprocess, sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))   # the repository root (this script is in common/sim/)
CDIR = os.path.join(ROOT, "common", "c")
OUT = os.path.join(ROOT, "build_dsd_sim")
EXE = ".exe" if os.name == "nt" else ""

ap = argparse.ArgumentParser()
ap.add_argument("inputs", nargs="+")
ap.add_argument("--blocks", type=int, default=2)
ap.add_argument("--fuzz", type=int, default=4)
ap.add_argument("--stall", action="store_true")
ap.add_argument("--seed", type=int, default=1)
ap.add_argument("--cc", default="cl" if shutil.which("cl") else ("gcc" if shutil.which("gcc") else None))
ap.add_argument("--oss", help="OSS CAD Suite folder (adds its bin and lib to PATH for iverilog / vvp)")
a = ap.parse_args()

files = []
for i in a.inputs:
    files += sorted(glob.glob(os.path.join(i, "**", "*.wv"), recursive=True)) if os.path.isdir(i) else [i]
if not files:
    sys.exit("no .wv files")
os.makedirs(OUT, exist_ok=True)

if a.oss:
    os.environ["PATH"] = os.pathsep.join([os.path.join(a.oss, "bin"), os.path.join(a.oss, "lib"), os.environ.get("PATH", "")])

src = [os.path.join(ROOT, "common", "tools", "dsd_tv.c")] + [os.path.join(CDIR, f) for f in ("dsd_ref.c", "dsd_hw.c")]
tv = os.path.join(OUT, "dsd_tv" + EXE)
if a.cc:
    if a.cc == "cl":
        cmd = ["cl", "/nologo", "/O2", "/D_CRT_SECURE_NO_WARNINGS", "/I" + CDIR, "/Fe:" + tv, "/Fo:" + OUT + os.sep] + src
    else:
        cmd = ["gcc", "-O2", "-I", CDIR, "-o", tv] + src + ["-lm"]
    if subprocess.run(cmd).returncode:
        sys.exit("compiling dsd_tv failed")
elif os.path.exists(tv) and os.path.getmtime(tv) >= max(os.path.getmtime(f) for f in src):
    print("no C compiler in this shell; using the existing " + os.path.relpath(tv, ROOT))
else:
    sys.exit("no C compiler found (cl or gcc) and no up-to-date " + os.path.relpath(tv, ROOT) +
             ": run this once in a Visual Studio prompt first")

prefix = os.path.join(OUT, "tv")
r = subprocess.run([tv, prefix, "--blocks", str(a.blocks), "--fuzz", str(a.fuzz), "--seed", str(a.seed)] + files)
if r.returncode:
    sys.exit("dsd_tv failed")

if not shutil.which("iverilog") or not shutil.which("vvp"):
    print("\nThe vectors are ready, but iverilog / vvp are not on PATH in this shell. Run the same command in the OSS CAD shell")
    print("(it reuses dsd_tv), or add --oss C:\\path\\to\\oss-cad-suite here.")
    sys.exit(2)
vvp = os.path.join(OUT, "dsd_core_tb.vvp")
r = subprocess.run(["iverilog", "-g2005", "-o", vvp] + [os.path.join(ROOT, "common", "sim", "dsd_core_tb.v")] + [os.path.join(ROOT, "common", "rtl", "dsd", f) for f in
                    ("dsd_core.v", "dsd_hfilt.v")])
if r.returncode:
    sys.exit("iverilog failed")
p = subprocess.Popen(["vvp", "-n", vvp, "+tv=" + prefix.replace(os.sep, "/")] + (["+stall"] if a.stall else []),
                     stdout=subprocess.PIPE, text=True, bufsize=1)
ok = False
for line in p.stdout:                      # show each block as it finishes
    print(line, end="", flush=True)
    ok = ok or "DSD CORE PASS" in line
p.wait()
sys.exit(0 if ok else 1)
