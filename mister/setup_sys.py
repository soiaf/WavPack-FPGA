#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# setup_sys.py -- puts MiSTer's framework (the sys/ folder of Template_MiSTer, GPL-2.0) into mister/sys at the version this core was
# written against, so it is not copied into this repository. Needs git. Run once before the first build, and again to update.
#   python setup_sys.py            (the pinned version)       python setup_sys.py --latest     (Template_MiSTer's current master)
import os, shutil, subprocess, sys, tempfile
URL = "https://github.com/MiSTer-devel/Template_MiSTer"
PIN = "e901a9fa6548f4eb024619357b89d48be94fd9f8"          # 
here = os.path.dirname(os.path.abspath(__file__))
dst = os.path.join(here, "sys")
with tempfile.TemporaryDirectory() as t:
    subprocess.run(["git", "clone", "-q", URL, t], check=True)
    if "--latest" not in sys.argv:
        subprocess.run(["git", "-C", t, "checkout", "-q", PIN], check=True)
    rev = subprocess.run(["git", "-C", t, "rev-parse", "HEAD"], check=True, capture_output=True, text=True).stdout.strip()
    if os.path.isdir(dst):
        shutil.rmtree(dst)
    shutil.copytree(os.path.join(t, "sys"), dst)
    shutil.copy(os.path.join(t, "LICENSE"), os.path.join(dst, "LICENSE_Template_MiSTer"))
print("sys/ from Template_MiSTer", rev)
