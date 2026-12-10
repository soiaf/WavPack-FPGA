#!/bin/sh
# SPDX-License-Identifier: BSD-3-Clause
# fetch_upstream.sh: clone the Game Bub sources (github.com/elipsitz/gamebub) at the pinned release into $GAMEBUB_UPSTREAM
# (default ~/gamebub-upstream). It lives OUTSIDE the repository / snapshot folder, so a new snapshot does not lose it or its
# builds. Upstream is CERN-OHL-S-2.0 (FPGA) / GPL-3.0-only (firmware); it is never committed to this repository.
#   sh gamebub/fetch_upstream.sh
set -e
TAG=v1.1.0
UP="${GAMEBUB_UPSTREAM:-$HOME/gamebub-upstream}"
if [ ! -d "$UP/.git" ]; then
    git clone https://github.com/elipsitz/gamebub.git "$UP"
fi
cd "$UP"
git fetch --tags origin
# -f: the build scripts leave our patches applied in this checkout; they are applied again at each build
git checkout -q -f "$TAG"
git submodule update --init --recursive      # fpga/verilog/hdmi (systemverilog-hdmi)
echo "$UP is at $TAG ($(git rev-parse --short HEAD))"
