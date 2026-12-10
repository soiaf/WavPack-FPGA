#!/bin/sh
# SPDX-License-Identifier: BSD-3-Clause
# install_to_card.sh -- puts the WavPack player on a MiSTer SD card mounted on this (Linux) machine.
#   sh install_to_card.sh CARD [RBF]
#     CARD: the card's mount point (Ubuntu: /run/media/$USER/MiSTer_Data or /media/$USER/MiSTer_Data)
#     RBF:  the core (mister/output_files/WavPack.rbf); copied as _Utility/WavPack_<date>.rbf, replacing older WavPack_*.rbf.
#           Leave it out when only wvplayer changed: the core on the card is then left alone.
# It copies wvplayer (built with "make" in this folder) to CARD/wavpack/, makes CARD/music if there is none, and adds the
# start of wvplayer to CARD/linux/user-startup.sh (once), which MiSTer runs at boot. wvplayer then waits in the background until
# the WavPack core is loaded. Its log: CARD/wavpack/wvplayer.log (written again at each boot).
set -e
H=$(cd "$(dirname "$0")" && pwd)
CARD=${1:?usage: sh install_to_card.sh CARD [RBF]}
[ -d "$CARD" ] || { echo "no such folder: $CARD"; exit 1; }
[ -f "$H/wvplayer" ] || { echo "build wvplayer first: make (in $H)"; exit 1; }
# the core is checked before anything on the card is changed (a missing RBF, or one given from the card itself, used
# to delete the core on the card and then fail)
if [ -n "$2" ]; then
    [ -f "$2" ] || { echo "no such core file: $2 (nothing changed on the card)"; exit 1; }
    case "$(cd "$(dirname "$2")" && pwd)" in "$(cd "$CARD" && pwd)"/_Utility) echo "$2 is already on the card: run without the RBF argument (nothing changed)"; exit 1;; esac
fi
file "$H/wvplayer" 2>/dev/null | grep -q ARM || echo "warning: $H/wvplayer does not look like an ARM program (made with make CC=cc?)"
mkdir -p "$CARD/wavpack" "$CARD/linux"
cp "$H/wvplayer" "$CARD/wavpack/wvplayer"
[ -d "$CARD/music" ] || { mkdir -p "$CARD/music"; echo "made $CARD/music: put your .wv files (and folders) there"; }
U="$CARD/linux/user-startup.sh"
[ -f "$U" ] || printf '#!/bin/sh\n' > "$U"
if ! grep -q "wavpack/wvplayer" "$U"; then
    cat >> "$U" <<'S'
# WavPack player (Linux side): copied to /tmp (the card's exFAT keeps no "executable" flag), then run in the background
if [ -f /media/fat/wavpack/wvplayer ]; then
    cp /media/fat/wavpack/wvplayer /tmp/wvplayer && chmod +x /tmp/wvplayer
    /tmp/wvplayer /media/fat/music > /media/fat/wavpack/wvplayer.log 2>&1 &
fi
S
    echo "added the WavPack player to $U"
else
    echo "$U already starts the WavPack player"
fi
if [ -n "$2" ]; then
    mkdir -p "$CARD/_Utility"
    N="$CARD/_Utility/WavPack_$(date +%Y%m%d).rbf"
    cp "$2" "$N.new"                                   # the new core first; the old ones are removed only once it is there
    for o in "$CARD"/_Utility/WavPack_*.rbf; do [ -f "$o" ] && rm -f "$o"; done
    mv "$N.new" "$N"
    echo "core: $CARD/_Utility/WavPack_$(date +%Y%m%d).rbf"
fi
sync
echo "done: eject the card, put it in the DE10-Nano and power on"
