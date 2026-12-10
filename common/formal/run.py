#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""run.py [prove|cover|mutants|all] -- the formal checks (SymbiYosys from the OSS CAD Suite).

  prove     every .sby task "prove": the RTL against its specification, by k-induction (all input sequences, all lengths)
  cover     every .sby task "cover": each kind of event is reachable (the proofs are not vacuous)
  mutants   the proofs must FAIL on deliberately broken copies of the RTL (MUTANTS below): shows they have teeth
  random    stream_byte_fifo_sd's constrained-random test (common/sim/fifo_sd_rand_tb.v, iverilog), 3 seeds x 1M clocks
Run from anywhere; work folders go to build_formal/ in the repository root."""
import os, shutil, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
WORK = os.path.join(ROOT, "build_formal")
SBY = {"frame_rx.sby": ("prove", "cover"), "desc_q.sby": ("prove", "cover"), "byte_fifo3.sby": ("prove", "cover"),
       "byte_fifo_sd.sby": ("bmc", "cover"), "dsd_sink.sby": ("prove", "cover"), "stream_dsd.sby": ("prove", "cover")}

# (sby file, RTL file, text to replace, replacement, what the bug is)
MUTANTS = [
    ("frame_rx.sby", "stream_frame_rx.v", "if (crc_rx != crc) begin", "if (1'b0) begin", "a frame with a bad CRC is accepted"),
    ("frame_rx.sby", "stream_frame_rx.v", "wr_ok <= seq_ok && room_data;", "wr_ok <= seq_ok;", "DATA ignores the FIFO's room"),
    ("frame_rx.sby", "stream_frame_rx.v", "wr_ok <= seq_ok && room_data2;", "wr_ok <= seq_ok && room_data;", "DATA2 checks the wrong FIFO's room"),
    ("frame_rx.sby", "stream_frame_rx.v", "if (cnt + 1'b1 == flen) st <= S_CRC0;", "if (cnt == flen) st <= S_CRC0;", "one payload byte too many"),
    ("frame_rx.sby", "stream_frame_rx.v", "if (len16 > 16'd2048) begin", "if (len16 > 16'd2049) begin", "length limit off by one"),
    ("frame_rx.sby", "stream_frame_rx.v", "((x << 1) ^ 16'h1021)", "((x << 1) ^ 16'h1023)", "wrong CRC polynomial"),
    ("frame_rx.sby", "stream_frame_rx.v", "end else if (!seq_ok) begin", "end else if (1'b0) begin", "no sequence check"),
    ("frame_rx.sby", "stream_frame_rx.v", "else if (idle_cnt != 32'hFFFFFFFF) idle_cnt <= idle_cnt + 1'b1;", "", "the timeout never fires"),
    ("desc_q.sby", "stream_desc_q.v", "assign has_space  = (used != NS);", "assign has_space  = 1'b1;", "the queue claims room when full"),
    ("desc_q.sby", "stream_desc_q.v", "if (wr_start)  woff <= 11'd0;", "", "a descriptor does not start at its slot's first byte"),
    ("desc_q.sby", "stream_desc_q.v", "lens[wslot] <= wr_len;", "lens[rslot] <= wr_len;", "the length goes to the wrong slot"),
    ("desc_q.sby", "stream_desc_q.v", "wcnt <= wcnt + 1'b1;", "wcnt <= wcnt + (wr_len != 0);", "an empty descriptor is not queued"),
    ("desc_q.sby", "stream_desc_q.v", "rd_data <= mem[{rslot, rd_addr}];", "rd_data <= mem[{wslot, rd_addr}];", "reads the slot being written"),
    ("byte_fifo3.sby", "stream_byte_fifo3.v", "if (wr_abort)  swp <= wp;", "", "an aborted frame's bytes are kept"),
    ("byte_fifo3.sby", "stream_byte_fifo3.v", "wire [AW:0] rp_nx = adv_en ? rp + {{(AW-12){1'b0}}, adv_n} : rp;", "wire [AW:0] rp_nx = rp;", "fill ignores an advance"),
    ("byte_fifo3.sby", "stream_byte_fifo3.v", "wire [AW-1:0] raddr = rp[AW-1:0] + {{(AW-12){1'b0}}, rd_off};", "wire [AW-1:0] raddr = rp[AW-1:0] + {{(AW-12){1'b0}}, rd_off} + 1'b1;", "peeks one byte off"),
    # beyond the bounded check's 24 clocks (a 1-byte read at an odd ring address): the random test must catch it
    ("random", "stream_byte_fifo_sd.v", "rbyte <= (rn2 || !rp[0]) ? phys_rd_data[7:0] : phys_rd_data[15:8];", "rbyte <= phys_rd_data[7:0];", "an odd ring address reads the wrong half of the word"),
    ("random", "stream_byte_fifo_sd.v", "wire             can_r = (ring_fill != 0) && (fr_free >= 4);", "wire             can_r = (ring_fill != 0) && (fr_free >= 1);", "the front FIFO can overflow"),
    ("byte_fifo_sd.sby", "stream_byte_fifo_sd.v", "p_mask  <= wn2 ? 2'b00 : (wp[0] ? 2'b01 : 2'b10);", "p_mask  <= wn2 ? 2'b00 : (wp[0] ? 2'b10 : 2'b01);", "a 1-byte write masks the wrong half"),
    # DSD check 4: the native DSD output and the DSD block parser
    ("dsd_sink.sby", "dsd/dsd_sink.v", "wire        take   = (st == S_PLAY) && frame_end && have && !at_end;", "wire        take   = (st == S_PLAY) && frame_end && have;", "plays past the end of the track"),
    ("dsd_sink.sby", "dsd/dsd_sink.v", "if (take) begin sl <= rdata[63:32]; sr <= rdata[31:0];", "if (take) begin sl <= rdata[31:0]; sr <= rdata[63:32];", "left and right swapped"),
    ("dsd_sink.sby", "dsd/dsd_sink.v", "bitn <= bitn - 5'd1; sl <= {sl[30:0], 1'b0}; sr <= {sr[30:0], 1'b0};", "bitn <= bitn - 5'd1; sl <= {sl[30:0], 1'b0}; sr <= {sr[29:0], 2'b0};", "a right-channel bit skipped"),
    ("dsd_sink.sby", "dsd/dsd_sink.v", "if (upd_q) begin frames <= frames + 32'd1; crc <= crc_next; end", "if (upd_q) frames <= frames + 32'd1;", "the CRC misses the frames"),
    ("dsd_sink.sby", "dsd/dsd_sink.v", "if (st == S_PLAY && !at_end && !have) under <= under + 32'd1;", "if (st == S_PLAY && !have) under <= under + 32'd1;", "underruns counted after the end"),
    ("dsd_sink.sby", "dsd/dsd_sink.v", "assign rinc = take || (clrq && have);", "assign rinc = take || clrq;", "reads the empty FIFO during clr"),
    ("dsd_sink.sby", "dsd/dsd_sink.v", "(rdata[65:64] == 2'd3) ? 3'd1 : (rdata[65:64] == 2'd2) ? 3'd3 : 3'd7;", "(rdata[65:64] == 2'd3) ? 3'd1 : (rdata[65:64] == 2'd2) ? 3'd1 : 3'd7;", "DSD128 played at the DSD256 bit rate"),
    ("dsd_sink.sby", "dsd/dsd_sink.v", "snap_frames <= frames; snap_crc <= crc;", "snap_frames <= frames; snap_crc <= crc_next;", "the snapshot's CRC is not the counter's"),
    ("dsd_sink.sby", "dsd/dsd_sink.v", "if (rdiv == 0 && ramp != RAMP_TOP) ramp <= ramp + 17'd1;", "if (rdiv == 0) ramp <= ramp + 17'd1;", "the start ramp overshoots"),
    ("stream_dsd.sby", "dsd/stream_dsd.v", "(h_frames <= 32'd1048576)", "(h_frames <= 32'd2097152)", "a block longer than the decoder takes is accepted"),
    ("stream_dsd.sby", "dsd/stream_dsd.v", "else if (!h_ok) begin bad <= 1'b1; prem <= h_plen;", "else if (!h_ok) begin bad <= 1'b1; prem <= h_plen - 32'd1;", "a bad descriptor's payload skipped one byte short"),
    ("stream_dsd.sby", "dsd/stream_dsd.v", "(skn + {3'd0, pv1} < 4'd7)", "(skn + {3'd0, pv1} < 4'd9)", "the skid buffer overflows"),
    ("stream_dsd.sby", "dsd/stream_dsd.v", "fifo_adv_en <= 1'b1; fifo_adv_n <= {1'b0, ro}; consumed_bytes <= consumed_bytes + {20'd0, ro};\n                    ro <= 12'd0; advg <= 2'd2;", "fifo_adv_en <= 1'b1; fifo_adv_n <= {1'b0, ro}; consumed_bytes <= consumed_bytes + {20'd0, ro} + 32'd1;\n                    ro <= 12'd0; advg <= 2'd2;", "consumed_bytes miscounts an advance"),
    ("stream_dsd.sby", "dsd/stream_dsd.v", "wire        c_keep = (bcnt >= win_s)", "wire        c_keep = (bcnt > win_s)", "the byte window starts one byte late"),
    ("stream_dsd.sby", "dsd/stream_dsd.v", "sil_n <= {h_frames[24:0], 1'b0};", "sil_n <= {1'b0, h_frames[24:0]};", "half the silence"),
    ("stream_dsd.sby", "dsd/stream_dsd.v", "out_data <= (npend == 2'd2) ? nw_l : nw_r;", "out_data <= (npend == 2'd2) ? nw_r : nw_l;", "native words: R before L"),
    ("stream_dsd.sby", "dsd/stream_dsd.v", "if (dlen != 12'd24 && dlen != 12'd32) begin", "if (dlen < 12'd24) begin", "a 25..31-byte descriptor taken for one"),
    ("stream_dsd.sby", "dsd/stream_dsd.v", "wire [31:0] h_index = {hdr[3], hdr[2], hdr[1], hdr[0]};", "wire [31:0] h_index = {hdr[2], hdr[3], hdr[1], hdr[0]};", "the block index byte order"),
    ("stream_dsd.sby", "dsd/stream_dsd.v", "bd_flags <= (c_res == 2'd0) ? 8'h00 : (c_res == 2'd1) ? 8'h01 : 8'h04;", "bd_flags <= (c_res == 2'd0) ? 8'h00 : (c_res == 2'd1) ? 8'h04 : 8'h04;", "a CRC mismatch reported as undecodable"),
    ("stream_dsd.sby", "dsd/stream_dsd.v", "skr <= skr + {3'd0, (c_in_valid && c_in_ready)};", "skr <= skr + {3'd0, c_in_ready};", "the core is handed a byte that is not there"),
]


def sby(path, task, workdir, files=None):
    """run one task of an .sby file in its own copy of the sources; True if PASS"""
    tmp = tempfile.mkdtemp(dir=WORK)
    shutil.copytree(os.path.join(ROOT, "common", "rtl"), os.path.join(tmp, "rtl"))
    shutil.copytree(HERE, os.path.join(tmp, "formal"), ignore=shutil.ignore_patterns("*_prove", "*_cover", "__pycache__"))
    for name, text in (files or {}).items():
        open(os.path.join(tmp, "rtl", name), "w").write(text)
    r = subprocess.run(["sby", "-f", "-d", workdir, path, task], cwd=os.path.join(tmp, "formal"), capture_output=True, text=True)
    out = r.stdout + r.stderr
    ok = "DONE (PASS" in out
    open(os.path.join(WORK, os.path.basename(workdir) + ".log"), "w").write(out)
    shutil.rmtree(tmp, ignore_errors=True)
    return ok, out


def random_ok(files=None, seeds=(1, 2, 3), verbose=False):
    """the constrained-random test of stream_byte_fifo_sd (with replaced RTL files if given): True if every seed passes"""
    tmp = tempfile.mkdtemp(dir=WORK)
    srcs = []
    for p in ("common/sim/fifo_sd_rand_tb.v", "common/rtl/stream_byte_fifo_sd.v", "common/rtl/stream_byte_fifo3.v"):
        name = os.path.basename(p)
        if files and name in files:
            open(os.path.join(tmp, name), "w").write(files[name]); srcs.append(os.path.join(tmp, name))
        else:
            srcs.append(os.path.join(ROOT, p))
    exe = os.path.join(tmp, "t")
    subprocess.run(["iverilog", "-g2012", "-o", exe] + srcs, check=True)
    ok = True
    for seed in seeds:
        out = subprocess.run(["vvp", exe, f"+seed={seed}", "+cycles=1000000"], capture_output=True, text=True).stdout
        line = [l for l in out.splitlines() if l.startswith("fifo_sd_rand")]
        if verbose: print(line[0] if line else out[-500:], flush=True)
        ok = ok and bool(line) and line[0].endswith("PASS")
    shutil.rmtree(tmp, ignore_errors=True)
    return ok


def main():
    what = sys.argv[1] if len(sys.argv) > 1 else "all"
    if not shutil.which("sby"):
        sys.exit("sby not on PATH (OSS CAD Suite: export PATH=/opt/oss26/oss-cad-suite/bin:$PATH)")
    os.makedirs(WORK, exist_ok=True)
    bad = 0
    for kind in ("prove", "cover"):
        if what not in (kind, "all"): continue
        for f, tasks in SBY.items():
            task = tasks[0] if kind == "prove" else tasks[1]
            ok, out = sby(f, task, os.path.join(WORK, f"{f[:-4]}_{task}"))
            print(f"{f} {task}: {'PASS' if ok else 'FAIL'}", flush=True)
            if not ok:
                bad += 1; print(out[-1500:])
    if what in ("mutants", "all"):
        for i, (f, rtl, old, new, why) in enumerate(MUTANTS):
            src = open(os.path.join(ROOT, "common", "rtl", rtl)).read()
            if old not in src:
                print(f"mutant {i} ({why}): text not found in {rtl}"); bad += 1; continue
            if f == "random":
                ok = random_ok({rtl: src.replace(old, new, 1)}, seeds=(1,))
            else:
                ok, out = sby(f, SBY[f][0], os.path.join(WORK, f"mutant{i}"), {rtl: src.replace(old, new, 1)})
            print(f"mutant {i}: {why}: {'caught' if not ok else 'NOT CAUGHT'}", flush=True)
            bad += ok
    if what in ("random", "all"):
        bad += not random_ok(verbose=True)
    print("ALL OK" if not bad else f"{bad} problem(s)")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
