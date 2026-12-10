// SPDX-License-Identifier: BSD-3-Clause
`timescale 1ns/1ps
// m5_top_tb.v -- pin-level test of the whole M5 top level in PLAY mode.
// Plays a PLAY stream written by wv_stream_gen --play (PREFIX.stream.hex) into ftdi_txd at 3,000,000 baud and
// checks, until the virtual consumer reports it is done:
//   * the STATUS playback fields: consumer_frames, consumer_crc (against the CRC computed here from the expected
//     words, left-justified), underruns, ring flags, CONFIG accepted
//   * the I2S pins, decoded by an independent receiver in this testbench (frames and CRC)
//   * BLOCK_DONE records against PREFIX.blk.hex, the decoder's own data_crc, no SAMPLES frames in PLAY mode
// plusargs: +pre=PREFIX +len=N +nout=N +nblk=N +bits=B +wpf=W(1|2) +frames=F [+under_ok=1] [+refuse=1] [+maxclk=N]
// optional: +stall_at=N +stall_us=U (the PC pauses U microseconds after byte N: starves the playback -> underruns, use +under_ok=1)
// parameters (iverilog -P m5_top_tb.FAMILY=48 etc.): FAMILY, MAIN37, RING_AW, START_FILL
module m5_top_tb;
    parameter FAMILY = 44;
    parameter MAIN37 = 1;
    parameter RING_AW = 13;
    parameter START_FILL = 4096;
    parameter SD_FIFO = 1;
    parameter NS_LOG2 = 5;
    parameter SD_RING_AW = 8;       // small ring in simulation so it wraps
    reg clk = 1'b0;
    always #20 clk = ~clk;                // 25 MHz board oscillator
    reg [6:0] btn = 7'b0000000;
    reg ftdi_txd = 1'b1;
    wire ftdi_rxd; wire [25:24] gp; wire [24:24] gn; wire gp24 = gp[24], gn24 = gn[24], gp25 = gp[25];
    wire [7:0] led;
    wire [3:0] jl, jr;
    wire [15:0] sdram_d; wire [12:0] sdram_a; wire [1:0] sdram_dqm, sdram_ba; wire sdram_csn, sdram_wen, sdram_rasn, sdram_casn, sdram_cke, sdram_clk;

    m5_top #(.NS_LOG2(NS_LOG2), .FIFO_AW(16), .RX_TIMEOUT(250000), .STATUS_PERIOD(250000), .SF_AW(12), .FAMILY(FAMILY), .MAIN37(MAIN37), .RING_AW(RING_AW), .START_FILL(START_FILL), .SD_FIFO(SD_FIFO), .SD_RING_AW(SD_RING_AW)) dut (
        .clk_25mhz(clk), .btn(btn), .led(led), .ftdi_txd(ftdi_txd), .ftdi_rxd(ftdi_rxd), .gp(gp), .gn(gn), .audio_l(jl), .audio_r(jr),
        .sdram_d(sdram_d), .sdram_a(sdram_a), .sdram_dqm(sdram_dqm), .sdram_ba(sdram_ba), .sdram_csn(sdram_csn), .sdram_wen(sdram_wen),
        .sdram_rasn(sdram_rasn), .sdram_casn(sdram_casn), .sdram_cke(sdram_cke), .sdram_clk(sdram_clk)
    );
    sdram_model #(.MEM_AW(23)) u_sdram_model (.sd_clk(sdram_clk), .sd_cs(sdram_csn), .sd_ras(sdram_rasn), .sd_cas(sdram_casn), .sd_we(sdram_wen),
                               .sd_ba(sdram_ba), .sd_addr(sdram_a), .sd_dqm(sdram_dqm), .sd_data(sdram_d));
    integer jl_min = 99, jl_max = -1, jchg = 0; reg [3:0] jl_prev = 0;
    always @(posedge dut.clk_aud) if (dut.rst_aud_n) begin
        if (jl < jl_min) jl_min = jl; if (jl > jl_max) jl_max = jl; if (jl !== jl_prev) jchg = jchg + 1; jl_prev <= jl;
    end

    function [15:0] crc16_byte; input [15:0] c; input [7:0] d; reg [15:0] x; integer i;
        begin x = c ^ {d, 8'h00}; for (i = 0; i < 8; i = i + 1) x = x[15] ? ((x << 1) ^ 16'h1021) : (x << 1); crc16_byte = x; end
    endfunction
    function [31:0] crc32_word; input [31:0] c; input [31:0] d; reg [31:0] x; integer i;
        begin x = c ^ d; for (i = 0; i < 32; i = i + 1) x = x[0] ? ((x >> 1) ^ 32'hEDB88320) : (x >> 1); crc32_word = x; end
    endfunction
    // consumer CRC: raw CRC-32 over the 8 bytes (left word LE, right word LE), written byte-wise
    function [31:0] crcf; input [31:0] c0; input [31:0] l; input [31:0] r;
        reg [31:0] c; reg [63:0] d; integer by, bt;
        begin
            c = c0; d = {r, l};
            for (by = 0; by < 8; by = by + 1) begin
                c = c ^ d[8*by +: 8];
                for (bt = 0; bt < 8; bt = bt + 1) c = c[0] ? ((c >> 1) ^ 32'hEDB88320) : (c >> 1);
            end
            crcf = c;
        end
    endfunction

    localparam real BIT = 333.3333;
    reg [7:0]  stream [0:1048575];        // testbench limits raised (were 128 KB / 64 K words)
    reg [31:0] expout [0:262143];
    reg [31:0] pcm [0:524287];            // gapless: expected left-justified L/R words of all tracks (+pcm=1)
    integer use_pcm, silent_mid, seen_nz = 0;
    time last_t = 0;
    reg [31:0] expblk [0:4095];
    reg [8*256-1:0] pre, fname;
    integer skip_at, ns0, ns1, skipping, len, nout, nblk, maxclk, errors = 0, bits, wpf, frames, under_ok, refuse, stall_at, stall_us;
    integer exp_bad, exp_dseq;    // fault cases (common/tools/mk_faults.py): link frames the FPGA must reject (STATUS frames_bad / drop_seq)
    reg [31:0] s_dseq;
    integer f_up;

    task uart_byte; input [7:0] b; integer i;
        begin
            ftdi_txd = 1'b0; #(BIT);
            for (i = 0; i < 8; i = i + 1) begin ftdi_txd = b[i]; #(BIT); end
            ftdi_txd = 1'b1; #(BIT);
        end
    endtask

    // ---------- uplink parser ----------
    reg [7:0] rcur;
    integer ri;
    integer fst = 0, fn = 0, flen = 0;
    reg [7:0] fb [0:700];
    reg [15:0] frc;
    reg bd_dmg;
    integer n_bd = 0, n_st = 0, n_sm = 0, bad_frames = 0, exp_bd_seq = 0;
    reg [31:0] s_dcrc, s_cons, s_ok, s_bad;
    reg [15:0] s_dseq0;
    reg [7:0]  s_flags;
    reg [31:0] p_frames, p_crc, p_under, p_pushed, p_work, p_maxc;
    reg [15:0] p_level, p_min;
    reg [7:0]  p_flags, p_div, p_bits, p_ch;
    integer k;

    function [31:0] g32; input integer o; g32 = {fb[o+3], fb[o+2], fb[o+1], fb[o]}; endfunction

    task on_frame;
        begin
            frc = 16'hFFFF;
            for (k = 1; k < 6 + flen; k = k + 1) frc = crc16_byte(frc, fb[k]);
            if (frc !== {fb[7 + flen], fb[6 + flen]}) begin
                bad_frames = bad_frames + 1; errors = errors + 1; $display("ERROR: uplink frame CRC (type %02x)", fb[1]);
            end else if (fb[1] == 8'h83) begin
                n_sm = n_sm + 1;
            end else if (fb[1] == 8'h82) begin
                if ({fb[3], fb[2]} !== exp_bd_seq[15:0]) begin errors = errors + 1; $display("ERROR: BD seq mismatch"); end
                exp_bd_seq = exp_bd_seq + 1;
                if (n_bd < nblk) begin
                    // a damaged block may be reported as 0x02 (error) or 0x04 (mute): both mean it was silenced, and its decoder
                    // checksum then covers only part of the block, so only the label and the checksum may differ
                    bd_dmg = ((g32(10) & 32'h6) != 0) && ((expblk[4*n_bd+1] & 32'h6) != 0) && ((g32(10) & ~32'h6) === (expblk[4*n_bd+1] & ~32'h6));
                    if ((g32(6) !== expblk[4*n_bd] && expblk[4*n_bd] !== 32'hFFFFFFFF) ||   // index FFFFFFFF: any (a descriptor too short to carry one)
                         (!bd_dmg && (g32(10) !== expblk[4*n_bd+1] || g32(14) !== expblk[4*n_bd+2])) || g32(18) !== expblk[4*n_bd+3]) begin
                        errors = errors + 1;
                        $display("ERROR: BD %0d got idx %0d flags %08x crc %08x frames %0d; expected idx %0d flags %08x crc %08x frames %0d", n_bd,
                            g32(6), g32(10), g32(14), g32(18), expblk[4*n_bd], expblk[4*n_bd+1], expblk[4*n_bd+2], expblk[4*n_bd+3]);
                    end
                end else begin errors = errors + 1; $display("ERROR: extra BLOCK_DONE"); end
                n_bd = n_bd + 1;
            end else if (fb[1] == 8'h81) begin
                if (flen !== 96) begin errors = errors + 1; $display("ERROR: STATUS length %0d, expected 96", flen); end
                s_flags = fb[8]; s_cons = g32(9); s_dcrc = g32(22); s_dseq0 = {fb[27], fb[26]}; s_ok = g32(30); s_bad = g32(34); s_dseq = g32(38);
                p_frames = g32(46); p_crc = g32(50); p_under = g32(54); p_level = {fb[59], fb[58]}; p_min = {fb[61], fb[60]};
                p_flags = fb[62]; p_div = fb[63]; p_bits = fb[64]; p_ch = fb[65]; p_pushed = g32(66); p_work = g32(70); p_maxc = g32(74);
                n_st = n_st + 1;
            end
        end
    endtask

    task rx_byte; input [7:0] b;
        begin
            if (f_up != 0) $fwrite(f_up, "%02x\n", b);
            case (fst)
                0: if (b == 8'hA5) begin fb[0] = b; fn = 1; fst = 1; end
                1: begin fb[fn] = b; fn = fn + 1; if (fn == 6) begin flen = {fb[5], fb[4]}; fst = 2; end end
                default: begin
                    fb[fn] = b; fn = fn + 1;
                    if (fn == 6 + flen + 2) begin on_frame; fst = 0; end
                end
            endcase
        end
    endtask

    always @(negedge ftdi_rxd) begin : rxproc
        #(BIT * 1.5);
        for (ri = 0; ri < 8; ri = ri + 1) begin rcur[ri] = ftdi_rxd; #(BIT); end
        rx_byte(rcur);
    end

    // ---------- independent I2S receiver (pins) ----------
    reg        prev_l = 0;
    reg [31:0] sh = 0, cap_l = 0;
    integer    nb = 0;
    reg [31:0] rx_crc = 32'hFFFFFFFF;
    integer    rx_good = 0, rx_bad = 0, rx_silent = 0, ridx = 0;
    reg [31:0] el, er;
    task handle_frame; input [31:0] l; input [31:0] r;
        begin
            if (last_t != 0 && ridx >= 1 && (ridx % 64) == 32) $display("  RATE ridx=%0d period_ns=%0d", ridx, ($time - last_t));
            last_t = $time;
            if (use_pcm) begin el = pcm[2*ridx]; er = pcm[2*ridx+1]; end
            else if (wpf == 2) begin el = expout[2*ridx] << (32 - bits); er = expout[2*ridx+1] << (32 - bits); end
            else begin el = expout[ridx] << (32 - bits); er = el; end
            if (ridx < frames && l === el && r === er) begin
                if (l != 32'd0 || r != 32'd0) seen_nz = 1;       // the audio proper has started (its first samples may be digital silence)
                rx_good = rx_good + 1; ridx = ridx + 1; rx_crc = crcf(rx_crc, l, r);
            end else if (l == 32'd0 && r == 32'd0) begin
                rx_silent = rx_silent + 1;
                if (seen_nz && ridx < frames) begin silent_mid = silent_mid + 1; if (silent_mid == 1 || (silent_mid % 50) == 0) $display("  silent frame #%0d at ridx %0d, t=%0t, LR=%08x %08x", silent_mid, ridx, $time, l, r); end      // silence in the middle of the audio = a gap
            end else begin
                rx_bad = rx_bad + 1;
                if (rx_bad <= 5) $display("  I2S RX MISMATCH after %0d good frames: got L=%08x R=%08x expected L=%08x R=%08x", rx_good, l, r, el, er);
            end
        end
    endtask
    always @(posedge gp24) begin
        if (gn24 !== prev_l) begin
            sh = {sh[30:0], gp25}; nb = nb + 1;
            if (nb == 32) begin
                if (prev_l == 1'b0) cap_l = sh; else handle_frame(cap_l, sh);
            end
            nb = 0; prev_l = gn24;
        end else begin
            sh = {sh[30:0], gp25}; nb = nb + 1;
        end
    end

    // ---------- main ----------
    reg [31:0] ecrc, dcrc;
    integer clkcount = 0, j, w, pass, replay, jstart;
    reg [31:0] lw, rw;
    always @(posedge dut.clk) clkcount <= clkcount + 1;
    initial begin
        if (!$value$plusargs("pre=%s", pre)) begin $display("need +pre="); $finish; end
        if (!$value$plusargs("len=%d", len)) len = 0;
        if (!$value$plusargs("nout=%d", nout)) nout = 0;
        if (!$value$plusargs("nblk=%d", nblk)) nblk = 0;
        if (!$value$plusargs("bits=%d", bits)) bits = 16;
        if (!$value$plusargs("wpf=%d", wpf)) wpf = 2;
        if (!$value$plusargs("frames=%d", frames)) frames = nout / 2;
        if (!$value$plusargs("under_ok=%d", under_ok)) under_ok = 0;
        if (!$value$plusargs("exp_bad=%d", exp_bad)) exp_bad = 0;
        if (!$value$plusargs("exp_dseq=%d", exp_dseq)) exp_dseq = 0;
        if (!$value$plusargs("refuse=%d", refuse)) refuse = 0;
        if (!$value$plusargs("maxclk=%d", maxclk)) maxclk = 60000000;
        if (!$value$plusargs("replay=%d", replay)) replay = 0;     // play the whole stream again after the first run (RESET -> clear/drain check)
        if (!$value$plusargs("stall_at=%d", stall_at)) stall_at = -1;
        if (!$value$plusargs("skip_at=%d", skip_at)) skip_at = 0;
        if (!$value$plusargs("pcm=%d", use_pcm)) use_pcm = 0;
        silent_mid = 0;       // +skip_at=N (needs +replay=1): RESET while the consumer has played only N frames of the first run
        if (!$value$plusargs("stall_us=%d", stall_us)) stall_us = 0;
        $sformat(fname, "%0s.stream.hex", pre); $readmemh(fname, stream);
        $sformat(fname, "%0s.out.hex", pre);    $readmemh(fname, expout);
        if (use_pcm) begin $sformat(fname, "%0s.pcm.hex", pre); $readmemh(fname, pcm); end
        $sformat(fname, "%0s.blk.hex", pre);    $readmemh(fname, expblk);
        $sformat(fname, "%0s.uplink5.hex", pre); f_up = $fopen(fname, "w");
        #5000; btn[0] = 1'b1;
        #20000;
        if ($test$plusargs("voltest")) begin
            if (dut.vol !== 5'd5) begin errors = errors + 1; $display("ERROR: default volume %0d", dut.vol); end
            btn[4] = 1'b1; #3000000; btn[4] = 1'b0; #3000000;           // DOWN = quieter: 6
            if (dut.vol !== 5'd6) begin errors = errors + 1; $display("ERROR: after DOWN volume %0d", dut.vol); end
            btn[3] = 1'b1; #3000000; btn[3] = 1'b0; #3000000; btn[3] = 1'b1; #3000000; btn[3] = 1'b0; #3000000;   // UP twice: 4
            if (dut.vol !== 5'd4) begin errors = errors + 1; $display("ERROR: after UP volume %0d", dut.vol); end
            force dut.vol_set_ev = 1'b1; force dut.vol_set_val = 5'd9; #200; release dut.vol_set_ev; release dut.vol_set_val; #1000;
            if (dut.vol !== 5'd9) begin errors = errors + 1; $display("ERROR: after SET_VOLUME volume %0d", dut.vol); end
            btn[1] = 1'b1; #3000000; if (dut.tone_en !== 1'b1) begin errors = errors + 1; $display("ERROR: tone button"); end
            btn[1] = 1'b0; #3000000; if (dut.tone_en !== 1'b0) begin errors = errors + 1; $display("ERROR: tone button release"); end
            $display("voltest done: vol=%0d", dut.vol);
        end
        for (pass = 0; pass <= replay; pass = pass + 1) begin
        jstart = 0;
        if (pass > 0) begin
            $display("--- replay: second run after RESET ---");
            if (skip_at > 0) begin
                $display("  RESET mid-playback: buffered compressed data before=%0d bytes, consumer frames=%0d", dut.u_core.buf_fill, p_frames);
            end
            for (j = 0; j < 8; j = j + 1) uart_byte(stream[j]);      // the RESET frame
            if (skip_at > 0) begin
                #300000; ns0 = rx_good + rx_bad;                      // 0.3 ms after the RESET: the old audio must be gone
                #14700000; ns1 = rx_good + rx_bad;
                $display("  after RESET: non-silent I2S frames after 0.3 ms: %0d (must be 0); buffered now=%0d", ns1 - ns0, dut.u_core.buf_fill);
                if (ns1 != ns0) begin errors = errors + 1; $display("ERROR: stale audio leaked after RESET"); end
                if (dut.u_core.buf_fill != 0) begin errors = errors + 1; $display("ERROR: compressed data left buffered after RESET"); end
            end else
            #15000000;                                               // > one STATUS period: old numbers are gone
            n_bd = 0; exp_bd_seq = 0; n_st = 0; n_sm = 0; p_flags = 8'd0; rx_good = 0; rx_bad = 0; rx_silent = 0; ridx = 0; rx_crc = 32'hFFFFFFFF;
            jstart = 8;
        end
        for (j = jstart; j < len; j = j + 1) begin
            if (j == stall_at) #(stall_us * 1000.0);
            uart_byte(stream[j]);
        end
        skipping = (skip_at > 0 && pass == 0);
        if (skipping) begin
            while (p_frames < skip_at && clkcount < maxclk) #1000;      // the whole stream is in; interrupt part-way through the audio
            #50000;
            $display("--- first run interrupted at consumer frame %0d of %0d (jack/ring still busy) ---", p_frames, frames);
        end else begin
        if (refuse) begin
            repeat (60) #100000;                         // 6 ms: let the refusal show in a few STATUS frames
        end else begin
            while (!(n_st > 0 && p_flags[4] && p_flags[7]) && clkcount < maxclk) #1000;   // consumer done and total known
            // let the last frames leave the I2S pins and one more STATUS arrive
            w = n_st;
            while (n_st < w + 2 && clkcount < maxclk + 1000000) #1000;
            #200000;
        end
        $display("M5 TOP: %0d STATUS, %0d BLOCK_DONE, %0d SAMPLES, %0d bad frames, %0d main clocks; led=%b", n_st, n_bd, n_sm, bad_frames, clkcount, led);
        $display("  consumer: frames=%0d crc=%08x underruns=%0d  ring level=%0d min=%0d  flags=%02x step_hi=%0d bits=%0d ch=%0d pushed=%0d",
                 p_frames, p_crc, p_under, p_level, p_min, p_flags, p_div, p_bits, p_ch, p_pushed);
        $display("  decoder: work_clks=%0d max_chunk_clks=%0d (%0d clocks/frame)", p_work, p_maxc, (p_pushed != 0) ? p_work / p_pushed : 0);
        $display("  I2S pins: good=%0d bad=%0d silent=%0d crc=%08x", rx_good, rx_bad, rx_silent, rx_crc);
        if (refuse) begin
            if (!p_flags[2]) begin errors = errors + 1; $display("ERROR: CONFIG was not refused"); end
            if (p_flags[1]) begin errors = errors + 1; $display("ERROR: CONFIG accepted"); end
            if (n_bd != 0) begin errors = errors + 1; $display("ERROR: decoder ran although PLAY was refused"); end
        end else begin
            ecrc = 32'hFFFFFFFF;
            for (j = 0; j < frames; j = j + 1) begin
                if (use_pcm) begin lw = pcm[2*j]; rw = pcm[2*j+1]; end
                else if (wpf == 2) begin lw = expout[2*j] << (32 - bits); rw = expout[2*j+1] << (32 - bits); end
                else begin lw = expout[j] << (32 - bits); rw = lw; end
                ecrc = crcf(ecrc, lw, rw);
            end
            dcrc = 32'hFFFFFFFF; for (j = 0; j < nout; j = j + 1) dcrc = crc32_word(dcrc, expout[j]);
            if (!p_flags[0] || !p_flags[1] || p_flags[2]) begin errors = errors + 1; $display("ERROR: play flags %02x (play_mode/cfg_ok/refused)", p_flags); end
            if (p_frames !== frames) begin errors = errors + 1; $display("ERROR: consumer_frames %0d expected %0d", p_frames, frames); end
            if (p_pushed !== frames) begin errors = errors + 1; $display("ERROR: frames pushed %0d expected %0d", p_pushed, frames); end
            if (p_crc !== ecrc) begin errors = errors + 1; $display("ERROR: consumer_crc %08x expected %08x", p_crc, ecrc); end
            if (use_pcm) begin $display("  gapless: silent frames in the middle of the audio: %0d (must be 0)", silent_mid); if (silent_mid != 0) begin errors = errors + 1; $display("ERROR: gap in the audio"); end end
            if (p_under !== 0 && !under_ok) begin errors = errors + 1; $display("ERROR: %0d underruns", p_under); end
            if (p_flags[6]) begin errors = errors + 1; $display("ERROR: ring overflow flag"); end
            if (rx_good !== frames || rx_bad !== 0) begin errors = errors + 1; $display("ERROR: I2S pins: %0d good, %0d bad, expected %0d good", rx_good, rx_bad, frames); end
            if (rx_crc !== ecrc) begin errors = errors + 1; $display("ERROR: I2S pin CRC %08x expected %08x", rx_crc, ecrc); end
            if (n_bd !== nblk) begin errors = errors + 1; $display("ERROR: %0d BLOCK_DONE received, expected %0d", n_bd, nblk); end
            if (n_sm != 0) begin errors = errors + 1; $display("ERROR: %0d SAMPLES frames in PLAY mode", n_sm); end
            if (s_dcrc !== dcrc) begin errors = errors + 1; $display("ERROR: STATUS data_crc %08x expected %08x", s_dcrc, dcrc); end
            if (s_dseq0 !== nblk) begin errors = errors + 1; $display("ERROR: STATUS blocks_done %0d expected %0d", s_dseq0, nblk); end
        end
        end
        end
        if (SD_FIFO) begin
            $display("  SDRAM: %0d writes, %0d reads, model errors %0d; ring wp=%0d rp=%0d", u_sdram_model.n_wr, u_sdram_model.n_rd, u_sdram_model.errs, dut.u_core.g_sd.u_fifo.wp, dut.u_core.g_sd.u_fifo.rp);
            if (u_sdram_model.errs != 0) begin errors = errors + 1; $display("ERROR: SDRAM model errors"); end
            if (u_sdram_model.n_wr == 0) begin errors = errors + 1; $display("ERROR: no SDRAM traffic"); end
        end
        $display("  jack(L): min=%0d max=%0d changes=%0d  now=%0d vol=%0d", jl_min, jl_max, jchg, jl, dut.vol);
        if (s_bad !== exp_bad) begin errors = errors + 1; $display("ERROR: STATUS frames_bad %0d expected %0d", s_bad, exp_bad); end
        if (s_dseq !== exp_dseq) begin errors = errors + 1; $display("ERROR: STATUS drop_seq %0d expected %0d", s_dseq, exp_dseq); end
        if (errors == 0) $display("ALL M5 CHECKS PASSED"); else $display("SOME M5 CHECKS FAILED (%0d errors)", errors);
        $finish;
    end
endmodule
