// SPDX-License-Identifier: BSD-3-Clause
`timescale 1ns/1ps
// edge_a7_top_tb.v -- m5_top_tb.v adapted to edge_a7_top.v (Edge Artix-7 board layer; generated from m5_top_tb.v, same checks).
// Differences: 50 MHz oscillator, active-low buttons, 1-bit jack pins, i2s_* pins, 16 LEDs, Xilinx primitive models (sim_prims_a7.v);
// it also prints the measured I2S frame period so the MMCM frequency plan is checked end to end.
// Original header:
// m5_top_tb.v -- pin-level test of the whole M5 top level in PLAY mode.
// Plays a PLAY stream written by wv_stream_gen --play (PREFIX.stream.hex) into ftdi_txd at UART_BAUD (12,000,000 by default) and
// checks, until the virtual consumer reports it is done:
//   * the STATUS playback fields: consumer_frames, consumer_crc (against the CRC computed here from the expected
//     words, left-justified), underruns, ring flags, CONFIG accepted
//   * the I2S pins, decoded by an independent receiver in this testbench (frames and CRC)
//   * BLOCK_DONE records against PREFIX.blk.hex, the decoder's own data_crc, no SAMPLES frames in PLAY mode
// plusargs: +pre=PREFIX +len=N +nout=N +nblk=N +bits=B +wpf=W(1|2) +frames=F [+under_ok=1] [+refuse=1] [+maxclk=N]
// optional: +stall_at=N +stall_us=U (the PC pauses U microseconds after byte N: starves the playback -> underruns, use +under_ok=1)
// parameters (iverilog -P edge_a7_top_tb.FAMILY=192 etc.): FAMILY, MAIN37, RING_AW, START_FILL, UART_BAUD, BAUD_PPM
module edge_a7_top_tb;
    parameter FAMILY = 44;
    parameter I2S_EXACT = 0;
    wire i2s_mclk;                  // MCLK output (frame-length check below)
    parameter MAIN37 = 1;
    parameter RING_AW = 13;
    parameter START_FILL = 4096;
    parameter SD_FIFO = 1;
    parameter NS_LOG2 = 5;
    parameter SD_RING_AW = 8;       // small ring in simulation so it wraps
    parameter UART_BAUD = 12000000; // PC link rate (the DUT is built for the same rate)
    parameter BAUD_PPM = 0;         // the simulated PC's rate error in ppm (both directions), e.g. -20000 / +20000 = +-2 %
    reg clk = 1'b0;
    always #10 clk = ~clk;                // 50 MHz board oscillator
    reg [4:0] btn = 5'b11110;             // active low: btn[0] (reset) held pressed, the rest released
    reg ftdi_txd = 1'b1;
    wire ftdi_rxd; wire gp24, gn24, gp25;
    wire [15:0] led;
    wire jl0, jr0; wire [3:0] jl = {3'b000, jl0}, jr = {3'b000, jr0};
    wire [15:0] sdram_d; wire [12:0] sdram_a; wire [1:0] sdram_dqm, sdram_ba; wire sdram_csn, sdram_wen, sdram_rasn, sdram_casn, sdram_cke, sdram_clk;

    edge_a7_top #(.BTN_LEARN_LOG2(8), .NS_LOG2(NS_LOG2), .FIFO_AW(16), .RX_TIMEOUT(250000), .STATUS_PERIOD(250000), .SF_AW(12), .FAMILY(FAMILY), .I2S_EXACT(I2S_EXACT), .MAIN37(MAIN37), .RING_AW(RING_AW), .START_FILL(START_FILL), .SD_FIFO(SD_FIFO), .SD_RING_AW(SD_RING_AW), .UART_BAUD(UART_BAUD)) dut (
        .clk_50mhz(clk), .btn(btn), .led(led), .uart_rx(ftdi_txd), .uart_tx(ftdi_rxd), .i2s_bck(gp24), .i2s_lrck(gn24), .i2s_din(gp25), .i2s_mclk(i2s_mclk), .audio_l(jl0), .audio_r(jr0),
        .sdram_d(sdram_d), .sdram_a(sdram_a), .sdram_dqm(sdram_dqm), .sdram_ba(sdram_ba), .sdram_csn(sdram_csn), .sdram_wen(sdram_wen),
        .sdram_rasn(sdram_rasn), .sdram_casn(sdram_casn), .sdram_cke(sdram_cke), .sdram_clk(sdram_clk)
    );
    sdram_model #(.MEM_AW(23)) u_sdram_model (.sd_clk(sdram_clk), .sd_cs(sdram_csn), .sd_ras(sdram_rasn), .sd_cas(sdram_casn), .sd_we(sdram_wen),
                               .sd_ba(sdram_ba), .sd_addr(sdram_a), .sd_dqm(sdram_dqm), .sd_data(sdram_d));
`ifdef SD_REF_SIM
    // the microSD card on the card reader's wires (edge_a7_top's SD_REF_SIM build; common/sim/sim_ref_tests.py)
    wire c_sck = dut.sdc_sck_s, c_mosi = dut.sdc_mosi_s, c_cs = dut.sdc_cs_s;
    wire c_miso;
    sd_card_model u_card (.sck(c_sck), .mosi(c_mosi), .cs(c_cs), .miso(c_miso));
    initial force dut.sdc_miso_s = c_miso;
`endif
    integer n_sec = 0, sec_bad = 0, exp_sec = 0;     // SECTOR frames (0x84) received, wrong ones; +exp_sectors=N expected
    integer jl_min = 99, jl_max = -1, jchg = 0; reg [3:0] jl_prev = 0;
    always @(posedge dut.clk_aud) if (dut.rst_aud_n) begin
        if (jl < jl_min) jl_min = jl; if ($signed({28'd0, jl}) > jl_max) jl_max = jl; if (jl !== jl_prev) jchg = jchg + 1; jl_prev <= jl;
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

    localparam real BIT = 1.0e9 / UART_BAUD * (1.0 + BAUD_PPM / 1.0e6);   // ns per bit as the simulated PC sees it
    reg [7:0]  stream [0:1048575];        // testbench limits raised (were 128 KB / 64 K words)
    // the stream the end-of-run checks walk (buffer / FIFO 2 CRCs, descriptor header CRCs, first-chunk copies): the stream itself,
    // or with +norm=FILE +normlen=N (common/sim/sim_ref_tests.py) the same stream with DATA / DATA2 frames where the played one
    // has DATA_REF frames (common/tools/ref_check.c checks the two carry the same bytes)
    reg [7:0]  cstream [0:1048575];
    integer    clen;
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
    reg [31:0] bd_hc [0:4095]; reg [31:0] bd_mp [0:4095]; reg [31:0] bd_fl [0:4095]; reg [31:0] bd_cc [0:4095]; reg [7:0] dbytes [0:1048575];   // BLOCK_DONE diagnostics per block
    reg [31:0] s_dcrc, s_cons, s_ok, s_bad, s_bufcrc, s_cons2, s_d2crc, s_b2crc, bcrc2, n2;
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
            end else if (fb[1] == 8'h84) begin
                // SECTOR: [0:3] sector, [4:515] data, [516] status; the data must be the card's
                n_sec = n_sec + 1;
                if (flen !== 517 || fb[6 + 516] !== 8'd0) begin sec_bad = sec_bad + 1; $display("ERROR: SECTOR frame length %0d status %0d", flen, fb[6 + 516]); end
`ifdef SD_REF_SIM
                else for (k = 0; k < 512; k = k + 1) if (fb[10 + k] !== u_card.disk[g32(6) * 512 + k]) begin
                    if (sec_bad < 3) $display("ERROR: SECTOR %0d byte %0d is %02x, the card has %02x", g32(6), k, fb[10 + k], u_card.disk[g32(6) * 512 + k]);
                    sec_bad = sec_bad + 1; k = 512;
                end
`endif
                $display("  SECTOR frame %0d: sector %0d, status %0d", n_sec, g32(6), fb[6 + 516]);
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
                if (flen !== 32) begin errors = errors + 1; $display("ERROR: BLOCK_DONE length %0d, expected 32", flen); end
                if (g32(10) & 32'd4) $display("  BD %0d MUTED at frame %0d on value %0d, header CRC %08x", n_bd, g32(26), $signed(g32(30)), g32(22));
                if (n_bd < 4096) begin bd_fl[n_bd] = g32(10); bd_hc[n_bd] = g32(22); bd_mp[n_bd] = g32(26); bd_cc[n_bd] = g32(34); end
                n_bd = n_bd + 1;
            end else if (fb[1] == 8'h81) begin
                if (flen !== 96) begin errors = errors + 1; $display("ERROR: STATUS length %0d, expected 96", flen); end
                s_flags = fb[8]; s_cons = g32(9); s_dcrc = g32(22); s_dseq0 = {fb[27], fb[26]}; s_ok = g32(30); s_bad = g32(34); s_dseq = g32(38); s_bufcrc = g32(82); s_cons2 = g32(86); s_d2crc = g32(94); s_b2crc = g32(98);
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

    // ---------- native DSD: receiver on the jack pins ----------
    // Samples both pins in the last clock of every DSD bit (the sink's bit timer says when; the pins lag its shift register by one
    // clock and a bit lasts >= 2 clocks) and assembles 32-bit words; a frame counts only if the sink took it from its FIFO
    // (the frames before and after the data are the 0x69 silence and the soft-start / stop ramps).
    // the soft start / stop ramp lasts 0.37 s on the board (longer than the test clips); 2^16 steps of 4 clocks = 12 ms here
    defparam dut.u_core.u_play.g_nat.u_nsink.RAMP_LOG2 = 2;
    integer    native = 0, nat_good = 0, nat_bad = 0, nat_bits = 0, nat_idx = 0, nat_silent = 0;
    reg [31:0] nat_l = 0, nat_r = 0, nat_crc = 32'hFFFFFFFF;
    reg        nat_taken = 0;
    real       nat_t0 = 0.0, nat_t1 = 0.0, nat_fr = 0.0;
    integer    nat_rate = 0;
    always @(posedge dut.clk_dsd) if (native) begin
        if (dut.u_core.u_play.g_nat.u_nsink.bit_end) begin
            nat_l = {nat_l[30:0], jl0}; nat_r = {nat_r[30:0], jr0}; nat_bits = nat_bits + 1;
            if (dut.u_core.u_play.g_nat.u_nsink.bitn == 5'd0) begin
                if (nat_taken && nat_bits == 32) begin
                    if (nat_idx < frames && nat_l === expout[2*nat_idx] && nat_r === expout[2*nat_idx+1]) begin
                        if (nat_good == 0) nat_t0 = $realtime; nat_t1 = $realtime;
                        nat_good = nat_good + 1; nat_crc = crcf(nat_crc, nat_l, nat_r); nat_idx = nat_idx + 1;
                    end else begin
                        nat_bad = nat_bad + 1;
                        if (nat_bad <= 5) $display("  JACK DSD MISMATCH after %0d good frames: got L=%08x R=%08x expected L=%08x R=%08x", nat_good, nat_l, nat_r, expout[2*nat_idx], expout[2*nat_idx+1]);
                    end
                end else if (dut.u_core.u_play.g_nat.u_nsink.st == 2'd2) nat_silent = nat_silent + 1;
                nat_taken = dut.u_core.u_play.g_nat.u_nsink.take; nat_bits = 0;
            end
        end
    end

    // (SDRAM byte FIFO builds only: these name its internals)
    generate if (SD_FIFO) begin : g_dbg_sd
    // +dbgdec: the byte FIFO's state when the receiver refuses a DATA frame for lack of room
    reg [31:0] dbg_ovf_prev = 0;
    always @(posedge dut.clk) if ($test$plusargs("dbgdec") && dut.u_core.drop_ovf != dbg_ovf_prev) begin
        dbg_ovf_prev <= dut.u_core.drop_ovf;
        $display("  OVF at %0d ns: stage fill %0d free %0d, ring fill %0d, front fill %0d, mover st %0d, decoder st %0d fifo_fill %0d",
                 $time / 1000, dut.u_core.g_sd.u_fifo.st_fill, dut.u_core.g_sd.u_fifo.st_free, dut.u_core.g_sd.u_fifo.ring_fill,
                 dut.u_core.g_sd.u_fifo.fr_fill, dut.u_core.g_sd.u_fifo.st, dut.u_core.u_dec.st, dut.u_core.u_dec.fifo_fill);
    end
    // +dbgfifo: the byte FIFO every millisecond (stage / ring / front fill, ring pointers, mover state, decoder state)
    always #1000000 if ($test$plusargs("dbgfifo") && $time < 64'd60000000000)
        $display("  FIFO t=%0d us: stage %0d ring %0d front %0d wp %0d rp %0d mover %0d dec %0d", $time / 1000000,
                 dut.u_core.g_sd.u_fifo.st_fill, dut.u_core.g_sd.u_fifo.ring_fill, dut.u_core.g_sd.u_fifo.fr_fill,
                 dut.u_core.g_sd.u_fifo.wp, dut.u_core.g_sd.u_fifo.rp, dut.u_core.g_sd.u_fifo.st, dut.u_core.u_dec.st);
    end endgenerate
    // ---------- main ----------
    reg [31:0] ecrc, dcrc, bcrc, hc, pb; integer k2, k3, hn, nd, doff, dok, ncc = 0;
    function [31:0] crc8_32; input [31:0] c; input [7:0] d; reg [31:0] x; integer i;
        begin x = c ^ {24'd0, d}; for (i = 0; i < 8; i = i + 1) x = x[0] ? ((x >> 1) ^ 32'hEDB88320) : (x >> 1); crc8_32 = x; end
    endfunction
    integer clkcount = 0, j, w, pass, replay, jstart;
    reg [31:0] lw, rw;
    always @(posedge dut.clk) clkcount <= clkcount + 1;
    // I2S frame period: time of LRCK falling edges (start of a left slot), first and last while playing
    real lr_t0 = 0.0, lr_t1 = 0.0; integer lr_n = 0; reg lr_prev = 1'b0;
    // frame length in MCLK cycles (I2S_EXACT: must be a constant 256 x N), and BCK / MCLK
    integer mc_n = 0, mc_at = 0, fr_min = 1 << 30, fr_max = 0;
    always @(posedge i2s_mclk) mc_n <= mc_n + 1;
    always @(posedge gp24) begin
        if (lr_prev && !gn24 && dut.play_en) begin
            if (lr_n == 0) lr_t0 = $realtime; lr_t1 = $realtime; lr_n = lr_n + 1;
            if (lr_n > 2) begin if (mc_n - mc_at < fr_min) fr_min = mc_n - mc_at; if (mc_n - mc_at > fr_max) fr_max = mc_n - mc_at; end
            mc_at = mc_n;
        end
        lr_prev <= gn24;
    end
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
        if (!$value$plusargs("native=%d", native)) native = 0;
        if (!$value$plusargs("rate=%d", nat_rate)) nat_rate = 0;    // native: the expected frame rate (DSD rate / 32)     // native DSD: check the jack pins instead of I2S
        silent_mid = 0;       // +skip_at=N (needs +replay=1): RESET while the consumer has played only N frames of the first run
        if (!$value$plusargs("stall_us=%d", stall_us)) stall_us = 0;
        $sformat(fname, "%0s.stream.hex", pre); $readmemh(fname, stream);
        if ($value$plusargs("norm=%s", fname)) begin $readmemh(fname, cstream); if (!$value$plusargs("normlen=%d", clen)) clen = 0; end
        else begin for (clen = 0; clen < len; clen = clen + 1) cstream[clen] = stream[clen]; end
        $sformat(fname, "%0s.out.hex", pre);    $readmemh(fname, expout);
        if (use_pcm) begin $sformat(fname, "%0s.pcm.hex", pre); $readmemh(fname, pcm); end
        $sformat(fname, "%0s.blk.hex", pre);    $readmemh(fname, expblk);
        $sformat(fname, "%0s.uplink5.hex", pre); f_up = $fopen(fname, "w");
        #5000; btn[0] = 1'b1;
        #20000;
        if ($test$plusargs("voltest")) begin
            if (dut.vol !== 5'd5) begin errors = errors + 1; $display("ERROR: default volume %0d", dut.vol); end
            btn[4] = 1'b0; #3000000; btn[4] = 1'b1; #3000000;           // DOWN = quieter: 6
            if (dut.vol !== 5'd6) begin errors = errors + 1; $display("ERROR: after DOWN volume %0d", dut.vol); end
            btn[3] = 1'b0; #3000000; btn[3] = 1'b1; #3000000; btn[3] = 1'b0; #3000000; btn[3] = 1'b1; #3000000;   // UP twice: 4
            if (dut.vol !== 5'd4) begin errors = errors + 1; $display("ERROR: after UP volume %0d", dut.vol); end
            force dut.vol_set_ev = 1'b1; force dut.vol_set_val = 5'd9; #200; release dut.vol_set_ev; release dut.vol_set_val; #1000;
            if (dut.vol !== 5'd9) begin errors = errors + 1; $display("ERROR: after SET_VOLUME volume %0d", dut.vol); end
            btn[1] = 1'b0; #3000000; if (dut.tone_en !== 1'b1) begin errors = errors + 1; $display("ERROR: tone button"); end
            btn[1] = 1'b1; #3000000; if (dut.tone_en !== 1'b0) begin errors = errors + 1; $display("ERROR: tone button release"); end
            $display("voltest done: vol=%0d", dut.vol);
        end
        for (pass = 0; pass <= replay; pass = pass + 1) begin
        jstart = 0;
        if (pass > 0) begin
            $display("--- replay: second run after RESET ---");
            if ($value$plusargs("pre2=%s", pre)) begin      // +pre2=PREFIX: the second run plays another case (e.g. PCM after native DSD)
                if (!$value$plusargs("len2=%d", len)) len = 0;
                if (!$value$plusargs("nout2=%d", nout)) nout = 0;
                if (!$value$plusargs("nblk2=%d", nblk)) nblk = 0;
                if (!$value$plusargs("bits2=%d", bits)) bits = 16;
                if (!$value$plusargs("wpf2=%d", wpf)) wpf = 2;
                if (!$value$plusargs("frames2=%d", frames)) frames = nout / 2;
                if (!$value$plusargs("native2=%d", native)) native = 0;
                if (!$value$plusargs("rate2=%d", nat_rate)) nat_rate = 0;
                $sformat(fname, "%0s.stream.hex", pre); $readmemh(fname, stream);
                $sformat(fname, "%0s.out.hex", pre);    $readmemh(fname, expout);
                $sformat(fname, "%0s.blk.hex", pre);    $readmemh(fname, expblk);
                nat_good = 0; nat_bad = 0; nat_idx = 0; nat_silent = 0; nat_crc = 32'hFFFFFFFF;
                $display("    second case: %0s (len %0d, frames %0d, blocks %0d, native %0d)", pre, len, frames, nblk, native);
            end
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
        if (native) $display("  jack pins (native DSD): good=%0d bad=%0d silence frames=%0d crc=%08x", nat_good, nat_bad, nat_silent, nat_crc);
        if (native && nat_good > 1) $display("  jack pins: mean frame period %.3f ns -> %.2f frames/s (DSD rate %.0f Hz)", (nat_t1 - nat_t0) / (nat_good - 1),
                                             1.0e9 * (nat_good - 1) / (nat_t1 - nat_t0), 32.0e9 * (nat_good - 1) / (nat_t1 - nat_t0));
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
            if (native) begin
                if (nat_good !== frames || nat_bad !== 0) begin errors = errors + 1; $display("ERROR: jack pins: %0d good, %0d bad, expected %0d good", nat_good, nat_bad, frames); end
                if (nat_crc !== ecrc) begin errors = errors + 1; $display("ERROR: jack pin CRC %08x expected %08x", nat_crc, ecrc); end
                if (rx_good !== 0 || rx_bad !== 0) begin errors = errors + 1; $display("ERROR: I2S carried %0d / %0d non-silent frames during native DSD", rx_good, rx_bad); end
                // the pins must run at the DSD rate (clk_dsd = 22.580645 MHz, 64 ppm above nominal): within 0.2 %
                if (nat_good > 1) nat_fr = 1.0e9 * (nat_good - 1) / (nat_t1 - nat_t0);
                if (nat_rate > 0 && (nat_fr < 0.998 * nat_rate || nat_fr > 1.002 * nat_rate)) begin
                    errors = errors + 1; $display("ERROR: jack pins at %.1f frames/s, expected %0d (DSD rate / 32)", nat_fr, nat_rate); end
            end else begin
            if (rx_good !== frames || rx_bad !== 0) begin errors = errors + 1; $display("ERROR: I2S pins: %0d good, %0d bad, expected %0d good", rx_good, rx_bad, frames); end
            if (rx_crc !== ecrc) begin errors = errors + 1; $display("ERROR: I2S pin CRC %08x expected %08x", rx_crc, ecrc); end
            end
            if (n_bd !== nblk) begin errors = errors + 1; $display("ERROR: %0d BLOCK_DONE received, expected %0d", n_bd, nblk); end
            if (n_sm != 0) begin errors = errors + 1; $display("ERROR: %0d SAMPLES frames in PLAY mode", n_sm); end
            if (s_dcrc !== dcrc) begin errors = errors + 1; $display("ERROR: STATUS data_crc %08x expected %08x", s_dcrc, dcrc); end
            // buffer CRC (STATUS [76:79]): CRC-32 of every DATA payload byte, as the decoder side of the buffer saw it
            bcrc = 32'hFFFFFFFF; j = 0;
            while (j + 8 <= clen) begin
                w = {cstream[j + 5], cstream[j + 4]};
                if (cstream[j + 1] == 8'h03) for (k2 = 0; k2 < w; k2 = k2 + 1) bcrc = crc8_32(bcrc, cstream[j + 6 + k2]);
                j = j + 8 + w;
            end
            // FIFO 2 (correction files, STATUS [80:95]): every DATA2 byte must have been taken by the decoder (consumed2, data2_crc)
            // and have left the buffer memory intact (buf2_crc)
            bcrc2 = 32'hFFFFFFFF; n2 = 0; j = 0;
            while (j + 8 <= clen) begin
                w = {cstream[j + 5], cstream[j + 4]};
                if (cstream[j + 1] == 8'h07) for (k2 = 0; k2 < w; k2 = k2 + 1) begin bcrc2 = crc8_32(bcrc2, cstream[j + 6 + k2]); n2 = n2 + 1; end
                j = j + 8 + w;
            end
            if (s_cons2 !== n2 || s_d2crc !== bcrc2 || s_b2crc !== bcrc2) begin
                errors = errors + 1;
                $display("ERROR: FIFO 2: consumed2 %0d data2_crc %08x buf2_crc %08x, expected %0d bytes, CRC %08x", s_cons2, s_d2crc, s_b2crc, n2, bcrc2);
            end else if (n2 != 0) $display("  FIFO 2: %0d correction bytes taken by the decoder, CRCs %08x match", n2, bcrc2);
            // BLOCK_DONE header CRC: CRC-32 of the first 120 + 80 * nterms (+ 32 with the correction extension) bytes of each PCM BLOCK payload (what stream_decoder loads)
            begin
                // the DATA bytes in stream order, for the first-chunk copy CRCs
                j = 0; nd = 0;
                while (j + 8 <= clen) begin
                    w = {cstream[j + 5], cstream[j + 4]};
                    if (cstream[j + 1] == 8'h03) for (k2 = 0; k2 < w; k2 = k2 + 1) begin dbytes[nd] = cstream[j + 6 + k2]; nd = nd + 1; end
                    j = j + 8 + w;
                end
                j = 0; k3 = 0; doff = 0; dok = 1;
                while (j + 8 <= clen && k3 < n_bd && k3 < 4096) begin
                    w = {cstream[j + 5], cstream[j + 4]};
                    if (cstream[j + 1] == 8'h02) begin
                        if (w >= 120) begin
                            hn = 120 + 80 * cstream[j + 6 + 88][4:0];
                            if (cstream[j + 6 + 88][4:0] == 0 || cstream[j + 6 + 88][4:0] > 16 || hn > w) hn = 120;
                            if (cstream[j + 6 + 91][6] && hn + 32 <= w) hn = hn + 32;     // the correction extension
                            hc = 32'hFFFFFFFF; for (k2 = 0; k2 < hn; k2 = k2 + 1) hc = crc8_32(hc, cstream[j + 6 + k2]);
                            if (bd_hc[k3] !== hc) begin errors = errors + 1; $display("ERROR: BD %0d header CRC %08x expected %08x", k3, bd_hc[k3], hc); end
                            pb = {cstream[j + 6 + 15], cstream[j + 6 + 14], cstream[j + 6 + 13], cstream[j + 6 + 12]};
                            if (dok && {cstream[j + 6 + 7], cstream[j + 6 + 6], cstream[j + 6 + 5], cstream[j + 6 + 4]} != 0 && pb != 0) begin
                                hc = 32'hFFFFFFFF; for (k2 = 0; k2 < ((pb > 4096) ? 4096 : pb) && doff + k2 < nd; k2 = k2 + 1) hc = crc8_32(hc, dbytes[doff + k2]);
                                if (bd_cc[k3] !== hc) begin errors = errors + 1; $display("ERROR: BD %0d first-chunk copy CRC %08x expected %08x", k3, bd_cc[k3], hc); end
                                ncc = ncc + 1;
                            end
                            doff = doff + pb;
                        end else if (w != 24) dok = 0;     // a DSD descriptor: its payload is not in PCM terms, stop the copy checks
                        if (bd_fl[k3] == 0 && bd_mp[k3] !== 32'hFFFFFFFF) begin errors = errors + 1; $display("ERROR: BD %0d mute position %08x on a good block", k3, bd_mp[k3]); end
                        k3 = k3 + 1;
                    end
                    j = j + 8 + w;
                end
                $display("  BLOCK_DONE header CRCs checked: %0d blocks, first-chunk copy CRCs: %0d", k3, ncc);
            end
            if (s_bufcrc !== bcrc) begin errors = errors + 1; $display("ERROR: STATUS buffer CRC %08x expected %08x", s_bufcrc, bcrc); end
            else $display("  buffer CRC %08x matches the DATA bytes sent", s_bufcrc);
            if (s_dseq0 !== nblk) begin errors = errors + 1; $display("ERROR: STATUS blocks_done %0d expected %0d", s_dseq0, nblk); end
        end
        end
        end
        if (SD_FIFO) begin
            $display("  SDRAM: %0d writes, %0d reads, model errors %0d; ring wp=%0d rp=%0d", u_sdram_model.n_wr, u_sdram_model.n_rd, u_sdram_model.errs, dut.u_core.g_sd.u_fifo.wp, dut.u_core.g_sd.u_fifo.rp);
            if (u_sdram_model.errs != 0) begin errors = errors + 1; $display("ERROR: SDRAM model errors"); end
`ifdef DDR_SIM
            // sim_edge_tests.py --ddr: the buffers go through ddr_phys_bridge to the DDR model, the SDRAM pins stay idle
            $display("  DDR: %0d burst writes, %0d burst reads, model errors %0d", dut.g_sdram.u_sdram.u_model.n_wr,
                     dut.g_sdram.u_sdram.u_model.n_rd, dut.g_sdram.u_sdram.u_model.errors);
            if (dut.g_sdram.u_sdram.u_model.n_wr == 0) begin errors = errors + 1; $display("ERROR: no DDR traffic"); end
`else
            if (u_sdram_model.n_wr == 0) begin errors = errors + 1; $display("ERROR: no SDRAM traffic"); end
`endif
        end
        $display("  jack(L): min=%0d max=%0d changes=%0d  now=%0d vol=%0d", jl_min, jl_max, jchg, jl, dut.vol);
        if (lr_n > 2) $display("  I2S: %0d frames measured, mean frame period %.4f ns -> Fs %.2f Hz", lr_n, (lr_t1 - lr_t0) / (lr_n - 1), 1.0e9 * (lr_n - 1) / (lr_t1 - lr_t0));
        if (lr_n > 3) $display("  MCLK: %0d .. %0d cycles per frame%s", fr_min, fr_max, (fr_min == fr_max) ? " (constant)" : " (varies)");
        if (I2S_EXACT && lr_n > 3 && fr_min != fr_max) begin errors = errors + 1; $display("ERROR: I2S_EXACT but the frame length varies (%0d .. %0d MCLK cycles)", fr_min, fr_max); end
        if (I2S_EXACT && lr_n > 3 && fr_min != 128 && fr_min != 256 && fr_min != 512 && fr_min != 1024) begin errors = errors + 1; $display("ERROR: MCLK / LRCK %0d is not 256 x N", fr_min); end
        if (s_bad !== exp_bad) begin errors = errors + 1; $display("ERROR: STATUS frames_bad %0d expected %0d", s_bad, exp_bad); end
        if (!$value$plusargs("exp_sectors=%d", exp_sec)) exp_sec = 0;
        if (n_sec !== exp_sec || sec_bad != 0) begin errors = errors + 1; $display("ERROR: %0d SECTOR frames (%0d wrong), expected %0d", n_sec, sec_bad, exp_sec); end
`ifdef SD_REF_SIM
        $display("  card reader: %0d references done, %0d bytes copied, %0d card errors (last %0d), card model: %0d blocks, %0d errors injected, %0d initialisations",
                 dut.u_core.g_ref.u_ref.refs_done, dut.u_core.g_ref.u_ref.ref_bytes, dut.u_core.g_ref.u_ref.card_errors,
                 dut.u_core.g_ref.u_ref.last_error, u_card.blocks, u_card.errors_sent, u_card.inits);
        if (dut.u_core.g_ref.u_ref.card_errors != u_card.errors_sent) begin errors = errors + 1; $display("ERROR: card errors seen %0d, injected %0d", dut.u_core.g_ref.u_ref.card_errors, u_card.errors_sent); end
`endif
        if (s_dseq !== exp_dseq) begin errors = errors + 1; $display("ERROR: STATUS drop_seq %0d expected %0d", s_dseq, exp_dseq); end
        if ($test$plusargs("dbgdec"))      // +dbgdec: the PCM decoder's state at the end (for a stall)
            $display("  DEC: st=%0d frames_done=%0d total=%0d off=%0d pay=%0d fifo_fill=%0d out_space=%0d skip_rem=%0d blk_w=%0d win=%0d..%0d open=%0d run_ok=%0d head_valid=%0d",
                     dut.u_core.u_dec.st, dut.u_core.u_dec.frames_done, dut.u_core.u_dec.d_total_frames, dut.u_core.u_dec.off,
                     dut.u_core.u_dec.d_payload_bytes, dut.u_core.u_dec.fifo_fill, dut.u_core.u_dec.out_space, dut.u_core.u_dec.skip_rem,
                     dut.u_core.u_dec.blk_w, dut.u_core.u_dec.win_s, dut.u_core.u_dec.win_e, dut.u_core.u_dec.win_open,
                     dut.u_core.u_dec.run_ok, dut.u_core.u_dec.head_valid);
        if ($test$plusargs("dbgdec"))
            $display("  RX: frames_ok=%0d frames_bad=%0d drop_seq=%0d drop_ovf=%0d buf_fill=%0d stage_free=%0d",
                     dut.u_core.frames_ok, dut.u_core.frames_bad, dut.u_core.drop_seq, dut.u_core.drop_ovf, dut.u_core.buf_fill, dut.u_core.f_free);
        if (errors == 0) $display("ALL M5 CHECKS PASSED"); else $display("SOME M5 CHECKS FAILED (%0d errors)", errors);
        $finish;
    end
endmodule
