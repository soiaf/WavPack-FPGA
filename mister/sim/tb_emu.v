// SPDX-License-Identifier: BSD-3-Clause
`timescale 1ns/1ps
// tb_emu.v -- the MiSTer core (emu, mister/WavPack.sv) end to end. Based on ulx3s/m5_top_tb.v.
// The Linux program is modelled here: it writes a PLAY stream made by wv_stream_gen --play (PREFIX.stream.hex, as for the ULX3S
// tests) into the DDR3 down ring at about the ULX3S link's pace (3 Mbaud, which the 64 KB block-RAM buffer is sized for) and
// reads the up ring; a DDR3 model with random wait states and read latency stands in for MiSTer's DDRAM port.
// Checks, until the consumer reports it is done:
//   * the STATUS playback fields: consumer_frames, consumer_crc, underruns, CONFIG accepted; STATUS is 100 bytes (gamepad word)
//   * the I2S inside the core, decoded here (frames and CRC), and AUDIO_L / AUDIO_R = its top 16 bits
//   * BLOCK_DONE records against PREFIX.blk.hex, the decoder's data_crc
//   * the gamepad: a joystick change shows in STATUS [96:99] in the firmware's bit order
//   * the picture: 640 x 480 with 800 x 525 per frame (VGA_DE, VGA_HS, VGA_VS)
// plusargs: +pre=PREFIX +len=N +nout=N +nblk=N +bits=B +wpf=W +frames=F [+maxclk=N] [+fast=1: no pacing]
module tb;
    reg clk50 = 1'b0;
    always #10 clk50 = ~clk50;

    // ---------------- the core ----------------
    wire        DDRAM_CLK, DDRAM_RD, DDRAM_WE;
    wire [7:0]  DDRAM_BURSTCNT, DDRAM_BE;
    wire [28:0] DDRAM_ADDR;
    wire [63:0] DDRAM_DIN;
    reg         DDRAM_BUSY = 1'b0, DDRAM_DOUT_READY = 1'b0;
    reg  [63:0] DDRAM_DOUT = 64'd0;
    wire [15:0] AUDIO_L, AUDIO_R;
    wire        VGA_HS, VGA_VS, VGA_DE, CLK_VIDEO, LED_USER;
    wire [7:0]  VGA_R, VGA_G, VGA_B;
    wire [45:0] HPS_BUS;
    emu dut (
        .CLK_50M(clk50), .RESET(1'b0), .HPS_BUS(HPS_BUS), .CLK_VIDEO(CLK_VIDEO), .CE_PIXEL(), .VIDEO_ARX(), .VIDEO_ARY(),
        .VGA_R(VGA_R), .VGA_G(VGA_G), .VGA_B(VGA_B), .VGA_HS(VGA_HS), .VGA_VS(VGA_VS), .VGA_DE(VGA_DE), .VGA_F1(), .VGA_SL(),
        .VGA_SCALER(), .VGA_DISABLE(), .HDMI_WIDTH(12'd1920), .HDMI_HEIGHT(12'd1080), .HDMI_FREEZE(), .HDMI_BLACKOUT(), .HDMI_BOB_DEINT(),
        .LFB_FMT(6'd0), .LFB_BASE(32'd0), .LFB_WIDTH(12'd0), .LFB_HEIGHT(12'd0), .LFB_STRIDE(14'd0),
        .LED_USER(LED_USER), .LED_POWER(), .LED_DISK(), .BUTTONS(), .CLK_AUDIO(1'b0), .AUDIO_L(AUDIO_L), .AUDIO_R(AUDIO_R),
        .AUDIO_S(), .AUDIO_MIX(), .ADC_BUS(), .SD_SCK(), .SD_MOSI(), .SD_MISO(1'b1), .SD_CS(), .SD_CD(1'b1),
        .DDRAM_CLK(DDRAM_CLK), .DDRAM_BUSY(DDRAM_BUSY), .DDRAM_BURSTCNT(DDRAM_BURSTCNT), .DDRAM_ADDR(DDRAM_ADDR),
        .DDRAM_DOUT(DDRAM_DOUT), .DDRAM_DOUT_READY(DDRAM_DOUT_READY), .DDRAM_RD(DDRAM_RD), .DDRAM_DIN(DDRAM_DIN),
        .DDRAM_BE(DDRAM_BE), .DDRAM_WE(DDRAM_WE),
        .SDRAM_CLK(), .SDRAM_CKE(), .SDRAM_A(), .SDRAM_BA(), .SDRAM_DQ(), .SDRAM_DQML(), .SDRAM_DQMH(), .SDRAM_nCS(), .SDRAM_nCAS(),
        .SDRAM_nRAS(), .SDRAM_nWE(), .UART_CTS(1'b0), .UART_RTS(), .UART_RXD(1'b1), .UART_TXD(), .UART_DTR(), .UART_DSR(1'b0),
        .USER_IN(7'h7F), .USER_OUT(), .OSD_STATUS(1'b0)
    );

    // ---------------- DDR3 model (the core's DDRAM port; 2.2 MB from the link's base: the rings and the cover) ----------------
    localparam [31:0] BASE = 32'h3800_0000, DOFF = 32'h0001_0000, UOFF = 32'h0011_0000, COFF = 32'h0020_0000;
    localparam integer DL = 20, UL = 18, MW = 278528;
    reg [63:0] mem [0:MW-1];
    integer i;
    initial for (i = 0; i < MW; i = i + 1) mem[i] = 64'd0;
    reg [28:0] rq_a = 0; integer rq_left = 0, rq_wait = 0, n_ddr_rd = 0, n_ddr_wr = 0;
    function integer idx(input [28:0] a); idx = a - BASE[31:3]; endfunction
    always @(posedge DDRAM_CLK) begin
        DDRAM_BUSY <= ($random & 3) == 0;
        DDRAM_DOUT_READY <= 1'b0;
        if (DDRAM_WE && !DDRAM_BUSY) begin
            n_ddr_wr = n_ddr_wr + 1;
            for (i = 0; i < 8; i = i + 1) if (DDRAM_BE[i]) mem[idx(DDRAM_ADDR)][8*i +: 8] = DDRAM_DIN[8*i +: 8];
        end
        if (DDRAM_RD && !DDRAM_BUSY && rq_left == 0) begin rq_a <= DDRAM_ADDR; rq_left = DDRAM_BURSTCNT; rq_wait = 4 + ($random & 15); n_ddr_rd = n_ddr_rd + 1; end
        else if (rq_left > 0) begin
            if (rq_wait > 0) rq_wait = rq_wait - 1;
            else if (($random & 7) != 0) begin DDRAM_DOUT <= mem[idx(rq_a)]; DDRAM_DOUT_READY <= 1'b1; rq_a <= rq_a + 1; rq_left = rq_left - 1; end
        end
    end
    function [63:0] w(input [31:0] off); w = mem[off >> 3]; endfunction

    // ---------------- helpers (from m5_top_tb) ----------------
    function [15:0] crc16_byte; input [15:0] c; input [7:0] d; reg [15:0] x; integer i;
        begin x = c ^ {d, 8'h00}; for (i = 0; i < 8; i = i + 1) x = x[15] ? ((x << 1) ^ 16'h1021) : (x << 1); crc16_byte = x; end
    endfunction
    function [31:0] crc32_word; input [31:0] c; input [31:0] d; reg [31:0] x; integer i;
        begin x = c ^ d; for (i = 0; i < 32; i = i + 1) x = x[0] ? ((x >> 1) ^ 32'hEDB88320) : (x >> 1); crc32_word = x; end
    endfunction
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

    reg [7:0]  stream [0:1048575];
    reg [31:0] expout [0:262143];
    reg [31:0] expblk [0:4095];
    reg [8*256-1:0] pre, fname;
    integer len, nout, nblk, maxclk, errors = 0, bits, wpf, frames, fast;

    // ---------------- uplink parser (from m5_top_tb) ----------------
    integer fst = 0, fn = 0, flen = 0;
    reg [7:0] fb [0:700];
    reg [15:0] frc;
    reg bd_dmg;
    integer n_bd = 0, n_st = 0, n_sm = 0, bad_frames = 0, exp_bd_seq = 0, k;
    reg [31:0] s_dcrc, s_cons, s_ok, s_bad, s_dseq, s_aux;
    reg [15:0] s_dseq0;
    reg [7:0]  s_flags;
    reg [31:0] p_frames, p_crc, p_under, p_pushed, p_work, p_maxc;
    reg [15:0] p_level, p_min;
    reg [7:0]  p_flags, p_div, p_bits, p_ch;
    function [31:0] g32; input integer o; g32 = {fb[o+3], fb[o+2], fb[o+1], fb[o]}; endfunction
    task on_frame;
        begin
            frc = 16'hFFFF;
            for (k = 1; k < 6 + flen; k = k + 1) frc = crc16_byte(frc, fb[k]);
            if (frc !== {fb[7 + flen], fb[6 + flen]}) begin
                bad_frames = bad_frames + 1; errors = errors + 1; $display("ERROR: uplink frame CRC (type %02x)", fb[1]);
            end else if (fb[1] == 8'h83) n_sm = n_sm + 1;
            else if (fb[1] == 8'h82) begin
                if ({fb[3], fb[2]} !== exp_bd_seq[15:0]) begin errors = errors + 1; $display("ERROR: BD seq mismatch"); end
                exp_bd_seq = exp_bd_seq + 1;
                if (n_bd < nblk) begin
                    bd_dmg = ((g32(10) & 32'h6) != 0) && ((expblk[4*n_bd+1] & 32'h6) != 0) && ((g32(10) & ~32'h6) === (expblk[4*n_bd+1] & ~32'h6));
                    if ((g32(6) !== expblk[4*n_bd] && expblk[4*n_bd] !== 32'hFFFFFFFF) ||
                         (!bd_dmg && (g32(10) !== expblk[4*n_bd+1] || g32(14) !== expblk[4*n_bd+2])) || g32(18) !== expblk[4*n_bd+3]) begin
                        errors = errors + 1;
                        $display("ERROR: BD %0d got idx %0d flags %08x crc %08x frames %0d; expected idx %0d flags %08x crc %08x frames %0d", n_bd,
                            g32(6), g32(10), g32(14), g32(18), expblk[4*n_bd], expblk[4*n_bd+1], expblk[4*n_bd+2], expblk[4*n_bd+3]);
                    end
                end else begin errors = errors + 1; $display("ERROR: extra BLOCK_DONE"); end
                n_bd = n_bd + 1;
            end else if (fb[1] == 8'h81) begin
                if (flen !== 100) begin errors = errors + 1; $display("ERROR: STATUS length %0d, expected 100", flen); end
                s_flags = fb[8]; s_cons = g32(9); s_dcrc = g32(22); s_dseq0 = {fb[27], fb[26]}; s_ok = g32(30); s_bad = g32(34); s_dseq = g32(38);
                p_frames = g32(46); p_crc = g32(50); p_under = g32(54); p_level = {fb[59], fb[58]}; p_min = {fb[61], fb[60]};
                p_flags = fb[62]; p_div = fb[63]; p_bits = fb[64]; p_ch = fb[65]; p_pushed = g32(66); p_work = g32(70); p_maxc = g32(74);
                s_aux = g32(6 + 96);
                n_st = n_st + 1;
            end
        end
    endtask
    task rx_byte; input [7:0] b;
        begin
            case (fst)
                0: if (b == 8'hA5) begin fb[0] = b; fn = 1; fst = 1; end
                1: begin fb[fn] = b; fn = fn + 1; if (fn == 6) begin flen = {fb[5], fb[4]}; fst = 2; end end
                default: begin fb[fn] = b; fn = fn + 1; if (fn == 6 + flen + 2) begin on_frame; fst = 0; end end
            endcase
        end
    endtask

    // ---------------- the Linux program ----------------
    integer dw = 0, ur = 0, sent = 0;
    task up_poll; integer up_w, cnt, q; begin
        up_w = w(32'h18); cnt = up_w - ur;
        for (q = 0; q < cnt; q = q + 1) rx_byte(mem[(UOFF + ((ur + q) & ((1 << UL) - 1))) >> 3][8*((ur + q) & 7) +: 8]);
        ur = ur + cnt; mem[32'h20 >> 3] = {32'd0, ur[31:0]};
    end endtask
    task put_bytes(input integer n); integer q; begin           // the next n stream bytes into the down ring, then down_wr
        while ((dw + n) - w(32'h10) > (1 << DL)) @(posedge DDRAM_CLK);
        for (q = 0; q < n; q = q + 1) mem[(DOFF + ((dw + q) & ((1 << DL) - 1))) >> 3][8*((dw + q) & 7) +: 8] = stream[sent + q];
        dw = dw + n; sent = sent + n; mem[32'h08 >> 3] = {32'd0, dw[31:0]};
    end endtask
    always @(posedge DDRAM_CLK) if (($random & 63) == 0) up_poll;
    task put_raw(input [7:0] b); begin                          // one byte of the program's own frames into the down ring
        mem[(DOFF + (dw & ((1 << DL) - 1))) >> 3][8*(dw & 7) +: 8] = b;
        dw = dw + 1; mem[32'h08 >> 3] = {32'd0, dw[31:0]};
    end endtask
    task image_show; reg [15:0] c; begin                        // IMAGE (0x0B), payload 0x01: show the cover
        c = 16'hFFFF; c = crc16_byte(c, 8'h0B); c = crc16_byte(c, 8'h00); c = crc16_byte(c, 8'h00);
        c = crc16_byte(c, 8'h01); c = crc16_byte(c, 8'h00); c = crc16_byte(c, 8'h01);
        put_raw(8'hA5); put_raw(8'h0B); put_raw(8'h00); put_raw(8'h00); put_raw(8'h01); put_raw(8'h00); put_raw(8'h01);
        put_raw(c[7:0]); put_raw(c[15:8]);
    end endtask
    // the cover the program has written (rtl/cover_ddr.v): 240 rows of 240 RGB565 pixels, 512 bytes apart
    function [15:0] cpat(input integer r, input integer c); cpat = {r[7:0], c[7:0]} ^ 16'h5AA5; endfunction
    integer cr, cw;
    initial #1 for (cr = 0; cr < 240; cr = cr + 1) for (cw = 0; cw < 60; cw = cw + 1)
        mem[(COFF + cr * 512) / 8 + cw] = {cpat(cr, 4*cw+3), cpat(cr, 4*cw+2), cpat(cr, 4*cw+1), cpat(cr, 4*cw)};

    // ---------------- I2S inside the core, decoded here; AUDIO_L / R against it ----------------
    wire bck = dut.core_bck, lrck = dut.core_lrck, din = dut.core_din;
    reg        prev_l = 0;
    reg [31:0] sh = 0, cap_l = 0;
    integer    nb = 0, rx_good = 0, rx_bad = 0, rx_silent = 0, ridx = 0, aud_chk = 0, aud_bad = 0;
    reg [31:0] rx_crc = 32'hFFFFFFFF;
    reg [31:0] el, er, last_l, last_r;
    reg        aud_pend = 0;
    task handle_frame; input [31:0] l; input [31:0] r;
        begin
            if (wpf == 2) begin el = expout[2*ridx] << (32 - bits); er = expout[2*ridx+1] << (32 - bits); end
            else begin el = expout[ridx] << (32 - bits); er = el; end
            if (ridx < frames && l === el && r === er) begin rx_good = rx_good + 1; ridx = ridx + 1; rx_crc = crcf(rx_crc, l, r); end
            else if (l == 32'd0 && r == 32'd0) rx_silent = rx_silent + 1;
            else begin
                rx_bad = rx_bad + 1;
                if (rx_bad <= 5) $display("  I2S MISMATCH after %0d good frames: got L=%08x R=%08x expected L=%08x R=%08x", rx_good, l, r, el, er);
            end
            // the framework's sample: this frame's top 16 bits, or the previous frame's (i2s_rx updates at about this moment)
            if (ridx > 0) begin
                aud_chk = aud_chk + 1;
                if (!((AUDIO_L === l[31:16] && AUDIO_R === r[31:16]) || (AUDIO_L === last_l[31:16] && AUDIO_R === last_r[31:16]))) begin
                    aud_bad = aud_bad + 1;
                    if (aud_bad <= 3) $display("  AUDIO_L/R %04x %04x, expected %04x %04x or %04x %04x", AUDIO_L, AUDIO_R, l[31:16], r[31:16], last_l[31:16], last_r[31:16]);
                end
            end
            last_l = l; last_r = r;
        end
    endtask
    always @(posedge bck) begin
        if (lrck !== prev_l) begin
            sh = {sh[30:0], din}; nb = nb + 1;
            if (nb == 32) begin if (prev_l == 1'b0) cap_l = sh; else handle_frame(cap_l, sh); end
            nb = 0; prev_l = lrck;
        end else begin sh = {sh[30:0], din}; nb = nb + 1; end
    end
    // ---------------- the picture's timing ----------------
    integer v_px = 0, v_lines = 0, v_frames = 0, v_line_px = 0, v_bad = 0;
    reg de_d = 0, vs_d = 0;
    integer show_frame = -1, cov_px = 0, cov_bad = 0; reg [15:0] cexp;
    always @(posedge CLK_VIDEO) begin
        // the cover's pixels, in the frames after the core started showing it
        if (dut.u_cov.show_p && show_frame < 0) show_frame = v_frames;
        if (VGA_DE && show_frame >= 0 && v_frames > show_frame && v_line_px >= 384 && v_line_px < 624 && v_lines >= 48 && v_lines < 288) begin
            cexp = cpat(v_lines - 48, v_line_px - 384);
            cov_px = cov_px + 1;
            if (VGA_R !== {cexp[15:11], cexp[15:13]} || VGA_G !== {cexp[10:5], cexp[10:9]} || VGA_B !== {cexp[4:0], cexp[4:2]}) begin
                if (cov_bad < 5) $display("ERROR: cover pixel (%0d, %0d) %02x%02x%02x, expected %04x", v_line_px, v_lines, VGA_R, VGA_G, VGA_B, cexp);
                cov_bad = cov_bad + 1;
            end
        end
        if (VGA_DE) v_line_px = v_line_px + 1;
        if (!VGA_DE && de_d) begin if (v_frames > 0 && v_line_px != 640) v_bad = v_bad + 1; v_lines = v_lines + 1; v_line_px = 0; end
        if (VGA_VS && !vs_d) begin if (v_frames > 0 && v_lines != 480) v_bad = v_bad + 1; v_frames = v_frames + 1; v_lines = 0; end
        de_d <= VGA_DE; vs_d <= VGA_VS;
    end

    // ---------------- main ----------------
    reg [31:0] ecrc, dcrc, lw, rw;
    integer clkcount = 0, j, t, pace, ws;
    always @(posedge dut.clk_sys) clkcount <= clkcount + 1;
    initial begin
        if (!$value$plusargs("pre=%s", pre)) begin $display("need +pre="); $finish; end
        if (!$value$plusargs("len=%d", len)) len = 0;
        if (!$value$plusargs("nout=%d", nout)) nout = 0;
        if (!$value$plusargs("nblk=%d", nblk)) nblk = 0;
        if (!$value$plusargs("bits=%d", bits)) bits = 16;
        if (!$value$plusargs("wpf=%d", wpf)) wpf = 2;
        if (!$value$plusargs("frames=%d", frames)) frames = nout / 2;
        if (!$value$plusargs("maxclk=%d", maxclk)) maxclk = 60000000;
        if (!$value$plusargs("fast=%d", fast)) fast = 0;
        $sformat(fname, "%0s.stream.hex", pre); $readmemh(fname, stream);
        $sformat(fname, "%0s.out.hex", pre);    $readmemh(fname, expout);
        $sformat(fname, "%0s.blk.hex", pre);    $readmemh(fname, expblk);
        // the Linux program starts: magic and session 1, then waits for the core's acknowledgement
        #30000;
        mem[0] = {32'd1, 32'h314D5657};
        t = 0; while (w(32'h28) !== {32'd1, 32'h314D5657} && t < 100000) begin @(posedge DDRAM_CLK); t = t + 1; end
        if (t >= 100000) begin $display("ERROR: no acknowledgement from the core"); $finish; end
        dw = w(32'h10); ur = w(32'h18);
        $display("link: session acknowledged after %0d clocks; LED_USER=%b", t, LED_USER);
        image_show;
        if (!LED_USER) begin errors = errors + 1; $display("ERROR: LED_USER off with the link up"); end
        // the stream, 64 bytes at a time at about 3 Mbaud (0.3 MB/s: 64 bytes every 213 us)
        while (sent < len) begin
            put_bytes((len - sent) < 64 ? (len - sent) : 64);
            if (!fast) #213000;
        end
        // the gamepad: A and UP pressed
        dut.hps_io.joy = 32'h0000_0018;
        while (!(n_st > 0 && p_flags[4] && p_flags[7]) && clkcount < maxclk) #1000;
        ws = n_st; while (n_st < ws + 2 && clkcount < maxclk + 1000000) #1000;
        #200000;
        $display("MiSTer core: %0d STATUS, %0d BLOCK_DONE, %0d SAMPLES, %0d bad frames, %0d main clocks; DDR3 %0d reads, %0d writes",
                 n_st, n_bd, n_sm, bad_frames, clkcount, n_ddr_rd, n_ddr_wr);
        $display("  consumer: frames=%0d crc=%08x underruns=%0d flags=%02x pushed=%0d", p_frames, p_crc, p_under, p_flags, p_pushed);
        $display("  decoder: work_clks=%0d (%0d clocks/frame)", p_work, (p_pushed != 0) ? p_work / p_pushed : 0);
        $display("  I2S: good=%0d bad=%0d silent=%0d crc=%08x; AUDIO_L/R checked %0d, wrong %0d", rx_good, rx_bad, rx_silent, rx_crc, aud_chk, aud_bad);
        $display("  gamepad word %08x; picture: %0d frames, %0d bad line / frame counts", s_aux, v_frames, v_bad);
        $display("  cover: shown from frame %0d; %0d pixels checked, %0d wrong", show_frame, cov_px, cov_bad);
        ecrc = 32'hFFFFFFFF;
        for (j = 0; j < frames; j = j + 1) begin
            if (wpf == 2) begin lw = expout[2*j] << (32 - bits); rw = expout[2*j+1] << (32 - bits); end
            else begin lw = expout[j] << (32 - bits); rw = lw; end
            ecrc = crcf(ecrc, lw, rw);
        end
        dcrc = 32'hFFFFFFFF; for (j = 0; j < nout; j = j + 1) dcrc = crc32_word(dcrc, expout[j]);
        if (!p_flags[0] || !p_flags[1] || p_flags[2]) begin errors = errors + 1; $display("ERROR: play flags %02x", p_flags); end
        if (p_frames !== frames) begin errors = errors + 1; $display("ERROR: consumer_frames %0d expected %0d", p_frames, frames); end
        if (p_crc !== ecrc) begin errors = errors + 1; $display("ERROR: consumer_crc %08x expected %08x", p_crc, ecrc); end
        if (p_under !== 0) begin errors = errors + 1; $display("ERROR: %0d underruns", p_under); end
        if (rx_good !== frames || rx_bad !== 0) begin errors = errors + 1; $display("ERROR: I2S %0d good, %0d bad, expected %0d", rx_good, rx_bad, frames); end
        if (rx_crc !== ecrc) begin errors = errors + 1; $display("ERROR: I2S CRC %08x expected %08x", rx_crc, ecrc); end
        if (aud_chk < frames - 1 || aud_bad != 0) begin errors = errors + 1; $display("ERROR: AUDIO_L/R"); end
        if (n_bd !== nblk) begin errors = errors + 1; $display("ERROR: %0d BLOCK_DONE, expected %0d", n_bd, nblk); end
        if (s_dcrc !== dcrc) begin errors = errors + 1; $display("ERROR: STATUS data_crc %08x expected %08x", s_dcrc, dcrc); end
        if (s_aux[10:0] !== 11'h411) begin errors = errors + 1; $display("ERROR: gamepad word %08x, expected ...411 (here, A, up)", s_aux); end
        if (v_frames < 2 || v_bad != 0) begin errors = errors + 1; $display("ERROR: picture timing"); end
        if (cov_px < 57600 || cov_bad != 0) begin errors = errors + 1; $display("ERROR: the cover"); end
        if (errors == 0) $display("ALL PASS"); else $display("FAILED (%0d errors)", errors);
        $finish;
    end
endmodule
