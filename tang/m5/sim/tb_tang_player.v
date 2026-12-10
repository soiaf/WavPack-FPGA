// SPDX-License-Identifier: BSD-3-Clause
// tb_tang_player.v -- the Tang standalone player (tang_m5_top with STANDALONE and BUF_DDR3) at its pins: a BL616 stand-in on the
// UART at 10 Mbit/s, the microSD card model on the card pins, the DDR3 stand-in (sim/ddr3_ip_sim.v).
// The stand-in sends a TEXT frame, then a reference stream made by common/sim/sim_ref_tests.py (+pre=p_ref/<case>: its
// .stream.hex is the reference stream, .disk.hex the card image, .out.hex / .blk.hex the expected output), as the BL616 firmware
// would (frames whole, back to back). Checks: the STATUS consumer frames and CRC (from the expected words, as edge_a7_top_tb.v),
// the BLOCK_DONE records, the SECTOR frames against the card image, no lost frames, and the text on the screen (text_term's RAM).
// Run: python tang/m5/sim/run_player_sim.py [case]   (needs the p_ref cases: python common/sim/sim_ref_tests.py first)
`timescale 1ps/1ps
module tb_tang_player;
    reg sys_clk = 1'b0;
    always #10000 sys_clk = ~sys_clk;              // 50 MHz
    reg  rxd = 1'b1;                               // FPGA uart_rx (from the BL616)
    wire txd;
    wire sck, mosi, cs, miso;
    wire [15:0] dq;
    wire cp, cn; wire [2:0] dp, dn;
    wire u1p, u1n, u2p, u2n;                       // the USB-A ports: nothing plugged in (the host pull-downs)
    pulldown (u1p); pulldown (u1n); pulldown (u2p); pulldown (u2n);
    tri1 ddc_a, ddc_b;                       // (no screen: the EDID reader retries; not checked here)
    integer n_htgl = 0;
    always @(dut.h_tgl) n_htgl = n_htgl + 1;
    tang_m5_top #(.KEY_LEARN(1000)) dut (
        .sys_clk(sys_clk), .key0(1'b1), .key1(1'b1), .uart_rx(rxd), .uart_tx(txd),
        .usb_dp(), .usb_dn(), .usb_pu(),
        .usb_rxdp_p(1'b0), .usb_rxdp_n(1'b0), .usb_rxdn_p(1'b0), .usb_rxdn_n(1'b0), .usb_term_p(1'b0), .usb_term_n(1'b0),
        .i2s_mclk(), .i2s_lrck(), .i2s_bck(), .i2s_din(), .i2s1_mclk(), .i2s1_lrck(), .i2s1_bck(), .i2s1_din(),
        .sdram_dq(dq), .sdram_addr(), .sdram_ba(), .sdram_dqm(), .sdram_clk(), .sdram_cs_n(), .sdram_we_n(), .sdram_ras_n(),
        .sdram_cas_n(),
        .sd_clk(sck), .sd_cmd(mosi), .sd_d0(miso), .sd_d3(cs),
        .tmds_clk_p(cp), .tmds_clk_n(cn), .tmds_d_p(dp), .tmds_d_n(dn),
        .usb1_dp(u1p), .usb1_dn(u1n), .usb2_dp(u2p), .usb2_dn(u2n),
        .ddc_a(ddc_a), .ddc_b(ddc_b), .hdmi_hpd(1'b0),
        .ddr_addr(), .ddr_bank(), .ddr_cs(), .ddr_ras(), .ddr_cas(), .ddr_we(), .ddr_ck(), .ddr_ck_n(), .ddr_cke(), .ddr_odt(),
        .ddr_reset_n(), .ddr_dm(), .ddr_dq(), .ddr_dqs(), .ddr_dqs_n());
    sd_card_model u_card (.sck(sck), .mosi(mosi), .cs(cs), .miso(miso));

    localparam integer BIT = 100000;               // 10 Mbit/s
    task send_byte(input [7:0] b);
        integer i; begin rxd = 1'b0; #(BIT); for (i = 0; i < 8; i = i + 1) begin rxd = b[i]; #(BIT); end rxd = 1'b1; #(BIT); end
    endtask
    function [15:0] crc16_byte(input [15:0] c, input [7:0] d);
        reg [15:0] x; integer i; begin x = c ^ {d, 8'h00}; for (i = 0; i < 8; i = i + 1) x = x[15] ? ((x << 1) ^ 16'h1021) : (x << 1); crc16_byte = x; end
    endfunction
    task send_text(input [8*40-1:0] s, input integer n);   // a TEXT frame (0x0A), not sequenced
        reg [7:0] b [0:63]; reg [15:0] c; integer i;
        begin
            b[0] = 8'hA5; b[1] = 8'h0A; b[2] = 8'h00; b[3] = 8'h00; b[4] = n; b[5] = 8'h00;
            for (i = 0; i < n; i = i + 1) b[6 + i] = s[8 * (n - 1 - i) +: 8];
            c = 16'hFFFF; for (i = 1; i < 6 + n; i = i + 1) c = crc16_byte(c, b[i]);
            b[6 + n] = c[7:0]; b[7 + n] = c[15:8];
            for (i = 0; i < 8 + n; i = i + 1) send_byte(b[i]);
        end
    endtask

    // ---------------- uplink ----------------
    reg [7:0] fb [0:700]; integer fst = 0, fn = 0, flen = 0, k, ri;
    reg [7:0] rcur;
    reg [15:0] frc;
    integer n_st = 0, n_bd = 0, n_sec = 0, sec_bad = 0, bad_frames = 0, errors = 0, nblk = 0;
    reg [31:0] expblk [0:4095];
    reg [31:0] p_frames = 0, p_crc = 0, p_under = 0, s_bad = 0, s_dseq = 0, s_dovf = 0, caps = 0, pads = 32'hFFFFFFFF;
    integer st_len = 0;
    reg [7:0]  p_flags = 0;
    function [31:0] g32(input integer o); g32 = {fb[o+3], fb[o+2], fb[o+1], fb[o]}; endfunction
    task on_frame;
        begin
            frc = 16'hFFFF; for (k = 1; k < 6 + flen; k = k + 1) frc = crc16_byte(frc, fb[k]);
            if (frc !== {fb[7 + flen], fb[6 + flen]}) begin bad_frames = bad_frames + 1; $display("ERROR: uplink frame CRC (type %02x)", fb[1]); end
            else if (fb[1] == 8'h81) begin
                n_st = n_st + 1; s_bad = g32(34); s_dseq = g32(38); s_dovf = g32(42); caps = g32(78); st_len = flen;
                if (flen >= 100) pads = g32(102);
                p_frames = g32(46); p_crc = g32(50); p_under = g32(54); p_flags = fb[62];
            end else if (fb[1] == 8'h82) begin
                if (n_bd < nblk && (g32(6) !== expblk[4*n_bd] || g32(10) !== expblk[4*n_bd+1] || g32(14) !== expblk[4*n_bd+2] || g32(18) !== expblk[4*n_bd+3])) begin
                    errors = errors + 1;
                    $display("ERROR: BD %0d got idx %0d flags %08x crc %08x frames %0d; expected idx %0d flags %08x crc %08x frames %0d", n_bd,
                             g32(6), g32(10), g32(14), g32(18), expblk[4*n_bd], expblk[4*n_bd+1], expblk[4*n_bd+2], expblk[4*n_bd+3]);
                end
                n_bd = n_bd + 1;
            end else if (fb[1] == 8'h84) begin
                n_sec = n_sec + 1;
                if (flen !== 517 || fb[6 + 516] !== 8'd0) sec_bad = sec_bad + 1;
                else for (k = 0; k < 512; k = k + 1) if (fb[10 + k] !== u_card.disk[g32(6) * 512 + k]) begin sec_bad = sec_bad + 1; k = 512; end
            end
        end
    endtask
    always @(negedge txd) begin : rxproc
        #(BIT * 3 / 2);
        for (ri = 0; ri < 8; ri = ri + 1) begin rcur[ri] = txd; #(BIT); end
        case (fst)
            0: if (rcur == 8'hA5) begin fb[0] = rcur; fn = 1; fst = 1; end
            1: begin fb[fn] = rcur; fn = fn + 1; if (fn == 6) begin flen = {fb[5], fb[4]}; fst = 2; end end
            default: begin fb[fn] = rcur; fn = fn + 1; if (fn == 6 + flen + 2) begin on_frame; fst = 0; end end
        endcase
    end

    // ---------------- expected output ----------------
    function [31:0] crcf(input [31:0] c0, input [31:0] l, input [31:0] r);
        reg [31:0] c; reg [63:0] d; integer by, bt;
        begin c = c0; d = {r, l}; for (by = 0; by < 8; by = by + 1) begin c = c ^ d[8*by +: 8]; for (bt = 0; bt < 8; bt = bt + 1) c = c[0] ? ((c >> 1) ^ 32'hEDB88320) : (c >> 1); end crcf = c; end
    endfunction
    reg [7:0]  stream [0:1048575];
    reg [31:0] expout [0:262143];
    reg [8*256-1:0] pre, fname;
    integer len, nout, frames, bits, wpf, exp_sec, j, maxms;
    reg [31:0] ecrc, lw, rw;
    reg [8*80-1:0] line;
    // +padflood: a STATUS request every 2 us (board: thousands a second), as the first gamepad build made with a pad plugged in (board run):
    // does the player survive an uplink full of STATUS frames?
    // (+padflood_us=N: every N us instead; 2000 = the most usb_pads now sends)
    reg flood = 0; integer flood_us;
    initial if ($test$plusargs("padflood")) begin
        flood = 1;
        if (!$value$plusargs("padflood_us=%d", flood_us)) flood_us = 2;
        forever begin @(posedge dut.clk); force dut.pads_ev = 1'b1; @(posedge dut.clk); release dut.pads_ev; #(flood_us * 1000000); end
    end
    initial begin
        if (!$value$plusargs("pre=%s", pre)) begin $display("need +pre="); $finish; end
        if (!$value$plusargs("len=%d", len)) len = 0;
        if (!$value$plusargs("nout=%d", nout)) nout = 0;
        if (!$value$plusargs("nblk=%d", nblk)) nblk = 0;
        if (!$value$plusargs("frames=%d", frames)) frames = 0;
        if (!$value$plusargs("bits=%d", bits)) bits = 16;
        if (!$value$plusargs("wpf=%d", wpf)) wpf = 2;
        if (!$value$plusargs("exp_sectors=%d", exp_sec)) exp_sec = 0;
        if (!$value$plusargs("maxms=%d", maxms)) maxms = 400;
        $sformat(fname, "%0s.stream.hex", pre); $readmemh(fname, stream);
        $sformat(fname, "%0s.out.hex", pre);    $readmemh(fname, expout);
        $sformat(fname, "%0s.blk.hex", pre);    $readmemh(fname, expblk);
        $sformat(fname, "%0s.disk.hex", pre);   $readmemh(fname, u_card.disk);
        wait (dut.rst_n === 1'b1);
        #20000000;                                                   // 20 us
        send_text("BL616 stand-in: hello\n", 22);
        for (j = 0; j < len; j = j + 1) send_byte(stream[j]);
        $display("  stream sent (%0d bytes) at %0d us", len, $time / 1000000);
        while (!(n_st > 0 && p_flags[4] && p_flags[7]) && $time < maxms * 64'd1000000000) #1000000;
        #20000000;
        ecrc = 32'hFFFFFFFF;
        for (j = 0; j < frames; j = j + 1) begin
            if (wpf == 2) begin lw = expout[2*j] << (32 - bits); rw = expout[2*j+1] << (32 - bits); end
            else begin lw = expout[j] << (32 - bits); rw = lw; end
            ecrc = crcf(ecrc, lw, rw);
        end
        $display("  STATUS: %0d frames, consumer frames %0d crc %08x (expected %0d / %08x), underruns %0d, flags %02x, capabilities %08x",
                 n_st, p_frames, p_crc, frames, ecrc, p_under, p_flags, caps);
        $display("  %0d BLOCK_DONE (expected %0d), %0d SECTOR frames (expected %0d, %0d wrong), lost frames: bad %0d seq %0d no room %0d",
                 n_bd, nblk, n_sec, exp_sec, sec_bad, s_bad, s_dseq, s_dovf);
        $display("  card reader: %0d references, %0d bytes, %0d card errors; card model: %0d blocks, %0d initialisations",
                 dut.u_core.g_ref.u_ref.refs_done, dut.u_core.g_ref.u_ref.ref_bytes, dut.u_core.g_ref.u_ref.card_errors, u_card.blocks, u_card.inits);
        for (j = 0; j < 80; j = j + 1) line[8 * (79 - j) +: 8] = dut.u_term.ram[j];
        $display("  screen line 0: |%0s|", line);
        if (p_frames !== frames || p_crc !== ecrc) begin errors = errors + 1; $display("ERROR: consumer"); end
        if (p_under !== 0) begin errors = errors + 1; $display("ERROR: underruns"); end
        if (n_bd !== nblk) begin errors = errors + 1; $display("ERROR: BLOCK_DONE count"); end
        if (n_sec !== exp_sec || sec_bad != 0) begin errors = errors + 1; $display("ERROR: SECTOR frames"); end
        if (s_bad != 0 || s_dseq != 0 || s_dovf != 0 || bad_frames != 0) begin errors = errors + 1; $display("ERROR: frames lost"); end
        if (!caps[10]) begin errors = errors + 1; $display("ERROR: capability bit 10 (card reader) not set"); end
        $display("  STATUS payload %0d bytes, gamepads %08x", st_len, pads);
        if (!caps[11] || !caps[14] || st_len != 104 || pads !== 32'd0) begin errors = errors + 1; $display("ERROR: gamepad word / EDID window (capability bits 11 / 14, STATUS 104 bytes, no pads: 0)"); end
        if (line[8*80-1 -: 8*21] !== "BL616 stand-in: hello") begin errors = errors + 1; $display("ERROR: screen text"); end
        // HDMI audio: the samples reach hdmi_tx (i2s_rx toggles), and capability bits 12 / 13
        $display("  HDMI: %0d sample frames taken back from the I2S, rate code %0d, CTS %0d, lost %0d", n_htgl, dut.u_hdmi.rate, dut.u_hdmi.cts, dut.u_hdmi.n_ovf);
        if (!caps[12] || !caps[13]) begin errors = errors + 1; $display("ERROR: capability bits 12 / 13"); end
        if (n_htgl < 100 || dut.u_hdmi.n_ovf !== 16'd0) begin errors = errors + 1; $display("ERROR: HDMI audio samples"); end
        if (errors == 0) $display("ALL PASS"); else $display("SOME CHECKS FAILED (%0d)", errors);
        $finish;
    end
endmodule
