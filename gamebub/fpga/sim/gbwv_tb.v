`timescale 1ns/1ps
// SPDX-License-Identifier: CERN-OHL-S-2.0
// gbwv_tb.v   Game Bub WavPack player core (gamebub/fpga/rtl/gbwv_core.v) in PLAY mode: edge_a7/edge_a7_top_tb.v's checks with the
// Game Bub's interfaces instead of the Edge board's pins.
//   * The PC link: an emulated MCU moves PREFIX.stream.hex into RX_PORT through the host bus (the platform's two-clock enable / done
//     protocol), limited by RX_FREE and paced like the Edge board's 12 Mbaud UART (+fast: as fast as the bus goes); it reads the
//     uplink from TX_PORT within TX_COUNT, writing TX_READ_LIMIT first and then reading two bytes more (the QSPI receiver's
//     prefetch), which must not be lost.
//   * The DAC: the emulated MCU answers DAC_REQ like the firmware (programs the "DAC", acknowledges after +dac_us microseconds);
//     the requested rate must be the case's rate (+rate=), the I2S frame rate must match it within 0.1 %, and MCLK / LRCK must be a
//     constant 128 x N.
//   * Everything the Edge testbench checks: STATUS playback fields, I2S pins (independent receiver), BLOCK_DONE records, data /
//     buffer / FIFO 2 CRCs, BLOCK_DONE header and first-chunk CRCs, SDRAM traffic and model errors.
//   * The SDRAM calibration: some phase points must pass, the chosen one must be inside the passing run.
// plusargs: +pre=PREFIX +len=N +nout=N +nblk=N +bits=B +wpf=W +frames=F [+rate=FS] [+under_ok=1] [+maxclk=N] [+fast] [+dac_us=U]
module gbwv_tb;
    parameter SD_FIFO = 1;
    parameter NS_LOG2 = 5;
    parameter SD_RING_AW = 8;       // small ring in simulation so it wraps
    reg clk50 = 1'b0;
    always #10 clk50 = ~clk50;

    wire        clock;              // system clock, returned by the "platform"
    reg         reset = 1'b1;
    wire        locked;
    reg         mem_enable = 1'b0, mem_write = 1'b0;
    reg  [31:0] mem_address = 32'd0, mem_dataWrite = 32'd0;
    wire        mem_done;
    wire [31:0] mem_dataRead;
    reg         cmdh_request = 1'b0;
    wire        cmdh_busy, cmdh_done, cmdh_error, cmdc_request;
    wire [4:0]  vid_r, vid_g, vid_b;
    wire        vid_de, vid_hblank, vid_vblank;
    wire        sdram_clk, sdram_cke, sdram_cs, sdram_ras, sdram_cas, sdram_we, sdram_dq_oe;
    wire [1:0]  sdram_dqm, sdram_ba;
    wire [12:0] sdram_a;
    wire [15:0] sdram_dq, sdram_dq_o;
    wire        dac_mclk, gp24, gn24, gp25;           // MCLK, BCLK, WCLK, DIN (names as in the Edge testbench)

    gbwv_core #(.FRAME_CLKS(23000), .SD_FIFO(SD_FIFO), .CAL_WORDS_LOG2(6), .SD_INIT_WAIT(200), .NS_LOG2(NS_LOG2),
                .SD_RING_AW(SD_RING_AW), .RX_TIMEOUT(500000), .STATUS_PERIOD(500000)) dut (
        .clock(clock), .reset(reset), .clk_in_50(clk50), .clk_out_sys(clock), .clk_out_disp(), .clk_out_spi(), .clocks_locked(locked),
        .mem_enable(mem_enable), .mem_write(mem_write), .mem_address(mem_address), .mem_dataWrite(mem_dataWrite),
        .mem_done(mem_done), .mem_dataRead(mem_dataRead),
        .cmdh_request(cmdh_request), .cmdh_busy(cmdh_busy), .cmdh_done(cmdh_done), .cmdh_error(cmdh_error), .cmdc_request(cmdc_request),
        .vid_r(vid_r), .vid_g(vid_g), .vid_b(vid_b), .vid_de(vid_de), .vid_hblank(vid_hblank), .vid_vblank(vid_vblank),
        .sdram_clk(sdram_clk), .sdram_cke(sdram_cke), .sdram_cs(sdram_cs), .sdram_ras(sdram_ras), .sdram_cas(sdram_cas), .sdram_we(sdram_we),
        .sdram_dqm(sdram_dqm), .sdram_ba(sdram_ba), .sdram_a(sdram_a), .sdram_dq_i(sdram_dq), .sdram_dq_o(sdram_dq_o), .sdram_dq_oe(sdram_dq_oe),
        .dac_mclk(dac_mclk), .dac_bclk(gp24), .dac_wclk(gn24), .dac_din(gp25)
    );
    // the platform's tristate buffer (top.sv)
    assign sdram_dq = sdram_dq_oe ? sdram_dq_o : 16'hzzzz;
    sdram_model #(.MEM_AW(23)) u_sdram_model (.sd_clk(sdram_clk), .sd_cs(sdram_cs), .sd_ras(sdram_ras), .sd_cas(sdram_cas), .sd_we(sdram_we),
                               .sd_ba(sdram_ba), .sd_addr(sdram_a), .sd_dqm(sdram_dqm), .sd_data(sdram_dq));

    // platform reset: held until the core's clocks are locked, then 16 more clocks (pll_reset_generator)
    integer rcnt = 0;
    always @(posedge clock) begin
        if (!locked) rcnt <= 0; else if (rcnt < 16) rcnt <= rcnt + 1;
        reset <= !(locked && rcnt == 16);
    end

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
    integer len, nout, nblk, maxclk, errors = 0, bits, wpf, frames, under_ok, rate, fast, dac_us;
    integer exp_bad, exp_dseq;    // fault cases (common/tools/mk_faults.py): link frames the FPGA must reject (STATUS frames_bad / drop_seq)
    reg [31:0] s_dseq;
    integer f_up;
    time last_t = 0;

    // ---------- host bus (the platform's SpiReceiverFifo system side): enable held, the access completes on `done` ----------
    // signals change 1 ns after a clock edge or mid-cycle; `done` is looked at mid-cycle (no race with the core's registers);
    // enable drops right after the access's last edge (back-to-back calls give the platform's two clocks per access)
    task bus; input wr; input [31:0] a; input [31:0] d; output [31:0] q;
        reg fin;
        begin
            mem_enable = 1'b1; mem_write = wr; mem_address = a; mem_dataWrite = d; fin = 1'b0;
            while (!fin) begin
                @(negedge clock);
                if (mem_done) begin q = mem_dataRead; fin = 1'b1; end
            end
            @(posedge clock); #1;
            mem_enable = 1'b0;
        end
    endtask
    task bus_idle; begin #1; mem_enable = 1'b0; end endtask
    reg [31:0] q;

    // ---------- uplink parser (as the Edge testbench) ----------
    integer fst = 0, fn = 0, flen = 0;
    reg [7:0] fb [0:700];
    reg [15:0] frc;
    reg bd_dmg;
    integer n_bd = 0, n_st = 0, n_sm = 0, bad_frames = 0, exp_bd_seq = 0, n_up = 0;
    reg [31:0] bd_hc [0:4095]; reg [31:0] bd_mp [0:4095]; reg [31:0] bd_fl [0:4095]; reg [31:0] bd_cc [0:4095]; reg [7:0] dbytes [0:1048575];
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
            end else if (fb[1] == 8'h82) begin
                if ({fb[3], fb[2]} !== exp_bd_seq[15:0]) begin errors = errors + 1; $display("ERROR: BD seq mismatch"); end
                exp_bd_seq = exp_bd_seq + 1;
                if (n_bd < nblk) begin
                    bd_dmg = ((g32(10) & 32'h6) != 0) && ((expblk[4*n_bd+1] & 32'h6) != 0) && ((g32(10) & ~32'h6) === (expblk[4*n_bd+1] & ~32'h6));
                    if ((g32(6) !== expblk[4*n_bd] && expblk[4*n_bd] !== 32'hFFFFFFFF) ||   // index FFFFFFFF: any (a descriptor too short to carry one)
                         (!bd_dmg && (g32(10) !== expblk[4*n_bd+1] || g32(14) !== expblk[4*n_bd+2])) || g32(18) !== expblk[4*n_bd+3]) begin
                        errors = errors + 1;
                        $display("ERROR: BD %0d got idx %0d flags %08x crc %08x frames %0d; expected idx %0d flags %08x crc %08x frames %0d", n_bd,
                            g32(6), g32(10), g32(14), g32(18), expblk[4*n_bd], expblk[4*n_bd+1], expblk[4*n_bd+2], expblk[4*n_bd+3]);
                    end
                end else begin errors = errors + 1; $display("ERROR: extra BLOCK_DONE"); end
                if (flen !== 32) begin errors = errors + 1; $display("ERROR: BLOCK_DONE length %0d, expected 32", flen); end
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
            n_up = n_up + 1;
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

    // ---------- independent I2S receiver (DAC pins) ----------
    reg        prev_l = 0;
    reg [31:0] sh = 0, cap_l = 0;
    integer    nb = 0;
    reg [31:0] rx_crc = 32'hFFFFFFFF;
    integer    rx_good = 0, rx_bad = 0, rx_silent = 0, ridx = 0;
    reg [31:0] el, er;
    task handle_frame; input [31:0] l; input [31:0] r;
        begin
            last_t = $time;
            if (wpf == 2) begin el = expout[2*ridx] << (32 - bits); er = expout[2*ridx+1] << (32 - bits); end
            else begin el = expout[ridx] << (32 - bits); er = el; end
            if (ridx < frames && l === el && r === er) begin
                rx_good = rx_good + 1; ridx = ridx + 1; rx_crc = crcf(rx_crc, l, r);
            end else if (l == 32'd0 && r == 32'd0) begin
                rx_silent = rx_silent + 1;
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

    // ---------- I2S frame period and MCLK cycles per frame, while playing ----------
    real lr_t0 = 0.0, lr_t1 = 0.0; integer lr_n = 0; reg lr_prev = 1'b0;
    integer mc_n = 0, mc_at = 0, fr_min = 1 << 30, fr_max = 0;
    always @(posedge dac_mclk) mc_n <= mc_n + 1;
    always @(posedge gp24) begin
        if (lr_prev && !gn24 && dut.play_en && !dut.u_core.u_play.u_sink.rhold && ridx > 0 && ridx < frames) begin
            if (lr_n == 0) lr_t0 = $realtime; lr_t1 = $realtime; lr_n = lr_n + 1;
            if (lr_n > 2) begin if (mc_n - mc_at < fr_min) fr_min = mc_n - mc_at; if (mc_n - mc_at > fr_max) fr_max = mc_n - mc_at; end
            mc_at = mc_n;
        end
        lr_prev <= gn24;
    end

    integer clkcount = 0;
    always @(posedge dut.clk) clkcount <= clkcount + 1;

    // ---------- emulated MCU: the firmware's pump (RX / TX / DAC), one loop ----------
    integer sent = 0, n_dac = 0, dac_fs = 0, dac_n = 0, rxfree, txn, t, chunk, rx_seen_max = 0, run_mcu = 0;
    reg [31:0] dreq, dack_last = 0, lnk;
    integer mcu_pass = 0;
    real next_byte_t = 0.0;
    localparam real BYTE_NS = 10.0e9 / 12000000.0;      // 12 Mbaud, 10 bits per byte (the Edge board's link)
    always begin : mcu
        wait (run_mcu);
        // passes alternate between the firmware's way (one LINK read: DAC pending, RX_FREE, TX_COUNT) and the single registers
        mcu_pass = mcu_pass + 1;
        bus(1'b0, 32'h0002_0014, 0, lnk); bus_idle;
        bus(1'b0, 32'h0002_0000, 0, dreq); bus_idle;
        if (lnk[31] !== dreq[29] && !(lnk[31] == 0 && dreq[29] == 1)) begin errors = errors + 1; $display("ERROR: LINK %08x pending vs DAC_REQ %08x", lnk, dreq); end
        if (dreq[29]) begin
            dac_n  = dreq[4:0] + 1;
            dac_fs = (dreq[30] ? 49152000 : 45158400) / (256 * dac_n);
            n_dac = n_dac + 1;
            $display("  DAC request %0d at %0d us: family %s, N %0d -> fs %0d Hz, MCLK / fs %0d", n_dac, $time / 1000, dreq[30] ? "48k" : "44.1k", dac_n, dac_fs, 128 * dac_n);
            if (rate != 0 && dac_fs != rate) begin errors = errors + 1; $display("ERROR: DAC request for %0d Hz, the case is %0d Hz", dac_fs, rate); end
            #(dac_us * 1000.0);
            bus(1'b1, 32'h0002_0004, {dreq[31], 31'd0}, q); bus_idle;
        end
        // RX: write what fits, paced like the 12 Mbaud UART unless +fast
        if (sent < len) begin
            if (mcu_pass[0]) rxfree = lnk[28:16]; else begin bus(1'b0, 32'h0000_8000, 0, q); bus_idle; rxfree = q; end
            if (rxfree > 4096) begin errors = errors + 1; $display("ERROR: RX_FREE %0d", rxfree); end
            chunk = len - sent; if (chunk > rxfree) chunk = rxfree; if (chunk > 256) chunk = 256;
            for (t = 0; t < chunk; t = t + 1) begin
                if (!fast && $realtime < next_byte_t) begin bus_idle; #(next_byte_t - $realtime); end
                bus(1'b1, 32'h0000_0000 + t, {24'd0, stream[sent]}, q);   // auto-increment addresses within the window
                sent = sent + 1; next_byte_t = (next_byte_t > $realtime ? next_byte_t : $realtime) + BYTE_NS;
            end
            bus_idle;
        end
        // TX: TX_COUNT, TX_READ_LIMIT, the bytes, plus two prefetched reads that must not take anything
        if (mcu_pass[0]) begin bus(1'b0, 32'h0002_0014, 0, lnk); bus_idle; txn = lnk[12:0]; end
        else begin bus(1'b0, 32'h0001_8000, 0, q); bus_idle; txn = q; end
        if (txn > 0) begin
            if (txn > 4096) begin errors = errors + 1; $display("ERROR: TX_COUNT %0d", txn); end
            bus(1'b1, 32'h0001_8004, txn, q);
            for (t = 0; t < txn + 2; t = t + 1) begin
                bus(1'b0, 32'h0001_0000, 0, q);
                if (t < txn) rx_byte(q[7:0]);
            end
            bus_idle;
        end
        #2000;
    end

    // +prog: a progress line every simulated millisecond
    always #1000000 if ($test$plusargs("prog")) begin
        $display("  t=%0d us: reset %b cal_st %0d core_rst_n %b sent %0d STATUS %0d BD %0d I2S good %0d silent %0d DAC req %0d",
                 $time / 1000, reset, (SD_FIFO ? dut.g_sdram.u_sdcal.st : 0), dut.core_rst_n, sent, n_st, n_bd, rx_good, rx_silent, n_dac);
        $fflush;
    end
    // ---------- main ----------
    reg [31:0] ecrc, dcrc, bcrc, hc, pb; integer k2, k3, hn, nd, doff, dok, ncc = 0, j, w, best_ok;
    function [31:0] crc8_32; input [31:0] c; input [7:0] d; reg [31:0] x; integer i;
        begin x = c ^ {24'd0, d}; for (i = 0; i < 8; i = i + 1) x = x[0] ? ((x >> 1) ^ 32'hEDB88320) : (x >> 1); crc8_32 = x; end
    endfunction
    reg [31:0] lw, rw;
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
        if (!$value$plusargs("maxclk=%d", maxclk)) maxclk = 120000000;
        if (!$value$plusargs("rate=%d", rate)) rate = 0;
        if (!$value$plusargs("dac_us=%d", dac_us)) dac_us = 50;
        fast = $test$plusargs("fast");
        $sformat(fname, "%0s.stream.hex", pre); $readmemh(fname, stream);
        $sformat(fname, "%0s.out.hex", pre);    $readmemh(fname, expout);
        $sformat(fname, "%0s.blk.hex", pre);    $readmemh(fname, expblk);
        $sformat(fname, "%0s.uplink5.hex", pre); f_up = $fopen(fname, "w");
        wait (!reset);
        // the firmware's first look: ID, then wait for the player (STATUS bit 17 clears when the SDRAM is calibrated)
        bus(1'b0, 32'h0002_0008, 0, q); bus_idle;
        if (q !== 32'h5750_0002) begin errors = errors + 1; $display("ERROR: ID %08x", q); end
        // the framework's lifecycle commands, as the firmware sends them
        bus(1'b1, 32'hF000_0000, 32'h0000, q); bus_idle;           // GET_STATUS
        @(posedge clock); #1 cmdh_request = 1'b1; wait (cmdh_done || cmdh_error); @(posedge clock); #1;
        bus(1'b0, 32'hF000_0000, 0, q); bus_idle; cmdh_request = 1'b0;
        if (q !== 32'd2 || cmdh_error) begin errors = errors + 1; $display("ERROR: GET_STATUS answered %0d (error %b)", q, cmdh_error); end
        q = 32'h0002_0000;
        while (q[17] || !q[0]) begin #20000; bus(1'b0, 32'h0002_000C, 0, q); bus_idle; end
        $display("  player up at %0d us: STATUS %08x", $time / 1000, q);
        bus(1'b0, 32'h0002_0010, 0, w); bus_idle;
        $display("  SDRAM calibration: mask %08x, point %0d (%.3f ns), found %b", w, q[12:8], q[12:8] * 13.3333 / 32.0, q[3]);
        if (SD_FIFO) begin
            if (!q[3] || !q[2]) begin errors = errors + 1; $display("ERROR: SDRAM calibration found no window"); end
            best_ok = w[q[12:8]];
            if (!best_ok) begin errors = errors + 1; $display("ERROR: the chosen SDRAM phase point did not pass"); end
        end
        run_mcu = 1;
        while (!(n_st > 0 && p_flags[4] && p_flags[7]) && clkcount < maxclk) #1000;   // consumer done and total known
        w = n_st;
        while (n_st < w + 2 && clkcount < maxclk + 1000000) #1000;
        #200000;
        run_mcu = 0; #100000;                                  // let the MCU loop finish its pass (the bus is shared below)
        $display("M5 TOP: %0d STATUS, %0d BLOCK_DONE, %0d SAMPLES, %0d bad frames, %0d main clocks, %0d uplink bytes, %0d DAC requests",
                 n_st, n_bd, n_sm, bad_frames, clkcount, n_up, n_dac);
        $display("  consumer: frames=%0d crc=%08x underruns=%0d  ring level=%0d min=%0d  flags=%02x step_hi=%0d bits=%0d ch=%0d pushed=%0d",
                 p_frames, p_crc, p_under, p_level, p_min, p_flags, p_div, p_bits, p_ch, p_pushed);
        $display("  decoder: work_clks=%0d max_chunk_clks=%0d (%0d clocks/frame)", p_work, p_maxc, (p_pushed != 0) ? p_work / p_pushed : 0);
        $display("  I2S pins: good=%0d bad=%0d silent=%0d crc=%08x", rx_good, rx_bad, rx_silent, rx_crc);
        ecrc = 32'hFFFFFFFF;
        for (j = 0; j < frames; j = j + 1) begin
            if (wpf == 2) begin lw = expout[2*j] << (32 - bits); rw = expout[2*j+1] << (32 - bits); end
            else begin lw = expout[j] << (32 - bits); rw = lw; end
            ecrc = crcf(ecrc, lw, rw);
        end
        dcrc = 32'hFFFFFFFF; for (j = 0; j < nout; j = j + 1) dcrc = crc32_word(dcrc, expout[j]);
        if (!p_flags[0] || !p_flags[1] || p_flags[2]) begin errors = errors + 1; $display("ERROR: play flags %02x (play_mode/cfg_ok/refused)", p_flags); end
        if (p_frames !== frames) begin errors = errors + 1; $display("ERROR: consumer_frames %0d expected %0d", p_frames, frames); end
        if (p_pushed !== frames) begin errors = errors + 1; $display("ERROR: frames pushed %0d expected %0d", p_pushed, frames); end
        if (p_crc !== ecrc) begin errors = errors + 1; $display("ERROR: consumer_crc %08x expected %08x", p_crc, ecrc); end
        if (p_under !== 0 && !under_ok) begin errors = errors + 1; $display("ERROR: %0d underruns", p_under); end
        if (p_flags[6]) begin errors = errors + 1; $display("ERROR: ring overflow flag"); end
        if (rx_good !== frames || rx_bad !== 0) begin errors = errors + 1; $display("ERROR: I2S pins: %0d good, %0d bad, expected %0d good", rx_good, rx_bad, frames); end
        if (rx_crc !== ecrc) begin errors = errors + 1; $display("ERROR: I2S pin CRC %08x expected %08x", rx_crc, ecrc); end
        if (n_bd !== nblk) begin errors = errors + 1; $display("ERROR: %0d BLOCK_DONE received, expected %0d", n_bd, nblk); end
        if (n_sm != 0) begin errors = errors + 1; $display("ERROR: %0d SAMPLES frames in PLAY mode", n_sm); end
        if (s_dcrc !== dcrc) begin errors = errors + 1; $display("ERROR: STATUS data_crc %08x expected %08x", s_dcrc, dcrc); end
        bcrc = 32'hFFFFFFFF; j = 0;
        while (j + 8 <= len) begin
            w = {stream[j + 5], stream[j + 4]};
            if (stream[j + 1] == 8'h03) for (k2 = 0; k2 < w; k2 = k2 + 1) bcrc = crc8_32(bcrc, stream[j + 6 + k2]);
            j = j + 8 + w;
        end
        bcrc2 = 32'hFFFFFFFF; n2 = 0; j = 0;
        while (j + 8 <= len) begin
            w = {stream[j + 5], stream[j + 4]};
            if (stream[j + 1] == 8'h07) for (k2 = 0; k2 < w; k2 = k2 + 1) begin bcrc2 = crc8_32(bcrc2, stream[j + 6 + k2]); n2 = n2 + 1; end
            j = j + 8 + w;
        end
        if (s_cons2 !== n2 || s_d2crc !== bcrc2 || s_b2crc !== bcrc2) begin
            errors = errors + 1;
            $display("ERROR: FIFO 2: consumed2 %0d data2_crc %08x buf2_crc %08x, expected %0d bytes, CRC %08x", s_cons2, s_d2crc, s_b2crc, n2, bcrc2);
        end else if (n2 != 0) $display("  FIFO 2: %0d correction bytes taken by the decoder, CRCs %08x match", n2, bcrc2);
        begin
            j = 0; nd = 0;
            while (j + 8 <= len) begin
                w = {stream[j + 5], stream[j + 4]};
                if (stream[j + 1] == 8'h03) for (k2 = 0; k2 < w; k2 = k2 + 1) begin dbytes[nd] = stream[j + 6 + k2]; nd = nd + 1; end
                j = j + 8 + w;
            end
            j = 0; k3 = 0; doff = 0; dok = 1;
            while (j + 8 <= len && k3 < n_bd && k3 < 4096) begin
                w = {stream[j + 5], stream[j + 4]};
                if (stream[j + 1] == 8'h02) begin
                    if (w >= 120) begin
                        hn = 120 + 80 * stream[j + 6 + 88][4:0];
                        if (stream[j + 6 + 88][4:0] == 0 || stream[j + 6 + 88][4:0] > 16 || hn > w) hn = 120;
                        if (stream[j + 6 + 91][6] && hn + 32 <= w) hn = hn + 32;
                        hc = 32'hFFFFFFFF; for (k2 = 0; k2 < hn; k2 = k2 + 1) hc = crc8_32(hc, stream[j + 6 + k2]);
                        if (bd_hc[k3] !== hc) begin errors = errors + 1; $display("ERROR: BD %0d header CRC %08x expected %08x", k3, bd_hc[k3], hc); end
                        pb = {stream[j + 6 + 15], stream[j + 6 + 14], stream[j + 6 + 13], stream[j + 6 + 12]};
                        if (dok && {stream[j + 6 + 7], stream[j + 6 + 6], stream[j + 6 + 5], stream[j + 6 + 4]} != 0 && pb != 0) begin
                            hc = 32'hFFFFFFFF; for (k2 = 0; k2 < ((pb > 4096) ? 4096 : pb) && doff + k2 < nd; k2 = k2 + 1) hc = crc8_32(hc, dbytes[doff + k2]);
                            if (bd_cc[k3] !== hc) begin errors = errors + 1; $display("ERROR: BD %0d first-chunk copy CRC %08x expected %08x", k3, bd_cc[k3], hc); end
                            ncc = ncc + 1;
                        end
                        doff = doff + pb;
                    end else if (w != 24) dok = 0;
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
        if (SD_FIFO) begin
            $display("  SDRAM: %0d writes, %0d reads, model errors %0d", u_sdram_model.n_wr, u_sdram_model.n_rd, u_sdram_model.errs);
            if (u_sdram_model.n_wr == 0) begin errors = errors + 1; $display("ERROR: no SDRAM traffic"); end
        end
        // the DAC: rate requested and I2S timing
        if (n_dac == 0 && rate != 48000) begin errors = errors + 1; $display("ERROR: no DAC rate request (the case is %0d Hz)", rate); end
        if (lr_n > 2) $display("  I2S: %0d frames measured, mean frame period %.4f ns -> Fs %.2f Hz", lr_n, (lr_t1 - lr_t0) / (lr_n - 1), 1.0e9 * (lr_n - 1) / (lr_t1 - lr_t0));
        if (lr_n > 2 && rate != 0) begin
            if (1.0e9 * (lr_n - 1) / (lr_t1 - lr_t0) < 0.999 * rate || 1.0e9 * (lr_n - 1) / (lr_t1 - lr_t0) > 1.001 * rate) begin
                errors = errors + 1; $display("ERROR: I2S frame rate is not %0d Hz", rate); end
        end
        if (lr_n > 3) $display("  MCLK: %0d .. %0d cycles per frame%s", fr_min, fr_max, (fr_min == fr_max) ? " (constant)" : " (varies)");
        if (lr_n > 3 && (fr_min != fr_max || (dac_n != 0 && fr_min != 128 * dac_n))) begin
            errors = errors + 1; $display("ERROR: MCLK / LRCK %0d .. %0d, expected a constant %0d", fr_min, fr_max, 128 * dac_n); end
        if (s_bad !== exp_bad) begin errors = errors + 1; $display("ERROR: STATUS frames_bad %0d expected %0d", s_bad, exp_bad); end
        if (s_dseq !== exp_dseq) begin errors = errors + 1; $display("ERROR: STATUS drop_seq %0d expected %0d", s_dseq, exp_dseq); end
        bus(1'b0, 32'h0002_000C, 0, q); bus_idle;
        if (q[16]) begin errors = errors + 1; $display("ERROR: RX FIFO overflow (STATUS %08x)", q); end
        if (errors == 0) $display("ALL M5 CHECKS PASSED"); else $display("SOME M5 CHECKS FAILED (%0d errors)", errors);
        $finish;
    end
endmodule
