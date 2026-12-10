// SPDX-License-Identifier: BSD-3-Clause
`timescale 1ns/1ps
// gbpk_tb.v   Game Bub pack core (gamebub/pack/rtl/gbpk_core.v) with a model of the MCU's side. BSD.
//   * The firmware's lifecycle commands (GET_STATUS, SETUP_COMPLETE, CORE_RUN), then its FileRead service as the 1.1 firmware
//     does it (src/core/command.rs, files_on_demand.rs): on commandCore.request it reads the six command words at 0xF000_1000,
//     waits +lat_us (the card), writes the pack's bytes to the core's address space 32 bits at a time (little-endian, as the
//     QSPI receiver assembles them with byte swapping on), paced at +mbps MB/s, writes status and byte count back, sets done and
//     clears it when the request drops (the framework).
//   * A script (+script=FILE: lines "microseconds command argument": 1 play track (0-based), 2 pause, 3 resume) acts on the
//     core's PLAY / PAUSE registers; 4 holds the buttons (mask, InputBasicV0's order) down for 20 ms; 6 saves the next whole
//     frame of the screen as +shots=DIR/shot_N.ppm (N the argument).
//   * Each time the player finishes a run (m5_play's done: the segment played out), its frame count and consumer CRC must be
//     the C reference's for that run (+exp=FILE from pack_expect.c: per track, the output from that track to its segment's end),
//     the run being the one the reader started (autoplay: track 0; a jump: that track; playing on: the next segment's first);
//     the receiver must have refused nothing (frames_bad / drop_seq / drop_ovf 0) and, unless paused, nothing underran.
//   * At the end (the last segment played out): every run checked, the reader without error, the RX FIFO never overflowed.
// plusargs: +pack=FILE +exp=FILE +ntr=N [+script=FILE] [+lat_us=U] [+mbps=M] [+maxms=MS]
module gbpk_tb;
    parameter RING_AW = 13;             // m5_play's ring (smaller: the decoder waits on it, so a pause shows in the output)
    parameter START_FILL = 4096;        // (frames in the ring before playback starts: at most the ring's size)
    parameter NS_LOG2 = 4;              // m5_core's descriptor queue (as gbpk_core's default; 5: 32 slots)
    parameter AUTOPLAY = 1;             // 1: the core plays from track 1 at once; 0: the menu chooses (the script presses buttons)
    reg clk50 = 1'b0;
    always #10 clk50 = ~clk50;
    wire        clock;
    reg         reset = 1'b1;
    wire        locked;
    reg         mem_enable = 1'b0, mem_write = 1'b0;
    reg  [31:0] mem_address = 32'd0, mem_dataWrite = 32'd0;
    wire        mem_done;
    wire [31:0] mem_dataRead;
    reg         cmdh_request = 1'b0;
    wire        cmdh_busy, cmdh_done, cmdh_error, cmdc_request;
    reg         cmdc_busy = 1'b0, cmdc_done = 1'b0, cmdc_error = 1'b0;
    reg  [11:0] buttons = 12'd0;
    wire [4:0]  vid_r, vid_g, vid_b;
    wire        vid_de, vid_hblank, vid_vblank;
    wire        sdram_clk, sdram_cke, sdram_cs, sdram_ras, sdram_cas, sdram_we, sdram_dq_oe;
    wire [1:0]  sdram_dqm, sdram_ba;
    wire [12:0] sdram_a;
    wire [15:0] sdram_dq, sdram_dq_o;
    wire        dac_mclk, dac_bclk, dac_wclk, dac_din;

    gbpk_core #(.FRAME_CLKS(40000), .SD_FIFO(1), .CAL_WORDS_LOG2(6), .SD_INIT_WAIT(200), .SD_RING_AW(16),
                .STATUS_PERIOD(500000), .RING_AW(RING_AW), .START_FILL(START_FILL), .AUTOPLAY(AUTOPLAY), .NS_LOG2(NS_LOG2)) dut (
        .clock(clock), .reset(reset), .clk_in_50(clk50), .clk_out_sys(clock), .clk_out_disp(), .clk_out_spi(), .clocks_locked(locked),
        .mem_enable(mem_enable), .mem_write(mem_write), .mem_address(mem_address), .mem_dataWrite(mem_dataWrite),
        .mem_done(mem_done), .mem_dataRead(mem_dataRead),
        .cmdh_request(cmdh_request), .cmdh_busy(cmdh_busy), .cmdh_done(cmdh_done), .cmdh_error(cmdh_error),
        .cmdc_request(cmdc_request), .cmdc_busy(cmdc_busy), .cmdc_done(cmdc_done), .cmdc_error(cmdc_error), .buttons(buttons),
        .vid_r(vid_r), .vid_g(vid_g), .vid_b(vid_b), .vid_de(vid_de), .vid_hblank(vid_hblank), .vid_vblank(vid_vblank),
        .sdram_clk(sdram_clk), .sdram_cke(sdram_cke), .sdram_cs(sdram_cs), .sdram_ras(sdram_ras), .sdram_cas(sdram_cas), .sdram_we(sdram_we),
        .sdram_dqm(sdram_dqm), .sdram_ba(sdram_ba), .sdram_a(sdram_a), .sdram_dq_i(sdram_dq), .sdram_dq_o(sdram_dq_o), .sdram_dq_oe(sdram_dq_oe),
        .audio_l(audio_l), .audio_r(audio_r),
        .dac_mclk(dac_mclk), .dac_bclk(dac_bclk), .dac_wclk(dac_wclk), .dac_din(dac_din)
    );
    wire [15:0] audio_l, audio_r;
    assign sdram_dq = sdram_dq_oe ? sdram_dq_o : 16'hzzzz;
    sdram_model #(.MEM_AW(23)) u_sdram_model (.sd_clk(sdram_clk), .sd_cs(sdram_cs), .sd_ras(sdram_ras), .sd_cas(sdram_cas), .sd_we(sdram_we),
                               .sd_ba(sdram_ba), .sd_addr(sdram_a), .sd_dqm(sdram_dqm), .sd_data(sdram_dq));
    integer rcnt = 0;
    always @(posedge clock) begin
        if (!locked) rcnt <= 0; else if (rcnt < 16) rcnt <= rcnt + 1;
        reset <= !(locked && rcnt == 16);
    end

    // ---------- the host bus (as gbwv_tb.v) ----------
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
    reg [31:0] q;

    // ---------- the pack, the expectations, the script ----------
    reg [7:0]  pk [0:8388607];
    integer    pk_n, ntr, lat_us, maxms, errors = 0;
    real       mbps;
    reg [31:0] exp [0:4095];                       // per track: frames, CRC
    reg [8*256-1:0] fname;
    integer    sfd, s_t, s_c, s_a, s_have;

    // ---------- the runs ----------
    integer cur = 0, runs = 0, finished = 0, paused_run = 0, nseg_left;
    reg [31:0] mf, mc, mu;
    reg [31:0] seg_next [0:4095];                  // per track: the first track of the next segment (from the pack's entries)
    // the menu's plays (AUTOPLAY 0): the run checked next is from the track it chose
    always @(posedge clock) if (dut.m_play) cur = dut.m_play_trk;
    always @(posedge dut.m_paused) paused_run = 1;
    always @(posedge dut.play_done_m) begin
        #1;
        mf = dut.u_core.u_play.m_frames; mc = dut.u_core.u_play.m_crc; mu = dut.u_core.u_play.m_under;
        runs = runs + 1;
        if (mf !== exp[2 * cur] || mc !== exp[2 * cur + 1]) begin
            errors = errors + 1;
            $display("ERROR: run %0d (from track %0d): %0d frames, CRC %08x; expected %0d frames, CRC %08x", runs, cur + 1, mf, mc, exp[2 * cur], exp[2 * cur + 1]);
        end else $display("  run %0d (from track %0d) at %0d us: %0d frames, CRC %08x: as the reference", runs, cur + 1, $time / 1000, mf, mc);
        if (dut.frames_bad !== 0 || dut.drop_seq !== 0 || dut.drop_ovf !== 0) begin
            errors = errors + 1; $display("ERROR: the receiver refused frames: bad %0d, sequence %0d, no room %0d", dut.frames_bad, dut.drop_seq, dut.drop_ovf);
        end
        if (mu !== 0 && !paused_run) begin errors = errors + 1; $display("ERROR: %0d underruns", mu); end
        paused_run = 0;
        cur = seg_next[cur];
        if (cur >= ntr) finished = 1;
    end

    // ---------- the MCU ----------
    integer i, k, off, len, addr, got, nreq = 0, served_bytes = 0;
    reg [31:0] w [0:5];
    reg [31:0] word;
    real t_next;
    task serve;
        begin
            nreq = nreq + 1;
            for (k = 0; k < 6; k = k + 1) begin bus(1'b0, 32'hF000_1000 + 4 * k, 0, q); w[k] = q; end
            cmdc_busy = 1'b1;
            if (w[0] !== 32'h0000_0402 || w[1] !== 0 || w[4] !== 0) begin
                errors = errors + 1; $display("ERROR: core request %08x %08x ... (expected FileRead of file 0, offset < 4 GB)", w[0], w[1]);
                bus(1'b1, 32'hF000_1000, 1, q); bus(1'b1, 32'hF000_1004, 0, q);
                @(posedge clock); #1 cmdc_done = 1'b1; cmdc_error = 1'b1;
            end else begin
                addr = w[2]; off = w[3]; len = w[5];
                if (len % 4 != 0 || len > 16384 || len == 0) begin errors = errors + 1; $display("ERROR: FileRead length %0d", len); end
                #(lat_us * 1000.0);
                got = 0; t_next = $realtime;
                for (i = 0; i + 4 <= len && off + i < pk_n; i = i + 4) begin
                    word = {pk[off + i + 3], pk[off + i + 2], pk[off + i + 1], pk[off + i]};
                    if ($realtime < t_next) #(t_next - $realtime);
                    bus(1'b1, addr + i, word, q);
                    t_next = t_next + 4000.0 / mbps;
                    got = got + ((pk_n - (off + i) >= 4) ? 4 : pk_n - (off + i));
                end
                served_bytes = served_bytes + got;
                bus(1'b1, 32'hF000_1000, 0, q); bus(1'b1, 32'hF000_1004, got, q); bus(1'b1, 32'hF000_1008, 0, q);
                @(posedge clock); #1 cmdc_done = 1'b1;
            end
            wait (!cmdc_request);
            @(posedge clock); #1 cmdc_done = 1'b0; cmdc_error = 1'b0; cmdc_busy = 1'b0;
        end
    endtask
    task script_step;
        begin
            if (s_c == 1) begin $display("  script at %0d us: play track %0d", $time / 1000, s_a + 1); bus(1'b1, 32'h0002_0020, s_a, q); cur = s_a; end
            else if (s_c == 2) begin $display("  script at %0d us: pause", $time / 1000); bus(1'b1, 32'h0002_0024, 1, q); paused_run = 1; end
            else if (s_c == 3) begin $display("  script at %0d us: resume", $time / 1000); bus(1'b1, 32'h0002_0024, 0, q); end
            else if (s_c == 4) begin $display("  script at %0d us: buttons %03x", $time / 1000, s_a); buttons = s_a; btn_until = $time + 20000000; end
            else if (s_c == 6) begin $display("  script at %0d us: picture %0d", $time / 1000, s_a); shot_n = s_a; shot_req = 1; end
            s_have = 0;
            if (sfd != 0) s_have = ($fscanf(sfd, "%d %d %d\n", s_t, s_c, s_a) == 3);
        end
    endtask
    reg run_mcu = 0;
    always begin : mcu
        wait (run_mcu);
        if (s_have && $time / 1000 >= s_t) script_step;
        else if (cmdc_request && !cmdc_done) serve;
        else #500;
    end

    // +slog=FILE: the 48 kHz converter's events (rate changes, ticks, input frames, outputs), for src48_test --check: the model
    // must make the same outputs from the same inputs in the same order
    integer slf = 0, n_out = 0, n_nz = 0;
    initial if ($value$plusargs("slog=%s", fname)) slf = $fopen(fname, "w");
    always @(posedge dut.clk) if (slf != 0) begin
        if (dut.src_rate_set) $fwrite(slf, "R %0d %0d\n", dut.src_fam, dut.src_nm1 + 1);
        if (dut.src_tick && dut.u_src.e == 0 && !dut.src_rate_set) $fwrite(slf, "T 0 0\n");
        if (!dut.af_empty && !dut.src_rate_set) $fwrite(slf, "P %06x %06x\n", dut.af_q[47:24], dut.af_q[23:0]);
        if (dut.so_valid) $fwrite(slf, "O %04x %04x\n", dut.so_l, dut.so_r);
    end
    // the framework's side: AudioV0 changes about every 20.8 us
    reg [15:0] al_d = 0;
    always @(posedge clock) begin al_d <= audio_l; if (audio_l != al_d) n_nz = n_nz + 1; end
    real t_out0 = 0.0, t_out1 = 0.0;
    always @(posedge dut.clk) if (dut.so_valid) begin if (n_out == 0) t_out0 = $realtime; t_out1 = $realtime; n_out = n_out + 1; end
    // buttons held 20 ms; a picture of the screen: the next whole frame as DIR/shot_N.ppm (+shots=DIR)
    time btn_until = 0;
    always #1000000 if (btn_until != 0 && $time >= btn_until) begin buttons = 12'd0; btn_until = 0; end
    integer shot_n = 0, shot_req = 0, sx = 0, sy = 0, sfd2 = 0, s_state = 0, s_count = 0;
    reg [8*256-1:0] shot_dir, shot_f;
    reg [14:0] shot_px [0:240*160-1];
    reg vb_d = 1'b1, hb_d = 1'b0;
    always @(posedge clock) begin
        // the framework's capture: pixels while de, a line ends at hblank's rise, the frame at vblank's rise
        if (s_state == 1 && !vid_vblank && vb_d) begin s_state = 2; sx = 0; sy = 0; end
        if (s_state == 2) begin
            if (vid_de) begin if (sx < 240 && sy < 160) shot_px[sy * 240 + sx] = {vid_r, vid_g, vid_b}; sx = sx + 1; end
            if (vid_hblank && !hb_d) begin sx = 0; sy = sy + 1; end
            if (vid_vblank && !vb_d) begin
                $sformat(shot_f, "%0s/shot_%0d.ppm", shot_dir, shot_n);
                sfd2 = $fopen(shot_f, "w"); $fwrite(sfd2, "P3\n240 160\n31\n");
                for (s_count = 0; s_count < 240 * 160; s_count = s_count + 1)
                    $fwrite(sfd2, "%0d %0d %0d\n", shot_px[s_count][14:10], shot_px[s_count][9:5], shot_px[s_count][4:0]);
                $fclose(sfd2); s_state = 0; shot_req = 0;
            end
        end
        if (shot_req && s_state == 0) s_state = 1;
        vb_d <= vid_vblank; hb_d <= vid_hblank;
    end
    initial if (!$value$plusargs("shots=%s", shot_dir)) shot_dir = ".";
    integer fd, j, prog_ms = 0, gtf = 0;
    // +gtrace=FILE: every byte the gate passes to the player (hex, one per line)
    initial if ($value$plusargs("gtrace=%s", fname)) gtf = $fopen(fname, "w");
    always @(posedge dut.clk) if (gtf != 0 && dut.g_rx_valid) $fwrite(gtf, "%02x\n", dut.g_rx_data);
    always #1000000 if ($test$plusargs("prog")) begin
        $display("  t=%0d us: reader state %0d err %0d track %0d, reads %0d, gate frames %0d (waited %0d), runs %0d",
                 $time / 1000, dut.r_state, dut.r_err, dut.r_track, nreq, dut.g_frames, dut.g_wait, runs);
        if ($test$plusargs("dbg"))
            $display("     core: ok %0d bad %0d dseq %0d dovf %0d exp_seq %0d state %0d play_en %b mode %b refused %b done %b frames %0d fifo_free %0d gate st %0d",
                     dut.frames_ok, dut.frames_bad, dut.drop_seq, dut.drop_ovf, dut.expected_seq, dut.state, dut.play_en, dut.play_mode,
                     dut.cfg_refused_m, dut.play_done_m, dut.u_core.u_play.m_frames, dut.fifo_free, dut.u_gate.st);
        $fflush;
    end
    initial begin
        if (!$value$plusargs("pack=%s", fname)) begin $display("need +pack="); $finish; end
        fd = $fopen(fname, "rb"); pk_n = $fread(pk, fd); $fclose(fd);
        if (!$value$plusargs("exp=%s", fname)) begin $display("need +exp="); $finish; end
        $readmemh(fname, exp);
        if (!$value$plusargs("ntr=%d", ntr)) ntr = 1;
        if (!$value$plusargs("lat_us=%d", lat_us)) lat_us = 300;
        if (!$value$plusargs("mbps=%f", mbps)) mbps = 5.0;
        if (!$value$plusargs("maxms=%d", maxms)) maxms = 2000;
        sfd = 0; s_have = 0;
        if ($value$plusargs("script=%s", fname)) begin sfd = $fopen(fname, "r"); s_have = ($fscanf(sfd, "%d %d %d\n", s_t, s_c, s_a) == 3); end
        // the next segment of each track, from the pack's entries (WT_NEXT_TRK at 248)
        for (j = 0; j < ntr; j = j + 1) begin
            k = {pk[27], pk[26], pk[25], pk[24]} + 256 * j + 248;
            seg_next[j] = {pk[k + 3], pk[k + 2], pk[k + 1], pk[k]};
        end
        $display("  pack: %0d bytes, %0d tracks; FileRead latency %0d us, %.1f MB/s", pk_n, ntr, lat_us, mbps);
        wait (!reset);
        bus(1'b0, 32'h0002_0008, 0, q);
        if (q !== 32'h5750_1001) begin errors = errors + 1; $display("ERROR: ID %08x", q); end
        // the firmware's lifecycle: GET_STATUS, SETUP_COMPLETE, CORE_RUN
        bus(1'b1, 32'hF000_0000, 32'h0000, q);
        @(posedge clock); #1 cmdh_request = 1'b1; wait (cmdh_done || cmdh_error); @(posedge clock); #1;
        bus(1'b0, 32'hF000_0000, 0, q); cmdh_request = 1'b0;
        if (q !== 32'd2) begin errors = errors + 1; $display("ERROR: GET_STATUS answered %0d", q); end
        q = 32'h0002_0000;
        while (q[17] || !q[0]) begin #20000; bus(1'b0, 32'h0002_000C, 0, q); end
        $display("  player up at %0d us", $time / 1000);
        bus(1'b1, 32'hF000_0000, 32'h0102, q); @(posedge clock); #1 cmdh_request = 1'b1; wait (cmdh_done); @(posedge clock); #1 cmdh_request = 1'b0;
        #1000;
        bus(1'b1, 32'hF000_0000, 32'h0100, q); @(posedge clock); #1 cmdh_request = 1'b1; wait (cmdh_done); @(posedge clock); #1 cmdh_request = 1'b0;
        run_mcu = 1;
        while (!finished && $time / 1000000 < maxms) #10000;
        #200000;
        run_mcu = 0; #50000;
        if (!finished) begin errors = errors + 1; $display("ERROR: not finished after %0d ms (run from track %0d)", maxms, cur + 1); end
        bus(1'b0, 32'h0002_0018, 0, q);
        $display("  reader: state %0d, error %0d, %0d FileReads (%0d bytes); gate: %0d frames, %0d clocks waiting for room",
                 q[4:0], q[11:8], nreq, served_bytes, dut.g_frames, dut.g_wait);
        if (q[11:8] != 0) begin errors = errors + 1; $display("ERROR: reader error %0d", q[11:8]); end
        bus(1'b0, 32'h0002_000C, 0, q);
        if (q[16]) begin errors = errors + 1; $display("ERROR: RX FIFO overflow"); end
        $display("  %0d runs; SDRAM model errors %0d; 48 kHz: %0d frames out (%.3f kHz; the simulated clocks are rounded to picoseconds), converter restarts %0d, AudioV0 changes %0d",
                 runs, u_sdram_model.errs, n_out, (n_out - 1) * 1.0e6 / (t_out1 - t_out0), dut.so_restarts, n_nz);
        if (n_out < 100 || (n_out - 1) * 1.0e9 / (t_out1 - t_out0) < 47950.0 || (n_out - 1) * 1.0e9 / (t_out1 - t_out0) > 48050.0) begin
            errors = errors + 1; $display("ERROR: the output is not 48 kHz"); end
        if (u_sdram_model.errs != 0) errors = errors + 1;
        if (errors == 0) $display("ALL PACK CHECKS PASSED"); else $display("SOME PACK CHECKS FAILED (%0d errors)", errors);
        $finish;
    end
endmodule
