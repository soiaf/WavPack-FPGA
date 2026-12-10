// SPDX-License-Identifier: BSD-3-Clause
// ddr_bridge_rand_tb.v -- constrained-random test of ddr_phys_bridge (BSD, like common/): the two stream buffers as m5_core
// has them (FIFO 1: ring at word 0 on ch1; FIFO 2: ring at word 0x200000 on ch0), each a stream_byte_fifo_sd driven by
// fifo_sd_rand_tb's random writer / reader (provisional bytes, commit / abort, random peeks and advances, stalls, clears),
// through the bridge to ddr3_ui_model (random command / write-data stalls, random in-order read latency), main clock
// 37.5 MHz, DDR user clock 100 MHz. Small rings (RING_AW 9: 512 bytes = 16 lines) so they wrap often and the reader keeps
// hitting lines the writer has just changed. Every peeked byte is checked against a model of each committed stream.
//   iverilog -g2012 -o t common/sim/ddr_bridge_rand_tb.v common/sim/ddr3_ui_model.v common/rtl/ddr_phys_bridge.v \
//            common/rtl/stream_byte_fifo_sd.v common/rtl/stream_byte_fifo3.v && vvp -n t +seed=1 +cycles=400000
// -P ddr_bridge_rand_tb.CACHE=0: no read cache, so every byte read comes from the model's memory (checks the write masks).
`timescale 1ns/1ps
module fifo_agent #(parameter RING_AW = 9, parameter [22:0] BASE_W = 23'd0, parameter ID = 0) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        run,
    output wire        p_req, output wire p_wr, output wire [22:0] p_addr, output wire [15:0] p_wdata, output wire [1:0] p_mask,
    input  wire        p_ready, input wire p_rvalid, input wire [15:0] p_rdata
);
    localparam AW = 13;
    reg clear = 0, wr_en = 0, wr_commit = 0, wr_abort = 0, adv_en = 0;
    reg [7:0] wr_data = 0; reg [11:0] rd_off = 0; reg [12:0] adv_n = 0;
    wire [AW:0] free, fill; wire [31:0] fill_all; wire [7:0] rd_data; wire empty;
    stream_byte_fifo_sd #(.AW(AW), .STAGE_AW(13), .FRONT_AW(13), .RING_AW(RING_AW), .BASE_W(BASE_W)) dut (
        .clk(clk), .rst_n(rst_n), .clear(clear),
        .wr_en(wr_en), .wr_data(wr_data), .wr_commit(wr_commit), .wr_abort(wr_abort), .free(free),
        .rd_off(rd_off), .rd_data(rd_data), .adv_en(adv_en), .adv_n(adv_n),
        .fill(fill), .fill_all(fill_all), .empty(empty), .buf_crc(),
        .phys_req(p_req), .phys_wr_en(p_wr), .phys_addr(p_addr), .phys_wr_data(p_wdata), .phys_wr_mask(p_mask),
        .phys_ready(p_ready), .phys_rd_valid(p_rvalid), .phys_rd_data(p_rdata));
    reg [7:0] model [0:(1<<20)-1];
    integer w = 0, s = 0, r = 0, seed, n, errors = 0, peeks = 0, frames = 0, aborts = 0, clears = 0, total_read = 0;
    integer frame_left = 0, pend_pos = -1, phase = 0, stalled = 0, max_fill = 0, ring_hi = 0, wphase = 0, wslow = 0;
    reg pend_valid = 0;
    initial begin if (!$value$plusargs("seed=%d", seed)) seed = 1; seed = seed * 7919 + ID * 104729; n = $urandom(seed); end
    // the ring stays inside its region
    always @(posedge clk) if (p_req && ((p_addr & ~BASE_W) >> (RING_AW - 1)) != 0) begin
        errors = errors + 1; if (errors < 10) $display("ERROR ch%0d: address %h outside the ring", ID, p_addr);
    end
    always @(negedge clk) if (run) begin
        if (pend_valid) begin
            peeks = peeks + 1;
            if (rd_data !== model[pend_pos]) begin
                errors = errors + 1;
                if (errors < 10) $display("ERROR ch%0d at %0t: position %0d read %h, committed %h", ID, $time, pend_pos, rd_data, model[pend_pos]);
            end
        end
        if (fill_all != w - r) begin errors = errors + 1; if (errors < 10) $display("ERROR ch%0d: fill_all %0d, model %0d", ID, fill_all, w - r); end
        if (empty != (w == r)) begin errors = errors + 1; if (errors < 10) $display("ERROR ch%0d: empty", ID); end
        if (r + fill > w) begin errors = errors + 1; if (errors < 10) $display("ERROR ch%0d: fill %0d beyond the committed bytes", ID, fill); end
        wr_en = 0; wr_commit = 0; wr_abort = 0; adv_en = 0; clear = 0; pend_valid = 0;
        // writer phases: fast, or slow (one step in 60 clocks, frames of 1-3 bytes) so that the mover finds odd byte counts
        // in the stage and writes single bytes (byte masks)
        if (wphase == 0) begin wslow = ($urandom(seed) % 2) == 0; wphase = 1 + $urandom(seed) % 20000; end
        wphase = wphase - 1;
        if (wslow && ($urandom(seed) % 60) != 0) ;
        else if (frame_left == 0 && s == w && ($urandom(seed) % 4) == 0) begin
            if ($urandom(seed) % 30000 == 0) begin clear = 1; clears = clears + 1; w = 0; s = 0; r = 0; end
            else if (free > 0) frame_left = 1 + $urandom(seed) % (free < (wslow ? 3 : 40) ? free : (wslow ? 3 : 40));
        end else if (frame_left > 0 && ($urandom(seed) % 3) != 0) begin
            wr_en = 1; wr_data = $urandom(seed); model[s] = wr_data; s = s + 1; frame_left = frame_left - 1;
        end else if (frame_left == 0 && s != w) begin
            if ($urandom(seed) % 10 == 0) begin wr_abort = 1; s = w; aborts = aborts + 1; end
            else begin wr_commit = 1; w = s; frames = frames + 1; end
        end
        if (phase == 0) begin stalled = ($urandom(seed) % 3) == 0; phase = 1 + $urandom(seed) % (stalled ? 40000 : 5000); end
        phase = phase - 1;
        if (fill > max_fill) max_fill = fill;
        if (w - r > ring_hi) ring_hi = w - r;
        if (!clear) begin
            rd_off = (fill == 0) ? ($urandom(seed) % 16) : ($urandom(seed) % (fill > 4000 ? 4000 : fill));
            if (fill != 0) begin pend_valid = 1; pend_pos = r + rd_off; end
            if (fill != 0 && !stalled && ($urandom(seed) % 3) == 0) begin
                adv_en = 1; adv_n = 1 + $urandom(seed) % (fill > 8 ? 8 : fill); r = r + adv_n; total_read = total_read + adv_n;
            end
        end
        if (s > (1 << 20) - 64) frame_left = 0;
    end
endmodule

module ddr_bridge_rand_tb;
    parameter CACHE = 1;          // -P ddr_bridge_rand_tb.CACHE=0: no read cache (every read from the model)
    reg clk = 0; always #13.333 clk = ~clk;        // 37.5 MHz
    reg clk_ddr = 0; always #5 clk_ddr = ~clk_ddr; // 100 MHz
    reg rst_n = 0, run = 0;
    wire a_req, a_wr, a_rdy, a_rv; wire [22:0] a_addr; wire [15:0] a_wd, a_rd; wire [1:0] a_m;
    wire b_req, b_wr, b_rdy, b_rv; wire [22:0] b_addr; wire [15:0] b_wd, b_rd; wire [1:0] b_m;
    fifo_agent #(.RING_AW(9), .BASE_W(23'd0), .ID(1)) f1 (.clk(clk), .rst_n(rst_n), .run(run),
        .p_req(b_req), .p_wr(b_wr), .p_addr(b_addr), .p_wdata(b_wd), .p_mask(b_m), .p_ready(b_rdy), .p_rvalid(b_rv), .p_rdata(b_rd));
    fifo_agent #(.RING_AW(9), .BASE_W(23'h200000), .ID(2)) f2 (.clk(clk), .rst_n(rst_n), .run(run),
        .p_req(a_req), .p_wr(a_wr), .p_addr(a_addr), .p_wdata(a_wd), .p_mask(a_m), .p_ready(a_rdy), .p_rvalid(a_rv), .p_rdata(a_rd));
    wire calib, cmd_ready, cmd_en, wr_rdy, wr_en, rd_valid; wire [2:0] cmd; wire [28:0] addr;
    wire [255:0] wr_data, rd_data; wire [31:0] wr_mask; wire [31:0] n_trans, n_miss;
    ddr_phys_bridge #(.CACHE(CACHE)) br (.clk(clk), .rst_n(rst_n),
        .ch0_req(a_req), .ch0_wr_en(a_wr), .ch0_addr(a_addr), .ch0_wr_data(a_wd), .ch0_wr_mask(a_m),
        .ch0_ready(a_rdy), .ch0_rd_valid(a_rv), .ch0_rd_data(a_rd),
        .ch1_req(b_req), .ch1_wr_en(b_wr), .ch1_addr(b_addr), .ch1_wr_data(b_wd), .ch1_wr_mask(b_m),
        .ch1_ready(b_rdy), .ch1_rd_valid(b_rv), .ch1_rd_data(b_rd),
        .n_trans(n_trans), .n_miss(n_miss),
        .clk_ddr(clk_ddr), .calib(calib), .cmd_ready(cmd_ready), .cmd(cmd), .cmd_en(cmd_en), .addr(addr),
        .wr_rdy(wr_rdy), .wr_data(wr_data), .wr_en(wr_en), .wr_mask(wr_mask), .rd_data(rd_data), .rd_valid(rd_valid));
    ddr3_ui_model #(.IDX_BITS(9), .HI_BIT(17)) mdl (.clk(clk_ddr), .calib(calib), .cmd_ready(cmd_ready), .cmd(cmd), .cmd_en(cmd_en),
        .addr(addr), .wr_rdy(wr_rdy), .wr_data(wr_data), .wr_en(wr_en), .wr_mask(wr_mask), .rd_data(rd_data), .rd_valid(rd_valid));
    // the port contract: ready only for a request, one pulse; rd_valid only with ready on a read
    always @(posedge clk) begin
        if (a_rdy && !a_req) begin $display("ERROR: ch0 ready without a request"); f2.errors = f2.errors + 1; end
        if (b_rdy && !b_req) begin $display("ERROR: ch1 ready without a request"); f1.errors = f1.errors + 1; end
        if (a_rv && (!a_rdy || a_wr)) begin $display("ERROR: ch0 rd_valid"); f2.errors = f2.errors + 1; end
        if (b_rv && (!b_rdy || b_wr)) begin $display("ERROR: ch1 rd_valid"); f1.errors = f1.errors + 1; end
    end
    integer cycles, seed, resets = 0, i, rs;
    initial begin
        if (!$value$plusargs("cycles=%d", cycles)) cycles = 400000;
        if (!$value$plusargs("seed=%d", seed)) seed = 1;
        rs = seed;
        repeat (3) @(posedge clk); rst_n <= 1; run <= 1;
        // a player reset (rst_n, with the agents' state cleared as RESET does) twice in the run, with transactions in flight
        for (i = 0; i < cycles; i = i + 1) begin
            @(posedge clk);
            if (i == cycles / 3 || i == 2 * cycles / 3) begin
                run <= 0; @(negedge clk);
                f1.w = 0; f1.s = 0; f1.r = 0; f1.frame_left = 0; f1.pend_valid = 0;
                f2.w = 0; f2.s = 0; f2.r = 0; f2.frame_left = 0; f2.pend_valid = 0;
                f1.wr_en = 0; f1.wr_commit = 0; f1.wr_abort = 0; f1.adv_en = 0; f1.clear = 0;
                f2.wr_en = 0; f2.wr_commit = 0; f2.wr_abort = 0; f2.adv_en = 0; f2.clear = 0;
                rst_n <= 0; repeat (2) @(posedge clk); rst_n <= 1; @(negedge clk); run <= 1; resets = resets + 1;
            end
        end
        $display("ddr_bridge_rand (cache %0d): seed %0d, %0d cycles, %0d resets; ch1: %0d frames, %0d aborts, %0d clears, %0d peeks, %0d bytes read, ring fill up to %0d; ch2: %0d frames, %0d peeks, %0d bytes read, ring fill up to %0d; %0d transactions, %0d DDR reads, %0d DDR writes; model errors %0d: %s",
                 CACHE, seed, cycles, resets, f1.frames, f1.aborts, f1.clears, f1.peeks, f1.total_read, f1.ring_hi, f2.frames, f2.peeks, f2.total_read, f2.ring_hi,
                 n_trans, mdl.n_rd, mdl.n_wr, mdl.errors, (f1.errors || f2.errors || mdl.errors) ? "FAIL" : "PASS");
        $finish;
    end
endmodule
