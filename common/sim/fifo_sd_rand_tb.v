// SPDX-License-Identifier: BSD-3-Clause
// fifo_sd_rand_tb.v -- constrained-random test of stream_byte_fifo_sd (BSD, like common/).
// The formal bounded check (common/formal/byte_fifo_sd.sby) follows every input sequence but only for ~20 clocks; this runs
// the same environment for millions of clocks with random choices, with an 8-byte SDRAM ring (RING_AW 3) so that the ring
// wraps hundreds of thousands of times: a random frame writer (provisional bytes, commit or abort, frames up to the stage's
// free room), a random reader (peeks at random offsets inside the fill, advances by random amounts up to the fill), an SDRAM
// channel with random ready delays (sdram_ctrl's contract) and random clears (between frames, with SDRAM transactions in
// flight). Every peeked byte is checked against a model of the committed stream; fill_all / empty against the model too.
//   iverilog -g2012 -o t common/sim/fifo_sd_rand_tb.v common/rtl/stream_byte_fifo_sd.v common/rtl/stream_byte_fifo3.v
//   vvp t +seed=1 +cycles=2000000
`timescale 1ns/1ps
module fifo_sd_rand_tb;
    localparam AW = 13, RING_AW = 3;
    reg clk = 0; always #5 clk = ~clk;
    reg rst_n = 0;
    reg clear = 0, wr_en = 0, wr_commit = 0, wr_abort = 0, adv_en = 0;
    reg [7:0] wr_data = 0; reg [11:0] rd_off = 0; reg [12:0] adv_n = 0;
    wire [AW:0] free, fill; wire [31:0] fill_all; wire [7:0] rd_data; wire empty;
    wire p_req, p_wr; wire [22:0] p_addr; wire [15:0] p_wdata; wire [1:0] p_mask;
    reg p_ready = 0; reg [15:0] p_rdata = 0;

    stream_byte_fifo_sd #(.AW(AW), .STAGE_AW(13), .FRONT_AW(13), .RING_AW(RING_AW)) dut (
        .clk(clk), .rst_n(rst_n), .clear(clear),
        .wr_en(wr_en), .wr_data(wr_data), .wr_commit(wr_commit), .wr_abort(wr_abort), .free(free),
        .rd_off(rd_off), .rd_data(rd_data), .adv_en(adv_en), .adv_n(adv_n),
        .fill(fill), .fill_all(fill_all), .empty(empty), .buf_crc(),
        .phys_req(p_req), .phys_wr_en(p_wr), .phys_addr(p_addr), .phys_wr_data(p_wdata), .phys_wr_mask(p_mask),
        .phys_ready(p_ready), .phys_rd_valid(), .phys_rd_data(p_rdata));

    // the committed stream (positions since the last clear) and the open frame
    reg [7:0] model [0:(1<<20)-1];
    integer w = 0, s = 0, r = 0;            // committed / written / read positions
    integer seed, seed0, cycles, n, errors = 0, peeks = 0, frames = 0, aborts = 0, clears = 0, wraps = 0;
    integer frame_left = 0, delay = 0, pend_pos = -1, total_read = 0, phase = 0, stalled = 0, max_fill = 0;
    reg [15:0] sd [0:(1<<(RING_AW-1))-1];
    reg pend_valid = 0;

    // SDRAM channel: ready after a random delay (0..6 clocks), one pulse per request, read data in the ready cycle
    always @(posedge clk) begin
        p_ready <= 1'b0;
        if (p_req && !p_ready) begin
            if (delay == 0) begin
                p_ready <= 1'b1;
                p_rdata <= sd[p_addr[RING_AW-2:0]];
                if (p_wr) begin
                    if (!p_mask[0]) sd[p_addr[RING_AW-2:0]][7:0]  <= p_wdata[7:0];
                    if (!p_mask[1]) sd[p_addr[RING_AW-2:0]][15:8] <= p_wdata[15:8];
                end
                if (p_addr[22:RING_AW-1] != 0) begin errors = errors + 1; $display("ERROR: SDRAM address %h outside the ring", p_addr); end
                delay = $urandom(seed) % 7;
            end else delay = delay - 1;
        end
    end

    initial begin
        if (!$value$plusargs("seed=%d", seed)) seed = 1;
        if (!$value$plusargs("cycles=%d", cycles)) cycles = 1000000;
        seed0 = seed; n = $urandom(seed);
        repeat (3) @(posedge clk); rst_n <= 1;
        repeat (cycles) begin
            @(negedge clk);
            // check the peek issued in the previous cycle
            if (pend_valid) begin
                peeks = peeks + 1;
                if (rd_data !== model[pend_pos]) begin
                    errors = errors + 1;
                    if (errors < 10) $display("ERROR at %0t: position %0d read %h, committed %h", $time, pend_pos, rd_data, model[pend_pos]);
                end
            end
            if (fill_all != w - r) begin errors = errors + 1; if (errors < 10) $display("ERROR: fill_all %0d, model %0d", fill_all, w - r); end
            if (empty != (w == r)) begin errors = errors + 1; if (errors < 10) $display("ERROR: empty"); end
            if (r + fill > w) begin errors = errors + 1; if (errors < 10) $display("ERROR: fill %0d beyond the committed bytes", fill); end
            wr_en = 0; wr_commit = 0; wr_abort = 0; adv_en = 0; clear = 0; pend_valid = 0;
            // writer: open a frame (up to the stage's free room), write it in bursts, then commit (most) or abort
            if (frame_left == 0 && s == w && ($urandom(seed) % 4) == 0) begin
                if ($urandom(seed) % 30000 == 0) begin clear = 1; clears = clears + 1; w = 0; s = 0; r = 0; end
                else if (free > 0) frame_left = 1 + $urandom(seed) % (free < 40 ? free : 40);
            end else if (frame_left > 0 && ($urandom(seed) % 3) != 0) begin
                wr_en = 1; wr_data = $urandom(seed); model[s] = wr_data; s = s + 1; frame_left = frame_left - 1;
            end else if (frame_left == 0 && s != w) begin
                if ($urandom(seed) % 10 == 0) begin wr_abort = 1; s = w; aborts = aborts + 1; end
                else begin wr_commit = 1; w = s; frames = frames + 1; end
            end
            // reader: peek somewhere inside the fill, sometimes advance; phases where it stalls (no advance, up to 40000
            // clocks) let the stage, the ring and the 8 KB front FIFO fill up completely
            if (phase == 0) begin stalled = ($urandom(seed) % 3) == 0; phase = 1 + $urandom(seed) % (stalled ? 40000 : 5000); end
            phase = phase - 1;
            if (fill > max_fill) max_fill = fill;
            if (!clear) begin
                rd_off = (fill == 0) ? ($urandom(seed) % 16) : ($urandom(seed) % (fill > 4000 ? 4000 : fill));
                if (fill != 0) begin pend_valid = 1; pend_pos = r + rd_off; end
                if (fill != 0 && !stalled && ($urandom(seed) % 3) == 0) begin
                    adv_en = 1; adv_n = 1 + $urandom(seed) % (fill > 8 ? 8 : fill); r = r + adv_n; total_read = total_read + adv_n;
                end
            end
            if (s > (1 << 20) - 64) begin              // keep the model's positions small: drain, then clear
                frame_left = 0;
            end
        end
        wraps = total_read / (1 << RING_AW);
        $display("fifo_sd_rand: seed %0d, %0d cycles: %0d frames committed, %0d aborted, %0d clears, %0d peeks checked, the ring wrapped ~%0d times, front fill up to %0d: %s",
                 seed0, cycles, frames, aborts, clears, peeks, wraps, max_fill, errors ? "FAIL" : "PASS");
        $finish;
    end
endmodule
