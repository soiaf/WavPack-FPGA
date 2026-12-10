// SPDX-License-Identifier: BSD-3-Clause
`default_nettype none
// tb_ddr_arb.v -- rtl/ddr_arb.v under random traffic. BSD.
// A DDR model (random wait states, random read latency, data returned in order, one word a clock) behind the arbiter; master 0
// does what ddr_link.v does (single-word writes, read bursts of 1-8 words, one at a time), master 1 what cover_ddr.v does (read
// bursts of 60 words). Every word read is checked against what the memory holds (master 0's writes included), and both masters
// must keep finishing transactions. Now and then the core's reset is pulsed in the middle of whatever is going on: the masters
// drop their requests and forget their bursts (as the real ones do: the rest of such a burst arrives while they are idle and is
// ignored), and must not get the other one's data, or stale data, in a later transaction.
// Run: iverilog -g2012 -o x mister/sim/tb_ddr_arb.v mister/rtl/ddr_arb.v && vvp -n x      (prints ALL PASS)
`timescale 1ns/1ps
module tb;
    reg clk = 0; always #5 clk = !clk;
    reg rst_n = 0;
    wire m0_busy, m0_dr, m1_busy, m1_dr, s_busy, s_dr, s_rd, s_we;
    wire [63:0] m0_dout, m1_dout, s_dout, s_din; wire [7:0] s_bc, s_be; wire [28:0] s_addr;
    reg  [7:0] m0_bc = 0, m1_bc = 0; reg [28:0] m0_addr = 0, m1_addr = 0; reg m0_rd = 0, m0_we = 0, m1_rd = 0; reg [63:0] m0_din = 0;
    ddr_arb dut (.clk(clk), .rst_n(rst_n),
        .m0_busy(m0_busy), .m0_burstcnt(m0_bc), .m0_addr(m0_addr), .m0_dout(m0_dout), .m0_dout_ready(m0_dr), .m0_rd(m0_rd),
        .m0_din(m0_din), .m0_be(8'hFF), .m0_we(m0_we),
        .m1_busy(m1_busy), .m1_burstcnt(m1_bc), .m1_addr(m1_addr), .m1_dout(m1_dout), .m1_dout_ready(m1_dr), .m1_rd(m1_rd),
        .s_busy(s_busy), .s_burstcnt(s_bc), .s_addr(s_addr), .s_dout(s_dout), .s_dout_ready(s_dr), .s_rd(s_rd), .s_din(s_din),
        .s_be(s_be), .s_we(s_we));

    // ---------------- the DDR model ----------------
    reg [63:0] mem [0:4095];
    integer i; initial for (i = 0; i < 4096; i = i + 1) mem[i] = {32'hC0DE0000 | i, 32'h0BAD0000 | i};
    reg busy_r = 0; assign s_busy = busy_r;
    always @(posedge clk) busy_r <= ($random & 3) == 0;
    // accepted reads queue up as (address, count); the data comes back in order after a random latency
    reg [28:0] qa [0:63]; reg [7:0] qn [0:63]; integer qw = 0, qr = 0, lat = 0, left = 0; reg [28:0] ra;
    reg [63:0] dout_r = 0; reg dr_r = 0; assign s_dout = dout_r; assign s_dr = dr_r;
    always @(posedge clk) begin
        dr_r <= 0;
        if (s_rd && !s_busy) begin qa[qw & 63] = s_addr; qn[qw & 63] = s_bc; qw = qw + 1; end
        if (s_we && !s_busy) mem[s_addr[11:0]] <= s_din;
        if (left == 0 && qr != qw) begin ra = qa[qr & 63]; left = qn[qr & 63]; qr = qr + 1; lat = 3 + ($random & 31); end
        if (left != 0) begin
            if (lat != 0) lat = lat - 1;
            else if (($random & 7) != 0) begin dout_r <= mem[ra[11:0]]; dr_r <= 1; ra = ra + 1; left = left - 1; end
        end
    end

    // ---------------- master 0 (as ddr_link.v): writes to words 0-1023, reads of 1-8 words anywhere ----------------
    reg [63:0] shadow [0:4095]; initial for (i = 0; i < 4096; i = i + 1) shadow[i] = {32'hC0DE0000 | i, 32'h0BAD0000 | i};
    reg [28:0] ta0, ta1; reg [7:0] tb0;
    integer stale = 0;
    integer m0_left = 0, m0_done = 0, m0_wait = 0; reg [28:0] m0_next = 0; integer errors = 0;
    always @(posedge clk) begin
        if (!rst_n) begin m0_rd <= 0; m0_we <= 0; m0_left = 0; m0_wait = 300; end
        else if (m0_wait != 0) m0_wait = m0_wait - 1;
        else if (m0_we) begin if (!m0_busy) begin m0_we <= 0; shadow[m0_addr[11:0]] = m0_din; m0_done = m0_done + 1; end end
        else if (m0_rd) begin if (!m0_busy) m0_rd <= 0; end
        else if (m0_left == 0) begin
            if ($random & 1) begin
                m0_addr <= $random & 1023; m0_din <= {$random, $random}; m0_we <= 1;
            end else begin
                ta0 = $random & 4087; tb0 = 1 + ($random & 7);
                m0_addr <= ta0; m0_bc <= tb0; m0_rd <= 1; m0_left = tb0; m0_next = ta0;
            end
        end
        if (rst_n && m0_dr) begin
            if (m0_left == 0) stale = stale + 1;            // the rest of a burst it gave up at a reset: ignored, as the real masters do
            else begin
                if (m0_dout !== shadow[m0_next[11:0]]) begin errors = errors + 1; if (errors < 5) $display("ERROR: master 0 word %0d: %h, expected %h", m0_next, m0_dout, shadow[m0_next[11:0]]); end
                m0_next = m0_next + 1; m0_left = m0_left - 1; if (m0_left == 0) m0_done = m0_done + 1;
            end
        end
    end

    // ---------------- master 1 (as cover_ddr.v): bursts of 60 words from words 2048-4095 ----------------
    integer m1_left = 0, m1_done = 0, m1_wait = 0; reg [28:0] m1_next = 0;
    always @(posedge clk) begin
        if (!rst_n) begin m1_rd <= 0; m1_left = 0; m1_wait = 300; end
        else if (m1_wait != 0) m1_wait = m1_wait - 1;
        else if (m1_rd) begin if (!m1_busy) m1_rd <= 0; end
        else if (m1_left == 0 && ($random & 15) == 0) begin
            ta1 = 2048 + ($random & 1983);
            m1_addr <= ta1; m1_bc <= 60; m1_rd <= 1; m1_left = 60; m1_next = ta1;
        end
        if (rst_n && m1_dr) begin
            if (m1_left == 0) stale = stale + 1;            // the rest of a burst it gave up at a reset: ignored, as the real masters do
            else begin
                if (m1_dout !== shadow[m1_next[11:0]]) begin errors = errors + 1; if (errors < 5) $display("ERROR: master 1 word %0d: %h, expected %h", m1_next, m1_dout, shadow[m1_next[11:0]]); end
                m1_next = m1_next + 1; m1_left = m1_left - 1; if (m1_left == 0) m1_done = m1_done + 1;
            end
        end
    end

    // ---------------- the run: random resets, then a check that both keep going ----------------
    integer k, d0, d1, resets = 0;
    initial begin
        repeat (5) @(posedge clk); rst_n = 1;
        for (k = 0; k < 40; k = k + 1) begin
            repeat (2000 + ($random & 4095)) @(posedge clk);
            @(negedge clk) rst_n = 0; resets = resets + 1;
            repeat (3 + ($random & 7)) @(posedge clk);
            @(negedge clk) rst_n = 1;
        end
        d0 = m0_done; d1 = m1_done;
        repeat (20000) @(posedge clk);
        if (0) $display("state: g=%0d outs=%0d m0 rd=%0d we=%0d left=%0d wait=%0d; m1 rd=%0d left=%0d; q %0d/%0d model left %0d", dut.g, dut.outs, m0_rd, m0_we, m0_left, m0_wait, m1_rd, m1_left, qr, qw, left);
        $display("master 0: %0d transactions, master 1: %0d bursts, %0d resets (%0d words of abandoned bursts ignored); after the last reset: %0d / %0d more; %0d errors",
                 m0_done, m1_done, resets, stale, m0_done - d0, m1_done - d1, errors);
        if (errors == 0 && m0_done - d0 > 100 && m1_done - d1 > 20) $display("ALL PASS"); else $display("FAILED");
        $finish;
    end
endmodule
