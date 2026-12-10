// SPDX-License-Identifier: BSD-3-Clause
`timescale 1ns/1ps
// gbpk_src48_tb.v   the 48 kHz converter (gbpk_src48.v) against its integer model (gamebub/pack/src48/src48.c), bit for bit
//BSD. +vec=FILE: src48_test --vec's events: "R fam n" a new rate, "P l r" an input frame (24-bit hex),
// "T l r" a 48 kHz tick and the output the model made (16-bit hex). Input frames that follow a tick in the file are pushed
// while the converter is still working on it (as in the core, where frames come at any time); the next tick waits for it.
module gbpk_src48_tb;
    reg clk = 1'b0;
    always #6.667 clk = ~clk;
    reg rst_n = 1'b0, rate_set = 1'b0, fam48 = 1'b0, in_valid = 1'b0, tick = 1'b0;
    reg [4:0] nm1 = 5'd0;
    reg [23:0] in_l = 0, in_r = 0;
    wire out_valid, busy, running;
    wire [15:0] out_l, out_r, restarts;
    gbpk_src48 dut (.clk(clk), .rst_n(rst_n), .rate_set(rate_set), .fam48(fam48), .nm1(nm1), .in_valid(in_valid), .in_l(in_l),
                    .in_r(in_r), .tick(tick), .out_valid(out_valid), .out_l(out_l), .out_r(out_r), .busy(busy), .running(running),
                    .restarts(restarts));
    integer fd, rc, a, b, nt = 0, np = 0, errors = 0, pend = 0, maxbusy = 0, bc = 0;
    reg [7:0] c;
    reg [15:0] el, er;
    reg [8*256-1:0] fname;
    // the outputs, checked as they come (one tick at a time)
    always @(posedge clk) begin
        if (busy) bc <= bc + 1; else begin if (bc > maxbusy) maxbusy <= bc; bc <= 0; end
        if (out_valid) begin
            if (!pend) begin errors = errors + 1; $display("ERROR: an output without a tick"); end
            else if (out_l !== el || out_r !== er) begin
                errors = errors + 1;
                if (errors < 10) $display("ERROR: tick %0d: %04x %04x, the model %04x %04x", nt, out_l, out_r, el, er);
            end
            pend = 0;
        end
    end
    initial begin
        if (!$value$plusargs("vec=%s", fname)) begin $display("need +vec="); $finish; end
        fd = $fopen(fname, "r");
        repeat (5) @(posedge clk); rst_n = 1'b1; repeat (300) @(posedge clk);
        while (!$feof(fd)) begin
            rc = $fscanf(fd, "%c %h %h\n", c, a, b);
            if (rc == 3) begin
                if (c == "R") begin
                    wait (!pend); @(posedge clk); #1 rate_set = 1'b1; fam48 = a; nm1 = b - 1; @(posedge clk); #1 rate_set = 1'b0;
                end else if (c == "P") begin
                    @(posedge clk); #1 in_valid = 1'b1; in_l = a; in_r = b; @(posedge clk); #1 in_valid = 1'b0;
                    np = np + 1;
                end else if (c == "T") begin
                    while (pend || busy) @(posedge clk);
                    @(posedge clk); #1 el = a; er = b; pend = 1; tick = 1'b1; nt = nt + 1; @(posedge clk); #1 tick = 1'b0;
                end
            end
        end
        while (pend) @(posedge clk);
        $display("  %0d ticks, %0d input frames; longest tick %0d clocks (of 1562 at 75 MHz); restarts %0d", nt, np, maxbusy, restarts);
        if (errors == 0 && nt > 0) $display("SRC48 BIT-EXACT: PASS"); else $display("SRC48: FAIL (%0d errors)", errors);
        $finish;
    end
endmodule
