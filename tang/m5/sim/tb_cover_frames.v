// SPDX-License-Identifier: BSD-3-Clause
// tb_cover_frames.v -- cover_frames.v: IMAGE frames (show, rows, hide) in the byte stream among other frames; the picture read
// back at the screen positions (doubled, at (384, 48)), and nothing outside it or while hidden.
//   iverilog -g2012 -o t sim/tb_cover_frames.v cover_frames.v && vvp -n t
`timescale 1ns/1ps
module tb_cover_frames;
    reg clk = 0; always #13 clk = ~clk;
    reg pclk = 0; always #20 pclk = ~pclk;
    reg rst_n = 0; reg v = 0; reg [7:0] d = 0;
    reg [9:0] x = 0, y = 0;
    wire on; wire [15:0] rgb;
    wire [1:0] hm;
    cover_frames dut (.clk(clk), .rst_n(rst_n), .in_valid(v), .in_data(d), .clk_pix(pclk), .x(x), .y(y), .on(on), .rgb(rgb), .hmode(hm));
    task byte_(input [7:0] b); begin @(posedge clk); v <= 1; d <= b; @(posedge clk); v <= 0; end endtask
    reg [7:0] pl [0:300];
    task frame(input [7:0] typ, input integer n); integer i; begin
        byte_(8'hA5); byte_(typ); byte_(0); byte_(0); byte_(n[7:0]); byte_(n[15:8]);
        for (i = 0; i < n; i = i + 1) byte_(pl[i]);
        byte_(8'h12); byte_(8'h34);
    end endtask
    function [15:0] pix(input integer r, input integer c); pix = r * 256 + c + 16'h0101; endfunction
    integer r, c, errors = 0, k;
    initial begin
        #100 rst_n = 1;
        pl[0] = 8'h41; pl[1] = 8'hA5; pl[2] = 8'h0B; frame(8'h0A, 3);           // a TEXT frame with A5 0B inside
        for (r = 0; r < 120; r = r + 1) begin
            pl[0] = 2; pl[1] = r;
            for (c = 0; c < 120; c = c + 1) begin pl[2 + 2 * c] = pix(r, c) & 8'hFF; pl[3 + 2 * c] = pix(r, c) >> 8; end
            frame(8'h0B, 242);
            if (r == 60) begin pl[0] = 8'h00; pl[1] = 8'h11; frame(8'h02, 2); end  // another frame in between
        end
        pl[0] = 1; frame(8'h0B, 1);                                               // show
        repeat (10) @(posedge pclk);
        for (k = 0; k < 400; k = k + 1) begin                                    // sample points
            r = $urandom % 300; c = $urandom % 700;
            @(posedge pclk); x <= c; y <= r;
            repeat (4) @(posedge pclk);                                            // (on / rgb follow x / y by 3 clocks; held)
            if (c >= 384 && c < 624 && r >= 48 && r < 288) begin
                if (!on || rgb !== pix((r - 48) / 2, (c - 384) / 2)) begin errors = errors + 1; if (errors < 5) $display("ERROR at %0d,%0d: on %b rgb %04x want %04x", c, r, on, rgb, pix((r - 48) / 2, (c - 384) / 2)); end
            end else if (on) begin errors = errors + 1; if (errors < 5) $display("ERROR: on outside at %0d,%0d", c, r); end
        end
        pl[0] = 0; frame(8'h0B, 1);                                               // hide
        repeat (10) @(posedge pclk); x <= 400; y <= 100; repeat (5) @(posedge pclk);
        if (on) begin errors = errors + 1; $display("ERROR: still shown after hide"); end
        if (hm !== 2'd0) begin errors = errors + 1; $display("ERROR: HDMI mode not 0 at start"); end
        pl[0] = 3; pl[1] = 2; frame(8'h0B, 2); repeat (5) @(posedge clk);                 // HDMI output: DVI
        if (hm !== 2'd2) begin errors = errors + 1; $display("ERROR: HDMI mode %0d, not 2", hm); end
        pl[0] = 3; pl[1] = 9; frame(8'h0B, 2); repeat (5) @(posedge clk);                 // out of range: back to 0
        if (hm !== 2'd0) begin errors = errors + 1; $display("ERROR: HDMI mode %0d, not 0", hm); end
        if (errors == 0) $display("ALL PASS"); else $display("SOME CHECKS FAILED (%0d)", errors);
        $finish;
    end
endmodule
