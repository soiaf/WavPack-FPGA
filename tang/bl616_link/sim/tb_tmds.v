// SPDX-License-Identifier: BSD-3-Clause
// tb_tmds.v -- tmds_enc against the DVI 1.0 decoder rule, and its running disparity (DC balance), over random data and
// control periods.   iverilog -o t sim/tb_tmds.v dvi_tx.v && vvp -n t
`timescale 1ns/1ps
module tb_tmds;
    reg clk = 0; always #5 clk = ~clk;
    reg [7:0] d = 0; reg de = 0, c0 = 0, c1 = 0;
    wire [9:0] q;
    tmds_enc u (.clk(clk), .d(d), .c0(c0), .c1(c1), .de(de), .q(q));
    reg [7:0] dp; reg dep, c0p, c1p; reg [7:0] dec, w; integer i, n, err = 0, disp = 0, maxd = 0, ones;
    initial begin
        for (n = 0; n < 200000; n = n + 1) begin
            @(negedge clk);
            d = $random; de = (n % 50) > 8; c0 = $random; c1 = $random; dp = d; dep = de; c0p = c0; c1p = c1;
            @(posedge clk); #1;
            if (n > 0) begin
                if (dep) begin
                    w = q[9] ? ~q[7:0] : q[7:0];
                    dec[0] = w[0];
                    for (i = 1; i < 8; i = i + 1) dec[i] = q[8] ? (w[i] ^ w[i-1]) : ~(w[i] ^ w[i-1]);
                    if (dec !== dp) err = err + 1;
                    ones = 0; for (i = 0; i < 10; i = i + 1) ones = ones + q[i];
                    disp = disp + 2 * ones - 10;
                    if (disp > maxd) maxd = disp; if (-disp > maxd) maxd = -disp;
                end else begin
                    disp = 0;
                    if (q !== (({c1p, c0p} == 2'b00) ? 10'b1101010100 : ({c1p, c0p} == 2'b01) ? 10'b0010101011 :
                               ({c1p, c0p} == 2'b10) ? 10'b0101010100 : 10'b1010101011)) err = err + 1;
                end
            end
        end
        $display("tmds: %0d errors, largest running disparity %0d bits: %s", err, maxd, (err == 0 && maxd <= 20) ? "PASS" : "FAIL");
        $finish;
    end
endmodule
