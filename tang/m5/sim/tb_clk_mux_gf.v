// SPDX-License-Identifier: BSD-3-Clause
// tb_clk_mux_gf.v -- clk_mux_gf: switch back and forth at random times between 45.139 and 49.167 MHz clocks; no high or low
// phase of the output may be shorter than the shorter of the two clocks' half periods. Prints PASS / FAIL.
`timescale 1ps/1ps
module tb_clk_mux_gf;
    reg c0 = 0, c1 = 0, sel = 0;
    always #11077 c0 = ~c0;
    always #10169 c1 = ~c1;
    wire co;
    clk_mux_gf dut (.clk0(c0), .clk1(c1), .sel(sel), .clk_out(co));
    realtime t_last = 0, mn_hi = 1e12, mn_lo = 1e12;
    integer edges = 0, sw = 0, k;
    always @(co) begin
        if ($realtime > 1000000) begin
            if (co == 1'b0 && ($realtime - t_last) < mn_hi) mn_hi = $realtime - t_last;
            if (co == 1'b1 && ($realtime - t_last) < mn_lo) mn_lo = $realtime - t_last;
        end
        t_last = $realtime; edges = edges + 1;
    end
    initial begin
        for (k = 0; k < 400; k = k + 1) begin
            #(500000 + ($urandom % 997) * 113);
            sel = ~sel; sw = sw + 1;
        end
        #2000000;
        $display("switches %0d, edges %0d, shortest high %0.0f ps, shortest low %0.0f ps (half periods 11077 / 10169)", sw, edges, mn_hi, mn_lo);
        if (mn_hi >= 10169 && mn_lo >= 10169) $display("PASS"); else $display("FAIL");
        $finish;
    end
endmodule
