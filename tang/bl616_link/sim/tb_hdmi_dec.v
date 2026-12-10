// SPDX-License-Identifier: BSD-3-Clause
// tb_hdmi_dec.v -- hdmi_dec.v: a stream at one rate (+p=audio clocks per frame, +fam48, +mask=screen rates) of two tones (left
// +fa Hz, right +fb Hz, 24-bit, -1 dBFS and -6 dBFS), the chosen divider, and every output sample written to hdmi_dec_out.txt for
// sim/check_hdmi_dec.py (bit-exact against a model of the filter, the output rate, the tones' levels).
//   iverilog -g2012 -o t sim/tb_hdmi_dec.v hdmi_dec.v && vvp -n t +p=256 +mask=7 +n=6000
`timescale 1ns/1ps
module tb_hdmi_dec;
    reg clk = 0; always #10.17 clk = ~clk;
    integer p = 512, mask = 127, n = 4000, fa = 1000, fb = 30000, f, i, cnt = 0, nout = 0;
    reg fam = 0;
    real fs, ph_a = 0, ph_b = 0;
    reg [47:0] lr = 0; reg tgl = 0;
    wire [47:0] o; wire ot; wire [1:0] div;
    reg  [6:0] m7;
    hdmi_dec dut (.clk(clk), .fam(fam), .mask(m7), .in_lr(lr), .in_tgl(tgl), .out_lr(o), .out_tgl(ot), .div(div));
    reg ot_d = 0;
    function [23:0] s24(input real v); integer k; begin k = $rtoi(v * 8388607.0); s24 = k[23:0]; end endfunction
    initial begin
        if ($test$plusargs("fam48")) fam = 1;
        void'($value$plusargs("p=%d", p)); void'($value$plusargs("mask=%d", mask)); void'($value$plusargs("n=%d", n));
        void'($value$plusargs("fa=%d", fa)); void'($value$plusargs("fb=%d", fb));
        m7 = mask[6:0];
        fs = (fam ? 49152000.0 : 45158400.0) / p;
        f = $fopen("hdmi_dec_out.txt", "w");
        $fdisplay(f, "# p %0d fam %0d mask %0d fa %0d fb %0d fs %f", p, fam, mask, fa, fb, fs);
        for (i = 0; i < n; i = i + 1) begin
            repeat (p) @(posedge clk);
            lr <= {s24(0.891 * $sin(ph_a)), s24(0.5 * $sin(ph_b))};
            $fdisplay(f, "i %0d %0d", $signed(s24(0.891 * $sin(ph_a))), $signed(s24(0.5 * $sin(ph_b))));
            ph_a = ph_a + 2.0 * 3.14159265358979 * fa / fs; ph_b = ph_b + 2.0 * 3.14159265358979 * fb / fs;
            tgl <= ~tgl;
        end
        repeat (2000) @(posedge clk);
        $fdisplay(f, "# div %0d outputs %0d", div, nout);
        $fclose(f); $finish;
    end
    always @(posedge clk) begin
        ot_d <= ot;
        if (ot != ot_d) begin nout = nout + 1; $fdisplay(f, "o %0d %0d %0d", $signed(o[47:24]), $signed(o[23:0]), div); end
    end
endmodule
