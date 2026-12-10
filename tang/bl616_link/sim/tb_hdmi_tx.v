// SPDX-License-Identifier: BSD-3-Clause
// tb_hdmi_tx.v -- hdmi_tx.v with an I2S source on its own audio clock (i2s_tx_ce: a sample counter in the left channel, its
// inverse in the right) through i2s_rx; writes every TMDS character with the pixel's position for sim/check_hdmi.py.
// Plusargs: +fam48 (49.152 MHz audio clock, else 45.1584), +div=N (ce every N audio clocks: 4 = 44.1 / 48 kHz, 2, 1),
// +switch (after 1 frame: ce every 2), +dvi (hdmi_en = 0), +frames=N (default 3). Output: hdmi_chars.txt.
//   iverilog -g2012 -DSIM_DVI -o t sim/tb_hdmi_tx.v hdmi_tx.v dvi_tx.v ../../common/rtl/i2s_tx_ce.v && vvp -n t +frames=3
`timescale 1ps/1ps
module tb_hdmi_tx;
    reg clk = 0, clka = 0;
    always #20000 clk = ~clk;                         // 25.000 MHz
    integer ha;                                       // half period of the audio clock (ps)
    initial ha = $test$plusargs("fam48") ? 10173 : 11072;   // 49.152 / 45.1584 MHz (rounded: the checker uses the real period)
    always #(ha) clka = ~clka;
    integer div = 4, frames = 3, f;
    initial begin
        if (!$value$plusargs("div=%d", div)) div = 4;
        if (!$value$plusargs("frames=%d", frames)) frames = 3;
    end
    // ---- audio ----
    reg [7:0] dc = 0; reg ce = 0; reg [31:0] n = 0; reg [3:0] ar = 0;
    always @(posedge clka) if (!ar[3]) ar <= ar + 1;
    always @(posedge clka) begin dc <= (dc + 1 >= div) ? 0 : dc + 1; ce <= (dc == 0); end
    wire req, bck, lrck, din;
    reg  [31:0] L = 0, R = 0;
    always @(posedge clka) if (req) begin n <= n + 1; L <= {n[23:0] + 24'd1, 8'h00}; R <= {~(n[23:0] + 24'd1), 8'h00}; end
    i2s_tx_ce u_i2s (.clk(clka), .rst_n(ar[3]), .ce(ce), .left(L), .right(R), .sample_req(req), .bck(bck), .lrck(lrck), .sdata(din));
    wire [47:0] lr; wire tg;
    i2s_rx u_rx (.clk(clka), .bck(bck), .lrck(lrck), .din(din), .lr(lr), .tgl(tg));
    // ---- video ----
    wire [9:0] x, y; wire de, hs, vs;
    dvi_timing u_t (.clk(clk), .x(x), .y(y), .de(de), .hs(hs), .vs(vs));
    wire [9:0] q0, q1, q2; wire [2:0] rate; wire [19:0] cts; wire [15:0] ovf;
    reg hdmi_en = 1;
    initial if ($test$plusargs("dvi")) hdmi_en = 0;
    hdmi_tx u (.clk(clk), .hdmi_en(hdmi_en), .aud_en(1'b1), .x(x), .y(y), .de(de), .hs(hs), .vs(vs), .r(x[7:0]), .g(y[7:0]), .b(x[7:0] ^ y[7:0]),
               .aud(lr), .aud_tgl(tg), .q0(q0), .q1(q1), .q2(q2), .rate(rate), .cts(cts), .n_ovf(ovf));
    reg [9:0] x1, y1, x2, y2; reg hs1, vs1, hs2, vs2;
    always @(posedge clk) begin x1 <= x; y1 <= y; x2 <= x1; y2 <= y1; hs1 <= hs; vs1 <= vs; hs2 <= hs1; vs2 <= vs1; end
    integer fr = 0;
    initial begin
        f = $fopen("hdmi_chars.txt", "w");
        $fdisplay(f, "# ha %0d div %0d", ha, div);
        // start at a frame boundary after the audio side settled (the rate meter needs 128 samples)
        wait (x == 799 && y == 524); @(posedge clk); @(posedge clk);
        while (fr < frames) begin
            @(posedge clk); #1;
            $fdisplay(f, "%0d %0d %0d %0d %03x %03x %03x", x2, y2, hs2, vs2, q0, q1, q2);
            if (x2 == 799 && y2 == 524) begin
                fr = fr + 1;
                $fdisplay(f, "# frame %0d rate %0d cts %0d ovf %0d", fr, rate, cts, ovf);
                if (fr == 1 && $test$plusargs("switch")) div = 2;
            end
        end
        $fclose(f); $finish;
    end
endmodule
