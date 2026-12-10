// SPDX-License-Identifier: BSD-3-Clause
// tb_hdmi_audio_test.v -- the whole test build (behavioural PLLs): writes the HDMI characters for ../../bl616_link/sim/check_hdmi.py
// (--tone), and the screen's first rows as text from the template and fields (a look at what the screen shows).
//   iverilog -g2012 -DSIM_DVI -I. -o t sim/tb_hdmi_audio_test.v ../bl616_link/sim/clkdiv_sim.v ../bl616_link/sim/pll_sim.v ../m5/sim/pll_sim.v
//       hdmi_audio_test_top.v ha_screen.v ../bl616_link/hdmi_tx.v ../bl616_link/dvi_tx.v ../bl616_link/font8x16.v
//       ../m5/clk_mux_gf.v ../tone_test/tone_gen.v ../../common/rtl/i2s_tx_ce.v && vvp -n t +frames=3
`timescale 1ps/1ps
module tb_hdmi_audio_test;
    reg sys_clk = 0; always #10000 sys_clk = ~sys_clk;
    reg key0 = 1, key1 = 1;
    wire tcp, tcn; wire [2:0] tdp, tdn; wire m0, l0, b0, d0, m1, l1, b1, d1;
    hdmi_audio_test_top u (.sys_clk(sys_clk), .key0(key0), .key1(key1), .tmds_clk_p(tcp), .tmds_clk_n(tcn), .tmds_d_p(tdp), .tmds_d_n(tdn),
        .i2s_mclk(m0), .i2s_lrck(l0), .i2s_bck(b0), .i2s_din(d0), .i2s1_mclk(m1), .i2s1_lrck(l1), .i2s1_bck(b1), .i2s1_din(d1));
    integer frames = 3, fr = 0, f, k;
    reg [9:0] x4, y4, x5, y5; reg hs4, vs4, hs5, vs5;
    always @(posedge u.clk_pix) begin
        x4 <= u.x3; y4 <= u.y3; x5 <= x4; y5 <= y4; hs4 <= u.hs_d[2]; vs4 <= u.vs_d[2]; hs5 <= hs4; vs5 <= vs4;
    end
    initial begin
        if (!$value$plusargs("frames=%d", frames)) frames = 3;
        f = $fopen("hdmi_chars.txt", "w");
        $fdisplay(f, "# ha 11071 div 4");
        wait (u.vr[7]);
        repeat (2) begin wait (u.x3 == 799 && u.y3 == 524); @(posedge u.clk_pix); end   // the rate meter settles in the first frame
        @(posedge u.clk_pix); @(posedge u.clk_pix);
        while (fr < frames) begin
            @(posedge u.clk_pix); #1;
            $fdisplay(f, "%0d %0d %0d %0d %03x %03x %03x", x5, y5, hs5, vs5, u.q0, u.q1, u.q2);
            if (x5 == 799 && y5 == 524) begin fr = fr + 1; $fdisplay(f, "# frame %0d rate %0d cts %0d ovf %0d", fr, u.m_rate, u.m_cts, u.m_ovf); end
        end
        $fclose(f);
        $display("measured: rate %0d CTS %0d (shown %h) lost %0d", u.m_rate, u.m_cts, u.u_scr.bcd_q, u.m_ovf);
        $finish;
    end
endmodule
