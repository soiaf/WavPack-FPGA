// SPDX-License-Identifier: BSD-3-Clause
// gamepad_test_top.v -- Tang Console 138K, test 4 of the standalone player: the two USB-A ports, which go straight to FPGA pins,
// read by a soft low-speed USB host (usb_hid_host, nand2mario, Apache-2.0: common/rtl/usb_hid_host/), one per port. The HDMI
// screen shows for each port: the device type, its VID / PID, the D+ / D- line levels, reports and connection errors counted,
// the last 8-byte report in hex, and the buttons as usb_hid_host decodes them. No BL616 involved. BSD, like common/.
// Pins (TangCore's Console constraints, "usb1 is on the left"): usb1 D+ H13, D- G13; usb2 D+ M15, D- M16.
module gamepad_test_top (
    input  wire       sys_clk,              // 50 MHz (V22)
    inout  wire       usb1_dp, inout wire usb1_dn,
    inout  wire       usb2_dp, inout wire usb2_dn,
    output wire       tmds_clk_p, output wire tmds_clk_n,
    output wire [2:0] tmds_d_p,   output wire [2:0] tmds_d_n
);
    // ---------------- clocks: 12 MHz for USB (VCO 1200 / 100), 125 / 25 MHz for the screen ----------------
    wire clk_usb, lock_u, clk_5x, clk_pix, lock_v;
    pll_link #(.MDIV(24), .ODIV0(100)) u_pll_u (.clkin(sys_clk), .clkout0(clk_usb), .clkout1(), .lock(lock_u));
    pll_link #(.MDIV(20), .ODIV0(8), .ODIV1(40), .EN1("TRUE")) u_pll_v (.clkin(sys_clk), .clkout0(clk_5x), .clkout1(clk_pix),
                                                                  .lock(lock_v));
    reg [7:0] rs = 8'd0;                    // reset for ~20 us after the PLL locks
    always @(posedge clk_usb or negedge lock_u) if (!lock_u) rs <= 8'd0; else if (!rs[7]) rs <= rs + 8'd1;
    wire rst_n = rs[7];
    // Re-enumeration (board runs): a pad plugged in while the test ran was found (D- high, type 'gamepad') but no
    // reports followed, so its enumeration had not completed (most likely SET_ADDRESS: the microcode now waits 5 ms after it
    // instead of 1 ms, firmware/ukp.s). Here: a device present (D- high) with no report for 1.5 s gets that port's host reset
    // (31 clocks), which starts the enumeration afresh, bus reset included. (A device that NAKs while nothing changes, such as
    // a keyboard, would be re-enumerated every 1.5 s; this pad reports at every poll, about 100 per second.)
    reg  [4:0]  hr1 = 5'd0, hr2 = 5'd0;
    reg  [24:0] q1 = 25'd0, q2 = 25'd0;     // clocks since the last report (12 MHz)
    wire       host1_rst_n = rst_n && hr1 == 5'd0;
    wire       host2_rst_n = rst_n && hr2 == 5'd0;
    localparam [24:0] QUIET = 25'd18000000;  // 1.5 s

    // ---------------- the two hosts ----------------
    wire [1:0]  typ [0:1];
    wire [1:0]  rep_ev, conerr;
    wire [63:0] hid [0:1];
    wire [31:0] vp [0:1];
    wire [9:0] bt0, bt1;
    usb_hid_host u_host1 (
        .usbclk(clk_usb), .usbce(1'b1), .usbrst_n(host1_rst_n), .usb_dm(usb1_dn), .usb_dp(usb1_dp),
        .typ(typ[0]), .report(rep_ev[0]), .conerr(conerr[0]),
        .key_modifiers(), .key1(), .key2(), .key3(), .key4(), .mouse_btn(), .mouse_dx(), .mouse_dy(),
        .game_l(bt0[2]), .game_r(bt0[3]), .game_u(bt0[0]), .game_d(bt0[1]), .game_a(bt0[4]), .game_b(bt0[5]),
        .game_x(bt0[6]), .game_y(bt0[7]), .game_sel(bt0[8]), .game_sta(bt0[9]), .dbg_hid_report(hid[0]), .dbg_vidpid(vp[0]));
    usb_hid_host u_host2 (
        .usbclk(clk_usb), .usbce(1'b1), .usbrst_n(host2_rst_n), .usb_dm(usb2_dn), .usb_dp(usb2_dp),
        .typ(typ[1]), .report(rep_ev[1]), .conerr(conerr[1]),
        .key_modifiers(), .key1(), .key2(), .key3(), .key4(), .mouse_btn(), .mouse_dx(), .mouse_dy(),
        .game_l(bt1[2]), .game_r(bt1[3]), .game_u(bt1[0]), .game_d(bt1[1]), .game_a(bt1[4]), .game_b(bt1[5]),
        .game_x(bt1[6]), .game_y(bt1[7]), .game_sel(bt1[8]), .game_sta(bt1[9]), .dbg_hid_report(hid[1]), .dbg_vidpid(vp[1]));

    // the line levels as the pins read them (inputs; usb_hid_host drives them only while it sends)
    reg [1:0] dp_s = 2'b00, dm_s = 2'b00;
    always @(posedge clk_usb) begin dp_s <= {usb2_dp, usb1_dp}; dm_s <= {usb2_dn, usb1_dn}; end

    // counters (USB clock)
    reg [15:0] rc [0:1], ec [0:1], re [0:1];
    reg [1:0]  ce_d = 2'b00;
    reg [23:0] tick = 24'd0;
    reg [15:0] secs = 16'd0;
    integer k;
    always @(posedge clk_usb) begin
        if (!rst_n) begin rc[0] <= 16'd0; rc[1] <= 16'd0; ec[0] <= 16'd0; ec[1] <= 16'd0; end
        else for (k = 0; k < 2; k = k + 1) begin
            if (rep_ev[k]) rc[k] <= rc[k] + 16'd1;
            if (conerr[k] && !ce_d[k]) ec[k] <= ec[k] + 16'd1;
        end
        ce_d <= conerr;
        // re-enumeration watchdog (see above)
        q1 <= (rep_ev[0] || !dm_s[0] || hr1 != 5'd0) ? 25'd0 : (q1 == QUIET ? 25'd0 : q1 + 25'd1);
        q2 <= (rep_ev[1] || !dm_s[1] || hr2 != 5'd0) ? 25'd0 : (q2 == QUIET ? 25'd0 : q2 + 25'd1);
        hr1 <= (rst_n && q1 == QUIET) ? 5'd31 : (hr1 != 5'd0 ? hr1 - 5'd1 : 5'd0);
        hr2 <= (rst_n && q2 == QUIET) ? 5'd31 : (hr2 != 5'd0 ? hr2 - 5'd1 : 5'd0);
        if (!rst_n) begin re[0] <= 16'd0; re[1] <= 16'd0; end
        else begin if (q1 == QUIET) re[0] <= re[0] + 16'd1; if (q2 == QUIET) re[1] <= re[1] + 16'd1; end
        if (tick == 24'd11999999) begin tick <= 24'd0; secs <= secs + 16'd1; end else tick <= tick + 24'd1;
    end

    // ---------------- screen ----------------
    wire [9:0] x, y;
    wire       de, hs, vs, trow, tpix, thi;
    dvi_timing u_tim (.clk(clk_pix), .x(x), .y(y), .de(de), .hs(hs), .vs(vs));
    reg  [2:0] de_d = 3'd0, hs_d = 3'b111, vs_d = 3'b111;
    always @(posedge clk_pix) begin de_d <= {de_d[1:0], de}; hs_d <= {hs_d[1:0], hs}; vs_d <= {vs_d[1:0], vs}; end
    gp_screen u_scr (.clk_pix(clk_pix), .x(x), .y(y),
        .rep({hid[1], hid[0]}), .vidpid({vp[1], vp[0]}), .rcnt({rc[1], rc[0]}), .ecnt({ec[1], ec[0]}), .rcnt2({re[1], re[0]}), .typ({typ[1], typ[0]}),
        .dp(dp_s), .dm(dm_s), .btn({bt1, bt0}), .secs(secs), .txt_row(trow), .txt_pix(tpix), .hi_pix(thi));
    // light grey on dark blue; a pressed button's letter in yellow
    wire [7:0] r = (trow && tpix) ? (thi ? 8'hFF : 8'hF0) : 8'h00;
    wire [7:0] g = (trow && tpix) ? (thi ? 8'hE0 : 8'hF0) : 8'h18;
    wire [7:0] b = (trow && tpix) ? (thi ? 8'h20 : 8'hF0) : 8'h50;
    dvi_out u_dvi (.clk_pix(clk_pix), .clk_5x(clk_5x), .rst(!lock_v), .r(r), .g(g), .b(b), .de(de_d[2]), .hs(hs_d[2]),
                   .vs(vs_d[2]), .tmds_clk_p(tmds_clk_p), .tmds_clk_n(tmds_clk_n), .tmds_d_p(tmds_d_p), .tmds_d_n(tmds_d_n));
endmodule
