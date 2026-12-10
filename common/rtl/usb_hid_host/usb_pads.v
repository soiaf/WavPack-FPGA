// usb_pads.v -- two USB gamepads on two low-speed USB ports (nand2mario's usb_hid_host, one per port, on a clock enable), their
// state as one 32-bit word in another clock domain. BSD, like common/ (usb_hid_host itself: Apache-2.0, LICENSE here).
// First user: the Tang standalone player (tang/m5 STANDALONE, 2026-11-13), whose STATUS frames carry the word to the BL616
// (m5_core AUX). Board-tested as tang/gamepad_test (both of the Console's USB-A ports, a generic SNES-style pad).
//
// clk_u: any clock that is a multiple of 12 MHz (DIV x 12 MHz); the hosts step on every DIV-th clock.
// Re-enumeration: a device present (D- not low for 1 ms: low speed) with no report for 1.5 s gets its host reset, which runs the whole
// enumeration again (gamepad_test: pads plugged in later were typed but never configured before the microcode's SET_ADDRESS
// wait was raised to 5 ms; this stays as a safety net).
// pads (clk domain): [9:0] port 1 buttons {start, select, Y, X, B, A, right, left, down, up}, [10] port 1 has a gamepad,
// [25:16] port 2 buttons, [26] port 2 has a gamepad; other bits 0. pads_ev: one clk pulse when the word changed (the word
// changes only at the end of a report or when a device comes or goes, and at most once per 2 ms).
module usb_pads #(
    parameter integer DIV = 5               // clk_u / 12 MHz
) (
    input  wire        clk_u,
    input  wire        rst_u_n,
    inout  wire        usb1_dp, inout wire usb1_dn,
    inout  wire        usb2_dp, inout wire usb2_dn,
    input  wire        clk,
    input  wire        rst_n,
    output reg  [31:0] pads,
    output reg         pads_ev
);
    reg [3:0] dv = 4'd0;
    wire      ce = (dv == 4'd0);
    always @(posedge clk_u) dv <= (dv == DIV - 1) ? 4'd0 : dv + 4'd1;

    reg  [4:0]  hr1 = 5'd0, hr2 = 5'd0;
    // each host's reset from a flip-flop of its own (board build 2026-11-13: the shared reset's route into the hosts' clock
    // enables missed 60 MHz by 0.06 ns)
    reg         hrst1 = 1'b0, hrst2 = 1'b0;
    always @(posedge clk_u) begin hrst1 <= rst_u_n && hr1 == 5'd0; hrst2 <= rst_u_n && hr2 == 5'd0; end
    reg  [24:0] q1 = 25'd0, q2 = 25'd0;
    localparam [24:0] QUIET = 25'd18000000;   // 1.5 s of 12 MHz enables
    wire [1:0]  typ1, typ2;
    wire        rep1, rep2;
    wire [9:0]  b1, b2;
    usb_hid_host u_h1 (
        .usbclk(clk_u), .usbce(ce), .usbrst_n(hrst1), .usb_dm(usb1_dn), .usb_dp(usb1_dp),
        .typ(typ1), .report(rep1), .conerr(),
        .key_modifiers(), .key1(), .key2(), .key3(), .key4(), .mouse_btn(), .mouse_dx(), .mouse_dy(),
        .game_l(b1[2]), .game_r(b1[3]), .game_u(b1[0]), .game_d(b1[1]), .game_a(b1[4]), .game_b(b1[5]),
        .game_x(b1[6]), .game_y(b1[7]), .game_sel(b1[8]), .game_sta(b1[9]), .dbg_hid_report(), .dbg_vidpid());
    usb_hid_host u_h2 (
        .usbclk(clk_u), .usbce(ce), .usbrst_n(hrst2), .usb_dm(usb2_dn), .usb_dp(usb2_dp),
        .typ(typ2), .report(rep2), .conerr(),
        .key_modifiers(), .key1(), .key2(), .key3(), .key4(), .mouse_btn(), .mouse_dx(), .mouse_dy(),
        .game_l(b2[2]), .game_r(b2[3]), .game_u(b2[0]), .game_d(b2[1]), .game_a(b2[4]), .game_b(b2[5]),
        .game_x(b2[6]), .game_y(b2[7]), .game_sel(b2[8]), .game_sta(b2[9]), .dbg_hid_report(), .dbg_vidpid());

    reg  [1:0]  dm_s = 2'b00;
    reg  [31:0] word = 32'd0, hold = 32'd0;
    reg         tgl = 1'b0;
    reg  [14:0] gap = 15'd0;
    // a gamepad: typed so by the host, and still on the line. usb_hid_host clears its type only when a configured device goes;
    // one pulled out during its enumeration would keep it (and in simulation the type starts unknown). On the line = D- not low
    // for 1 ms: D- is a data line, low for whole bits during every packet (board run 2026-11-13: the presence bit taken straight
    // from D- changed with every packet, and the STATUS frame sent at each change filled the uplink, so the BL616's sector
    // reads were starved: "could not be read", no card).
    reg  [13:0] lo1 = 14'd12000, lo2 = 14'd12000;   // enables with D- low in a row (to 12000 = 1 ms; starts 'off')
    wire        on1 = (lo1 < 14'd12000), on2 = (lo2 < 14'd12000);
    wire        g1 = (typ1 == 2'd3) && on1, g2 = (typ2 == 2'd3) && on2;
    always @(posedge clk_u) begin
        if (ce) begin
            dm_s <= {usb2_dn, usb1_dn};
            lo1 <= dm_s[0] ? 14'd0 : (on1 ? lo1 + 14'd1 : lo1);
            lo2 <= dm_s[1] ? 14'd0 : (on2 ? lo2 + 14'd1 : lo2);
            q1 <= (rep1 || !on1 || hr1 != 5'd0) ? 25'd0 : (q1 == QUIET ? 25'd0 : q1 + 25'd1);
            q2 <= (rep2 || !on2 || hr2 != 5'd0) ? 25'd0 : (q2 == QUIET ? 25'd0 : q2 + 25'd1);
            hr1 <= (q1 == QUIET) ? 5'd31 : (hr1 != 5'd0 ? hr1 - 5'd1 : 5'd0);
            hr2 <= (q2 == QUIET) ? 5'd31 : (hr2 != 5'd0 ? hr2 - 5'd1 : 5'd0);
            // the word: buttons taken at the end of a report; a port without a gamepad reads 0
            if (!g1) begin word[10:0] <= 11'd0; end
            else begin word[10] <= 1'b1; if (rep1) word[9:0] <= b1; end
            if (!g2) begin word[26:16] <= 11'd0; end
            else begin word[26] <= 1'b1; if (rep2) word[25:16] <= b2; end
        end
        // at most one change per 2 ms goes out (each one sends a STATUS frame: never more than ~500 a second, whatever happens)
        if (ce && gap != 15'd0) gap <= gap - 15'd1;
        if (word != hold && gap == 15'd0) begin hold <= word; tgl <= ~tgl; gap <= 15'd24000; end
        if (!rst_u_n) begin word <= 32'd0; hold <= 32'd0; lo1 <= 14'd12000; lo2 <= 14'd12000; end
    end
    // to clk: the toggle through two flops, then the held word (steady for far longer than this takes)
    (* ASYNC_REG = "TRUE" *) reg [2:0] ts = 3'b000;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin ts <= 3'b000; pads <= 32'd0; pads_ev <= 1'b0; end
        else begin
            ts <= {ts[1:0], tgl};
            pads_ev <= 1'b0;
            if (ts[2] != ts[1]) begin pads <= hold; pads_ev <= 1'b1; end
        end
endmodule
