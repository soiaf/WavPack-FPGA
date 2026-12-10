// SPDX-License-Identifier: BSD-3-Clause
// usb_pads_tb.v -- usb_pads' gamepad word against D- traffic (board run presence taken from D- changed with every
// packet and flooded the uplink with STATUS frames). Port 1: the host's type forced to "gamepad", D- toggling like packets
// (bits low and high, 1 ms frames) for 40 ms, then D- low (unplugged). Checks: the word says "gamepad" while traffic runs,
// only a couple of change events in all, and "no gamepad" after the unplug.
//   iverilog -g2012 -o t usb_pads_tb.v ../rtl/usb_hid_host/usb_pads.v ../rtl/usb_hid_host/usb_hid_host.v ../rtl/usb_hid_host/usb_hid_host_rom.v && vvp -n t
`timescale 1ns/1ps
module usb_pads_tb;
    reg clk_u = 0; always #8.333 clk_u = ~clk_u;      // 60 MHz
    reg clk = 0;   always #13.333 clk = ~clk;          // 37.5 MHz
    reg rst = 0;
    reg dm1 = 0;
    wire d1p, d1n, d2p, d2n;
    assign d1n = dm1;
    pulldown (d1p); pulldown (d2p); pulldown (d2n);
    wire [31:0] pads; wire ev;
    usb_pads #(.DIV(5)) dut (.clk_u(clk_u), .rst_u_n(rst), .usb1_dp(d1p), .usb1_dn(d1n), .usb2_dp(d2p), .usb2_dn(d2n),
                             .clk(clk), .rst_n(rst), .pads(pads), .pads_ev(ev));
    integer nev = 0, errors = 0, k, t;
    always @(posedge clk) if (ev) begin nev = nev + 1; $display("  %0t ns: pads %08x", $time, pads); end
    initial begin
        force dut.u_h1.typ = 2'd3; force dut.u_h2.typ = 2'd0;
        #200 rst = 1;
        // 40 ms of traffic: per 1 ms frame, a 100 us burst of bits (667 ns each) low or high at random, else idle (high)
        for (k = 0; k < 40; k = k + 1) begin
            dm1 = 1; #200;
            for (t = 0; t < 150; t = t + 1) begin dm1 = $random; #667; end
            dm1 = 1; #(1000000 - 200 - 150 * 667);
        end
        if (pads[10] !== 1'b1) begin errors = errors + 1; $display("ERROR: no gamepad during traffic"); end
        if (nev > 2) begin errors = errors + 1; $display("ERROR: %0d change events during traffic", nev); end
        dm1 = 0; #5000000;                               // unplugged: D- low
        if (pads[10] !== 1'b0) begin errors = errors + 1; $display("ERROR: gamepad still there after the unplug"); end
        $display("%0d events", nev);
        if (errors == 0) $display("ALL PASS"); else $display("SOME CHECKS FAILED (%0d)", errors);
        $finish;
    end
endmodule
