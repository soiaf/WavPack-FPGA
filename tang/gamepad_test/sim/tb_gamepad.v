// SPDX-License-Identifier: BSD-3-Clause
// tb_gamepad.v -- gamepad_test_top: the screen's text, read from gp_screen's character register over one frame, with the
// port values forced to known patterns (checks the template and every field); then released, with a low-speed device's D-
// pull-up on port 2 only (the line level fields, and the host left running).
//   iverilog -g2012 -DSIM_DVI -I. -o t sim/tb_gamepad.v ../bl616_link/sim/pll_sim.v gamepad_test_top.v gp_screen.v
//       ../bl616_link/font8x16.v ../bl616_link/dvi_tx.v ../../common/rtl/usb_hid_host/usb_hid_host.v
//       ../../common/rtl/usb_hid_host/usb_hid_host_rom.v && vvp -n t
`timescale 1ps/1ps
module tb_gamepad;
    reg sys_clk = 0; always #10000 sys_clk = ~sys_clk;
    wire u1p, u1n, u2p, u2n;
    pulldown (u1p); pulldown (u1n); pulldown (u2p);
    pullup (u2n);                                      // a low-speed device on the right port (pull-up on D-)
    wire cp, cn; wire [2:0] dp, dn;
    gamepad_test_top dut (.sys_clk(sys_clk), .usb1_dp(u1p), .usb1_dn(u1n), .usb2_dp(u2p), .usb2_dn(u2n),
                          .tmds_clk_p(cp), .tmds_clk_n(cn), .tmds_d_p(dp), .tmds_d_n(dn));
    reg [7:0] scr [0:15][0:79];
    reg [9:0] x1, y1, x2, y2;
    reg grab = 0;
    always @(posedge dut.clk_pix) begin
        x1 <= dut.x; y1 <= dut.y; x2 <= x1; y2 <= y1;
        if (grab && y2 < 256 && x2 < 640 && x2[2:0] == 3'd0) scr[y2[7:4]][x2[9:3]] <= dut.u_scr.ch;
    end
    reg [8*80-1:0] line;
    integer r, c, errors = 0;
    task show; begin
        for (r = 0; r < 16; r = r + 1) begin
            for (c = 0; c < 80; c = c + 1) line[8 * (79 - c) +: 8] = scr[r][c];
            $display("|%s|", line);
        end
    end endtask
    task frame; begin
        wait (dut.y == 10'd479); wait (dut.y == 10'd0); grab = 1; wait (dut.y == 10'd300); grab = 0;
    end endtask
    function [8*80-1:0] row(input integer rr); integer cc; begin
        for (cc = 0; cc < 80; cc = cc + 1) row[8 * (79 - cc) +: 8] = scr[rr][cc];
    end endfunction
    function has(input [8*80-1:0] l, input [8*40-1:0] s, input integer n);   // does line l hold the n-character string s?
        integer a, b; reg ok; begin
            has = 0;
            for (a = 0; a + n <= 80; a = a + 1) begin
                ok = 1;
                for (b = 0; b < n; b = b + 1) if (l[8 * (79 - a - b) +: 8] !== s[8 * (n - 1 - b) +: 8]) ok = 0;
                if (ok) has = 1;
            end
        end
    endfunction
    task chk(input integer rr, input [8*40-1:0] s, input integer n); begin
        if (!has(row(rr), s, n)) begin errors = errors + 1; $display("ERROR: row %0d lacks \"%0s\"", rr, s); end
    end endtask
    initial begin
        wait (dut.lock_v === 1'b1);
        force dut.u_scr.rep    = {64'h8877665544332211, 64'h0F007F7F7F7F0001};
        force dut.u_scr.vidpid = {32'hE5010810, 32'h00110079};
        force dut.u_scr.rcnt   = {16'h1234, 16'hABCD};
        force dut.u_scr.ecnt   = {16'h0002, 16'h0001};
        force dut.u_scr.rcnt2  = {16'h0005, 16'h0003};
        force dut.u_scr.typ    = {2'd1, 2'd3};
        force dut.u_scr.btn    = {10'b10_0000_0001, 10'b01_1001_0110};   // port 2: start, up; port 1: select, Y, A, left, down
        force dut.u_scr.secs   = 16'h0042;
        frame; frame; show;
        chk(1, "Running 0042 s", 14);
        chk(3, "Left USB-A port", 15);
        chk(4, "device: gamepad", 15); chk(4, "VID 0079  PID 0011", 18);
        chk(5, "reports: ABCD", 13); chk(5, "timeouts: 0001", 14); chk(5, "re-enumerations: 0003", 21);
        chk(6, "01 00 7F 7F 7F 7F 00 0F", 23);
        chk(7, "pad -DL-", 8); chk(7, "A B X Y A--Y", 12); chk(7, "select S  start -", 17);
        chk(9, "Right USB-A port", 16);
        chk(10, "device: keyboard", 16); chk(10, "VID 0810  PID E501", 18);
        chk(11, "reports: 1234", 13); chk(11, "timeouts: 0002", 14); chk(11, "re-enumerations: 0005", 21);
        chk(12, "11 22 33 44 55 66 77 88", 23);
        chk(13, "pad U---", 8); chk(13, "select -  start T", 17);
        release dut.u_scr.rep; release dut.u_scr.vidpid; release dut.u_scr.rcnt; release dut.u_scr.ecnt; release dut.u_scr.rcnt2; release dut.u_scr.typ;
        release dut.u_scr.btn; release dut.u_scr.secs;
        frame; frame; show;
        chk(4, "lines: D+ 0  D- 0", 17); chk(10, "lines: D+ 0  D- 1", 17);
        if (errors == 0) $display("ALL PASS"); else $display("SOME CHECKS FAILED (%0d)", errors);
        $finish;
    end
endmodule
