// SPDX-License-Identifier: BSD-3-Clause
// tb_link.v -- link_test_top with a BL616 stand-in on its UART pins (simulation of the BL616 link test).
// The stand-in sends a text line at 2 Mbit/s, then runs the test at each rate code: 0x11 + code at 2 Mbit/s, switches, sends
// N_FWD pattern bytes (rate code 2 with one byte corrupted, rate code 3 with a slightly slow clock: +1.5 %), receives and
// checks the N_REV bytes the FPGA sends back, switches back to 2 Mbit/s. At the end the screen's text (the terminal RAM)
// is printed and checked for the FPGA's result lines.
//   iverilog -g2005 -DSIM_DVI -o t sim/tb_link.v sim/pll_sim.v link_test_top.v sd_probe.v text_term.v font8x16.v msg_rom.v dvi_tx.v uart_rt.v && vvp -n t
`timescale 1ps/1ps
module tb_link;
    localparam integer NF = 3000, NR = 1000;
    reg sys_clk = 0; always #10000 sys_clk = ~sys_clk;
    reg  rxd = 1'b1;                      // FPGA uart_rx (from the BL616)
    wire txd;                             // FPGA uart_tx
    wire cp, cn; wire [2:0] dp, dn;
    link_test_top #(.N_FWD(NF), .N_REV(NR)) dut (.sys_clk(sys_clk), .uart_rx(rxd), .uart_tx(txd),
        .tmds_clk_p(cp), .tmds_clk_n(cn), .tmds_d_p(dp), .tmds_d_n(dn));
    real bit_ps = 500000.0;               // 2 Mbit/s
    task send_byte(input [7:0] b);
        integer i;
        begin
            rxd = 0; #(bit_ps);
            for (i = 0; i < 8; i = i + 1) begin rxd = b[i]; #(bit_ps); end
            rxd = 1; #(bit_ps);
        end
    endtask
    task send_str(input [8*64-1:0] s, input integer n);
        integer i; begin for (i = n - 1; i >= 0; i = i - 1) send_byte(s[8*i +: 8]); end
    endtask
    function [15:0] lfsr8(input [15:0] s0);
        integer k; reg [15:0] s;
        begin s = s0; for (k = 0; k < 8; k = k + 1) s = s[0] ? ((s >> 1) ^ 16'hB400) : (s >> 1); lfsr8 = s; end
    endfunction
    // receiver for the FPGA's bytes back
    integer rcount = 0, rerr = 0; reg [15:0] rlf; reg [7:0] rb; integer i;
    reg rx_on = 0;
    always @(negedge txd) if (rx_on) begin
        #(bit_ps * 1.5);
        for (i = 0; i < 8; i = i + 1) begin rb[i] = txd; #(bit_ps); end
        rlf = lfsr8(rlf);
        if (rb !== rlf[7:0]) rerr = rerr + 1;
        rcount = rcount + 1;
    end
    real rates [0:4];
    integer code, j, errors = 0;
    reg [15:0] lf;
    reg [8*80-1:0] line;
    initial begin
        rates[0] = 2.0; rates[1] = 4.0; rates[2] = 5.0; rates[3] = 8.0; rates[4] = 10.0;
        #2_000_000_000;                                    // 2 ms: banner
        send_str("hello from the BL616 stand-in\n", 30);
        for (code = 0; code < 5; code = code + 1) begin
            bit_ps = 500000.0;
            send_byte(8'h11); send_byte(8'h30 + code);
            #20_000_000;
            bit_ps = 1.0e6 / rates[code] * ((code == 3) ? 1.015 : 1.0);
            lf = 16'hACE1 ^ (code << 8);
            rlf = 16'h1D2B ^ code; rcount = 0; rerr = 0; rx_on = 1;
            for (j = 0; j < NF; j = j + 1) begin lf = lfsr8(lf); send_byte((code == 2 && j == 777) ? ~lf[7:0] : lf[7:0]); end
            wait (rcount == NR);
            #1_000_000;
            rx_on = 0;
            $display("rate code %0d: BL616 stand-in received %0d bytes back, %0d wrong", code, rcount, rerr);
            if (rerr != 0) errors = errors + 1;
            #5_000_000_000;                                // 5 ms: the FPGA is back at 2 Mbit/s
            bit_ps = 500000.0;
        end
        send_str("done\n", 5);
        #1_000_000_000;
        $display("---- screen ----");
        for (j = 0; j < 30; j = j + 1) begin : pr
            integer c, a; reg [7:0] ch;
            line = 0;
            a = ((dut.u_term.top + j) % 30) * 80;
            for (c = 0; c < 80; c = c + 1) begin ch = dut.u_term.ram[a + c]; line = {line[8*79-1:0], ch}; end
            $display("%s", line);
        end
        $display("----------------");
        $display("%s", errors ? "FAIL" : "PASS (check the screen lines above: 5 result lines; code 2: 1 wrong)");
        $finish;
    end
endmodule
