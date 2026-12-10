// SPDX-License-Identifier: BSD-3-Clause
`timescale 1ns/1ps
// uart_soak_tb.v   Simulation of uart_soak_top.v: a model PC sends pseudo-random bytes back to back (with a baud error of PPM)
// and checks the echo; then the right button switches to the next rate and the test repeats.
//   iverilog -g2005 -s uart_soak_tb -o soak.vvp edge_a7/uart_soak_tb.v edge_a7/uart_soak_top.v edge_a7/clocks_a7.v edge_a7/sim_prims_a7.v
//            edge_a7/btn_polarity.v uart_cdc_bridge.v async_fifo.v uart.v      then: vvp soak.vvp [+ppm=20000]
module uart_soak_tb;
    reg clk = 0; always #10 clk = ~clk;
    reg [4:0] btn = 5'b00000;
    wire [15:0] led; reg pc_tx = 1'b1; wire pc_rx;
    uart_soak_top #(.BTN_LEARN_LOG2(6), .DB_LOG2(6), .HOLD_LOG2(6)) dut (.clk_50mhz(clk), .btn(btn), .led(led), .seg_an(), .uart_rx(pc_tx), .uart_tx(pc_rx));

    integer ppm = 0, NB = 3000, rate_i, i, errs = 0, total_errs = 0, nrx;
    real bit_ns;
    reg [7:0] sent [0:65535];
    reg [31:0] x;
    task send_byte(input [7:0] b); integer k; begin
        pc_tx = 0; #(bit_ns); for (k = 0; k < 8; k = k + 1) begin pc_tx = b[k]; #(bit_ns); end pc_tx = 1; #(bit_ns); end endtask
    // receiver: samples at mid-bit with the PC's (possibly wrong) rate, like a real UART
    reg [7:0] rb; integer rk;
    initial nrx = 0;
    always @(negedge pc_rx) if (bit_ns > 0) begin
        #(bit_ns * 1.5); for (rk = 0; rk < 8; rk = rk + 1) begin rb[rk] = pc_rx; #(bit_ns); end
        if (pc_rx !== 1'b1) begin $display("  framing error on byte %0d", nrx); errs = errs + 1; end
        if (rb !== sent[nrx]) begin if (errs < 5) $display("  byte %0d: got %02x expected %02x", nrx, rb, sent[nrx]); errs = errs + 1; end
        nrx = nrx + 1;
    end
    initial begin
        if (!$value$plusargs("ppm=%d", ppm)) ppm = 0;
        if (!$value$plusargs("n=%d", NB)) NB = 3000;
        bit_ns = 0;
        wait (led[15] == 1'b0); #1000;
        for (rate_i = 0; rate_i < 4; rate_i = rate_i + 1) begin
            bit_ns = 1.0e9 / (rate_i == 0 ? 12.0e6 : rate_i == 1 ? 8.0e6 : rate_i == 2 ? 6.0e6 : 3.0e6) * (1.0 + ppm / 1.0e6);
            errs = 0; nrx = 0; x = 32'h12345678 + rate_i;
            if (led[3:0] !== (4'b0001 << rate_i)) begin $display("FAIL: rate LEDs %b", led[3:0]); total_errs = total_errs + 1; end
            for (i = 0; i < NB; i = i + 1) begin x = x ^ (x << 13); x = x ^ (x >> 17); x = x ^ (x << 5); sent[i] = x[18:11]; send_byte(x[18:11]); end
            #(bit_ns * 40);
            wait (nrx == NB || $time > 0 && 0); #(bit_ns * 20);
            $display("rate %0d (%.3f ns/bit, %0d ppm): sent %0d, echoed %0d, errors %0d, LEDs %b", rate_i, bit_ns, ppm, NB, nrx, errs, led[8:0]);
            if (nrx != NB || errs != 0 || led[7:4] != 0) total_errs = total_errs + 1;
            bit_ns = 0;
            if (rate_i < 3) begin
                btn[2] = 1; #20000; btn[2] = 0;     // next rate
                wait (led[3:0] == (4'b0010 << rate_i)); wait (led[15] == 1'b0); #2000;
            end
        end
        if (total_errs) $display("SOAK TB FAIL"); else $display("SOAK TB PASS");
        $finish;
    end
    initial begin #400_000_000; $display("TIMEOUT (echoed %0d)", nrx); $finish; end
endmodule
