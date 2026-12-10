// SPDX-License-Identifier: BSD-3-Clause
`timescale 1ns/1ps
// sdram_sweep_tb.v -- simulation of sdram_sweep_top.v: decodes its UART text and checks the sweep runs to "#E".
// The zero-delay sdram_model gives an idealised window; on the board the window comes from the real I/O and chip delays.
// iverilog -g2005 -s sdram_sweep_tb -o sw.vvp sdram_sweep_tb.v sdram_sweep_top.v btn_polarity.v sim_prims_a7.v ../sdram_ctrl.v ../sdram_model.v ../uart.v
module sdram_sweep_tb;
    parameter MAIN75 = 0;   // 1: the 75 MHz sweep (iverilog -Psdram_sweep_tb.MAIN75=1)
    reg clk = 1'b0; always #10 clk = ~clk;
    reg [4:0] btn = 5'b11110;
    wire [15:0] led; wire txd;
    wire [15:0] sdram_d; wire [12:0] sdram_a; wire [1:0] sdram_dqm, sdram_ba; wire sdram_csn, sdram_wen, sdram_rasn, sdram_casn, sdram_cke, sdram_clk;
    sdram_sweep_top #(.BTN_LEARN_LOG2(8), .WORDS_LOG2(6), .BAUD(1_500_000), .INIT_WAIT(100), .LOCK_WAIT(100), .MAIN75(MAIN75)) dut (
        .clk_50mhz(clk), .btn(btn), .led(led), .uart_rx(1'b1), .uart_tx(txd),
        .sdram_d(sdram_d), .sdram_a(sdram_a), .sdram_dqm(sdram_dqm), .sdram_ba(sdram_ba), .sdram_csn(sdram_csn), .sdram_wen(sdram_wen),
        .sdram_rasn(sdram_rasn), .sdram_casn(sdram_casn), .sdram_cke(sdram_cke), .sdram_clk(sdram_clk));
    sdram_model #(.MEM_AW(23)) u_m (.sd_clk(sdram_clk), .sd_cs(sdram_csn), .sd_ras(sdram_rasn), .sd_cas(sdram_casn), .sd_we(sdram_wen),
        .sd_ba(sdram_ba), .sd_addr(sdram_a), .sd_dqm(sdram_dqm), .sd_data(sdram_d));
    // UART receiver, 1.5 Mbaud
    localparam real BIT = 666.6667;
    integer f, i; reg [7:0] b;
    initial begin
        f = $fopen("sweep_sim.txt", "w");
        #3000 btn[0] = 1'b1;
        forever begin
            @(negedge txd); #(BIT * 1.5);
            for (i = 0; i < 8; i = i + 1) begin b[i] = txd; #(BIT); end
            $write("%c", b); $fwrite(f, "%c", b);
        end
    end
    // at the start of every point, measure the chip-clock delay against the main clock and compare with p x 1/8 VCO period
    localparam real TVCO = 20.0 / 12.0, PER = (MAIN75 ? 8.0 : 16.0) * 20.0 / 12.0;
    integer ph_bad = 0, ph_n = 0; real t0, t1, d, want;
    always @(posedge dut.start_s[2] or negedge dut.start_s[2]) if (dut.eng_rst_n) begin
        @(posedge dut.clk); t0 = $realtime; @(posedge dut.clk_sd); t1 = $realtime;
        d = t1 - t0; while (d >= PER - 0.001) d = d - PER;
        want = dut.pt * TVCO / 8.0; while (want >= PER - 0.001) want = want - PER;
        ph_n = ph_n + 1;
        if (d - want > 0.002 || want - d > 0.002) begin ph_bad = ph_bad + 1; $display("PHASE ERROR point %0d: chip clock %.3f ns after main clock, expected %.3f", dut.pt, d, want); end
    end
    initial begin
        wait (led[2]); #20000; $fclose(f);
        $display("phase check: %0d points measured, %0d wrong", ph_n, ph_bad);
        $display("sweep done: any point passed=%0d, model errors %0d", led[3], u_m.errs);
        $finish;
    end
    initial begin #2_000_000_000; $display("TIMEOUT"); $finish; end
endmodule
