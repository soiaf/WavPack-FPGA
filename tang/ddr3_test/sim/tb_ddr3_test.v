// SPDX-License-Identifier: BSD-3-Clause
`timescale 1ns/1ps
module tb;
    reg sys_clk = 0; always #10 sys_clk = ~sys_clk;
    wire tx, led; wire [31:0] dq; wire [3:0] dqs, dqsn;
    tang_ddr3_test_top #(.HOLD_S(0), .NB_LOG2(10)) dut (.sys_clk(sys_clk), .uart_tx(tx), .led(led),
        .ddr_addr(), .ddr_bank(), .ddr_cs(), .ddr_ras(), .ddr_cas(), .ddr_we(), .ddr_ck(), .ddr_ck_n(), .ddr_cke(), .ddr_odt(),
        .ddr_reset_n(), .ddr_dm(), .ddr_dq(dq), .ddr_dqs(dqs), .ddr_dqs_n(dqsn));
    // shorten the 56 ms wait after calibration
    initial begin wait (dut.calib); force dut.wait_n[22] = 1'b1; #100 release dut.wait_n[22]; end
    initial begin
        wait (dut.pass == 16'd3);
        $display("ref_ack pulses %0d, timeouts %0d, requests while busy %0d, most pending %0d", dut.ack_n, dut.rf_tmo, dut.u_ddr3.rf_busy_errs, dut.rf_maxp);
        $display("3 passes: errors %0d (expect 3: one planted bad burst per pass), first bad burst %0d (expect 100)", dut.errs, dut.first_bad);
        if (dut.errs == 3 && dut.first_bad == 100 && (dut.USER_REFRESH == 0 ? dut.ack_n == 0 : dut.ack_n > 0) && dut.rf_tmo == 0 && dut.u_ddr3.rf_busy_errs == 0) $display("PASS"); else $display("FAIL");
        $finish;
    end
    initial begin #20_000_000; $display("TIMEOUT"); $finish; end
endmodule
