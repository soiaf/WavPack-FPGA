// SPDX-License-Identifier: BSD-3-Clause
// tb_ddc_edid.v -- ddc_edid.v against an I2C EEPROM model at 0x50 (256 bytes, sequential read, an optional clock stretch) on
// open-drain lines with pull-ups: every byte read back through the STATUS window, both pin orders (+swap: SCL on ddc_b, so the
// first try fails and the second uses the other order), a hot-plug re-read, and a screen without EDID (no ACK: retries).
//   iverilog -g2012 -o t sim/tb_ddc_edid.v ddc_edid.v && vvp -n t [+swap] [+absent]
`timescale 1ns/1ps
module tb_ddc_edid;
    reg clk = 0; always #10 clk = ~clk;
    reg rst_n = 0, hpd = 1;
    tri1 a, b;                                   // the pins (pulled up)
    wire scl = $test$plusargs("swap") ? b : a;
    wire sda = $test$plusargs("swap") ? a : b;
    reg  sda_drv = 0;                            // the EEPROM pulls SDA low
    reg  scl_drv = 0;                            // ... and stretches SCL
    assign (strong0, highz1) a = $test$plusargs("swap") ? (sda_drv ? 1'b0 : 1'bz) : (scl_drv ? 1'b0 : 1'bz);
    assign (strong0, highz1) b = $test$plusargs("swap") ? (scl_drv ? 1'b0 : 1'bz) : (sda_drv ? 1'b0 : 1'bz);
    wire [31:0] win;
    ddc_edid #(.CLK_HZ(3_200_000), .STEP(40), .T_START(2000), .T_2S(20000)) dut (.clk(clk), .rst_n(rst_n), .ddc_a(a), .ddc_b(b),
              .hpd(hpd), .hdmi_div(2'd1), .win(win));
    // ---- the EEPROM ----
    reg [7:0] mem [0:255];
    integer i, errors = 0, reads = 0;
    reg [7:0] ptr = 0, sh; integer bitc; reg addr_ok, rd_mode, first;
    wire present = !$test$plusargs("absent");
    initial for (i = 0; i < 256; i = i + 1) mem[i] = (i * 37 + 11) & 255;
    // START / STOP detection
    reg active = 0;
    always @(negedge sda) if (scl === 1'b1) begin active = 1; bitc = -1; first = 1; end   // (-1: the START's own SCL fall comes next)
    always @(posedge sda) if (scl === 1'b1) begin active = 0; sda_drv = 0; end
    // byte shifting on SCL edges
    always @(posedge scl) if (active) begin
        if (bitc >= 0 && bitc < 8 && (first || !rd_mode)) sh = {sh[6:0], sda};
        else if (bitc == 8 && rd_mode && !first) begin if (sda !== 1'b0) active = 0; end       // master NACK: done
    end
    always @(negedge scl) if (active) begin
        if (bitc == 7) begin                                     // the byte is in: ACK it (or not)
            if (first) begin
                addr_ok = present && (sh[7:1] == 7'h50); rd_mode = sh[0];
                sda_drv = addr_ok; first = 0;
                if (!addr_ok) active = 0;
                if (addr_ok && rd_mode) reads = reads + 1;
            end else if (!rd_mode) begin ptr = sh; sda_drv = 1; end
            else sda_drv = 0;
            bitc = 8;
        end else if (bitc == 8) begin                            // after the ACK bit
            bitc = 0;
            if (rd_mode && addr_ok) begin sh = mem[ptr]; ptr = ptr + 1; sda_drv = !sh[7]; end else sda_drv = 0;
            if ($test$plusargs("stretch")) begin scl_drv = 1; #3000 scl_drv = 0; end
        end else begin
            bitc = bitc + 1;
            if (!first && rd_mode && addr_ok && bitc < 8) sda_drv = !sh[7 - bitc]; else if (first || !rd_mode || !addr_ok) sda_drv = 0;
        end
    end
    // ---- collect the window ----
    reg [7:0] got [0:255]; reg [127:0] seen; integer k, g0;
    task collect(input integer gen_min); begin
        seen = 0;
        while (seen !== {128{1'b1}}) begin
            @(posedge clk);
            if (win[31] && win[26:24] >= gen_min) begin got[win[23:16]] = win[15:8]; got[win[23:16] + 1] = win[7:0]; seen[win[23:17]] = 1'b1; end
        end
        for (k = 0; k < 256; k = k + 1) if (got[k] !== mem[k]) begin errors = errors + 1; if (errors < 5) $display("ERROR: byte %0d %02x, want %02x", k, got[k], mem[k]); end
    end endtask
    initial begin
        #200 rst_n = 1;
        if ($test$plusargs("absent")) begin
            #30_000_000;                                       // 30 ms: a few tries, never valid
            if (win[31]) begin errors = errors + 1; $display("ERROR: valid without a screen"); end
            $display("no EDID: flags %02x after 30 ms", win[31:24]);
        end else begin
            collect(1);
            $display("read 1: flags %02x (swap %0d, div %0d, gen %0d), %0d read transactions", win[31:24], win[29], win[28:27], win[26:24], reads);
            if (win[29] !== ($test$plusargs("swap") ? 1'b1 : 1'b0)) begin errors = errors + 1; $display("ERROR: pin order"); end
            if (win[28:27] !== 2'd1 || win[30] !== 1'b1) begin errors = errors + 1; $display("ERROR: flags"); end
            // a new screen: different bytes, hot plug low then high
            for (i = 0; i < 256; i = i + 1) mem[i] = (i * 91 + 5) & 255;
            hpd = 0; #100_000;
            if (win[31]) begin errors = errors + 1; $display("ERROR: still valid while unplugged"); end
            hpd = 1;
            collect(2);
            $display("read 2 (after hot plug): flags %02x, gen %0d", win[31:24], win[26:24]);
        end
        if (errors == 0) $display("ALL PASS"); else $display("SOME CHECKS FAILED (%0d)", errors);
        $finish;
    end
endmodule
