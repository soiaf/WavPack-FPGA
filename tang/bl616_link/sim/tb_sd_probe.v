// SPDX-License-Identifier: BSD-3-Clause
// tb_sd_probe.v -- sd_probe.v with a microSD card stand-in in SPI mode (answers CMD0 with 01 and CMD8 with 01 000001AA),
// then the status lines' characters as the pixel pipeline produces them.
//   iverilog -g2005 -o p sim/tb_sd_probe.v sd_probe.v font8x16.v && vvp -n p
`timescale 1ns/1ps
module tb_sd_probe;
    reg clk = 0; always #4.1667 clk = ~clk;          // 120 MHz
    reg clk_pix = 0; always #20 clk_pix = ~clk_pix;  // 25 MHz
    reg rst = 1, start = 0;
    wire sclk, mosi, cs;
    reg  miso = 1'b1;
    pulldown (sclk); pullup (mosi); pullup (cs);     // the card's 10K pull-ups (CLK: the FPGA's pull-down)
    reg [9:0] x = 0, y = 0;
    wire st_row, st_pix;
    sd_probe dut (.clk(clk), .rst(rst), .start(start), .sd_clk(sclk), .sd_cmd(mosi), .sd_d0(miso), .sd_d1(1'b1), .sd_d2(1'b1),
                  .sd_d3(cs), .sd_det(1'b0), .clk_pix(clk_pix), .x(x), .y(y), .st_row(st_row), .st_pix(st_pix));

    // the card: shifts in on rising SCK while CS low; after a command's 6 bytes it answers (mode 0: each bit set on the falling
    // edge before the rising edge that samples it), with one FF byte first
    reg [47:0] cmd = 0; integer nb = 0, bits = 0; reg [7:0] inb = 0;
    reg [63:0] out = {64{1'b1}}; reg active = 0;
    always @(posedge sclk) if (!cs) begin
        inb = {inb[6:0], mosi}; bits = bits + 1;
        if (bits == 8) begin
            bits = 0;
            if (!active && !(nb == 0 && inb[7:6] != 2'b01)) begin
                cmd = {cmd[39:0], inb}; nb = nb + 1;
                if (nb == 6) begin
                    nb = 0;
                    if (cmd[45:40] == 6'd0) begin out = {8'hFF, 8'h01, {48{1'b1}}}; active = 1; end
                    else if (cmd[45:40] == 6'd8) begin out = {8'hFF, 8'h01, 32'h000001AA, 16'hFFFF}; active = 1; end
                end
            end
        end
    end
    always @(negedge sclk) if (!cs && active) begin miso <= out[63]; out = {out[62:0], 1'b1}; end
    always @(posedge cs) begin nb = 0; bits = 0; active = 0; miso <= 1'b1; end

    // read back the status lines through the pixel pipeline: the characters (sd_probe's `ch`) at each column
    task show_row(input integer row);
        integer c; reg [8*80-1:0] line;
        begin
            line = 0;
            for (c = 0; c < 80; c = c + 1) begin
                @(negedge clk_pix); x = c * 8; y = row * 16;
                @(negedge clk_pix); @(negedge clk_pix);        // tc, then ch
                line = {line[8*79-1:0], dut.ch};
            end
            $display("row %0d: |%s|", row, line);
        end
    endtask

    initial begin
        #200 rst = 0;
        #100 @(posedge clk) start = 1; @(posedge clk) start = 0;
        wait (dut.ps == 4'd0 && dut.pcount == 8'd1);
        $display("res = %h (expected 01 01 000001AA), count %0d", dut.res, dut.pcount);
        repeat (20) @(posedge clk_pix);
        #100 @(posedge clk) start = 1; @(posedge clk) start = 0;
        wait (dut.ps == 4'd0 && dut.pcount == 8'd2);
        repeat (20) @(posedge clk_pix);
        show_row(0); show_row(1); show_row(2);
        if (dut.res !== 48'h0101000001AA) begin $display("FAIL"); $finish; end
        $display("PASS");
        $finish;
    end
endmodule
