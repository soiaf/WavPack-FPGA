// SPDX-License-Identifier: BSD-3-Clause
`timescale 1ns/1ps
module audio_jack_tb;
    parameter JB = 4;   // JACK_BITS of the DUT (4 = ULX3S ladder, 1 = Edge Artix-7 single pin)
    reg clk = 0, rst_n = 0;
    always #22.14 clk = ~clk;                 // 22.58 MHz
    reg sample_req = 0; reg [31:0] left = 0, right = 0;
    reg [4:0] vol = 5'd0; reg tone_en = 0, active = 0;
    wire [3:0] dl, dr;
    audio_jack #(.FAMILY(44), .JACK_BITS(JB), .RAMP_TICKS(1)) dut (.clk(clk), .rst_n(rst_n), .sample_req(sample_req), .left(left), .right(right),
        .vol(vol), .tone_en(tone_en), .active(active), .dac_l(dl), .dac_r(dr));
    integer mode, i, n, f, cyc;
    real ph;
    reg signed [15:0] s;
    // log every change of nothing: log each 4th clock (one tick) after the capture start
    reg logon = 0;
    integer tdiv = 0;
    always @(posedge clk) begin
        tdiv <= (tdiv == 3) ? 0 : tdiv + 1;
        if (logon && tdiv == 3) begin if (JB == 1) $fwrite(f, "%0d %0d %0d %0d %0d %0d\n", dl, dr, dut.xin_l, dut.i1l, dut.i2l, dut.tdiv); else $fwrite(f, "%0d %0d\n", dl, dr); end
    end
    // sample strobe every 512 clocks (44.1 kHz)
    integer sc = 0;
    always @(posedge clk) begin
        sc <= (sc == 511) ? 0 : sc + 1;
        sample_req <= (sc == 511);
        if (sc == 511 && mode == 1) begin
            s = $rtoi(16384.0 * $sin(ph)); ph = ph + 6.283185307 * 1000.0 / 44100.0;   // half scale
            left <= {s, 16'd0}; right <= {s, 16'd0};
        end
    end
    initial begin
        if (!$value$plusargs("mode=%d", mode)) mode = 0;
        if (!$value$plusargs("vol=%d", vol)) vol = 0;
        ph = 0;
        f = $fopen("jack_codes.txt", "w");
        #200 rst_n = 1;
        repeat (4000) @(posedge clk);
        // idle: expect 0 / 0
        if (dl !== 0 || dr !== 0) $display("FAIL idle not zero %0d %0d", dl, dr);
        else $display("idle ok (dac=0)");
        active = (mode != 2); tone_en = (mode == 0);
        repeat (400000) @(posedge clk);          // ramp (32768 ticks*4 = 131k clocks) + settle
        logon = 1;
        repeat (22 * 22580) @(posedge clk);     // not exactly used; 22.58k clk = 1 ms -> 22 ms... extend below
        repeat (20 * 22580) @(posedge clk);
        logon = 0; $fclose(f);
        active = 0; tone_en = 0;
        repeat (400000) @(posedge clk);
        $display("after release dac=%0d %0d", dl, dr);
        $finish;
    end
endmodule
