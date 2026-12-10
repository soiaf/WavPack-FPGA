// SPDX-License-Identifier: BSD-3-Clause
// dsd_pcm_tb.v   runs dsd_pcm over the streams written by common/tools/dsd_pcmtv.c and compares every PCM word.
//   iverilog -g2005 -o tb.vvp common/sim/dsd_pcm_tb.v common/rtl/dsd/dsd_pcm.v common/rtl/dsd/dsd_pcm_rom.v ; vvp tb.vvp +tv=PREFIX [+stall]
`timescale 1ns/1ps
module dsd_pcm_tb;
    reg clk = 1'b0, rst_n = 1'b0;
    always #5 clk = ~clk;
    reg         init = 1'b0;
    reg  [2:0]  first;                  // bit 2: pre (DSD256)
    reg  [2:0]  count;
    wire        busy_init, in_ready, out_valid;
    wire [23:0] out_data;
    reg  [7:0]  dsd [0:4194303];
    reg  [31:0] nbytes, ptr, nwords, ocnt;
    reg         feeding = 1'b0, vgate = 1'b1, ogate = 1'b1, stall = 1'b0;
    wire        in_valid = feeding && (ptr < nbytes) && vgate;
    wire        out_ready = ogate;

    dsd_pcm dut (.clk(clk), .rst_n(rst_n), .init(init), .first_i(first[1:0]), .count_i(count), .pre_i(first[2]), .busy_init(busy_init),
                 .in_valid(in_valid), .in_data(dsd[ptr]), .in_ready(in_ready), .out_valid(out_valid), .out_data(out_data),
                 .out_ready(out_ready));

    integer fi, fe, c, k, nstr = 0, nerr = 0, serr, maxerr = 20;
    reg [31:0] t32, cyc;
    reg [23:0] e;
    reg [8*256-1:0] prefix;
    task rd32; input integer f; output [31:0] v; begin
        v[7:0] = $fgetc(f); v[15:8] = $fgetc(f); v[23:16] = $fgetc(f); v[31:24] = $fgetc(f);
    end endtask

    always @(posedge clk) begin
        if (in_valid && in_ready) ptr <= ptr + 1;
        vgate <= stall ? (($random & 7) != 0) : 1'b1;
        ogate <= stall ? (($random & 3) != 0) : 1'b1;
        if (feeding) cyc <= cyc + 1;
        if (out_valid && out_ready) begin
            e[7:0] = $fgetc(fe); e[15:8] = $fgetc(fe); e[23:16] = $fgetc(fe);
            if (e != out_data) begin
                serr = serr + 1;
                if (nerr + serr <= maxerr) $display("  stream %0d: word %0d is %06x, expected %06x", nstr, ocnt, out_data, e);
            end
            ocnt = ocnt + 1;
        end
    end

    initial begin
        if (!$value$plusargs("tv=%s", prefix)) begin $display("need +tv=PREFIX"); $finish; end
        stall = $test$plusargs("stall");
        fi = $fopen({prefix, ".in"}, "rb"); fe = $fopen({prefix, ".exp"}, "rb");
        if (fi == 0 || fe == 0) begin $display("cannot open %0s.in / .exp", prefix); $finish; end
        repeat (3) @(posedge clk); rst_n = 1'b1;
        c = $fgetc(fi);
        while (c == "S") begin
            first = $fgetc(fi); count = $fgetc(fi); rd32(fi, t32); nbytes = 2 * t32;
            for (k = 0; k < nbytes; k = k + 1) dsd[k] = $fgetc(fi);
            rd32(fe, nwords);
            ptr = 0; ocnt = 0; serr = 0;
            @(negedge clk); init = 1'b1; @(negedge clk); init = 1'b0;
            @(negedge clk); while (busy_init) @(negedge clk);
            cyc = 0; feeding = 1'b1;
            while (ptr < nbytes || ocnt < nwords || out_valid || dut.ps != 3'd1) begin
                @(negedge clk);
                if (cyc > 400 * nbytes + 10000) begin $display("  stream %0d: TIMEOUT (%0d of %0d words)", nstr, ocnt, nwords); $finish; end
            end
            feeding = 1'b0;
            if (ocnt != nwords) begin serr = serr + 1; $display("  stream %0d: %0d words, expected %0d", nstr, ocnt, nwords); end
            $write("stream %3d: first stage %0d, %0d stages, %7d frames -> %6d PCM frames, %5.1f clocks per DSD frame", nstr,
                   first, count, nbytes / 2, nwords / 2, cyc * 2.0 / nbytes);
            if (serr) $display("  MISMATCH"); else $display("");
            $fflush;
            nerr = nerr + serr; nstr = nstr + 1;
            if (nerr > maxerr) c = 0; else c = $fgetc(fi);
        end
        $write("%0d streams, %0d mismatches", nstr, nerr);
        if (stall) $write(" (with stalls)");
        $display("");
        if (nerr) $display("DSD PCM FAIL"); else $display("DSD PCM PASS");
        $finish;
    end
endmodule
