// SPDX-License-Identifier: BSD-3-Clause
// dsd_core_tb.v   runs dsd_core over the vectors written by common/tools/dsd_tv.c and compares every output byte, the result code,
// mode, multiplier and CRC; reports clocks per block against the C model's estimate.
//   iverilog -g2005 -o tb.vvp common/sim/dsd_core_tb.v common/rtl/dsd/dsd_core.v common/rtl/dsd/dsd_hfilt.v
//   vvp tb.vvp +tv=PREFIX [+stall]          (+stall: random gaps on the input and random back-pressure on the output)
`timescale 1ns/1ps
module dsd_core_tb;
    reg clk = 1'b0, rst_n = 1'b0;
    always #5 clk = ~clk;

    reg         start = 1'b0;
    reg  [20:0] frames;
    reg         mono;
    reg  [31:0] hcrc;
    reg  [23:0] plen;
    wire        busy, in_ready, out_valid, done;
    wire [7:0]  out_data, mode_o, mult_o;
    wire [1:0]  result;
    wire [31:0] crc_o, cycles_o;
    reg  [7:0]  pay [0:4194303];
    reg  [23:0] ptr;
    reg         feeding = 1'b0, vgate = 1'b1, ogate = 1'b1, stall = 1'b0;
    wire        in_valid = feeding && (ptr < plen) && vgate;
    wire [7:0]  in_data = pay[ptr];
    wire        out_ready = ogate;

    dsd_core dut (.clk(clk), .rst_n(rst_n), .start(start), .frames_i(frames), .mono_i(mono), .hdr_crc_i(hcrc), .plen_i(plen),
                  .busy(busy), .in_valid(in_valid), .in_data(in_data), .in_ready(in_ready), .out_valid(out_valid),
                  .out_data(out_data), .out_ready(out_ready), .done(done), .result(result), .mode_o(mode_o), .mult_o(mult_o),
                  .crc_o(crc_o), .cycles_o(cycles_o));

    integer fi, fe, c, k, nblk = 0, nerr = 0, blk_err, ocnt, erc, emode, eml, maxerr = 20;
    reg [31:0] ecrc, mclk, t32;
    reg [63:0] tot_cyc = 0, tot_mclk = 0, tot_bytes = 0;
    reg [8*256-1:0] prefix;

    task rd32; input integer f; output [31:0] v; begin
        v[7:0] = $fgetc(f); v[15:8] = $fgetc(f); v[23:16] = $fgetc(f); v[31:24] = $fgetc(f);
    end endtask

    always @(posedge clk) begin
        if (in_valid && in_ready) ptr <= ptr + 24'd1;
        vgate <= stall ? (($random & 7) != 0) : 1'b1;
        ogate <= stall ? (($random & 3) != 0) : 1'b1;
        if (out_valid && out_ready) begin
            c = $fgetc(fe);
            if (c != out_data) begin
                blk_err = blk_err + 1;
                if (nerr + blk_err <= maxerr) $display("  block %0d: output byte %0d is %02x, expected %02x", nblk, ocnt, out_data, c);
            end
            ocnt = ocnt + 1;
        end
    end

    initial begin
        if (!$value$plusargs("tv=%s", prefix)) begin $display("need +tv=PREFIX"); $finish; end
        stall = $test$plusargs("stall");
        fi = $fopen({prefix, ".in"}, "rb"); fe = $fopen({prefix, ".exp"}, "rb");
        if (fi == 0 || fe == 0) begin $display("cannot open %0s.in / .exp", prefix); $finish; end
        repeat (5) @(posedge clk); rst_n = 1'b1; repeat (2) @(posedge clk);
        c = $fgetc(fi);
        while (c == "B") begin
            rd32(fi, t32); frames = t32[20:0]; mono = $fgetc(fi); rd32(fi, hcrc); rd32(fi, t32); plen = t32[23:0];
            for (k = 0; k < plen; k = k + 1) pay[k] = $fgetc(fi);
            erc = $fgetc(fe); emode = $fgetc(fe); eml = $fgetc(fe); rd32(fe, ecrc);
            ptr = 0; ocnt = 0; blk_err = 0;
            @(negedge clk); start = 1'b1; feeding = 1'b1;
            @(negedge clk); start = 1'b0;
            while (!done) begin
                @(negedge clk);
                if (cycles_o > 400 * frames + 200000) begin $display("  block %0d: TIMEOUT", nblk); $finish; end
            end
            feeding = 1'b0;
            rd32(fe, mclk);
            if (ocnt != 2 * frames) begin blk_err = blk_err + 1; $display("  block %0d: %0d output bytes, expected %0d", nblk, ocnt, 2 * frames); end
            if (ptr != plen) begin blk_err = blk_err + 1; $display("  block %0d: took %0d payload bytes of %0d", nblk, ptr, plen); end
            if (result != erc || mode_o != emode || mult_o != eml || crc_o != ecrc) begin
                blk_err = blk_err + 1;
                $display("  block %0d: result %0d mode %0d mult %0d crc %08x, expected %0d %0d %0d %08x", nblk, result, mode_o, mult_o,
                         crc_o, erc, emode, eml, ecrc);
            end
            $write("block %4d: %7d frames ", nblk, frames);
            if (mono) $write("mono  "); else $write("stereo");
            $write(" mode %3d result %0d  %9d clocks  %6.2f clk/B  (model %6.2f)", emode, erc, cycles_o, cycles_o / (2.0 * frames),
                   mclk / (2.0 * frames));
            if (blk_err) $display("  MISMATCH"); else $display("");
            $fflush;
            if (erc == 0) begin tot_cyc = tot_cyc + cycles_o; tot_mclk = tot_mclk + mclk; tot_bytes = tot_bytes + 2 * frames; end
            nerr = nerr + blk_err; nblk = nblk + 1;
            if (nerr > maxerr) begin $display("too many errors"); c = 0; end
            else c = $fgetc(fi);
        end
        $write("%0d blocks, %0d mismatches", nblk, nerr);
        if (stall) $write(" (with stalls)");
        $display("; good blocks: %.2f clocks per output byte (model %.2f)", tot_cyc * 1.0 / (tot_bytes ? tot_bytes : 1),
                 tot_mclk * 1.0 / (tot_bytes ? tot_bytes : 1));
        if (nerr) $display("DSD CORE FAIL"); else $display("DSD CORE PASS");
        $finish;
    end
endmodule
