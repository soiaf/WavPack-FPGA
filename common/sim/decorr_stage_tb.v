// SPDX-License-Identifier: BSD-3-Clause
`timescale 1ns/1ps
// decorr_stage_tb.v -- a 16-stage chain of decorr_stage against decorr_stage_vec.c's vectors.
//   iverilog -g2005 -o t.vvp common/sim/decorr_stage_tb.v common/rtl/core/decorr_stage.v && vvp t.vvp +vec=vec.hex
// Per case: write every stage's configuration, load, feed the frames (one per slot when the random gap allows: bubbles are
// tested too), compare every output frame (a, b, ca, cb) and, after a commit, every stage's end state (fields 2..19).
module decorr_stage_tb;
    reg clk = 0, rst_n = 0;
    always #5 clk = ~clk;
    reg [31:0] vec [0:4194303];
    reg [1023:0] vf;
    integer p = 0, ncase = 0, errors = 0, nt, mono, cross, F, s, f, k, cfgbase, inbase, expbase, stbase, nout, seed = 7;

    reg [1:0] ph = 0;
    reg clr = 0, load = 0, commit = 0, cfg_we = 0; reg [4:0] cfg_field; reg [31:0] cfg_data; reg [15:0] cfg_sel = 0;
    reg fv = 0; reg [31:0] fa, fb, fca, fcb;
    wire [16:0] v; wire [31:0] a [0:16], b [0:16], ca [0:16], cb [0:16]; wire [15:0] cbusy;
    assign v[0] = fv; assign a[0] = fa; assign b[0] = fb; assign ca[0] = fca; assign cb[0] = fcb;
    genvar g;
    generate for (g = 0; g < 16; g = g + 1) begin : st
        decorr_stage u (.clk(clk), .rst_n(rst_n), .ph(ph), .clr(clr), .en(g < nt), .mono(mono[0]), .cross_en(cross[0]),
            .cfg_we(cfg_we && cfg_sel[g]), .cfg_field(cfg_field), .cfg_data(cfg_data), .load(load), .commit(commit), .cbusy(cbusy[g]),
            .in_v(v[g]), .in_a(a[g]), .in_b(b[g]), .in_ca(ca[g]), .in_cb(cb[g]),
            .out_v(v[g + 1]), .out_a(a[g + 1]), .out_b(b[g + 1]), .out_ca(ca[g + 1]), .out_cb(cb[g + 1]));
    end endgenerate

    always @(posedge clk) ph <= ph + 2'd1;
    // output collector: the last stage's frame is valid from ph 0 of the slot after it was written
    always @(posedge clk) if (ph == 2'd0 && v[16] && rst_n && !clr) begin
        if (nout < F) begin
            if (a[16] !== vec[expbase + 4 * nout] || b[16] !== vec[expbase + 4 * nout + 1] ||
                ca[16] !== vec[expbase + 4 * nout + 2] || cb[16] !== vec[expbase + 4 * nout + 3]) begin
                if (errors < 20) $display("ERROR case %0d (nt %0d mono %0d cross %0d) frame %0d: %08x %08x %08x %08x, expected %08x %08x %08x %08x",
                    ncase, nt, mono, cross, nout, a[16], b[16], ca[16], cb[16], vec[expbase + 4 * nout], vec[expbase + 4 * nout + 1],
                    vec[expbase + 4 * nout + 2], vec[expbase + 4 * nout + 3]);
                errors = errors + 1;
            end
        end else begin
            if (errors < 20) $display("ERROR case %0d: extra output frame", ncase);
            errors = errors + 1;
        end
        nout = nout + 1;
    end

    task slot_wait; begin @(negedge clk); while (ph != 2'd3) @(negedge clk); end endtask   // returns in the last clock of a slot
    integer gap;
    initial begin
        if (!$value$plusargs("vec=%s", vf)) vf = "vec.hex";
        $readmemh(vf, vec);
        #22 rst_n = 1;
        while (vec[p] !== 32'hffffffff) begin
            nt = vec[p]; mono = vec[p + 1]; cross = vec[p + 2]; F = vec[p + 3];
            cfgbase = p + 4; inbase = cfgbase + 16 * 20; expbase = inbase + 4 * F; stbase = expbase + 4 * F;
            p = stbase + 16 * 18;
            // configuration
            for (s = 0; s < 16; s = s + 1) for (k = 0; k < 20; k = k + 1) begin
                @(negedge clk); cfg_we = 1; cfg_sel = 16'd1 << s; cfg_field = k; cfg_data = vec[cfgbase + 20 * s + k];
            end
            @(negedge clk); cfg_we = 0; clr = 1; load = 1;
            @(negedge clk); clr = 0; load = 0;
            while (cbusy != 0) @(negedge clk);
            nout = 0;
            // frames: presented to stage 0 at the last clock of a slot, so it latches them at the next ph 0
            for (f = 0; f < F; f = f + 1) begin
                gap = $random(seed) & 3;
                while (gap == 3) begin slot_wait; fv = 0; gap = $random(seed) & 3; end
                slot_wait;
                fv = 1; fa = vec[inbase + 4 * f]; fb = vec[inbase + 4 * f + 1]; fca = vec[inbase + 4 * f + 2]; fcb = vec[inbase + 4 * f + 3];
            end
            slot_wait; fv = 0;
            for (k = 0; k < 20; k = k + 1) slot_wait;
            if (nout != F) begin $display("ERROR case %0d: %0d output frames, expected %0d", ncase, nout, F); errors = errors + 1; end
            @(negedge clk); commit = 1; @(negedge clk); commit = 0;
            while (cbusy != 0) @(negedge clk);
            check_state;
            ncase = ncase + 1;
        end
        $display("decorr_stage_tb: %0d cases, %0d errors", ncase, errors);
        if (errors == 0) $display("PASS"); else $display("FAIL");
        $finish;
    end

    // a stage's committed state, field kk (2..19): weights in registers, the history in the low half of its RAMs
    function [31:0] cst; input [15:0] wa, wb; input [31:0] ra, rb; input integer kk;
        cst = (kk == 2) ? {{16{wa[15]}}, wa} : (kk == 3) ? {{16{wb[15]}}, wb} : (kk < 12) ? ra : rb;
    endfunction
    task check_state;
        integer ss, kk; reg [31:0] got;
        begin
            for (ss = 0; ss < 16; ss = ss + 1) for (kk = 2; kk < 20; kk = kk + 1) begin
                case (ss)
                    0: got = cst(st[0].u.c_wA, st[0].u.c_wB, st[0].u.ramA[(kk - 4) & 15], st[0].u.ramB[(kk - 12) & 15], kk);
                    1: got = cst(st[1].u.c_wA, st[1].u.c_wB, st[1].u.ramA[(kk - 4) & 15], st[1].u.ramB[(kk - 12) & 15], kk);
                    2: got = cst(st[2].u.c_wA, st[2].u.c_wB, st[2].u.ramA[(kk - 4) & 15], st[2].u.ramB[(kk - 12) & 15], kk);
                    3: got = cst(st[3].u.c_wA, st[3].u.c_wB, st[3].u.ramA[(kk - 4) & 15], st[3].u.ramB[(kk - 12) & 15], kk);
                    4: got = cst(st[4].u.c_wA, st[4].u.c_wB, st[4].u.ramA[(kk - 4) & 15], st[4].u.ramB[(kk - 12) & 15], kk);
                    5: got = cst(st[5].u.c_wA, st[5].u.c_wB, st[5].u.ramA[(kk - 4) & 15], st[5].u.ramB[(kk - 12) & 15], kk);
                    6: got = cst(st[6].u.c_wA, st[6].u.c_wB, st[6].u.ramA[(kk - 4) & 15], st[6].u.ramB[(kk - 12) & 15], kk);
                    7: got = cst(st[7].u.c_wA, st[7].u.c_wB, st[7].u.ramA[(kk - 4) & 15], st[7].u.ramB[(kk - 12) & 15], kk);
                    8: got = cst(st[8].u.c_wA, st[8].u.c_wB, st[8].u.ramA[(kk - 4) & 15], st[8].u.ramB[(kk - 12) & 15], kk);
                    9: got = cst(st[9].u.c_wA, st[9].u.c_wB, st[9].u.ramA[(kk - 4) & 15], st[9].u.ramB[(kk - 12) & 15], kk);
                    10: got = cst(st[10].u.c_wA, st[10].u.c_wB, st[10].u.ramA[(kk - 4) & 15], st[10].u.ramB[(kk - 12) & 15], kk);
                    11: got = cst(st[11].u.c_wA, st[11].u.c_wB, st[11].u.ramA[(kk - 4) & 15], st[11].u.ramB[(kk - 12) & 15], kk);
                    12: got = cst(st[12].u.c_wA, st[12].u.c_wB, st[12].u.ramA[(kk - 4) & 15], st[12].u.ramB[(kk - 12) & 15], kk);
                    13: got = cst(st[13].u.c_wA, st[13].u.c_wB, st[13].u.ramA[(kk - 4) & 15], st[13].u.ramB[(kk - 12) & 15], kk);
                    14: got = cst(st[14].u.c_wA, st[14].u.c_wB, st[14].u.ramA[(kk - 4) & 15], st[14].u.ramB[(kk - 12) & 15], kk);
                    15: got = cst(st[15].u.c_wA, st[15].u.c_wB, st[15].u.ramA[(kk - 4) & 15], st[15].u.ramB[(kk - 12) & 15], kk);
                endcase
                if (got !== vec[stbase + 18 * ss + kk - 2]) begin
                    if (errors < 20) $display("ERROR case %0d (nt %0d mono %0d cross %0d) stage %0d (term %0d) field %0d: %08x, expected %08x",
                        ncase, nt, mono, cross, ss, $signed(vec[cfgbase + 20 * ss][5:0]), kk, got, vec[stbase + 18 * ss + kk - 2]);
                    errors = errors + 1;
                end
            end
        end
    endtask
endmodule
