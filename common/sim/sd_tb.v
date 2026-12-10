// SPDX-License-Identifier: BSD-3-Clause
`timescale 1ns/1ps
// sd_tb.v -- stream_decoder on its own, at full speed (for decoder performance work).
// Plays a generator case's PCM descriptors and DATA / DATA2 bytes (common/sim/sd_tests.py splits PREFIX.stream.hex into
// PREFIX.sd_desc.hex / sd_dlen.hex / sd_data.hex / sd_data2.hex) through the decoder with unlimited output space, and compares every output
// word with PREFIX.out.hex and every BLOCK_DONE record with PREFIX.blk.hex. It also counts every clock into one bucket (the
// entropy decoder by state group, else the busy decorrelation core, else post-processing, else "other": sequencing, state load /
// store, output), so the cost per frame of each part can be compared before and after a change.
//   +pre=PREFIX +ndesc=N +ndata=B +ndata2=B2 +nout=W +nblk=K
module sd_tb;
    reg clk = 0, rst_n = 0;
    always #6.667 clk = ~clk;
    reg [7:0] dall [0:1048575];        // all descriptors, back to back
    reg [31:0] dlen [0:65535];         // each one's length
    reg [7:0] fmem [0:8388607];         // DATA bytes (8 MB: cut long files with the generator's --count)
    reg [7:0] f2mem [0:4194303];        // DATA2 bytes
    reg [31:0] exp_out [0:4194303];
    reg [31:0] exp_blk [0:262143];
    reg [1023:0] pre;
    integer ndesc, ndata, ndata2, nout_exp, nblk_exp;
    integer rp = 0, rp2 = 0, nout = 0, nbd = 0, di = 0, dbase = 0, errors = 0, total = 0, started = 0, frames = 0;

    wire [10:0] dq_a; reg [7:0] dq_d; wire [11:0] off, off2; reg [7:0] fd, fd2;
    wire adv, adv2; wire [12:0] advn, advn2; wire ov; wire [31:0] od; wire bdv; wire [7:0] bdf; wire [31:0] bdc, bdi, bdfr;
    wire dq_rel, dec_busy;
    reg have = 0; reg [11:0] hlen;
    wire [16:0] fill = (ndata - rp > 65535) ? 17'd65535 : (ndata - rp);
    wire [16:0] fill2 = (ndata2 - rp2 > 65535) ? 17'd65535 : (ndata2 - rp2);
    always @(posedge clk) begin dq_d <= dall[dbase + dq_a]; fd <= fmem[rp + off]; fd2 <= f2mem[rp2 + off2]; end
    reg ld = 0;

    stream_decoder #(.FIFO_AW(16)) u_dec (.clk(clk), .rst_n(rst_n), .clear(1'b0), .ld(ld), .ld_consumed(32'd0), .ld_descs(32'd0),
        .run_ok(1'b1), .head_valid(have), .head_len(hlen), .dq_rd_addr(dq_a), .dq_rd_data(dq_d), .dq_release(dq_rel),
        .fifo_fill(fill), .fifo_rd_off(off), .fifo_rd_data(fd), .fifo_adv_en(adv), .fifo_adv_n(advn),
        .fifo2_fill(fill2), .fifo2_rd_off(off2), .fifo2_rd_data(fd2), .fifo2_adv_en(adv2), .fifo2_adv_n(advn2),
        .ld_consumed2(32'd0), .consumed2(), .data2_crc(),
        .out_space(16'd8192), .out_valid(ov), .out_data(od), .consumed_bytes(), .descs_consumed(),
        .bd_valid(bdv), .bd_index(bdi), .bd_flags(bdf), .bd_crc(bdc), .bd_frames(bdfr), .bd_ext(), .blocks_done(), .blocks_bad(),
        .chunk_ev(), .chunk_bytes(), .busy(dec_busy), .dbg_state(), .max_chunk_clks(), .work_clks());

    // ---------------------------------------------------------------- clock buckets
    localparam NB = 20;
    reg [8*12-1:0] bname [0:NB-1];
    integer cnt [0:NB-1]; integer i, g, b;
    wire [5:0] es = u_dec.u_core.u_entropy.state, er = u_dec.u_core.u_entropy.return_state;
    function integer egroup; input [5:0] s; begin
        case (s)
            3,4,5,6,9,2,27,28,29,30,31,32,39: egroup = 1;          // unary / ones count, holding, escapes
            20,21,22,23,24,25,26:             egroup = 2;          // zero runs
            10,33,34,35,40,43,44,46,47:       egroup = 3;          // low / high, error limit
            11,12,13,14,15,45:                egroup = 4;          // read code bits
            36,37,38:                         egroup = 5;          // hybrid bisection
            16,17,48:                         egroup = 6;          // sign bit (and the correction write)
            default:                          egroup = 7;          // check done / idle in the entropy loop
        endcase end endfunction
    wire e_busy = u_dec.u_core.u_entropy.busy;
`ifndef OLD_DECORR
    wire [9:0] dbusy = {u_dec.u_core.pp_busy, u_dec.u_core.pipe_busy, 8'd0};
`else
    wire [9:0] dbusy = {u_dec.u_core.u_postproc.busy, u_dec.u_core.u_genm.busy, u_dec.u_core.u_t18m.busy, u_dec.u_core.u_t17m.busy,
                        u_dec.u_core.u_gen.busy, u_dec.u_core.u_n3.busy, u_dec.u_core.u_n2.busy, u_dec.u_core.u_n1.busy,
                        u_dec.u_core.u_t18.busy, u_dec.u_core.u_t17.busy};
`endif
    initial begin
        bname[0] = "other"; bname[1] = "ent unary"; bname[2] = "ent zeros"; bname[3] = "ent lowhigh"; bname[4] = "ent readcode";
        bname[5] = "ent bisect"; bname[6] = "ent sign"; bname[7] = "ent check";
        bname[8] = "dec t17"; bname[9] = "dec t18"; bname[10] = "dec neg1"; bname[11] = "dec neg2"; bname[12] = "dec neg3";
        bname[13] = "dec generic"; bname[14] = "dec t17 m"; bname[15] = "dec t18 m"; bname[16] = "dec gen m"; bname[17] = "postproc";
`ifndef OLD_DECORR
        bname[16] = "pipe (drain)";
`endif
        bname[18] = "idle"; bname[19] = "-";
        for (i = 0; i < NB; i = i + 1) cnt[i] = 0;
    end
    always @(posedge clk) if (started) begin
        total = total + 1;
        b = 0;
        if (e_busy) b = (es == 7 || es == 8 || es == 41 || es == 42) ? egroup(er) : egroup(es);
        else for (i = 0; i < 10; i = i + 1) if (dbusy[i] && b == 0) b = 8 + i;
        if (b == 0 && !dec_busy) b = 18;
        cnt[b] = cnt[b] + 1;
`ifdef PROF
        if (b == 0) st_cnt[u_dec.st] = st_cnt[u_dec.st] + 1;
`endif
    end
`ifdef PROF
    // +define PROF: the "other" clocks by stream_decoder state
    integer st_cnt [0:31];
    initial for (i = 0; i < 32; i = i + 1) st_cnt[i] = 0;
`endif

    // ---------------------------------------------------------------- descriptors, data, checks
    always @(posedge clk) if (rst_n) begin
        if (dq_rel) begin
            have <= 1'b0;
            dbase = dbase + dlen[di]; di = di + 1;
        end else if (!have && di < ndesc && started) begin
            have <= 1'b1; hlen <= dlen[di][11:0];
        end
        if (adv) rp = rp + advn;
        if (adv2) rp2 = rp2 + advn2;
        if (ov) begin
            if (nout >= nout_exp || od !== exp_out[nout]) begin
                if (errors < 10) $display("ERROR word %0d: %08x, expected %08x", nout, od, nout < nout_exp ? exp_out[nout] : 32'hdeadbeef);
                errors = errors + 1;
            end
            nout = nout + 1;
        end
        if (bdv) begin
            if (nbd >= nblk_exp || bdi !== exp_blk[4 * nbd] || bdf !== exp_blk[4 * nbd + 1][7:0] || bdc !== exp_blk[4 * nbd + 2] || bdfr !== exp_blk[4 * nbd + 3]) begin
                if (errors < 10) $display("ERROR block %0d: index %0d flags %02x crc %08x frames %0d, expected %0d %02x %08x %0d", nbd, bdi, bdf, bdc, bdfr,
                                          exp_blk[4 * nbd], exp_blk[4 * nbd + 1][7:0], exp_blk[4 * nbd + 2], exp_blk[4 * nbd + 3]);
                errors = errors + 1;
            end
            frames = frames + bdfr;
            nbd = nbd + 1;
        end
    end

    integer t_done = 0;
    always @(posedge clk) if (started && di >= ndesc && !dec_busy && !have) begin
        t_done = t_done + 1;
        if (t_done == 50) begin
            if (nout != nout_exp) begin $display("ERROR %0d words, expected %0d", nout, nout_exp); errors = errors + 1; end
            if (nbd != nblk_exp) begin $display("ERROR %0d blocks, expected %0d", nbd, nblk_exp); errors = errors + 1; end
            $display("SD: %0d blocks, %0d frames, %0d words, %0d clocks = %.2f clocks/frame", nbd, frames, nout, total, frames ? total * 1.0 / frames : 0.0);
            for (i = 0; i < NB; i = i + 1) if (cnt[i] != 0)
                $display("  %-12s %7.2f clocks/frame  %5.1f %%", bname[i], frames ? cnt[i] * 1.0 / frames : 0.0, 100.0 * cnt[i] / total);
`ifdef PROF
            for (i = 0; i < 32; i = i + 1) if (st_cnt[i] != 0)
                $display("  other: stream_decoder state %2d  %7.2f clocks/frame", i, frames ? st_cnt[i] * 1.0 / frames : 0.0);
`endif
            if (errors == 0) $display("SD PASS"); else $display("SD FAIL: %0d errors", errors);
            $finish;
        end
    end else t_done = 0;

    initial begin
        if (!$value$plusargs("pre=%s", pre)) begin $display("ERROR: +pre="); $finish; end
        if (!$value$plusargs("ndesc=%d", ndesc)) ndesc = 0;
        if (!$value$plusargs("ndata=%d", ndata)) ndata = 0;
        if (!$value$plusargs("ndata2=%d", ndata2)) ndata2 = 0;
        if (!$value$plusargs("nout=%d", nout_exp)) nout_exp = 0;
        if (!$value$plusargs("nblk=%d", nblk_exp)) nblk_exp = 0;
        $readmemh({pre, ".sd_desc.hex"}, dall); $readmemh({pre, ".sd_dlen.hex"}, dlen);
        if (ndata) $readmemh({pre, ".sd_data.hex"}, fmem);
        if (ndata2) $readmemh({pre, ".sd_data2.hex"}, f2mem);
        if (nout_exp) $readmemh({pre, ".out.hex"}, exp_out);
        $readmemh({pre, ".blk.hex"}, exp_blk);
        #200 rst_n = 1; repeat (5) @(posedge clk); ld <= 1; @(posedge clk); ld <= 0; repeat (60) @(posedge clk);
        started = 1;
    end
endmodule
