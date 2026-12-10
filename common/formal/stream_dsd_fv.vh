// SPDX-License-Identifier: BSD-3-Clause
// stream_dsd_fv.vh -- formal specification of stream_dsd, the DSD block parser (BSD).
// Included at the end of the module body when FORMAL is defined (common/formal/stream_dsd.sby). Not used by any build.
// dsd_core and dsd_pcm are replaced by stream_dsd_stubs.v: every behaviour their interface contract allows.
//
// Environment (assumptions):
//   * reset in the first clock only; clear (a RESET frame) at any time;
//   * the descriptor queue (stream_desc_q.v, proven in desc_q.sby): a head descriptor, once there, stays there with the same
//     length and bytes until it is released; a byte is read one clock after its address;
//   * the compressed-byte FIFO (stream_byte_fifo3 / _sd, proven in byte_fifo3.sby / byte_fifo_sd.sby): fill = committed bytes
//     not yet advanced, at most 2^FIFO_AW; a peek shows the byte at (read pointer + offset) one clock later; the stream is free
//     except that one position, chosen freely (anyconst), holds one byte value, also chosen freely;
//   * a 32-byte descriptor's byte window (skip, keep) is below 2^20 (the host never asks for more than a block has);
//   * native does not change between clears (it is a CONFIG field). Everything else is free.
// Properties, for every input sequence (k-induction):
//   * every descriptor is classified as the format says: decodable (24 / 32 bytes, 0xD5, 1 .. 2^20 frames, payload < 2^24),
//     silence (24 bytes, 0x51, no payload, 1 .. 2^24 frames), bad with a known payload length (skipped), or not a descriptor
//     (nothing skipped); its BLOCK_DONE record (exactly one, in order) has the index, flags and frame count that says;
//   * the payload: the core gets exactly the block's bytes, in stream order (the chosen byte arrives where it belongs);
//     the FIFO is advanced past exactly the payloads of decodable and skipped blocks, never past what was committed or
//     peeked; consumed_bytes and descs_consumed count exactly that;
//   * the DSD bytes: a decodable block puts exactly the bytes of its window into the byte FIFO, a silence descriptor exactly
//     2 x N bytes 0x69; the byte FIFO and the skid buffer never overflow;
//   * native DSD: every byte goes into the output words in order, 4 per channel per word, first byte in bits 31:24, L then R.

    reg f_first = 1'b1;
    always @(posedge clk) f_first <= 1'b0;
    always @(*) assume (rst_n == !f_first);
    localparam [31:0] F_CAP = 32'd1 << FIFO_AW;

    // ---------------- the descriptor queue ----------------
    (* anyseq *) reg [255:0] f_dnew;
    (* anyseq *) reg [11:0]  f_lnew;
    (* anyseq *) reg         f_vnew;
    reg [255:0] f_dsc;  reg [11:0] f_dl;  reg f_hv;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) f_hv <= 1'b0;
        else if (clear || dq_release) f_hv <= 1'b0;
        else if (!f_hv && f_vnew) begin f_hv <= 1'b1; f_dsc <= f_dnew; f_dl <= f_lnew; end
    function [7:0] dbyte(input [255:0] d, input [4:0] a); dbyte = d[8 * a +: 8]; endfunction
    always @(*) assume (head_valid == f_hv && (!f_hv || head_len == f_dl));
    always @(posedge clk) if (!f_first) assume (dq_rd_data == dbyte(f_dsc, $past(dq_rd_addr[4:0])));

    // ---------------- the compressed-byte FIFO ----------------
    reg [31:0] f_rp, f_wp;                                     // read / committed write position since the last clear
    (* anyseq *) reg [7:0] f_win;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin f_rp <= 0; f_wp <= 0; end
        else if (clear) begin f_rp <= 0; f_wp <= 0; end
        else begin f_rp <= f_rp + (fifo_adv_en ? {19'd0, fifo_adv_n} : 32'd0); f_wp <= f_wp + {24'd0, f_win}; end
    always @(*) begin
        assume (f_wp - f_rp <= F_CAP && f_wp >= f_rp && f_wp < 32'hF0000000);
        assume (fifo_fill == f_wp - f_rp);
    end
    (* anyconst *) reg [31:0] f_p;
    (* anyconst *) reg [7:0]  f_b;
    always @(posedge clk) if (!f_first && $past(rst_n) && !$past(clear) && $past(f_rp) + {20'd0, $past(fifo_rd_off)} == f_p) assume (fifo_rd_data == f_b);

    // ---------------- the rest of the environment ----------------
    always @(posedge clk) if (!f_first && !$past(clear)) assume (native == $past(native));
    always @(*) assume (f_nbw < 32'h80000000 && f_npk < 32'h80000000 && f_nrel < 32'h80000000);   // < 2^31 bytes / blocks between clears (no counter wrap)

    // ---------------- what the format says about the head descriptor ----------------
    wire [31:0] e_idx = f_dsc[31:0], e_frm = f_dsc[63:32], e_plen = f_dsc[127:96], e_skip = f_dsc[223:192], e_keep = f_dsc[255:224];
    wire [7:0]  e_b20 = dbyte(f_dsc, 5'd20), e_b21 = dbyte(f_dsc, 5'd21);
    wire        e_lok = (f_dl == 12'd24 || f_dl == 12'd32);
    wire        e_sil = f_dl == 12'd24 && e_b20 == 8'h51 && e_plen == 0 && e_frm != 0 && e_frm <= 32'd16777216 && e_b21[7:1] == 0;
    wire        e_dec = e_lok && !e_sil && e_b20 == 8'hD5 && e_frm != 0 && e_frm <= 32'd1048576 && e_plen < 32'd16777216;
    wire        e_skp = e_lok && !e_sil && !e_dec;
    always @(*) if (f_hv && f_dl >= 12'd32) assume (e_skip < 32'd1048576 && e_keep < 32'd1048576);

    // ---------------- the block being processed (latched when its descriptor is released) ----------------
    reg        f_open;                 // released, BLOCK_DONE not yet out
    reg        c_dec, c_sil, c_skp;    // its class
    reg [31:0] c_idx, c_frm, c_plen, c_pos;   // ... index, frames, payload length, stream position of the payload
    reg [21:0] c_ws, c_we;             // byte window (2 bytes per frame)
    reg [255:0] c_dsc; reg [11:0] c_dl;   // its bytes and length
    reg        c_wopen;               // no window end (keep 0 or a 24-byte descriptor)
    reg [31:0] f_next;                 // where the next block's payload starts
    reg [31:0] f_nrel, f_nbd;
    reg [23:0] f_k;                    // payload bytes the core has taken in this block
    reg [25:0] f_kept;                 // bytes this block has put into the byte FIFO
    reg [1:0]  f_res; reg f_cdone;     // the core's outcome
    reg [31:0] f_ccrc;                 // ... and its CRC
    wire       f_ctake = c_in_valid && c_in_ready;
    wire [21:0] e_ws = (f_dl >= 12'd32) ? {e_skip[20:0], 1'b0} : 22'd0;
    wire [21:0] e_we = (f_dl >= 12'd32 && e_keep != 0) ? {e_skip[20:0] + e_keep[20:0], 1'b0} : {e_frm[20:0], 1'b0};
    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin f_open <= 0; f_next <= 0; f_nrel <= 0; f_nbd <= 0; f_k <= 0; f_kept <= 0; f_cdone <= 0; end
        else if (clear) begin f_open <= 0; f_next <= 0; f_nrel <= 0; f_nbd <= 0; f_k <= 0; f_kept <= 0; f_cdone <= 0; end
        else begin
            if (dq_release) begin
                f_open <= 1; f_nrel <= f_nrel + 1; f_k <= 0; f_kept <= 0; f_cdone <= 0;
                c_dec <= e_dec; c_sil <= e_sil; c_skp <= e_skp; c_idx <= e_idx; c_frm <= e_frm; c_plen <= e_plen; c_pos <= f_next;
                c_ws <= e_ws; c_we <= e_we; c_dsc <= f_dsc; c_dl <= f_dl; c_wopen <= !(f_dl >= 12'd32 && e_keep != 0);
                f_next <= f_next + ((e_dec || e_skp) ? e_plen : 32'd0);
            end
            if (f_ctake) f_k <= (dq_release ? 24'd0 : f_k) + 24'd1;
            if ((c_take && c_keep) || sil_wr) f_kept <= (dq_release ? 26'd0 : f_kept) + 26'd1;   // (a silence byte can be written in the release clock)
            if (c_done) begin f_cdone <= 1; f_res <= c_res; f_ccrc <= c_crc; end
            if (bd_valid) begin f_open <= 0; f_nbd <= f_nbd + 1; end
        end

    // ---------------- dsd_core's contract (the stub's outputs are free) ----------------
    reg [21:0] f_cout;                 // bytes the core has given in this block
    reg        f_cb;                   // the core is busy: from the clock after start to the clock after done
    reg [7:0]  f_ob; reg f_ovh;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin f_cout <= 0; f_cb <= 0; f_ovh <= 0; end
        else begin
            if (c_start) f_cout <= 0; else if (c_take) f_cout <= f_cout + 1;
            if (c_start) f_cb <= 1; else if (c_done) f_cb <= 0;
            f_ovh <= c_out_valid && !bf_space; f_ob <= c_out;
            if (clear) begin f_cb <= 0; f_ovh <= 0; end
        end
    // (sub_rst_n: the core is reset for 3 clocks after clear)
    always @(*) if (rst_n) begin
        assume (c_busy == (f_cb || c_done) && sub_rst_n || !sub_rst_n && !c_busy);
        if (!sub_rst_n || !f_cb) assume (!c_in_ready && !c_out_valid && !c_done);
        if (c_in_ready) assume (f_open && c_dec && {8'd0, f_k} < c_plen);
        if (c_out_valid) assume (f_open && c_dec && f_cout < {c_frm[20:0], 1'b0});
        if (f_ovh) assume (c_out_valid && c_out == f_ob);
        if (c_done) assume (f_open && c_dec && {8'd0, f_k} == c_plen && f_cout == {c_frm[20:0], 1'b0} && !c_out_valid && !f_cdone);
        assume (c_res != 2'd3);
        if (f_cdone && f_open) assume (c_res == f_res && c_crc == f_ccrc);        // result and crc are held until the next start
    end

    // ---------------- the byte FIFO and native packing (positions since the last clear) ----------------
    (* anyconst *) reg [31:0] f_q;     // one byte of the byte FIFO's stream
    reg [31:0] f_nbw, f_nbr, f_npk, f_nwo, f_qi; reg [7:0] f_qv; reg f_qw, f_qp;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin f_nbw <= 0; f_nbr <= 0; f_npk <= 0; f_nwo <= 0; f_qw <= 0; f_qp <= 0; end
        else if (clear) begin f_nbw <= 0; f_nbr <= 0; f_npk <= 0; f_nwo <= 0; f_qw <= 0; f_qp <= 0; end
        else begin
            if ((c_take && c_keep) || sil_wr) begin
                f_nbw <= f_nbw + 1;
                if (f_nbw == f_q) begin f_qw <= 1; f_qv <= sil_wr ? 8'h69 : c_out; end
            end
            if (bf_take) f_nbr <= f_nbr + 1;
            if (n_take) begin f_npk <= f_npk + 1; if (!npad && f_nbr == f_q) begin f_qp <= 1; f_qi <= f_npk; end end
            if (out_valid && native) f_nwo <= f_nwo + 1;
        end
    wire [31:0] f_qword = ((f_qi >> 3) << 1) + {31'd0, f_qi[0]};          // word: 2 per 4 byte pairs, L then R
    wire [4:0]  f_qsh   = 5'd24 - {f_qi[2:1], 3'd0};                        // lane: first pair in bits 31:24

    // ---------------- properties ----------------
    genvar gi;
    wire [31:0] f_adv = f_rp + (fifo_adv_en ? {19'd0, fifo_adv_n} : 32'd0);   // advanced, including the advance being issued
    always @(*) if (rst_n) begin
        // FIFO accounting
        assert (consumed_bytes == f_adv && descs_consumed == f_nrel + {31'd0, dq_release} && blocks_done == f_nbd[15:0] + {15'd0, bd_valid});
        assert (!fifo_adv_en || {19'd0, fifo_adv_n} <= fifo_fill);       // never past what was committed
        assert (!c_start || !c_busy);
        assert (bn <= 9'd256 && skn <= 4'd8);
        assert (f_nrel == f_nbd + {31'd0, f_open});                       // one BLOCK_DONE per released descriptor
        assert (((f_open && !bd_valid) || dq_release) == !(qs == Q_IDLE || qs == Q_HDR || qs == Q_CHK));   // a block is open exactly while it is processed
        assert (!(f_open && dq_release));
        // the payload pipeline: peeked = taken by the core + in the skid buffer + arriving; advanced + not yet advanced = peeked
        if (f_open && c_dec && (qs == Q_RUN || qs == Q_WAIT)) begin
            assert (f_adv + {20'd0, ro} == c_pos + {8'd0, f_k} + {28'd0, skn} + {31'd0, pv1});
            assert (prem + {8'd0, f_k} + {28'd0, skn} + {31'd0, pv1} == c_plen);
            assert (prem <= c_plen && (!f_cdone || prem == 0 && skn == 0 && !pv1));
        end
        if (f_open && c_skp && qs == Q_SKIP) assert (f_adv + prem == c_pos + c_plen);
        if (f_open && !bd_valid && qs == Q_BD) assert (prem == 0 && f_adv == c_pos + ((c_dec || c_skp) ? c_plen : 32'd0));
        if (f_open && !bd_valid && !c_dec && !c_skp) assert (prem == 0 && f_adv == c_pos);
        if (!f_open || !c_dec || !(qs == Q_RUN || qs == Q_WAIT)) assert (skn == 0 && !pv1 && ro == 0);
        if (!f_open && !dq_release) assert (f_adv == f_next && ro == 0 && prem == 0);
        if (f_open) assert (f_next == c_pos + ((c_dec || c_skp) ? c_plen : 32'd0));
    end
    // the parser's state agrees with the block's class, and its copy of the descriptor with the descriptor
    always @(*) if (rst_n && f_open && !bd_valid) begin
        assert (!(c_dec && c_sil) && !(c_dec && c_skp) && !(c_sil && c_skp));
        if (c_dec) assert (c_plen < 32'd16777216 && c_frm != 0 && c_frm <= 32'd1048576 && {8'd0, f_k} <= c_plen);
        if (c_sil) assert (c_plen == 0 && c_frm != 0 && c_frm <= 32'd16777216);
        if (qs == Q_RUN || qs == Q_WAIT) assert (c_dec && !bad);
        if (qs == Q_SKIP) assert (c_skp && bad);
        if (qs == Q_SIL)  assert (c_sil && !c_busy || c_sil);
        if (qs == Q_BD)   assert (bad == !(c_dec || c_sil) && (!c_dec || (f_cdone && bd_flags == ((f_res == 2'd0) ? 8'h00 : (f_res == 2'd1) ? 8'h01 : 8'h04))));
        if (qs == Q_SIL) assert (sil_n + f_kept == {c_frm[24:0], 1'b0});
        if (c_dec && !f_cdone) assert (c_busy);
        if (c_dec && qs != Q_IDLE) begin
            assert (bcnt == f_cout && win_s == c_ws && win_open == c_wopen && (c_wopen || win_e == c_we));
            assert (f_kept == {4'd0, (c_wopen ? (bcnt > c_ws ? bcnt - c_ws : 22'd0)
                                              : ((bcnt < c_we ? bcnt : c_we) > c_ws ? (bcnt < c_we ? bcnt : c_we) - c_ws : 22'd0))});
            assert (f_cout <= {c_frm[20:0], 1'b0} && (!f_cdone || f_cout == {c_frm[20:0], 1'b0}) && (c_wopen ? c_we == {c_frm[20:0], 1'b0} : 1'b1));
        end
        if (!c_dec && !c_sil) assert (f_kept == 0);
        if (c_dec && f_cdone) assert (!c_busy || qs == Q_WAIT);
        assert (dlen == c_dl);
    end
    always @(*) if (rst_n && f_open) assert (c_idx == c_dsc[31:0] && c_frm == c_dsc[63:32] && c_plen == c_dsc[127:96]);
    always @(*) if (rst_n && (qs == Q_HDR || qs == Q_CHK)) assert (f_hv && dlen == f_dl && !c_busy);
    always @(*) if (rst_n && (qs == Q_IDLE || f_open && !c_dec && !bd_valid)) assert (!c_busy);
    always @(*) if (rst_n && qs == Q_HDR) begin
        assert (!rv1 || ri1 == ra[4:0] - 5'd1);
        assert (!rv2 || ri2 == ra[4:0] - (rv1 ? 5'd2 : 5'd1));
        assert (!rv2 || dq_d == dbyte(f_dsc, ri2));
        assert (ra <= h_len && (rv1 || !rv2 || ra != 0) && (ra >= {5'd0, rv1} + {5'd0, rv2}));
    end
    generate for (gi = 0; gi < 32; gi = gi + 1) begin : g_hdr
        always @(*) if (rst_n) begin
            if (qs == Q_HDR && gi < ra - {5'd0, rv1} - {5'd0, rv2}) assert (hdr[gi] == dbyte(f_dsc, gi));
            if (qs == Q_CHK && gi < h_len) assert (hdr[gi] == dbyte(f_dsc, gi));
            if (f_open && !bd_valid && gi < h_len) assert (hdr[gi] == dbyte(c_dsc, gi));
        end
    end endgenerate
    // the byte the core takes is the stream's byte at that position
    always @(*) if (rst_n && f_ctake && f_open && c_pos + {8'd0, f_k} == f_p) assert (sk[skr[2:0]] == f_b);
    // ... also while it waits in the skid buffer or arrives (needed for the induction)
    generate for (gi = 0; gi < 8; gi = gi + 1) begin : g_sk
        always @(*) if (rst_n && f_open && c_dec && {28'd0, gi[3:0]} < {28'd0, skn} && c_pos + {8'd0, f_k} + gi == f_p)
            assert (sk[(skr + gi) & 4'd7] == f_b);
    end endgenerate
    always @(posedge clk) if (rst_n && !f_first && pv1 && !$past(clear) && f_open && c_dec && c_pos + {8'd0, f_k} + {28'd0, skn} == f_p) assert (fifo_rd_data == f_b);

    // each block's end: its record, its payload advanced, its bytes in the byte FIFO
    always @(*) if (rst_n && bd_valid) begin
        assert (f_open && bd_index == c_idx);
        assert (f_adv == c_pos + ((c_dec || c_skp) ? c_plen : 32'd0));
        if (c_dec) begin
            assert (bd_flags == ((f_res == 2'd0) ? 8'h00 : (f_res == 2'd1) ? 8'h01 : 8'h04) && bd_frames == c_frm && f_cdone && bd_crc == f_ccrc);
            assert (f_kept == {4'd0, ((c_we < {c_frm[20:0], 1'b0} ? c_we : {c_frm[20:0], 1'b0}) > c_ws ?
                                      (c_we < {c_frm[20:0], 1'b0} ? c_we : {c_frm[20:0], 1'b0}) - c_ws : 22'd0)});
        end
        if (c_sil) assert (bd_flags == 8'h20 && bd_frames == c_frm && f_kept == {c_frm[24:0], 1'b0});
        if (!c_dec && !c_sil) assert (bd_flags == 8'h08 && bd_frames == 32'd0 && f_kept == 0);
    end
    always @(*) if (rst_n) begin
        assert (f_nbr <= f_nbw && f_nbw - f_nbr == {23'd0, bn} && bw == f_nbw[8:0] && br == f_nbr[8:0]);
        if (f_qw && f_nbr <= f_q) assert (bfm[f_q[7:0]] == f_qv);              // the chosen byte, while in the byte FIFO
        assert (f_qw == (f_q < f_nbw));
    end
    // native: the chosen byte in its word and lane
    always @(*) if (native) assume (!p_out_valid);            // the decimator gets no input in native mode, so it puts out nothing
    wire [2:0] f_pairs = {1'b0, nb} + ((f_qi[0] == 1'b0) ? {2'd0, nph} : 3'd0);   // pairs of the chosen byte's side in the open words
    wire [4:0] f_psh   = {f_pairs - 3'd1 - {1'b0, f_qi[2:1]}, 3'd0};
    always @(*) if (rst_n && native) begin
        assert ({nb, nph} == f_npk[2:0]);
        assert (f_nwo + {31'd0, out_valid} + {30'd0, npend} == ((f_npk >> 3) << 1));
        assert (!npad || npend == 0);
        assert (npend <= 2'd2);
        assert (npend == 0 || f_npk[2:0] == 3'd0);                          // nothing is packed while full words wait
        assert (!f_qp || (f_qi < f_npk && f_q < f_nbr && f_qw));
        assert (f_qw == (f_q < f_nbw) && f_qp == (f_q < f_nbr) && f_nbr <= f_nbw);
        if (f_qp && (f_qi >> 3) == (f_npk >> 3))                              // in the words being filled
            assert ((((f_qi[0] ? nw_r : nw_l) >> f_psh) & 32'hFF) == {24'd0, f_qv});
        if (f_qp && (f_qi >> 3) + 1 == (f_npk >> 3) && (npend == 2'd2 || npend == 2'd1 && f_qi[0]))   // full words not yet sent
            assert ((((f_qi[0] ? nw_r : nw_l) >> f_qsh) & 32'hFF) == {24'd0, f_qv});
    end
    always @(*) if (rst_n && native && out_valid && f_qp && f_nwo == f_qword) assert (out_data[f_qsh +: 8] == f_qv);

    // ---------------- cover ----------------
    always @(posedge clk) if (rst_n && !f_first) begin
        cover (bd_valid && c_dec && c_plen == 3 && f_kept == 2);                          // a block decoded, its bytes in the byte FIFO
        cover (f_ctake && c_pos + {8'd0, f_k} == f_p && f_p == 2 && c_dec);               // the chosen byte reaches the core
        cover (bd_valid && c_sil && c_frm == 2);                                          // silence: 4 bytes 0x69
        cover (bd_valid && c_skp && c_plen == 2);                                         // a bad descriptor, payload skipped
        cover (native && out_valid && f_qp && f_nwo == f_qword && f_q == 3);              // native packing of byte 3
        cover (bd_valid && f_nbd == 1 && c_pos == 2);                                     // a second block after a 2-byte payload
    end
