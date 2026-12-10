// SPDX-License-Identifier: BSD-3-Clause
// stream_desc_q_fv.vh -- formal specification of stream_desc_q (BSD, like common/).
// Included at the end of the module body when FORMAL is defined (common/formal/desc_q.sby). Not used by any build.
//
// Environment (assumptions): the writer behaves as stream_frame_rx does (its own proof, frame_rx.sby, shows that it does): a
// descriptor is wr_start (only with has_space), up to 2048 wr_en bytes, then wr_commit with wr_len = the number of bytes, or
// wr_abort; aborts may also come with no descriptor open (any bad frame aborts all queues); clear (a RESET frame) only between
// frames. The reader releases only when head_valid. Anything else (bytes, read addresses, timing) is free.
// Properties, for every input sequence (k-induction):
//   * the queue never over- or under-flows (0 <= used <= NS), has_space / head_valid say so;
//   * order and integrity: one descriptor and one byte offset are chosen freely (anyconst): the T-th committed descriptor
//     becomes the head after exactly T releases, its head_len is its wr_len, and the byte read at that offset is the byte
//     written there; aborted descriptors leave no trace; writes never touch a queued descriptor.

    reg f_first = 1'b1;
    always @(posedge clk) f_first <= 1'b0;
    always @(*) assume (rst_n == !f_first);

    // ---- the writer's protocol ----
    reg        f_open;                 // a descriptor is being written
    reg [11:0] f_cnt;                  // its bytes so far
    always @(posedge clk) begin
        if (!rst_n) begin f_open <= 0; f_cnt <= 0; end
        else begin
            if (wr_start) begin f_open <= 1; f_cnt <= 0; end
            if (wr_en) f_cnt <= f_cnt + 1'b1;
            if (wr_commit || wr_abort) f_open <= 0;
        end
    end
    always @(*) if (rst_n) begin
        if (wr_start) assume (!f_open && has_space && !wr_en && !wr_commit && !wr_abort && !clear);
        if (wr_en) assume (f_open && f_cnt < 12'd2048);
        if (wr_commit) assume (f_open && !wr_en && !wr_abort && wr_len == f_cnt);
        if (wr_abort) assume (!wr_en);
        if (clear) assume (!f_open && !wr_start && !wr_en && !wr_commit);
        if (rel) assume (head_valid);                   // (a release may meet a clear: the clear wins)
        if (wr_commit) assume (f_cw != 8'hFF);          // (the model's counters do not wrap)
    end

    // ---- the tracked descriptor and byte ----
    (* anyconst *) reg [7:0]  f_t;     // the f_t-th descriptor committed since the last clear
    (* anyconst *) reg [10:0] f_o;     // the byte offset watched
    reg [7:0]  f_cw, f_cr;             // descriptors committed / released since the last clear
    reg        f_pb_ok;  reg [7:0] f_pb;   // the byte written at offset f_o in the open descriptor
    reg        f_have;   reg [7:0] f_tb; reg [11:0] f_tlen; reg f_tb_ok;   // the tracked descriptor, once committed
    always @(posedge clk) begin
        if (!rst_n || clear) begin
            f_cw <= 0; f_cr <= 0; f_pb_ok <= 0; f_have <= 0; f_tb_ok <= 0;
        end else begin
            if (wr_start) f_pb_ok <= 0;
            if (wr_en && f_cnt[10:0] == f_o && f_cnt < 12'd2048) begin f_pb <= wr_data; f_pb_ok <= 1; end
            if (wr_commit) begin
                f_cw <= f_cw + 1'b1;
                if (f_cw == f_t) begin f_have <= 1; f_tb <= f_pb; f_tb_ok <= f_pb_ok; f_tlen <= wr_len; end
            end
            if (rel) f_cr <= f_cr + 1'b1;
        end
    end
    wire f_queued = f_have && f_cr <= f_t;              // the tracked descriptor is still in the queue
    wire [NS_LOG2-1:0] f_tslot = f_t[NS_LOG2-1:0];

    // ---- properties ----
    always @(*) if (!f_first && rst_n) begin
        assert (used <= NS);
        assert (has_space == (used != NS) && head_valid == (used != 0));
        assert (f_cw >= f_cr && f_cw - f_cr <= NS);
        assert (used == f_cw - f_cr);                    // (counted since the last clear)
        assert (wslot == f_cw[NS_LOG2-1:0] && rslot == f_cr[NS_LOG2-1:0]);
        if (f_open) assert (used < NS);                  // a descriptor is only open with a free slot
        if (f_open) assert (woff == f_cnt[10:0]);
        // the tracked descriptor: committed exactly once, kept until released, never overwritten
        if (f_have) assert (f_cw > f_t);
        if (!f_have) assert (f_cw <= f_t);
        if (f_queued) begin
            assert (f_t - f_cr < NS);
            assert (lens[f_tslot] == f_tlen);
            if (f_tb_ok) assert (mem[{f_tslot, f_o}] == f_tb);
            if (f_cr == f_t) assert (head_valid && head_len == f_tlen);
        end
        if (f_open && f_pb_ok) assert (mem[{wslot, f_o}] == f_pb);
    end
    // the registered read: the head's byte at the watched offset comes back one cycle later
    reg f_chk; always @(posedge clk) f_chk <= rst_n && !clear && f_queued && f_cr == f_t && f_tb_ok && rd_addr == f_o;
    always @(posedge clk) if (!f_first && rst_n && f_chk) assert (rd_data == f_tb);

    always @(posedge clk) if (!f_first && rst_n) begin
        cover (f_chk && f_t == 8'd5);                    // the sixth descriptor read back (the slots have wrapped)
        cover (used == NS);
        cover (f_have && f_cr == f_t && f_tb_ok && f_o == 11'd3 && head_len == 12'd4);   // a 4-byte descriptor's last byte
    end
