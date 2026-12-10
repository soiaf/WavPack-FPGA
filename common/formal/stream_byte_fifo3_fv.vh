// SPDX-License-Identifier: BSD-3-Clause
// stream_byte_fifo3_fv.vh -- formal specification of stream_byte_fifo3 (BSD, like common/).
// Included at the end of the module body when FORMAL is defined.
//
// The FIFO's contract with its two sides. Proven alone (byte_fifo3.sby, FIFO3_TOP defined) the contract on its inputs is
// ASSUMED; inside stream_byte_fifo_sd (byte_fifo_sd.sby, FIFO3_TOP not defined) the same lines are ASSERTED, so there they
// check that the SDRAM mover uses its stage and front FIFOs correctly.
//   writer: provisional bytes never overrun the reader (the frame receiver checks `free` against the frame's length before
//           writing: frame_rx.sby); commit / abort never with a write; reader: never advances past `fill`.
// Properties (k-induction, all input sequences): fill / free / empty are exact; the committed stream comes out unchanged and
// in order: one stream position is chosen freely (anyconst) and the byte committed there is the byte any peek at that
// position returns, until it is advanced past; aborted bytes are never seen.

`ifdef FIFO3_TOP
    reg f_first = 1'b1;
    always @(posedge clk) f_first <= 1'b0;
    always @(*) assume (rst_n == !f_first);
    `define F3_ENV assume
`else
    reg f_first = 1'b1;
    always @(posedge clk) f_first <= 1'b0;
    `define F3_ENV assert
`endif

    // stream positions since the last clear (wider than the pointers: no wrap within the proof)
    reg [AW+3:0] f_w, f_s, f_r;        // committed / provisional (written) / read
    always @(posedge clk) begin
        if (!rst_n || clear) begin f_w <= 0; f_s <= 0; f_r <= 0; end
        else begin
            if (wr_en) f_s <= f_s + 1'b1;
            if (wr_commit) f_w <= f_s;
            if (wr_abort) f_s <= f_w;
            if (adv_en) f_r <= f_r + adv_n;
        end
    end

    // the contract on the inputs
    always @(*) if (!f_first && rst_n && !clear) begin
        if (wr_en) `F3_ENV (f_s - f_r < (1 << AW) && !wr_commit && !wr_abort);
        if (wr_commit) `F3_ENV (!wr_abort);
        if (adv_en) `F3_ENV ({{(AW+3-12){1'b0}}, adv_n} <= f_w - f_r);
    end
`ifdef FIFO3_TOP
    always @(*) if (rst_n) assume (f_s < {1'b0, {(AW+3){1'b1}}});      // (the model's positions do not wrap)
`endif

`ifdef FIFO3_TOP
    // the tracked byte (proven here alone; inside stream_byte_fifo_sd the end-to-end check of fifo_sd_harness.v covers it,
    // and only the contract above is kept, to keep that bounded check fast)
    (* anyconst *) reg [AW+3:0] f_p;
    reg f_pv; reg [7:0] f_pb;          // written at f_p (provisionally)
    reg f_tv; reg [7:0] f_tb;          // committed at f_p
    always @(posedge clk) begin
        if (!rst_n || clear) begin f_pv <= 0; f_tv <= 0; end
        else begin
            if (wr_en && f_s == f_p) begin f_pv <= 1; f_pb <= wr_data; end
            if (wr_abort && f_p >= f_w) f_pv <= 0;
            if (wr_commit && f_p >= f_w && f_p < f_s) begin f_tv <= 1; f_tb <= f_pb; end
        end
    end

    always @(*) if (!f_first && rst_n) begin
        assert (f_r <= f_w && f_w <= f_s && f_s - f_r <= (1 << AW));
        assert (wp == f_w[AW:0] && swp == f_s[AW:0] && rp == f_r[AW:0]);
        assert (fill == f_w - f_r && free == (1 << AW) - (f_w - f_r) && empty == (f_w == f_r));
        if (f_p >= f_w && f_p < f_s) assert (f_pv);
        assert (f_tv == (f_p < f_w));
        if (f_pv && f_p >= f_w && f_p < f_s) assert (mem[f_p[AW-1:0]] == f_pb);
        if (f_tv && f_p >= f_r) assert (mem[f_p[AW-1:0]] == f_tb);
    end
    // a peek at the tracked committed byte returns it one clock later
    reg f_chk;
    always @(posedge clk) f_chk <= rst_n && !clear && f_tv && f_p >= f_r && f_p == f_r + rd_off;
    always @(posedge clk) if (!f_first && rst_n && f_chk) assert (rd_data == f_tb);
    always @(posedge clk) if (!f_first && rst_n) begin
        cover (f_chk && f_p == 3);
        cover (fill == 5 && f_s == 7);
    end
`endif
    `undef F3_ENV
