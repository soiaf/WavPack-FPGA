// SPDX-License-Identifier: BSD-3-Clause
// fifo_sd_harness.v -- formal harness for stream_byte_fifo_sd (BSD, like common/).
// common/formal/byte_fifo_sd.sby. Bounded model check (BMC, 24 clocks: enough for bytes to go through stage, SDRAM and front
// with every alignment and ready delay, and for clears to hit transactions in flight; deeper runs grow exponentially). The
// long-run behaviour (ring wraps, full FIFOs) is covered by the constrained-random test common/sim/fifo_sd_rand_tb.v.
//
// Around the FIFO: a writer that behaves as stream_frame_rx (provisional bytes never more than `free`, commit or abort per
// frame; clear only between frames), a reader that behaves as the decoder (advances at most `fill`; peeks anywhere), and an
// SDRAM channel that keeps the sdram_ctrl contract (ready after any delay, one pulse per request, read data in the ready
// cycle) over a memory of 16-bit words with byte masks. Everything else is free.
// Properties: one committed stream position is chosen freely; the byte the decoder peeks there is the byte committed there
// (through stage, SDRAM ring and front FIFO, across wraps, clears and in-flight transactions); fill / fill_all / empty agree
// with the stream; the ring stays in its SDRAM region. Inside, the stage and front FIFOs' own contracts are asserted
// (stream_byte_fifo3_fv.vh): the mover never advances the stage past its fill and never overruns the front FIFO.
module fifo_sd_harness (input wire clk);
    localparam AW = 13, RING_AW = 3;
    reg f_first = 1'b1;
    always @(posedge clk) f_first <= 1'b0;
    wire rst_n = !f_first;

    (* anyseq *) reg clear, wr_en, wr_commit, wr_abort, adv_en, go;
    (* anyseq *) reg [7:0] wr_data;
    (* anyseq *) reg [11:0] rd_off;
    (* anyseq *) reg [12:0] adv_n;
    wire [AW:0] free, fill;
    wire [31:0] fill_all;
    wire [7:0]  rd_data;
    wire        empty;
    wire        p_req, p_wr;
    wire [22:0] p_addr;
    wire [15:0] p_wdata;
    wire [1:0]  p_mask;
    reg         p_ready;
    reg  [15:0] p_rdata;

    stream_byte_fifo_sd #(.AW(AW), .STAGE_AW(13), .FRONT_AW(13), .RING_AW(RING_AW)) dut (
        .clk(clk), .rst_n(rst_n), .clear(clear),
        .wr_en(wr_en), .wr_data(wr_data), .wr_commit(wr_commit), .wr_abort(wr_abort), .free(free),
        .rd_off(rd_off), .rd_data(rd_data), .adv_en(adv_en), .adv_n(adv_n),
        .fill(fill), .fill_all(fill_all), .empty(empty), .buf_crc(),
        .phys_req(p_req), .phys_wr_en(p_wr), .phys_addr(p_addr), .phys_wr_data(p_wdata), .phys_wr_mask(p_mask),
        .phys_ready(p_ready), .phys_rd_valid(), .phys_rd_data(p_rdata)
    );

    // ---- SDRAM channel: ready after any delay, a single pulse per request; read data in the ready cycle ----
    reg [15:0] sd [0:(1 << (RING_AW - 1)) - 1];
    reg f_rdy_d;
    wire [RING_AW-2:0] sa = p_addr[RING_AW-2:0];
    always @(*) begin
        p_ready = rst_n && p_req && go && !f_rdy_d;
        p_rdata = sd[sa];
    end
    always @(posedge clk) f_rdy_d <= p_ready;
    always @(posedge clk) if (p_ready && p_wr) begin
        if (!p_mask[0]) sd[sa][7:0]  <= p_wdata[7:0];
        if (!p_mask[1]) sd[sa][15:8] <= p_wdata[15:8];
    end
    always @(*) if (rst_n && p_req) assert (p_addr[22:RING_AW-1] == 0);     // the ring stays in its region

    // ---- the writer (frame receiver) and the reader (decoder) ----
    reg [15:0] f_prov;                 // provisional bytes of the open frame
    always @(posedge clk) if (!rst_n || clear || wr_commit || wr_abort) f_prov <= 0; else if (wr_en) f_prov <= f_prov + 1'b1;
    always @(*) if (rst_n) begin
        if (wr_en) assume (f_prov < free && !wr_commit && !wr_abort && !clear);
        if (wr_commit) assume (!wr_abort && !clear);
        if (clear) assume (f_prov == 0);
        if (adv_en) assume ({3'b000, adv_n} <= fill && !clear);
        assume (rd_off < 12'd16);                            // (the tracked positions are small within the bound)
    end
    always @(*) if (!rst_n) assume (!wr_en && !wr_commit && !wr_abort && !adv_en && !clear);

    // ---- the stream: committed in, read out ----
    reg [15:0] f_w, f_s, f_r;
    always @(posedge clk) begin
        if (!rst_n || clear) begin f_w <= 0; f_s <= 0; f_r <= 0; end
        else begin
            if (wr_en) f_s <= f_s + 1'b1;
            if (wr_commit) f_w <= f_s;
            if (wr_abort) f_s <= f_w;
            if (adv_en) f_r <= f_r + adv_n;
        end
    end
    (* anyconst *) reg [15:0] f_p;
    reg f_pv, f_tv; reg [7:0] f_pb, f_tb;
    always @(posedge clk) begin
        if (!rst_n || clear) begin f_pv <= 0; f_tv <= 0; end
        else begin
            if (wr_en && f_s == f_p) begin f_pv <= 1; f_pb <= wr_data; end
            if (wr_commit && f_p >= f_w && f_p < f_s && f_pv) begin f_tv <= 1; f_tb <= f_pb; end
        end
    end
    reg f_chk;
    always @(posedge clk) f_chk <= rst_n && !clear && f_tv && f_p >= f_r && f_p < f_r + fill && f_p == f_r + rd_off;
    always @(posedge clk) if (rst_n && !f_first && f_chk) assert (rd_data == f_tb);

    always @(*) if (rst_n && !f_first) begin
        assert (fill_all == f_w - f_r);                     // every committed byte not yet advanced is counted once
        assert (empty == (f_w == f_r));
        assert (f_r + fill <= f_w);                         // the decoder only sees committed bytes
    end
    always @(posedge clk) if (rst_n && !f_first) begin
        cover (f_chk && f_p == 1);                          // a byte back through stage, SDRAM and front within the bound
    end
endmodule
