// SPDX-License-Identifier: BSD-3-Clause
// stream_byte_fifo_sd.v      (M7: compressed-byte FIFO with an SDRAM ring)
//
// Drop-in replacement for stream_byte_fifo3 (same write/peek/advance interface) that buffers MANY seconds of
// compressed audio in the board's SDRAM:
//
//   frame receiver --(provisional write, commit/abort)--> STAGE (BRAM, 2^STAGE_AW)
//        --> mover (1 byte per SDRAM transaction) --> SDRAM RING (2^RING_AW bytes, base address 0)
//        --> mover --> FRONT (BRAM, 2^FRONT_AW) --(peek + advance)--> decoder
//
//   * Only COMMITTED stage bytes move on, so the "a frame is accepted whole or not at all" behaviour is unchanged.
//   * `free`  = room in the STAGE (what the frame receiver checks).  The host's credit window (--fifo) must not be
//               larger than RING + FRONT bytes; the stage is only a short transit buffer.
//   * `fill`  = bytes the decoder can peek (the FRONT fill).  `fill_all` = every committed byte not yet advanced
//               (stage + ring + front), used for the START prefill threshold and for STATUS.
//   * One SDRAM transaction at a time, writes and reads alternate when both are possible.  A transaction moves a whole
//     16-bit word (2 bytes) when the ring address is even and 2 bytes are there, else 1 byte (byte mask): about 2.5 MB/s each
//     way, or about 2 MB/s each while both run (measured in simulation with sdram_ctrl + sdram_model; it was 1.1-1.3 MB/s
//     with one byte per transaction, too little for DSD128 at 12 Mbaud).
//   * `clear` (RESET frame) empties everything; a transaction in flight is finished and its result discarded.
//   * Drives channel 1 of sdram_ctrl.v directly (the same request / ready handshake sdram_byte_port.v uses).
//     Byte address range used: 0 .. 2^RING_AW-1 above BASE_W (words) (the sample buffer is BRAM in the PLAY build, so SDRAM is otherwise unused).
module stream_byte_fifo_sd #(
    parameter AW       = 16,      // width of free/fill ports (as the BRAM FIFO); must be >= FRONT_AW and >= STAGE_AW
    parameter STAGE_AW = 13,      // must be >= 13 (stream_byte_fifo3 limitation)
    parameter FRONT_AW = 14,
    parameter RING_AW  = 22,
    parameter LAW      = 24,
    parameter BASE_W   = 0        // SDRAM word address of the ring (FIFO 2 for correction files uses a second region)
) (
    input  wire          clk,
    input  wire          rst_n,
    input  wire          clear,
    input  wire          wr_en,
    input  wire [7:0]    wr_data,
    input  wire          wr_commit,
    input  wire          wr_abort,
    output wire [AW:0]   free,
    input  wire [11:0]   rd_off,
    output wire [7:0]    rd_data,
    input  wire          adv_en,
    input  wire [12:0]   adv_n,
    output wire [AW:0]   fill,
    output wire [31:0]   fill_all,
    output wire          empty,
    output reg  [31:0]   buf_crc,     // raw CRC-32 of the bytes leaving the ring for the front FIFO, in order
    output wire                 phys_req,
    output wire                 phys_wr_en,
    output wire [LAW-2:0]       phys_addr,
    output wire [15:0]          phys_wr_data,
    output wire [1:0]           phys_wr_mask,
    input  wire                 phys_ready,
    input  wire                 phys_rd_valid,
    input  wire [15:0]          phys_rd_data
);
    // ---------------- stage and front (the proven BRAM FIFO) ----------------
    wire [STAGE_AW:0] st_free, st_fill;
    wire [7:0]        st_data;
    wire              st_adv;
    reg               st_off;            // stage peek offset (0 / 1)
    reg               wn2;               // the current write moves 2 bytes
    stream_byte_fifo3 #(.AW(STAGE_AW)) u_stage (
        .clk(clk), .rst_n(rst_n), .clear(clear),
        .wr_en(wr_en), .wr_data(wr_data), .wr_commit(wr_commit), .wr_abort(wr_abort),
        .free(st_free),
        .rd_off({11'd0, st_off}), .rd_data(st_data), .adv_en(st_adv), .adv_n(wn2 ? 13'd2 : 13'd1),
        .fill(st_fill), .empty()
    );

    wire [FRONT_AW:0] fr_free, fr_fill;
    wire              fr_wr, fr_commit;
    reg  [7:0]        rbyte;
    stream_byte_fifo3 #(.AW(FRONT_AW)) u_front (
        .clk(clk), .rst_n(rst_n), .clear(clear),
        .wr_en(fr_wr), .wr_data(rbyte), .wr_commit(fr_commit), .wr_abort(1'b0),
        .free(fr_free),
        .rd_off(rd_off), .rd_data(rd_data), .adv_en(adv_en), .adv_n(adv_n),
        .fill(fr_fill), .empty()
    );

    assign free = {{(AW-STAGE_AW){1'b0}}, st_free};
    assign fill = {{(AW-FRONT_AW){1'b0}}, fr_fill};

    // ---------------- SDRAM channel 1 (request held until ready) ----------------
    reg               p_req, p_wr;
    reg  [LAW-2:0]    p_addr;
    reg  [15:0]       p_wdata;
    reg  [1:0]        p_mask;
    assign phys_req = p_req; assign phys_wr_en = p_wr; assign phys_addr = p_addr | BASE_W; assign phys_wr_data = p_wdata;
    assign phys_wr_mask = p_mask;

    // ---------------- mover ----------------
    localparam [3:0] S_IDLE = 4'd0, S_W0 = 4'd1, S_W1 = 4'd2, S_W2 = 4'd3, S_W3 = 4'd4, S_WREQ = 4'd5,
                     S_RREQ = 4'd6, S_RP0 = 4'd7, S_RP1 = 4'd8, S_RCOMMIT = 4'd9, S_GAP = 4'd10;
    reg [3:0]        st;
    reg [RING_AW:0]  wp, rp;
    reg              aborted, lastw, rn2;
    reg [7:0]        wb0, wb1;
    reg [15:0]       rword;
    wire [RING_AW:0] ring_fill = wp - rp;
    wire [RING_AW:0] ring_room = (1 << RING_AW) - ring_fill;
    wire             can_w = (st_fill != 0) && (ring_room >= 2);
    wire             can_r = (ring_fill != 0) && (fr_free >= 4);

    assign st_adv    = (st == S_WREQ) && phys_ready && !aborted && !clear;
    assign fr_wr     = (st == S_RP0 || st == S_RP1) && !aborted;
    // buffer integrity check: every byte that has been through the SDRAM, in stream order (STATUS [76:79]; m5_host compares it
    // with the CRC of the DATA bytes it sent). A RESET (clear) restarts it.
    function [31:0] crc32_b; input [31:0] c; input [7:0] d; integer k; reg [31:0] x;
        begin x = c ^ {24'd0, d}; for (k = 0; k < 8; k = k + 1) x = x[0] ? ((x >> 1) ^ 32'hEDB88320) : (x >> 1); crc32_b = x; end
    endfunction
    always @(posedge clk or negedge rst_n)
        if (!rst_n)      buf_crc <= 32'hFFFFFFFF;
        else if (clear)  buf_crc <= 32'hFFFFFFFF;
        else if (fr_wr)  buf_crc <= crc32_b(buf_crc, rbyte);
    assign fr_commit = (st == S_RCOMMIT) && !aborted;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; wp <= 0; rp <= 0; aborted <= 1'b0; lastw <= 1'b0; st_off <= 1'b0; wn2 <= 1'b0; rn2 <= 1'b0;
            p_req <= 1'b0; p_wr <= 1'b0; p_addr <= 0; p_wdata <= 16'd0; p_mask <= 2'b00; wb0 <= 8'd0; wb1 <= 8'd0;
            rbyte <= 8'd0; rword <= 16'd0;
        end else begin
            case (st)
                S_IDLE: begin
                    st_off <= 1'b0;
                    if (can_r && (!can_w || lastw)) begin
                        rn2 <= (ring_fill >= 2) && !rp[0];
                        p_req <= 1'b1; p_wr <= 1'b0; p_addr <= {{(LAW-RING_AW){1'b0}}, rp[RING_AW-1:1]};
                        aborted <= 1'b0; lastw <= 1'b0; st <= S_RREQ;
                    end else if (can_w) begin
                        aborted <= 1'b0; lastw <= 1'b1; st <= S_W0;
                    end
                end
                S_W0: st <= S_W1;                                    // stage byte 0 is read
                S_W1: begin
                    wb0 <= st_data;
                    wn2 <= (st_fill >= 2) && !wp[0];
                    if ((st_fill >= 2) && !wp[0]) begin st_off <= 1'b1; st <= S_W2; end else st <= S_W3;
                end
                S_W2: st <= S_W3;                                    // stage byte 1 is read
                S_W3: begin
                    if (wn2) wb1 <= st_data;
                    p_req <= 1'b1; p_wr <= 1'b1; p_addr <= {{(LAW-RING_AW){1'b0}}, wp[RING_AW-1:1]};
                    p_wdata <= wn2 ? {st_data, wb0} : {wb0, wb0};
                    p_mask  <= wn2 ? 2'b00 : (wp[0] ? 2'b01 : 2'b10);    // 1 = do not write that byte
                    st <= S_WREQ;
                end
                S_WREQ: if (phys_ready) begin
                    p_req <= 1'b0;
                    if (!aborted && !clear) wp <= wp + (wn2 ? 2 : 1);
                    st_off <= 1'b0;
                    st <= S_GAP;
                end
                S_RREQ: if (phys_ready) begin
                    p_req <= 1'b0; rword <= phys_rd_data;
                    rbyte <= (rn2 || !rp[0]) ? phys_rd_data[7:0] : phys_rd_data[15:8];
                    st <= S_RP0;
                end
                S_RP0: begin                                         // push the (first) byte
                    if (rn2) begin rbyte <= rword[15:8]; st <= S_RP1; end else st <= S_RCOMMIT;
                end
                S_RP1: st <= S_RCOMMIT;                              // push the second byte
                S_RCOMMIT: begin
                    if (!aborted && !clear) rp <= rp + (rn2 ? 2 : 1);
                    st <= S_GAP;
                end
                S_GAP: st <= S_IDLE;
                default: st <= S_IDLE;
            endcase
            if (clear) begin wp <= 0; rp <= 0; aborted <= 1'b1; end
        end
    end

    assign fill_all = {{(31-STAGE_AW){1'b0}}, st_fill} + {{(31-RING_AW){1'b0}}, ring_fill} + {{(31-FRONT_AW){1'b0}}, fr_fill};
    assign empty    = (fill_all == 32'd0);
endmodule
