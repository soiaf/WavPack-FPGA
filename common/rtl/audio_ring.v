// SPDX-License-Identifier: BSD-3-Clause
// audio_ring.v   (main clock domain)
//
// Output ring buffer between the decoder side and the audio clock domain.
// One entry = one stereo frame = 64 bits ({left, right}, 32-bit samples,
// left-justified). Storage is a single-port-style BRAM array (one write
// port, one read port, both on `clk`), written by the producer and drained
// by a small mover into the (distributed-RAM) async_fifo that crosses into
// the audio domain.
//
//   producer:  wr_valid / wr_data / wr_ready   (accept when wr_valid && wr_ready)
//   to async FIFO write side: fifo_winc / fifo_wdata, gated by fifo_wfull
//
// BRAM inference: the memory array is written and read in ONE reset-free
// always block with an unconditional registered read (same recipe as
// bram_sample_port.v). `level` is the number of frames currently stored.
//
// Mover timing (2 clocks per frame; the audio side needs one frame per 256+
// audio clocks, so this is never the bottleneck):
//   M_IDLE: if (level != 0 && !fifo_wfull) -> M_PUSH. During this clock the
//           registered read captures mem[rd_ptr] into rd_q.
//   M_PUSH: fifo_winc=1, fifo_wdata=rd_q; rd_ptr++, level--.
// The only thing that can make fifo_wfull rise is our own push, and the
// async_fifo's full flag is conservative (never falsely "not full"), so a
// push decided in M_IDLE is always legal one clock later.

module audio_ring #(
    parameter AW = 13,
    parameter DW = 64
) (
    input  wire          clk,
    input  wire          rst_n,

    input  wire          wr_valid,
    input  wire [DW-1:0] wr_data,
    output wire          wr_ready,

    input  wire          fifo_wfull,
    output wire          fifo_winc,
    output wire [DW-1:0] fifo_wdata,

    output reg  [AW:0]   level
);

    localparam DEPTH = 1 << AW;

    reg [DW-1:0] mem [0:DEPTH-1];
    reg [DW-1:0] rd_q;
    reg [AW-1:0] wr_ptr, rd_ptr;

    wire wr_en = wr_valid && wr_ready;
    assign wr_ready = (level != DEPTH);

    always @(posedge clk) begin
        if (wr_en) mem[wr_ptr] <= wr_data;
        rd_q <= mem[rd_ptr];
    end

    localparam M_IDLE = 1'b0, M_PUSH = 1'b1;
    reg mstate;

    assign fifo_winc  = (mstate == M_PUSH);
    assign fifo_wdata = rd_q;

    wire pop = (mstate == M_PUSH);

    always @(posedge clk) begin
        if (!rst_n) begin
            wr_ptr <= {AW{1'b0}};
            rd_ptr <= {AW{1'b0}};
            level  <= {(AW+1){1'b0}};
            mstate <= M_IDLE;
        end else begin
            if (wr_en) wr_ptr <= wr_ptr + 1'b1;
            if (pop)   rd_ptr <= rd_ptr + 1'b1;
            case ({wr_en, pop})
                2'b10:   level <= level + 1'b1;
                2'b01:   level <= level - 1'b1;
                default: level <= level;
            endcase

            case (mstate)
                M_IDLE: if (level != 0 && !fifo_wfull) mstate <= M_PUSH;
                M_PUSH: mstate <= M_IDLE;
            endcase
        end
    end

endmodule
