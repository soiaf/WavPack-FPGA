// SPDX-License-Identifier: BSD-3-Clause
// stream_desc_q.v
//
// Block-descriptor queue: 2**NS_LOG2 slots of 2048 bytes (one BLOCK frame
// payload each).  Same provisional-write idea as stream_byte_fifo.v: the
// payload is written into the next free slot while the frame is being
// received; `wr_commit` publishes it (recording its length), `wr_abort`
// discards it.  `wr_start` rewinds the byte offset at the start of a frame.
//
// READ SIDE: `head_valid` says a descriptor is queued; `head_len` is its
// length.  The reader drives `rd_addr` (byte offset in the head slot) and
// gets the byte on `rd_data` ONE cycle later (registered read).  `release`
// pops the head slot.  `has_space` is true when at least one slot is free.

module stream_desc_q #(
    parameter NS_LOG2 = 2
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clear,
    input  wire        wr_start,
    input  wire        wr_en,
    input  wire [7:0]  wr_data,
    input  wire        wr_commit,
    input  wire [11:0] wr_len,
    input  wire        wr_abort,
    output wire        has_space,
    output wire        head_valid,
    output wire [11:0] head_len,
    input  wire [10:0] rd_addr,
    output reg  [7:0]  rd_data,
    input  wire        rel
);
    localparam NS = (1 << NS_LOG2);

    reg [7:0]  mem [0:NS*2048-1];
    reg [11:0] lens [0:NS-1];

    reg [NS_LOG2:0] wcnt;
    reg [NS_LOG2:0] rcnt;
    reg [10:0]      woff;

    wire [NS_LOG2-1:0] wslot = wcnt[NS_LOG2-1:0];
    wire [NS_LOG2-1:0] rslot = rcnt[NS_LOG2-1:0];
    wire [NS_LOG2:0]   used  = wcnt - rcnt;

    assign has_space  = (used != NS);
    assign head_valid = (used != 0);
    assign head_len   = lens[rslot];

    always @(posedge clk) begin
        if (wr_en) mem[{wslot, woff}] <= wr_data;
    end
    always @(posedge clk) begin
        rd_data <= mem[{rslot, rd_addr}];
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wcnt <= 0; rcnt <= 0; woff <= 11'd0;
        end else if (clear) begin
            wcnt <= 0; rcnt <= 0; woff <= 11'd0;
        end else begin
            if (wr_start)  woff <= 11'd0;
            if (wr_en)     woff <= woff + 1'b1;
            if (wr_commit) begin
                lens[wslot] <= wr_len;
                wcnt <= wcnt + 1'b1;
            end
            if (wr_abort)  woff <= 11'd0;
            if (rel)       rcnt <= rcnt + 1'b1;
        end
    end
`ifdef FORMAL
    // the formal specification: common/formal/desc_q.sby
    `include "stream_desc_q_fv.vh"
`endif
endmodule
