// SPDX-License-Identifier: BSD-3-Clause
// sdram_byte_port.v
//
// Adapter presenting an 8-bit-wide logical req/valid port (matching what
// gw_bitreader_stream.v's FIFO backing store will need for compressed
// bytes) on top of sdram_ctrl.v's 16-bit-wide ch1 physical channel.
//
// Address mapping: logical byte address `addr` maps to physical word
// address addr[N:1] (i.e. addr>>1), with addr[0] selecting which byte
// of that 16-bit word.
//
// Writes use the physical channel's DQM byte mask (wr_mask) to write
// only the targeted byte, so a single compressed byte can be written
// without a read-modify-write cycle -- see sdram_ctrl.v's port-contract
// comment for the DQM convention (bit0=lower byte, bit1=upper byte,
// 1=mask/don't-write that byte).
//
// Unlike sdram_sample_port.v, one logical access here is exactly one
// physical transaction (no splitting needed), so this is a much
// simpler, mostly-combinational wrapper with a tiny 2-state handshake
// just to hold the physical request stable until accepted.

module sdram_byte_port #(
    parameter LOGICAL_ADDR_WIDTH = 23
) (
    input  wire clk,
    input  wire rst_n,

    input  wire                          req,
    input  wire                          wr_en,
    input  wire [LOGICAL_ADDR_WIDTH-1:0] addr,
    input  wire [7:0]                    wr_data,
    output reg                           ready,
    output reg                           rd_valid,
    output reg  [7:0]                    rd_data,

    output reg                              phys_req,
    output reg                              phys_wr_en,
    output reg  [LOGICAL_ADDR_WIDTH-2:0]    phys_addr,
    output reg  [15:0]                      phys_wr_data,
    output reg  [1:0]                       phys_wr_mask,
    input  wire                             phys_ready,
    input  wire                             phys_rd_valid,
    input  wire [15:0]                      phys_rd_data
);

    localparam S_IDLE = 0, S_WAIT = 1, S_DONE = 2;

    reg [1:0] state;
    reg       byte_sel_latched;
                                   // access targets -- latched at issue
                                   // time so it's still correct at
                                   // completion even though the client's
                                   // own `addr` is only guaranteed
                                   // stable up to when OUR ready pulses,
                                   // not necessarily bit-for-bit re-read
                                   // by us mid-transaction.

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state            <= S_IDLE;
            phys_req         <= 1'b0;
            phys_wr_en       <= 1'b0;
            phys_addr        <= 0;
            phys_wr_data     <= 16'd0;
            phys_wr_mask     <= 2'b00;
            byte_sel_latched <= 1'b0;
            ready            <= 1'b0;
            rd_valid         <= 1'b0;
            rd_data          <= 8'd0;
        end else begin
            ready    <= 1'b0;
            rd_valid <= 1'b0;
            phys_req <= 1'b0;

            case (state)
                S_IDLE: begin
                    if (req) begin
                        byte_sel_latched <= addr[0];
                        phys_req         <= 1'b1;
                        phys_wr_en       <= wr_en;
                        phys_addr        <= addr[LOGICAL_ADDR_WIDTH-1:1];
                        // Replicate the byte into both halves of the
                        // physical word; wr_mask picks which half
                        // actually gets written, so the other half's
                        // content here is a don't-care.
                        phys_wr_data     <= {wr_data, wr_data};
                        // addr[0]==0 -> targeting the LOWER byte -> mask
                        // OUT the upper byte (dqm=2'b10). addr[0]==1 ->
                        // targeting the UPPER byte -> mask out the lower
                        // byte (dqm=2'b01).
                        phys_wr_mask     <= addr[0] ? 2'b01 : 2'b10;
                        state            <= S_WAIT;
                    end
                end

                S_WAIT: begin
                    if (!phys_ready) begin
                        phys_req <= 1'b1;
                    end else begin
                        ready <= 1'b1;
                        if (!phys_wr_en) begin
                            rd_valid <= 1'b1;
                            rd_data  <= byte_sel_latched ? phys_rd_data[15:8]
                                                          : phys_rd_data[7:0];
                        end
                        state <= S_DONE;
                    end
                end

                // One-cycle buffer before re-arming S_IDLE -- same fix,
                // same reason, as sdram_sample_port.v's S_DONE state (see
                // that file's comment for the full race description). A
                // synchronous hardware consumer cannot drop `req` any
                // faster than one cycle after seeing `ready`; without this
                // state, S_IDLE would re-check `req` on the SAME edge
                // `ready` first becomes visible, using the consumer's
                // still-stale value from the transaction that just
                // completed, and launch a spurious duplicate transaction.
                S_DONE: begin
                    state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
