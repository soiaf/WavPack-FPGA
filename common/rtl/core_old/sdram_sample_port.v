// SPDX-License-Identifier: BSD-3-Clause
// sdram_sample_port.v   32-bit logical port over sdram_ctrl's 16-bit channel 0
//
// Each logical access is two back-to-back 16-bit physical transactions (low half then high half, no byte masking).
// logical address N maps to physical words 2N and 2N+1. Hold req + addr until ready; ready/rd_valid/rd_data as in bram_sample_port.
// Not used by the default build (the decorrelation sample buffer is bram_sample_port); kept as the SAMPLE_MEM = 0 option.

module sdram_sample_port #(
    parameter LOGICAL_ADDR_WIDTH = 22
                                         // LOGICAL_ADDR_WIDTH + 1 must not exceed the controller's CHAN_ADDR_WIDTH.
) (
    input  wire clk,
    input  wire rst_n,

    input  wire                              req,
    input  wire                              wr_en,
    input  wire [LOGICAL_ADDR_WIDTH-1:0]     addr,
    input  wire signed [31:0]                wr_data,
    output reg                               ready,
    output reg                               rd_valid,
    output reg  signed [31:0]                rd_data,

    output reg                               phys_req,
    output reg                               phys_wr_en,
    output reg  [LOGICAL_ADDR_WIDTH:0]       phys_addr,
    output reg  [15:0]                       phys_wr_data,
    output reg  [1:0]                        phys_wr_mask,
    input  wire                              phys_ready,
    input  wire                              phys_rd_valid,
    input  wire [15:0]                       phys_rd_data
);

    localparam S_IDLE = 0, S_LOW_WAIT = 1, S_HIGH_ISSUE = 2, S_HIGH_WAIT = 3,
               S_DONE = 4;

    reg [2:0]  state;
    reg        cur_wr_en;
    reg [15:0] low_half_captured;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= S_IDLE;
            phys_req     <= 1'b0;
            phys_wr_en   <= 1'b0;
            phys_addr    <= 0;
            phys_wr_data <= 16'd0;
            phys_wr_mask <= 2'b00;
            ready        <= 1'b0;
            rd_valid     <= 1'b0;
            rd_data      <= 32'sd0;
            cur_wr_en    <= 1'b0;
            low_half_captured <= 16'd0;
        end else begin
            ready    <= 1'b0;
            rd_valid <= 1'b0;
            phys_req <= 1'b0;

            case (state)
                S_IDLE: begin
                    if (req) begin
                        cur_wr_en    <= wr_en;
                        phys_req     <= 1'b1;
                        phys_wr_en   <= wr_en;
                        phys_addr    <= {addr, 1'b0};
                        phys_wr_data <= wr_data[15:0];
                        phys_wr_mask <= 2'b00;
                        state        <= S_LOW_WAIT;
                    end
                end

                S_LOW_WAIT: begin
                    if (!phys_ready) begin
                        phys_req <= 1'b1;
                    end else begin
                        if (!cur_wr_en)
                            low_half_captured <= phys_rd_data;
                        state <= S_HIGH_ISSUE;
                    end
                end

                S_HIGH_ISSUE: begin
                    phys_req     <= 1'b1;
                    phys_wr_en   <= cur_wr_en;
                    phys_addr    <= {addr, 1'b1};
                    phys_wr_data <= wr_data[31:16];
                    phys_wr_mask <= 2'b00;
                    state        <= S_HIGH_WAIT;
                end

                S_HIGH_WAIT: begin
                    if (!phys_ready) begin
                        phys_req <= 1'b1;
                    end else begin
                        ready <= 1'b1;
                        if (!cur_wr_en) begin
                            rd_valid <= 1'b1;
                            rd_data  <= {phys_rd_data, low_half_captured};
                        end
                        state <= S_DONE;
                    end
                end

                // One-cycle done state: a registered consumer drops req one clock after it sees ready, so S_IDLE must not look at req on that same edge (reference 15.3).
                S_DONE: begin
                    state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
