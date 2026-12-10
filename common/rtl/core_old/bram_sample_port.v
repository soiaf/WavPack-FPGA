// SPDX-License-Identifier: BSD-3-Clause
// bram_sample_port.v   shared decorrelation sample buffer in block RAM
//
// Same 32-bit logical port as sdram_sample_port (req / wr_en / addr / wr_data -> ready / rd_valid / rd_data), so decorr_mem_arbiter and the
// nine cores do not care which one is behind it. 4096 x 32 bit = 8 DP16KD; one 32-bit access takes 4 clocks (about 28 through SDRAM).
//
// Handshake: hold req, wr_en, addr, wr_data until `ready` pulses for one clock; a read's rd_valid and rd_data arrive in that same clock.
// A one-cycle S_DONE follows before a new req is looked at (reference 15.3).   IDLE -> ACC -> RESP -> DONE.
// Addressing: only the low DEPTH_LOG2 bits address the RAM. An address >= 2^DEPTH_LOG2 completes its handshake but the write is
// suppressed, the read returns 0 and `oor_sticky` latches until reset (a too-large call cannot alias and corrupt data).
// Memory style: the array has its own reset-free always block so Yosys infers block RAM (reference 15.5). Requires LOGICAL_ADDR_WIDTH > DEPTH_LOG2.
// Streaming side (used by the generic decorrelation cores and the fusion seed / final copies): one read and one write per clock, no handshake. The RAM is simple
// dual-port (separate read and write address). A read presented in cycle t (s_rd_en, s_rd_addr) returns s_rd_data in cycle t+2 (BRAM + output
// register); s_rd_valid marks it. A write presented in cycle t (s_wr_en, s_wr_addr, s_wr_data) lands at the end of cycle t. The streaming side
// has priority over the handshake FSM; the user must not use both at once (the fusion module runs one core at a time).
// Out-of-range streaming addresses behave like the handshake path: the write is suppressed, the read returns 0, oor_sticky latches.

module bram_sample_port #(
    parameter LOGICAL_ADDR_WIDTH = 22,
    parameter DEPTH_LOG2         = 12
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

    input  wire                              s_rd_en,
    input  wire [LOGICAL_ADDR_WIDTH-1:0]     s_rd_addr,
    output reg                               s_rd_valid,
    output reg  signed [31:0]                s_rd_data,
    input  wire                              s_wr_en,
    input  wire [LOGICAL_ADDR_WIDTH-1:0]     s_wr_addr,
    input  wire signed [31:0]                s_wr_data,

    output reg                               oor_sticky
);

    localparam DEPTH = 1 << DEPTH_LOG2;

    localparam S_IDLE = 2'd0, S_ACC = 2'd1, S_RESP = 2'd2, S_DONE = 2'd3;

    reg [1:0]                state;
    reg [DEPTH_LOG2-1:0]     ram_addr;
    reg                      ram_we;
    reg signed [31:0]        ram_wdata;
    reg                      cur_wr_en;
    reg                      cur_oor;

    wire oor_now = |addr[LOGICAL_ADDR_WIDTH-1:DEPTH_LOG2];
    wire s_rd_oor = |s_rd_addr[LOGICAL_ADDR_WIDTH-1:DEPTH_LOG2];
    wire s_wr_oor = |s_wr_addr[LOGICAL_ADDR_WIDTH-1:DEPTH_LOG2];

    // RAM port selection: the streaming side wins.
    wire [DEPTH_LOG2-1:0] ra  = s_rd_en ? s_rd_addr[DEPTH_LOG2-1:0] : ram_addr;
    wire                  we  = s_wr_en ? !s_wr_oor : ram_we;
    wire [DEPTH_LOG2-1:0] wa  = s_wr_en ? s_wr_addr[DEPTH_LOG2-1:0] : ram_addr;
    wire signed [31:0]    wd  = s_wr_en ? s_wr_data : ram_wdata;

    // ---- the RAM: own block, no reset, simple enable ----
    reg signed [31:0] mem [0:DEPTH-1];
    reg signed [31:0] q;

    // Power-up contents 0, like the SDRAM model: avoids X in simulation (maps to BRAM INIT values).
    integer init_i;
    initial begin
        for (init_i = 0; init_i < DEPTH; init_i = init_i + 1) mem[init_i] = 32'sd0;
        q = 32'sd0;
    end

    always @(posedge clk) begin
        if (we) mem[wa] <= wd;
        q <= mem[ra];
    end

    // ---- streaming read pipeline: cycle t address, t+1 q, t+2 s_rd_data ----
    reg s_v1, s_oor1;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s_v1 <= 1'b0; s_oor1 <= 1'b0; s_rd_valid <= 1'b0; s_rd_data <= 32'sd0;
        end else begin
            s_v1       <= s_rd_en;
            s_oor1     <= s_rd_en && s_rd_oor;
            s_rd_valid <= s_v1;
            s_rd_data  <= s_oor1 ? 32'sd0 : q;
        end
    end

    // ---- handshake FSM ----
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= S_IDLE;
            ram_addr   <= {DEPTH_LOG2{1'b0}};
            ram_we     <= 1'b0;
            ram_wdata  <= 32'sd0;
            cur_wr_en  <= 1'b0;
            cur_oor    <= 1'b0;
            ready      <= 1'b0;
            rd_valid   <= 1'b0;
            rd_data    <= 32'sd0;
            oor_sticky <= 1'b0;
        end else begin
            ready    <= 1'b0;
            rd_valid <= 1'b0;
            if ((s_rd_en && s_rd_oor) || (s_wr_en && s_wr_oor)) oor_sticky <= 1'b1;

            case (state)
                S_IDLE: begin
                    if (req) begin
                        cur_wr_en <= wr_en;
                        cur_oor   <= oor_now;
                        ram_addr  <= addr[DEPTH_LOG2-1:0];
                        ram_we    <= wr_en && !oor_now;
                        ram_wdata <= wr_data;
                        if (oor_now) oor_sticky <= 1'b1;
                        state     <= S_ACC;
                    end
                end

                S_ACC: begin
                    ram_we <= 1'b0;
                    state  <= S_RESP;
                end

                S_RESP: begin
                    ready <= 1'b1;
                    if (!cur_wr_en) begin
                        rd_valid <= 1'b1;
                        rd_data  <= cur_oor ? 32'sd0 : q;
                    end
                    state <= S_DONE;
                end

                S_DONE: begin
                    state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
