// SPDX-License-Identifier: BSD-3-Clause
// decorr_mono_generic.v   WavPack generic positive-term (1..8) mono decorrelation pass
//
//   Single-channel version of decorr_generic: 8-deep circular buffer, READ_CIRC registers the runtime-indexed mux output,
//   UPDATE multiplies, ROTATE re-indexes the buffer after the last sample (one position per clock, m times).
//
// Mono: one channel (A), direct sample addressing, one read and one write per sample; terms -1/-2/-3 do not exist for mono.
//
// Interface: host_wr_* / host_rd_* load and read back the state and samples (interleaved A,B,A,B addressing, only while !busy);
// mem_* is the port to the shared sample buffer through decorr_mem_arbiter (one read and one write per sample, in place).
// Every req/ready boundary has a one-cycle done state (reference 15.3).
// Pass (for 75 MHz timing): a streaming run on bram_sample_port's streaming side, 3 clocks per sample: predict (circular-buffer read), multiply, add.
// The product is registered (multiply and add in separate clocks) so the update path fits 75 MHz. Per word read in cycle t:
// t+2 data, t+3, t+4 the later steps; the write-back goes out the clock after its step. mem_* is used only for host loads
// (the SDRAM sample buffer option is not supported).
// Design notes: reference manual 8.1 and 15.19.

module decorr_mono_generic #(
    parameter SAMPLE_WIDTH       = 32,
    parameter WEIGHT_WIDTH       = 16,
    parameter MAX_SAMPLES        = 4096,
    parameter LOGICAL_ADDR_WIDTH = 22,
    parameter BASE_ADDR          = 0,
    parameter STREAM             = 1   // must be 1 (kept for the instance parameter)
                                           // shared sample-buffer base address; 0 is right because only one core runs at a time
) (
    input  wire                         clk,
    input  wire                         rst_n,

    input  wire                         start,
    input  wire [15:0]                  sample_count,
    input  wire [3:0]                   term_in,
    output reg                          done,
    output reg                          busy,

    input  wire signed [WEIGHT_WIDTH-1:0] delta,
    input  wire signed [WEIGHT_WIDTH-1:0] weight_A_in,
    input  wire signed [SAMPLE_WIDTH-1:0] samples_A0_in, samples_A1_in,
    input  wire signed [SAMPLE_WIDTH-1:0] samples_A2_in, samples_A3_in,
    input  wire signed [SAMPLE_WIDTH-1:0] samples_A4_in, samples_A5_in,
    input  wire signed [SAMPLE_WIDTH-1:0] samples_A6_in, samples_A7_in,

    output reg  signed [WEIGHT_WIDTH-1:0] weight_A_out,
    output reg  signed [SAMPLE_WIDTH-1:0] samples_A0_out, samples_A1_out,
    output reg  signed [SAMPLE_WIDTH-1:0] samples_A2_out, samples_A3_out,
    output reg  signed [SAMPLE_WIDTH-1:0] samples_A4_out, samples_A5_out,
    output reg  signed [SAMPLE_WIDTH-1:0] samples_A6_out, samples_A7_out,

    // Host load (req/ready handshake); only while !busy.
    input  wire                         host_wr_req,
    input  wire [$clog2(MAX_SAMPLES)-1:0] host_wr_addr,
    input  wire signed [SAMPLE_WIDTH-1:0] host_wr_data,
    output reg                          host_wr_ready,

    // Host read-back (req/valid handshake); only while !busy.
    input  wire                          host_rd_req,
    input  wire [$clog2(MAX_SAMPLES)-1:0] host_rd_addr,
    output reg                            host_rd_valid,
    output reg  signed [SAMPLE_WIDTH-1:0] host_rd_data,

    // Shared sample-buffer port (through decorr_mem_arbiter).
    output reg                              mem_req,
    output reg                              mem_wr_en,
    output reg  [LOGICAL_ADDR_WIDTH-1:0]    mem_addr,
    output reg  signed [SAMPLE_WIDTH-1:0]   mem_wr_data,
    input  wire                             mem_ready,
    input  wire                             mem_rd_valid,
    input  wire signed [SAMPLE_WIDTH-1:0]   mem_rd_data,

    // Streaming side of bram_sample_port: read data arrives 2 clocks after s_rd_en / s_rd_addr.
    output reg                              s_rd_en,
    output reg  [LOGICAL_ADDR_WIDTH-1:0]    s_rd_addr,
    input  wire                             s_rd_valid,
    input  wire signed [SAMPLE_WIDTH-1:0]   s_rd_data,
    output reg                              s_wr_en,
    output reg  [LOGICAL_ADDR_WIDTH-1:0]    s_wr_addr,
    output reg  signed [SAMPLE_WIDTH-1:0]   s_wr_data
);

    localparam ADDR_WIDTH = $clog2(MAX_SAMPLES);

    localparam S_IDLE         = 4'd0,
               S_HOST_WR_WAIT = 4'd1,
               S_HOST_RD_WAIT = 4'd2,
               S_STREAM   = 4'd3,
               S_READ_WAIT    = 4'd4,
               S_READ_CIRC    = 4'd5,
               S_UPDATE       = 4'd6,
               S_WRITE_ISSUE  = 4'd7,
               S_WRITE_WAIT   = 4'd8,
               S_ROTATE       = 4'd9,
               S_DONE         = 4'd10,
               // One-cycle done state: a registered host can drop its request before S_IDLE looks again (reference 15.3).
               S_HOST_DONE    = 4'd11;

    reg [3:0] state;

    reg [ADDR_WIDTH-1:0]          fsm_addr;
    reg signed [SAMPLE_WIDTH-1:0] in_A_reg;
    reg signed [SAMPLE_WIDTH-1:0] pending_A0;

    reg signed [WEIGHT_WIDTH-1:0] weight_A;
    reg signed [SAMPLE_WIDTH-1:0] samples_A [0:7];
    // m is kept as separate identical copies, one per wide mux (for 75 MHz timing): a single 3-bit m fanned out to the
    // 8:1 read mux and the eight rotate muxes (hundreds of LUTs), and the placer put it 180 tiles from its own incrementer.
    // (* keep *) stops yosys from merging the copies back into one register.
    reg [2:0] k;
    (* keep *) reg [2:0] m_rdA;
    (* keep *) reg [2:0] m_rotA;

    // Streaming run: slot / pair counters, write count and the per-word tag pipeline (i0 address out .. i4).
    reg [2:0]      sl;
    reg [ADDR_WIDTH:0]       pj, pj_last;
    reg [ADDR_WIDTH+1:0]     wr_cnt, w_last;
    reg                rd_go;
    reg                i0_v, i1_v, i2_v, i3_v, i4_v;
    reg                i0_b, i1_b, i2_b, i3_b, i4_b;      // channel: 0 = A, 1 = B
    reg [ADDR_WIDTH+1:0]     i0_a, i1_a, i2_a, i3_a, i4_a;      // word address (without BASE_ADDR)

    reg [ADDR_WIDTH:0] idx;
    reg [15:0]         total;

    // Pipeline register: circular-buffer read captured in S_READ_CIRC, used in S_UPDATE.
    reg signed [SAMPLE_WIDTH-1:0] sam_A_reg;

    // Runtime-indexed (8-to-1 mux).
    wire signed [SAMPLE_WIDTH-1:0] sam_A_circ = samples_A[m_rdA];

    wire signed [SAMPLE_WIDTH+WEIGHT_WIDTH+3:0] mul_A = weight_A * sam_A_reg;
    reg  signed [SAMPLE_WIDTH+WEIGHT_WIDTH+3:0] product_A;
    wire signed [SAMPLE_WIDTH+3:0] apply_A = (product_A + 512) >>> 10;
    wire signed [SAMPLE_WIDTH-1:0] new_A0 = apply_A + in_A_reg;
    wire sign_differs_A = (sam_A_reg[SAMPLE_WIDTH-1] ^ in_A_reg[SAMPLE_WIDTH-1]);

    wire [LOGICAL_ADDR_WIDTH-1:0] addr = BASE_ADDR + fsm_addr;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= S_IDLE;
            m_rdA <= 3'd0; m_rotA <= 3'd0;   // constant reset: without one Vivado builds the (* keep *) copies as FF + latch pairs
            busy          <= 1'b0;
            done          <= 1'b0;
            host_wr_ready <= 1'b0;
            host_rd_valid <= 1'b0;
            fsm_addr      <= 0;
            mem_req       <= 1'b0;
            mem_wr_en     <= 1'b0;
            mem_addr      <= 0;
            mem_wr_data   <= 0;
            s_rd_en       <= 1'b0;
            s_rd_addr     <= 0;
            s_wr_en       <= 1'b0;
            s_wr_addr     <= 0;
            s_wr_data     <= 0;
            rd_go         <= 1'b0;
            i0_v <= 1'b0; i1_v <= 1'b0; i2_v <= 1'b0; i3_v <= 1'b0; i4_v <= 1'b0;
        end else begin
            done          <= 1'b0;
            host_wr_ready <= 1'b0;
            host_rd_valid <= 1'b0;
            mem_req       <= 1'b0;
            s_rd_en       <= 1'b0;
            s_wr_en       <= 1'b0;

            case (state)
                S_IDLE: begin
                    if (start) begin
                        weight_A     <= weight_A_in;
                        samples_A[0] <= samples_A0_in; samples_A[1] <= samples_A1_in;
                        samples_A[2] <= samples_A2_in; samples_A[3] <= samples_A3_in;
                        samples_A[4] <= samples_A4_in; samples_A[5] <= samples_A5_in;
                        samples_A[6] <= samples_A6_in; samples_A[7] <= samples_A7_in;
                        m_rdA <= 3'd0; m_rotA <= 3'd0;
                        k            <= term_in[2:0];
                        idx          <= 0;
                        total        <= sample_count;
                        sl <= 0; pj <= 0; pj_last <= sample_count[ADDR_WIDTH:0] - 1'b1; rd_go <= 1'b1;
                        wr_cnt <= 0; w_last <= sample_count[ADDR_WIDTH:0] - 1'b1;
                        i0_v <= 1'b0; i1_v <= 1'b0; i2_v <= 1'b0; i3_v <= 1'b0; i4_v <= 1'b0;
                        busy         <= 1'b1;
                        if (sample_count == 0) begin
                            state <= S_ROTATE;
                        end else begin
                            fsm_addr <= 0;
                            state    <= S_STREAM;
                        end
                    end else if (host_wr_req) begin
                        mem_req     <= 1'b1;
                        mem_wr_en   <= 1'b1;
                        mem_addr    <= BASE_ADDR + host_wr_addr;
                        mem_wr_data <= host_wr_data;
                        state       <= S_HOST_WR_WAIT;
                    end else if (host_rd_req) begin
                        mem_req   <= 1'b1;
                        mem_wr_en <= 1'b0;
                        mem_addr  <= BASE_ADDR + host_rd_addr;
                        state     <= S_HOST_RD_WAIT;
                    end
                end

                S_HOST_WR_WAIT: begin
                    if (!mem_ready) begin
                        mem_req <= 1'b1;
                    end else begin
                        host_wr_ready <= 1'b1;
                        state         <= S_HOST_DONE;
                    end
                end

                S_HOST_RD_WAIT: begin
                    if (!mem_ready) begin
                        mem_req <= 1'b1;
                    end else begin
                        host_rd_valid <= 1'b1;
                        host_rd_data  <= mem_rd_data;
                        state         <= S_HOST_DONE;
                    end
                end

                S_HOST_DONE: begin
                    state <= S_IDLE;
                end

                S_STREAM: begin
                    // Issue: slot pattern A idle idle per sample.
                    i0_v <= 1'b0;
                    if (rd_go) begin
                        sl <= (sl == 2) ? 0 : sl + 1'b1;
                        if (sl == 2) begin pj <= pj + 1'b1; if (pj == pj_last) rd_go <= 1'b0; end
                        if (sl == 0) begin
                            s_rd_en <= 1'b1; s_rd_addr <= BASE_ADDR + pj;
                            i0_v <= 1'b1; i0_b <= 1'b0; i0_a <= pj;
                        end
                    end

                    i1_v <= i0_v; i1_b <= i0_b; i1_a <= i0_a;
                    i2_v <= i1_v; i2_b <= i1_b; i2_a <= i1_a;
                    i3_v <= i2_v; i3_b <= i2_b; i3_a <= i2_a;
                    i4_v <= i3_v; i4_b <= i3_b; i4_a <= i3_a;

                    // A, data (i2)
                    if (i2_v) begin
                        in_A_reg <= s_rd_data;
                        sam_A_reg <= sam_A_circ;
                    end

                    // A, step 3 (i3)
                    if (i3_v) begin
                        product_A <= mul_A;
                    end

                    // A, step 4 (i4)
                    if (i4_v) begin
                        samples_A[k] <= new_A0;
                        if (sam_A_reg != 0 && in_A_reg != 0) begin
                            if (sign_differs_A) weight_A <= weight_A - delta;
                            else                weight_A <= weight_A + delta;
                        end
                        m_rdA <= m_rdA + 3'd1; m_rotA <= m_rotA + 3'd1;
                        k <= k + 3'd1;
                        s_wr_en   <= 1'b1;
                        s_wr_addr <= BASE_ADDR + i4_a;
                        s_wr_data <= new_A0;
                        wr_cnt    <= wr_cnt + 1'b1;
                        if (wr_cnt == w_last) state <= S_ROTATE;
                    end
                end

                S_ROTATE: begin
                    // Rotate one position per clock, m_rot times (for 75 MHz timing): after k steps samples[i] = old[(i + k) & 7],
                    // the same result as the former one-clock rotation by m_rot, with 2:1 instead of 8:1 muxes (at most 7 extra clocks).
                    if (m_rotA != 3'd0) begin
                        samples_A[0] <= samples_A[1];
                        samples_A[1] <= samples_A[2];
                        samples_A[2] <= samples_A[3];
                        samples_A[3] <= samples_A[4];
                        samples_A[4] <= samples_A[5];
                        samples_A[5] <= samples_A[6];
                        samples_A[6] <= samples_A[7];
                        samples_A[7] <= samples_A[0];
                        m_rotA <= m_rotA - 3'd1;
                    end
                    if (m_rotA == 3'd0) state <= S_DONE;
                end

                S_DONE: begin
                    weight_A_out   <= weight_A;
                    samples_A0_out <= samples_A[0]; samples_A1_out <= samples_A[1];
                    samples_A2_out <= samples_A[2]; samples_A3_out <= samples_A[3];
                    samples_A4_out <= samples_A[4]; samples_A5_out <= samples_A[5];
                    samples_A6_out <= samples_A[6]; samples_A7_out <= samples_A[7];
                    busy  <= 1'b0;
                    done  <= 1'b1;
                    state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
