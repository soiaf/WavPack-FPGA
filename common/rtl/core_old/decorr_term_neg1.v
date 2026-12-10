// SPDX-License-Identifier: BSD-3-Clause
// decorr_term_neg1.v   WavPack term -1 (cross-channel) stereo decorrelation pass
//
//   sam_A = in_A + apply_weight(weight_A, s_A0);  weight_A = update_weight_clip(...)
//   out_A = sam_A
//   s_A0_new = in_B + apply_weight(weight_B, sam_A);  weight_B = update_weight_clip(...)
//   out_B = s_A0_new
//
// Channel B uses channel A's fresh result for the same sample, so the pass takes two clocks per pair (COMPUTE_A registers sam_A,
// COMPUTE_B uses it). update_weight_clip clamps the weight to +-1024; only s_A0 is a real history tap (reference 15.19).
//
// Interface: host_wr_* / host_rd_* load and read back the state and samples (interleaved A,B,A,B addressing, only while !busy);
// mem_* is the port to the shared sample buffer through decorr_mem_arbiter (one read and one write per sample, in place).
// Every req/ready boundary has a one-cycle done state (reference 15.3).
// Pass (for 75 MHz timing): a streaming run on bram_sample_port's streaming side, 4 clocks per pair (A, B, idle, idle): A multiply (from s_A0), A add, B multiply (from A's result), B add.
// The product is registered (multiply and add in separate clocks) so the update path fits 75 MHz. Per word read in cycle t:
// t+2 data, t+3, t+4 the later steps; the write-back goes out the clock after its step. mem_* is used only for host loads
// (the SDRAM sample buffer option is not supported).
// Design notes: reference manual 8.1 and 15.19.
// CROSS_DECORR (hybrid lossless): with cross_en the pass also updates the correction buffer
//   d[B] += apply_weight(wB, A_new + d[A]) - apply_weight(wB, A_new)   (wB before this pair's update)
// as product_D = wB * d[A] next to the existing product (w*(x+d) = w*x + w*d), rounded in step 4 and written to the buffer
// (c_wr_*) the clock after; d[A] is only read. The correction buffer's reads (c_rd_addr) return data with the samples' timing (i2).
module decorr_term_neg1 #(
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
    output reg                          done,
    output reg                          busy,

    input  wire signed [WEIGHT_WIDTH-1:0] delta,
    input  wire signed [WEIGHT_WIDTH-1:0] weight_A_in,
    input  wire signed [WEIGHT_WIDTH-1:0] weight_B_in,
    input  wire signed [SAMPLE_WIDTH-1:0] samples_A0_in,
    input  wire signed [SAMPLE_WIDTH-1:0] samples_A1_in,
    input  wire signed [SAMPLE_WIDTH-1:0] samples_B0_in,
    input  wire signed [SAMPLE_WIDTH-1:0] samples_B1_in,

    output reg  signed [WEIGHT_WIDTH-1:0] weight_A_out,
    output reg  signed [WEIGHT_WIDTH-1:0] weight_B_out,
    output reg  signed [SAMPLE_WIDTH-1:0] samples_A0_out,
    output reg  signed [SAMPLE_WIDTH-1:0] samples_A1_out,
    output reg  signed [SAMPLE_WIDTH-1:0] samples_B0_out,
    output reg  signed [SAMPLE_WIDTH-1:0] samples_B1_out,

    // Host load (req/ready handshake); only while !busy.
    input  wire                             host_wr_req,
    input  wire [$clog2(MAX_SAMPLES*2)-1:0] host_wr_addr,
    input  wire signed [SAMPLE_WIDTH-1:0]   host_wr_data,
    output reg                              host_wr_ready,

    // Host read-back (req/valid handshake); only while !busy.
    input  wire                              host_rd_req,
    input  wire [$clog2(MAX_SAMPLES*2)-1:0]  host_rd_addr,
    output reg                               host_rd_valid,
    output reg  signed [SAMPLE_WIDTH-1:0]    host_rd_data,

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
    output reg  signed [SAMPLE_WIDTH-1:0]   s_wr_data,

    // correction buffer (hybrid lossless CROSS_DECORR)
    input  wire                             cross_en,
    output reg  [$clog2(MAX_SAMPLES):0]     c_rd_addr,
    input  wire signed [SAMPLE_WIDTH-1:0]   c_rd_data,
    output reg                              c_wr_en,
    output reg  [$clog2(MAX_SAMPLES):0]     c_wr_addr,
    output reg  signed [SAMPLE_WIDTH-1:0]   c_wr_data
);

    localparam PAIR_ADDR_WIDTH = $clog2(MAX_SAMPLES);

    localparam S_IDLE          = 4'd0,
               S_HOST_WR_WAIT  = 4'd1,
               S_HOST_RD_WAIT  = 4'd2,
               S_STREAM  = 4'd3,
               S_READ_A_WAIT   = 4'd4,
               S_READ_B_ISSUE  = 4'd5,
               S_READ_B_WAIT   = 4'd6,
               S_COMPUTE_A     = 4'd7,
               S_COMPUTE_B     = 4'd8,
               S_WRITE_A_ISSUE = 4'd9,
               S_WRITE_A_WAIT  = 4'd10,
               S_WRITE_B_ISSUE = 4'd11,
               S_WRITE_B_WAIT  = 4'd12,
               S_DONE          = 4'd13,
               // One-cycle done state: a registered host can drop its request before S_IDLE looks again (reference 15.3).
               S_HOST_DONE     = 4'd14;

    reg [3:0] state;

    reg [PAIR_ADDR_WIDTH-1:0]      fsm_addr;
    reg signed [SAMPLE_WIDTH-1:0]  in_A_reg, in_B_reg;
    reg signed [SAMPLE_WIDTH-1:0]  pending_A0, pending_B0;

    reg signed [WEIGHT_WIDTH-1:0] weight_A, weight_B;
    reg signed [SAMPLE_WIDTH-1:0] samples_A0;
    reg signed [SAMPLE_WIDTH-1:0] samples_A1_hold, samples_B0_hold, samples_B1_hold;
    // Streaming run: slot / pair counters, write count and the per-word tag pipeline (i0 address out .. i4).
    reg [3:0]      sl;
    reg [PAIR_ADDR_WIDTH:0]       pj, pj_last;
    reg [PAIR_ADDR_WIDTH+1:0]     wr_cnt, w_last;
    reg                rd_go;
    reg                i0_v, i1_v, i2_v, i3_v, i4_v;
    reg                i0_b, i1_b, i2_b, i3_b, i4_b;      // channel: 0 = A, 1 = B
    reg [PAIR_ADDR_WIDTH+1:0]     i0_a, i1_a, i2_a, i3_a, i4_a;      // word address (without BASE_ADDR)

    reg [PAIR_ADDR_WIDTH:0]       idx;
    reg [15:0]                    total;

    // Pipeline registers: sam_A and weight_A_next captured in COMPUTE_A, used in COMPUTE_B.
    reg signed [SAMPLE_WIDTH-1:0]   sam_A_reg;
    reg signed [WEIGHT_WIDTH-1:0]   weight_A_next_reg;

    wire signed [SAMPLE_WIDTH+WEIGHT_WIDTH+3:0] mul_A = weight_A * samples_A0;
    reg  signed [SAMPLE_WIDTH+WEIGHT_WIDTH+3:0] product_A;
    wire signed [SAMPLE_WIDTH+3:0] apply_A = (product_A + 512) >>> 10;
    wire signed [SAMPLE_WIDTH-1:0] sam_A = apply_A + in_A_reg;

    wire sign_differs_A = (samples_A0[SAMPLE_WIDTH-1] ^ in_A_reg[SAMPLE_WIDTH-1]);
    wire signed [WEIGHT_WIDTH-1:0] weight_A_after_delta =
        sign_differs_A ? (weight_A - delta) : (weight_A + delta);
    wire weight_A_active = (samples_A0 != 0) && (in_A_reg != 0);
    // The clip check is tied to which operation happened (matches the reference ternary exactly).
    wire signed [WEIGHT_WIDTH-1:0] weight_A_clipped =
        sign_differs_A ? ((weight_A_after_delta < -1024) ? -16'sd1024 : weight_A_after_delta)
                       : ((weight_A_after_delta >  1024) ?  16'sd1024 : weight_A_after_delta);
    wire signed [WEIGHT_WIDTH-1:0] weight_A_next = weight_A_active ? weight_A_clipped : weight_A;

    wire signed [SAMPLE_WIDTH+WEIGHT_WIDTH+3:0] mul_B = weight_B * sam_A_reg;
    reg  signed [SAMPLE_WIDTH+WEIGHT_WIDTH+3:0] product_B;
    wire signed [SAMPLE_WIDTH+3:0] apply_B = (product_B + 512) >>> 10;
    wire signed [SAMPLE_WIDTH-1:0] new_samples_A0 = apply_B + in_B_reg;

    wire sign_differs_B = (sam_A_reg[SAMPLE_WIDTH-1] ^ in_B_reg[SAMPLE_WIDTH-1]);
    wire signed [WEIGHT_WIDTH-1:0] weight_B_after_delta =
        sign_differs_B ? (weight_B - delta) : (weight_B + delta);
    wire weight_B_active = (sam_A_reg != 0) && (in_B_reg != 0);
    wire signed [WEIGHT_WIDTH-1:0] weight_B_clipped =
        sign_differs_B ? ((weight_B_after_delta < -1024) ? -16'sd1024 : weight_B_after_delta)
                       : ((weight_B_after_delta >  1024) ?  16'sd1024 : weight_B_after_delta);
    wire signed [WEIGHT_WIDTH-1:0] weight_B_next = weight_B_active ? weight_B_clipped : weight_B;

    // cross-channel correction terms
    reg  signed [SAMPLE_WIDTH-1:0]               d_first, d_second;
    reg  signed [SAMPLE_WIDTH+WEIGHT_WIDTH+3:0]  product_D;
    reg  signed [SAMPLE_WIDTH-1:0]               pc_reg, pl_reg, d_second_hold;
    reg                                          cw_pend;
    reg  [$clog2(MAX_SAMPLES):0]                 cw_addr;
    wire signed [SAMPLE_WIDTH+WEIGHT_WIDTH+3:0]  mul_D = weight_B * d_first;
    wire signed [SAMPLE_WIDTH+WEIGHT_WIDTH+4:0]  pc_sum = product_B + product_D + 512;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin c_wr_en <= 1'b0; c_wr_addr <= 0; c_wr_data <= 0; end
        else begin
            c_wr_en <= cw_pend;
            if (cw_pend) begin c_wr_addr <= cw_addr; c_wr_data <= d_second_hold + pc_reg - pl_reg; end
        end
    end

    // Interleaved address: channel A at 2*pair, channel B at 2*pair+1.
    wire [LOGICAL_ADDR_WIDTH-1:0] addr_A = BASE_ADDR + (fsm_addr << 1);
    wire [LOGICAL_ADDR_WIDTH-1:0] addr_B = BASE_ADDR + (fsm_addr << 1) + 1'b1;

    // FSM: IDLE -> READ_A -> READ_B -> COMPUTE_A -> COMPUTE_B -> WRITE_A -> WRITE_B -> (loop | DONE)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= S_IDLE;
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
            cw_pend       <= 1'b0;
            c_rd_addr     <= 0;
            i0_v <= 1'b0; i1_v <= 1'b0; i2_v <= 1'b0; i3_v <= 1'b0; i4_v <= 1'b0;
        end else begin
            // Defaults: pulses clear; mem_req is re-asserted only by the WAIT states.
            done          <= 1'b0;
            host_wr_ready <= 1'b0;
            host_rd_valid <= 1'b0;
            mem_req       <= 1'b0;
            s_rd_en       <= 1'b0;
            s_wr_en       <= 1'b0;
            cw_pend       <= 1'b0;

            case (state)
                S_IDLE: begin
                    if (start) begin
                        weight_A        <= weight_A_in;
                        weight_B        <= weight_B_in;
                        samples_A0      <= samples_A0_in;
                        samples_A1_hold <= samples_A1_in;
                        samples_B0_hold <= samples_B0_in;
                        samples_B1_hold <= samples_B1_in;
                        idx             <= 0;
                        total           <= sample_count;
                        sl <= 0; pj <= 0; pj_last <= sample_count[PAIR_ADDR_WIDTH:0] - 1'b1; rd_go <= 1'b1;
                        wr_cnt <= 0; w_last <= {sample_count[PAIR_ADDR_WIDTH:0], 1'b0} - 1'b1;
                        i0_v <= 1'b0; i1_v <= 1'b0; i2_v <= 1'b0; i3_v <= 1'b0; i4_v <= 1'b0;
                        busy            <= 1'b1;
                        if (sample_count == 0) begin
                            state <= S_DONE;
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
                    // Issue: slot pattern A B idle idle per pair.
                    i0_v <= 1'b0;
                    if (rd_go) begin
                        sl <= (sl == 3) ? 0 : sl + 1'b1;
                        if (sl == 3) begin pj <= pj + 1'b1; if (pj == pj_last) rd_go <= 1'b0; end
                        if (sl == 0) begin
                            s_rd_en <= 1'b1; s_rd_addr <= BASE_ADDR + {pj, 1'b0};
                            i0_v <= 1'b1; i0_b <= 1'b0; i0_a <= {pj, 1'b0};
                        end
                        if (sl == 1) begin
                            s_rd_en <= 1'b1; s_rd_addr <= BASE_ADDR + {pj, 1'b0} + 1'b1;
                            i0_v <= 1'b1; i0_b <= 1'b1; i0_a <= {pj, 1'b0} + 1'b1;
                        end
                    end

                    i1_v <= i0_v; i1_b <= i0_b; i1_a <= i0_a;
                    i2_v <= i1_v; i2_b <= i1_b; i2_a <= i1_a;
                    i3_v <= i2_v; i3_b <= i2_b; i3_a <= i2_a;
                    i4_v <= i3_v; i4_b <= i3_b; i4_a <= i3_a;

                    // A, data (i2)
                    if (i2_v && i2_b == 1'b0) begin
                        in_A_reg  <= s_rd_data;
                        product_A <= mul_A;
                    end

                    // B, data (i2)
                    if (i2_v && i2_b == 1'b1) begin
                        in_B_reg  <= s_rd_data;
                    end

                    // A, step 3 (i3)
                    if (i3_v && i3_b == 1'b0) begin
                        sam_A_reg         <= sam_A;
                        weight_A_next_reg <= weight_A_next;
                        s_wr_en   <= 1'b1;
                        s_wr_addr <= BASE_ADDR + i3_a;
                        s_wr_data <= sam_A;
                        wr_cnt    <= wr_cnt + 1'b1;
                        if (wr_cnt == w_last) state <= S_DONE;
                    end

                    // B, step 3 (i3)
                    if (i3_v && i3_b == 1'b1) begin
                        product_B <= mul_B;
                    end

                    // B, step 4 (i4)
                    if (i4_v && i4_b == 1'b1) begin
                        samples_A0 <= new_samples_A0;
                        weight_A   <= weight_A_next_reg;
                        weight_B   <= weight_B_next;
                        s_wr_en   <= 1'b1;
                        s_wr_addr <= BASE_ADDR + i4_a;
                        s_wr_data <= new_samples_A0;
                        wr_cnt    <= wr_cnt + 1'b1;
                        if (wr_cnt == w_last) state <= S_DONE;
                    end

                    // cross-channel correction update (CROSS_DECORR): reads issued with the sample reads, data at i2
                    if (rd_go && sl == 0) c_rd_addr <= {pj[PAIR_ADDR_WIDTH-1:0], 1'b0};
                    if (rd_go && sl == 1) c_rd_addr <= {pj[PAIR_ADDR_WIDTH-1:0], 1'b1};
                    if (i2_v && i2_b == 1'b0) d_first  <= c_rd_data;
                    if (i2_v && i2_b == 1'b1) d_second <= c_rd_data;
                    if (i3_v && i3_b == 1'b1) product_D <= mul_D;
                    if (i4_v && i4_b == 1'b1 && cross_en) begin
                        pc_reg        <= pc_sum >>> 10;
                        pl_reg        <= apply_B;
                        d_second_hold <= d_second;
                        cw_addr       <= i4_a[PAIR_ADDR_WIDTH:0];
                        cw_pend       <= 1'b1;
                    end
                end

                S_DONE: begin
                    weight_A_out   <= weight_A;
                    weight_B_out   <= weight_B;
                    samples_A0_out <= samples_A0;
                    samples_A1_out <= samples_A1_hold;
                    samples_B0_out <= samples_B0_hold;
                    samples_B1_out <= samples_B1_hold;
                    busy  <= 1'b0;
                    done  <= 1'b1;
                    state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
