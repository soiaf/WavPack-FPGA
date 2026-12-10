// SPDX-License-Identifier: BSD-3-Clause
// stream_dsd_stubs.v -- abstract dsd_core and dsd_pcm for the formal check of stream_dsd (common/formal/stream_dsd.sby; BSD).
// They replace the real modules (whose arithmetic is checked bit-exact against WavPack elsewhere: dsdfuzz.py, dsddmg.py,
// dsd_hwcheck) with every behaviour their interface contract allows, so the proof covers stream_dsd for any decoder outcome.
//
// dsd_core: free outputs, constrained by its contract in stream_dsd_fv.vh (dsd_core.v header and handshakes): `start` is taken
// when !busy; busy then stays high until the clock after the single `done` pulse; in between it takes at most plen_i payload bytes,
// exactly plen_i by `done`, and puts out exactly 2 * frames_i bytes (L, R, ...) with any gaps; an offered output byte stays offered,
// unchanged, until taken; result 0 / 1 / 2 and crc are free. dsd_pcm: any timing; an offered word stays until taken.
module dsd_core (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,
    input  wire [20:0] frames_i,
    input  wire        mono_i,
    input  wire [31:0] hdr_crc_i,
    input  wire [23:0] plen_i,
    output wire        busy,
    input  wire        in_valid,
    input  wire [7:0]  in_data,
    output wire        in_ready,
    output wire        out_valid,
    output wire [7:0]  out_data,
    input  wire        out_ready,
    output reg         done,
    output reg  [1:0]  result,
    output reg  [7:0]  mode_o,
    output reg  [7:0]  mult_o,
    output reg  [31:0] crc_o,
    output reg  [31:0] cycles_o,
    output wire        active
);
    // free outputs; the contract (busy from start until the clock after done, at most plen bytes taken and exactly plen by done,
    // exactly 2 x frames bytes given, an offered byte held until taken) is assumed in stream_dsd_fv.vh, where the block's
    // counts are known
    (* anyseq *) reg s_busy, s_rdy, s_ov, s_act;
    (* anyseq *) reg [7:0] s_ob;
    assign busy = s_busy; assign in_ready = s_rdy; assign out_valid = s_ov; assign out_data = s_ob; assign active = s_act;
    (* anyseq *) reg s_done; (* anyseq *) reg [1:0] s_res; (* anyseq *) reg [31:0] s_crc;
    always @(*) begin done = s_done; result = s_res; crc_o = s_crc; mode_o = 0; mult_o = 0; cycles_o = 0; end
endmodule

module dsd_pcm (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        init,
    input  wire [1:0]  first_i,
    input  wire [2:0]  count_i,
    input  wire        pre_i,
    output wire        busy_init,
    input  wire        in_valid,
    input  wire [7:0]  in_data,
    output wire        in_ready,
    output wire        out_valid,
    output wire [23:0] out_data,
    input  wire        out_ready,
    output wire        idle
);
    (* anyseq *) reg rdy, emit, bi, idl;
    (* anyseq *) reg [23:0] w;
    reg ov; reg [23:0] ow;
    assign in_ready = rdy; assign out_valid = ov; assign out_data = ow; assign busy_init = bi; assign idle = idl && !ov;
    always @(posedge clk) begin
        if (!rst_n) ov <= 1'b0;
        else if (ov && out_ready) ov <= 1'b0;
        else if (!ov && emit) begin ov <= 1'b1; ow <= w; end
    end
endmodule
