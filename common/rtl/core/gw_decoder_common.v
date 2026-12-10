// SPDX-License-Identifier: BSD-3-Clause
// gw_decoder_common.v   entropy decoder (the reference get_words()), lossless and hybrid
//
// Features: byte-table ones_count fast path, holding-bit adjustment, median low/high computation, read_code() refinement, zero runs (short
// and long), both escape sequences (slow bit-by-bit unary after an all-ones byte; nested unary + extra bits at LIMIT_ONES), and hybrid mode
// (update_error_limit, HYBRID_BALANCE, bisection search for `mid` when error_limit is non-zero).
// Bit-level data comes from gw_bitreader (getbit / peek8 / getn, getn = 1..8 bits LSB first, used for read_code and the unary consume).
// S_GETBIT_WAIT, S_PEEK8_WAIT and S_GETN_WAIT all check br_error at once and go to S_ERROR, so the
// decoder never acts on bytes past the end of the loaded window. S_ERROR returns to S_IDLE; busy and error stay visible to the wrapper.
// update_error_limit is split over S_UPDATE_ERROR_LIMIT / _1B / _2 / _3 to keep the full-width bitrate_acc addition, the balance/selection
// logic and gw_exp2s's shift chain out of one cycle (three place-and-route passes were needed). gw_exp2s itself is split over _3 (|x|, table,
// shift count), _4 (shift) and _5 (negate) for 75 MHz.
// gw_mylog2 / gw_exp2s are ported from the verified C model; gw_exp2s computes |x| and negates at the end instead of recursing on negative input.
// error_where (below) says which of the five checks set `error`.
// Hybrid lossless: with wvc_rd, a second bit reader (u_cbitreader) reads the correction (.wvc) bitstream
// from its own 4 KB window. After each sample's sign, if that channel's error limit is not zero, read_code(high - low) on it gives the
// exact magnitude `value = code + low` and the correction `sign ? mid - value : value - mid` is written to corr_wr_* (the fusion
// module's correction buffer, same layout as the samples); zero-run samples, error limit 0 and !wvc_rd write 0. The read-code states
// are shared: rc2 routes their bit-reader requests to the second reader and their result to cval. Running out of correction data
// is error code 6 (the main bitstream's are 2 / 3).  Reference 15.7 (ones_med2_product) and 15.9 (mute policy) cover the related fixes.

module gw_decoder_common #(
    parameter MAX_BYTES = 4096,
    parameter MAX_SAMPLES = 4096,
    parameter BYTE_ADDR_WIDTH = $clog2(MAX_BYTES),
    parameter SAMPLE_ADDR_WIDTH = $clog2(MAX_SAMPLES),
    parameter RD_STREAM = 0             // 1: out_rd_addr reads the output memory while decoding too (gw_decorr_pipe)
) (
    input  wire clk,
    input  wire rst_n,

    input  wire                        buf_wr_en,
    input  wire [BYTE_ADDR_WIDTH-1:0]  buf_wr_addr,
    input  wire [7:0]                  buf_wr_data,

    input  wire                        start,
    input  wire [SAMPLE_ADDR_WIDTH:0]  sample_count,
    input  wire                        mono,
    input  wire                        hybrid_flag,
    input  wire                        hybrid_bitrate,
    input  wire                        hybrid_balance,
    input  wire [BYTE_ADDR_WIDTH-1:0]  start_byte_addr,
    input  wire [BYTE_ADDR_WIDTH-1:0]  ring_base, ring2_base,    // window starts in the two byte buffers (gw_bitreader)
    input  wire [3:0]                  start_bit_offset,
    input  wire [15:0]                 start_sr_value,
    input  wire [BYTE_ADDR_WIDTH:0]    valid_byte_count,

    // correction bitstream (hybrid lossless)
    input  wire                        buf2_wr_en,
    input  wire [BYTE_ADDR_WIDTH-1:0]  buf2_wr_addr,
    input  wire [7:0]                  buf2_wr_data,
    input  wire                        wvc_rd,
    input  wire [3:0]                  start2_bit_offset,
    input  wire [15:0]                 start2_sr_value,
    input  wire [BYTE_ADDR_WIDTH:0]    valid2_byte_count,
    input  wire [31:0]                 crc2_in,
    output reg  [BYTE_ADDR_WIDTH:0]    end2_byte_addr,
    output reg  [3:0]                  end2_bit_offset,
    output reg  [15:0]                 end2_sr_value,
    output reg  [31:0]                 crc2_out,
    output reg                         corr_wr_en,
    output reg  [SAMPLE_ADDR_WIDTH-1:0] corr_wr_addr,
    output reg  signed [31:0]          corr_wr_data,

    input  wire [31:0] c0_median0_in, c0_median1_in, c0_median2_in,
    input  wire [31:0] c1_median0_in, c1_median1_in, c1_median2_in,
    input  wire        holding_one_in,
    input  wire        holding_zero_in,
    input  wire [31:0] zeros_acc_in,
    input  wire signed [31:0] c0_error_limit_in, c1_error_limit_in,
    input  wire [31:0] c0_slow_level_in, c1_slow_level_in,
    input  wire signed [31:0] bitrate_delta0_in, bitrate_delta1_in,
    input  wire signed [31:0] bitrate_acc0_in, bitrate_acc1_in,

    output reg  [31:0] c0_median0_out, c0_median1_out, c0_median2_out,
    output reg  [31:0] c1_median0_out, c1_median1_out, c1_median2_out,
    output reg          holding_one_out,
    output reg          holding_zero_out,
    output reg  [31:0]  zeros_acc_out,
    output reg  signed [31:0] c0_error_limit_out, c1_error_limit_out,
    output reg  [31:0] c0_slow_level_out, c1_slow_level_out,
    output reg  signed [31:0] bitrate_acc0_out, bitrate_acc1_out,

    output reg  done,
    output reg  busy,
    output reg  error,

    // error_where: which check set `error`.
    //   0 none   1 S_ZERO_DISCOVER_UNARY_CHECK (zero-run unary > 33 bits)   2 S_PEEK8_WAIT br_error   3 S_GETBIT_WAIT br_error
    //   4 S_ESCAPE1_LOOP_CHECK (unary > LIMIT_ONES+1)   5 S_ESCAPE2_UNARY_CHECK (unary > 33 bits)
    // 2 and 3 mean "ran out of real data". 1, 4 and 5 are length guards that can also fire from running off the end, because bits past the end read as 0.
    output reg  [2:0] error_code,

    output reg  [BYTE_ADDR_WIDTH:0] end_byte_addr,
    output reg  [3:0]               end_bit_offset,
    output reg  [15:0]              end_sr_value,

    input  wire [SAMPLE_ADDR_WIDTH-1:0] out_rd_addr,
    output wire signed [31:0]            out_rd_data
);

    // --- Lookup tables, copied verbatim from the verified C model ---
    reg [3:0] nbits_table [0:255];
    reg [3:0] ones_count_table [0:255];
    reg [7:0] log2_table [0:255];
    reg [7:0] exp2_table [0:255];

    initial begin
        nbits_table[0] = 4'd0;
        nbits_table[1] = 4'd1;
        nbits_table[2] = 4'd2;
        nbits_table[3] = 4'd2;
        nbits_table[4] = 4'd3;
        nbits_table[5] = 4'd3;
        nbits_table[6] = 4'd3;
        nbits_table[7] = 4'd3;
        nbits_table[8] = 4'd4;
        nbits_table[9] = 4'd4;
        nbits_table[10] = 4'd4;
        nbits_table[11] = 4'd4;
        nbits_table[12] = 4'd4;
        nbits_table[13] = 4'd4;
        nbits_table[14] = 4'd4;
        nbits_table[15] = 4'd4;
        nbits_table[16] = 4'd5;
        nbits_table[17] = 4'd5;
        nbits_table[18] = 4'd5;
        nbits_table[19] = 4'd5;
        nbits_table[20] = 4'd5;
        nbits_table[21] = 4'd5;
        nbits_table[22] = 4'd5;
        nbits_table[23] = 4'd5;
        nbits_table[24] = 4'd5;
        nbits_table[25] = 4'd5;
        nbits_table[26] = 4'd5;
        nbits_table[27] = 4'd5;
        nbits_table[28] = 4'd5;
        nbits_table[29] = 4'd5;
        nbits_table[30] = 4'd5;
        nbits_table[31] = 4'd5;
        nbits_table[32] = 4'd6;
        nbits_table[33] = 4'd6;
        nbits_table[34] = 4'd6;
        nbits_table[35] = 4'd6;
        nbits_table[36] = 4'd6;
        nbits_table[37] = 4'd6;
        nbits_table[38] = 4'd6;
        nbits_table[39] = 4'd6;
        nbits_table[40] = 4'd6;
        nbits_table[41] = 4'd6;
        nbits_table[42] = 4'd6;
        nbits_table[43] = 4'd6;
        nbits_table[44] = 4'd6;
        nbits_table[45] = 4'd6;
        nbits_table[46] = 4'd6;
        nbits_table[47] = 4'd6;
        nbits_table[48] = 4'd6;
        nbits_table[49] = 4'd6;
        nbits_table[50] = 4'd6;
        nbits_table[51] = 4'd6;
        nbits_table[52] = 4'd6;
        nbits_table[53] = 4'd6;
        nbits_table[54] = 4'd6;
        nbits_table[55] = 4'd6;
        nbits_table[56] = 4'd6;
        nbits_table[57] = 4'd6;
        nbits_table[58] = 4'd6;
        nbits_table[59] = 4'd6;
        nbits_table[60] = 4'd6;
        nbits_table[61] = 4'd6;
        nbits_table[62] = 4'd6;
        nbits_table[63] = 4'd6;
        nbits_table[64] = 4'd7;
        nbits_table[65] = 4'd7;
        nbits_table[66] = 4'd7;
        nbits_table[67] = 4'd7;
        nbits_table[68] = 4'd7;
        nbits_table[69] = 4'd7;
        nbits_table[70] = 4'd7;
        nbits_table[71] = 4'd7;
        nbits_table[72] = 4'd7;
        nbits_table[73] = 4'd7;
        nbits_table[74] = 4'd7;
        nbits_table[75] = 4'd7;
        nbits_table[76] = 4'd7;
        nbits_table[77] = 4'd7;
        nbits_table[78] = 4'd7;
        nbits_table[79] = 4'd7;
        nbits_table[80] = 4'd7;
        nbits_table[81] = 4'd7;
        nbits_table[82] = 4'd7;
        nbits_table[83] = 4'd7;
        nbits_table[84] = 4'd7;
        nbits_table[85] = 4'd7;
        nbits_table[86] = 4'd7;
        nbits_table[87] = 4'd7;
        nbits_table[88] = 4'd7;
        nbits_table[89] = 4'd7;
        nbits_table[90] = 4'd7;
        nbits_table[91] = 4'd7;
        nbits_table[92] = 4'd7;
        nbits_table[93] = 4'd7;
        nbits_table[94] = 4'd7;
        nbits_table[95] = 4'd7;
        nbits_table[96] = 4'd7;
        nbits_table[97] = 4'd7;
        nbits_table[98] = 4'd7;
        nbits_table[99] = 4'd7;
        nbits_table[100] = 4'd7;
        nbits_table[101] = 4'd7;
        nbits_table[102] = 4'd7;
        nbits_table[103] = 4'd7;
        nbits_table[104] = 4'd7;
        nbits_table[105] = 4'd7;
        nbits_table[106] = 4'd7;
        nbits_table[107] = 4'd7;
        nbits_table[108] = 4'd7;
        nbits_table[109] = 4'd7;
        nbits_table[110] = 4'd7;
        nbits_table[111] = 4'd7;
        nbits_table[112] = 4'd7;
        nbits_table[113] = 4'd7;
        nbits_table[114] = 4'd7;
        nbits_table[115] = 4'd7;
        nbits_table[116] = 4'd7;
        nbits_table[117] = 4'd7;
        nbits_table[118] = 4'd7;
        nbits_table[119] = 4'd7;
        nbits_table[120] = 4'd7;
        nbits_table[121] = 4'd7;
        nbits_table[122] = 4'd7;
        nbits_table[123] = 4'd7;
        nbits_table[124] = 4'd7;
        nbits_table[125] = 4'd7;
        nbits_table[126] = 4'd7;
        nbits_table[127] = 4'd7;
        nbits_table[128] = 4'd8;
        nbits_table[129] = 4'd8;
        nbits_table[130] = 4'd8;
        nbits_table[131] = 4'd8;
        nbits_table[132] = 4'd8;
        nbits_table[133] = 4'd8;
        nbits_table[134] = 4'd8;
        nbits_table[135] = 4'd8;
        nbits_table[136] = 4'd8;
        nbits_table[137] = 4'd8;
        nbits_table[138] = 4'd8;
        nbits_table[139] = 4'd8;
        nbits_table[140] = 4'd8;
        nbits_table[141] = 4'd8;
        nbits_table[142] = 4'd8;
        nbits_table[143] = 4'd8;
        nbits_table[144] = 4'd8;
        nbits_table[145] = 4'd8;
        nbits_table[146] = 4'd8;
        nbits_table[147] = 4'd8;
        nbits_table[148] = 4'd8;
        nbits_table[149] = 4'd8;
        nbits_table[150] = 4'd8;
        nbits_table[151] = 4'd8;
        nbits_table[152] = 4'd8;
        nbits_table[153] = 4'd8;
        nbits_table[154] = 4'd8;
        nbits_table[155] = 4'd8;
        nbits_table[156] = 4'd8;
        nbits_table[157] = 4'd8;
        nbits_table[158] = 4'd8;
        nbits_table[159] = 4'd8;
        nbits_table[160] = 4'd8;
        nbits_table[161] = 4'd8;
        nbits_table[162] = 4'd8;
        nbits_table[163] = 4'd8;
        nbits_table[164] = 4'd8;
        nbits_table[165] = 4'd8;
        nbits_table[166] = 4'd8;
        nbits_table[167] = 4'd8;
        nbits_table[168] = 4'd8;
        nbits_table[169] = 4'd8;
        nbits_table[170] = 4'd8;
        nbits_table[171] = 4'd8;
        nbits_table[172] = 4'd8;
        nbits_table[173] = 4'd8;
        nbits_table[174] = 4'd8;
        nbits_table[175] = 4'd8;
        nbits_table[176] = 4'd8;
        nbits_table[177] = 4'd8;
        nbits_table[178] = 4'd8;
        nbits_table[179] = 4'd8;
        nbits_table[180] = 4'd8;
        nbits_table[181] = 4'd8;
        nbits_table[182] = 4'd8;
        nbits_table[183] = 4'd8;
        nbits_table[184] = 4'd8;
        nbits_table[185] = 4'd8;
        nbits_table[186] = 4'd8;
        nbits_table[187] = 4'd8;
        nbits_table[188] = 4'd8;
        nbits_table[189] = 4'd8;
        nbits_table[190] = 4'd8;
        nbits_table[191] = 4'd8;
        nbits_table[192] = 4'd8;
        nbits_table[193] = 4'd8;
        nbits_table[194] = 4'd8;
        nbits_table[195] = 4'd8;
        nbits_table[196] = 4'd8;
        nbits_table[197] = 4'd8;
        nbits_table[198] = 4'd8;
        nbits_table[199] = 4'd8;
        nbits_table[200] = 4'd8;
        nbits_table[201] = 4'd8;
        nbits_table[202] = 4'd8;
        nbits_table[203] = 4'd8;
        nbits_table[204] = 4'd8;
        nbits_table[205] = 4'd8;
        nbits_table[206] = 4'd8;
        nbits_table[207] = 4'd8;
        nbits_table[208] = 4'd8;
        nbits_table[209] = 4'd8;
        nbits_table[210] = 4'd8;
        nbits_table[211] = 4'd8;
        nbits_table[212] = 4'd8;
        nbits_table[213] = 4'd8;
        nbits_table[214] = 4'd8;
        nbits_table[215] = 4'd8;
        nbits_table[216] = 4'd8;
        nbits_table[217] = 4'd8;
        nbits_table[218] = 4'd8;
        nbits_table[219] = 4'd8;
        nbits_table[220] = 4'd8;
        nbits_table[221] = 4'd8;
        nbits_table[222] = 4'd8;
        nbits_table[223] = 4'd8;
        nbits_table[224] = 4'd8;
        nbits_table[225] = 4'd8;
        nbits_table[226] = 4'd8;
        nbits_table[227] = 4'd8;
        nbits_table[228] = 4'd8;
        nbits_table[229] = 4'd8;
        nbits_table[230] = 4'd8;
        nbits_table[231] = 4'd8;
        nbits_table[232] = 4'd8;
        nbits_table[233] = 4'd8;
        nbits_table[234] = 4'd8;
        nbits_table[235] = 4'd8;
        nbits_table[236] = 4'd8;
        nbits_table[237] = 4'd8;
        nbits_table[238] = 4'd8;
        nbits_table[239] = 4'd8;
        nbits_table[240] = 4'd8;
        nbits_table[241] = 4'd8;
        nbits_table[242] = 4'd8;
        nbits_table[243] = 4'd8;
        nbits_table[244] = 4'd8;
        nbits_table[245] = 4'd8;
        nbits_table[246] = 4'd8;
        nbits_table[247] = 4'd8;
        nbits_table[248] = 4'd8;
        nbits_table[249] = 4'd8;
        nbits_table[250] = 4'd8;
        nbits_table[251] = 4'd8;
        nbits_table[252] = 4'd8;
        nbits_table[253] = 4'd8;
        nbits_table[254] = 4'd8;
        nbits_table[255] = 4'd8;
        ones_count_table[0] = 4'd0;
        ones_count_table[1] = 4'd1;
        ones_count_table[2] = 4'd0;
        ones_count_table[3] = 4'd2;
        ones_count_table[4] = 4'd0;
        ones_count_table[5] = 4'd1;
        ones_count_table[6] = 4'd0;
        ones_count_table[7] = 4'd3;
        ones_count_table[8] = 4'd0;
        ones_count_table[9] = 4'd1;
        ones_count_table[10] = 4'd0;
        ones_count_table[11] = 4'd2;
        ones_count_table[12] = 4'd0;
        ones_count_table[13] = 4'd1;
        ones_count_table[14] = 4'd0;
        ones_count_table[15] = 4'd4;
        ones_count_table[16] = 4'd0;
        ones_count_table[17] = 4'd1;
        ones_count_table[18] = 4'd0;
        ones_count_table[19] = 4'd2;
        ones_count_table[20] = 4'd0;
        ones_count_table[21] = 4'd1;
        ones_count_table[22] = 4'd0;
        ones_count_table[23] = 4'd3;
        ones_count_table[24] = 4'd0;
        ones_count_table[25] = 4'd1;
        ones_count_table[26] = 4'd0;
        ones_count_table[27] = 4'd2;
        ones_count_table[28] = 4'd0;
        ones_count_table[29] = 4'd1;
        ones_count_table[30] = 4'd0;
        ones_count_table[31] = 4'd5;
        ones_count_table[32] = 4'd0;
        ones_count_table[33] = 4'd1;
        ones_count_table[34] = 4'd0;
        ones_count_table[35] = 4'd2;
        ones_count_table[36] = 4'd0;
        ones_count_table[37] = 4'd1;
        ones_count_table[38] = 4'd0;
        ones_count_table[39] = 4'd3;
        ones_count_table[40] = 4'd0;
        ones_count_table[41] = 4'd1;
        ones_count_table[42] = 4'd0;
        ones_count_table[43] = 4'd2;
        ones_count_table[44] = 4'd0;
        ones_count_table[45] = 4'd1;
        ones_count_table[46] = 4'd0;
        ones_count_table[47] = 4'd4;
        ones_count_table[48] = 4'd0;
        ones_count_table[49] = 4'd1;
        ones_count_table[50] = 4'd0;
        ones_count_table[51] = 4'd2;
        ones_count_table[52] = 4'd0;
        ones_count_table[53] = 4'd1;
        ones_count_table[54] = 4'd0;
        ones_count_table[55] = 4'd3;
        ones_count_table[56] = 4'd0;
        ones_count_table[57] = 4'd1;
        ones_count_table[58] = 4'd0;
        ones_count_table[59] = 4'd2;
        ones_count_table[60] = 4'd0;
        ones_count_table[61] = 4'd1;
        ones_count_table[62] = 4'd0;
        ones_count_table[63] = 4'd6;
        ones_count_table[64] = 4'd0;
        ones_count_table[65] = 4'd1;
        ones_count_table[66] = 4'd0;
        ones_count_table[67] = 4'd2;
        ones_count_table[68] = 4'd0;
        ones_count_table[69] = 4'd1;
        ones_count_table[70] = 4'd0;
        ones_count_table[71] = 4'd3;
        ones_count_table[72] = 4'd0;
        ones_count_table[73] = 4'd1;
        ones_count_table[74] = 4'd0;
        ones_count_table[75] = 4'd2;
        ones_count_table[76] = 4'd0;
        ones_count_table[77] = 4'd1;
        ones_count_table[78] = 4'd0;
        ones_count_table[79] = 4'd4;
        ones_count_table[80] = 4'd0;
        ones_count_table[81] = 4'd1;
        ones_count_table[82] = 4'd0;
        ones_count_table[83] = 4'd2;
        ones_count_table[84] = 4'd0;
        ones_count_table[85] = 4'd1;
        ones_count_table[86] = 4'd0;
        ones_count_table[87] = 4'd3;
        ones_count_table[88] = 4'd0;
        ones_count_table[89] = 4'd1;
        ones_count_table[90] = 4'd0;
        ones_count_table[91] = 4'd2;
        ones_count_table[92] = 4'd0;
        ones_count_table[93] = 4'd1;
        ones_count_table[94] = 4'd0;
        ones_count_table[95] = 4'd5;
        ones_count_table[96] = 4'd0;
        ones_count_table[97] = 4'd1;
        ones_count_table[98] = 4'd0;
        ones_count_table[99] = 4'd2;
        ones_count_table[100] = 4'd0;
        ones_count_table[101] = 4'd1;
        ones_count_table[102] = 4'd0;
        ones_count_table[103] = 4'd3;
        ones_count_table[104] = 4'd0;
        ones_count_table[105] = 4'd1;
        ones_count_table[106] = 4'd0;
        ones_count_table[107] = 4'd2;
        ones_count_table[108] = 4'd0;
        ones_count_table[109] = 4'd1;
        ones_count_table[110] = 4'd0;
        ones_count_table[111] = 4'd4;
        ones_count_table[112] = 4'd0;
        ones_count_table[113] = 4'd1;
        ones_count_table[114] = 4'd0;
        ones_count_table[115] = 4'd2;
        ones_count_table[116] = 4'd0;
        ones_count_table[117] = 4'd1;
        ones_count_table[118] = 4'd0;
        ones_count_table[119] = 4'd3;
        ones_count_table[120] = 4'd0;
        ones_count_table[121] = 4'd1;
        ones_count_table[122] = 4'd0;
        ones_count_table[123] = 4'd2;
        ones_count_table[124] = 4'd0;
        ones_count_table[125] = 4'd1;
        ones_count_table[126] = 4'd0;
        ones_count_table[127] = 4'd7;
        ones_count_table[128] = 4'd0;
        ones_count_table[129] = 4'd1;
        ones_count_table[130] = 4'd0;
        ones_count_table[131] = 4'd2;
        ones_count_table[132] = 4'd0;
        ones_count_table[133] = 4'd1;
        ones_count_table[134] = 4'd0;
        ones_count_table[135] = 4'd3;
        ones_count_table[136] = 4'd0;
        ones_count_table[137] = 4'd1;
        ones_count_table[138] = 4'd0;
        ones_count_table[139] = 4'd2;
        ones_count_table[140] = 4'd0;
        ones_count_table[141] = 4'd1;
        ones_count_table[142] = 4'd0;
        ones_count_table[143] = 4'd4;
        ones_count_table[144] = 4'd0;
        ones_count_table[145] = 4'd1;
        ones_count_table[146] = 4'd0;
        ones_count_table[147] = 4'd2;
        ones_count_table[148] = 4'd0;
        ones_count_table[149] = 4'd1;
        ones_count_table[150] = 4'd0;
        ones_count_table[151] = 4'd3;
        ones_count_table[152] = 4'd0;
        ones_count_table[153] = 4'd1;
        ones_count_table[154] = 4'd0;
        ones_count_table[155] = 4'd2;
        ones_count_table[156] = 4'd0;
        ones_count_table[157] = 4'd1;
        ones_count_table[158] = 4'd0;
        ones_count_table[159] = 4'd5;
        ones_count_table[160] = 4'd0;
        ones_count_table[161] = 4'd1;
        ones_count_table[162] = 4'd0;
        ones_count_table[163] = 4'd2;
        ones_count_table[164] = 4'd0;
        ones_count_table[165] = 4'd1;
        ones_count_table[166] = 4'd0;
        ones_count_table[167] = 4'd3;
        ones_count_table[168] = 4'd0;
        ones_count_table[169] = 4'd1;
        ones_count_table[170] = 4'd0;
        ones_count_table[171] = 4'd2;
        ones_count_table[172] = 4'd0;
        ones_count_table[173] = 4'd1;
        ones_count_table[174] = 4'd0;
        ones_count_table[175] = 4'd4;
        ones_count_table[176] = 4'd0;
        ones_count_table[177] = 4'd1;
        ones_count_table[178] = 4'd0;
        ones_count_table[179] = 4'd2;
        ones_count_table[180] = 4'd0;
        ones_count_table[181] = 4'd1;
        ones_count_table[182] = 4'd0;
        ones_count_table[183] = 4'd3;
        ones_count_table[184] = 4'd0;
        ones_count_table[185] = 4'd1;
        ones_count_table[186] = 4'd0;
        ones_count_table[187] = 4'd2;
        ones_count_table[188] = 4'd0;
        ones_count_table[189] = 4'd1;
        ones_count_table[190] = 4'd0;
        ones_count_table[191] = 4'd6;
        ones_count_table[192] = 4'd0;
        ones_count_table[193] = 4'd1;
        ones_count_table[194] = 4'd0;
        ones_count_table[195] = 4'd2;
        ones_count_table[196] = 4'd0;
        ones_count_table[197] = 4'd1;
        ones_count_table[198] = 4'd0;
        ones_count_table[199] = 4'd3;
        ones_count_table[200] = 4'd0;
        ones_count_table[201] = 4'd1;
        ones_count_table[202] = 4'd0;
        ones_count_table[203] = 4'd2;
        ones_count_table[204] = 4'd0;
        ones_count_table[205] = 4'd1;
        ones_count_table[206] = 4'd0;
        ones_count_table[207] = 4'd4;
        ones_count_table[208] = 4'd0;
        ones_count_table[209] = 4'd1;
        ones_count_table[210] = 4'd0;
        ones_count_table[211] = 4'd2;
        ones_count_table[212] = 4'd0;
        ones_count_table[213] = 4'd1;
        ones_count_table[214] = 4'd0;
        ones_count_table[215] = 4'd3;
        ones_count_table[216] = 4'd0;
        ones_count_table[217] = 4'd1;
        ones_count_table[218] = 4'd0;
        ones_count_table[219] = 4'd2;
        ones_count_table[220] = 4'd0;
        ones_count_table[221] = 4'd1;
        ones_count_table[222] = 4'd0;
        ones_count_table[223] = 4'd5;
        ones_count_table[224] = 4'd0;
        ones_count_table[225] = 4'd1;
        ones_count_table[226] = 4'd0;
        ones_count_table[227] = 4'd2;
        ones_count_table[228] = 4'd0;
        ones_count_table[229] = 4'd1;
        ones_count_table[230] = 4'd0;
        ones_count_table[231] = 4'd3;
        ones_count_table[232] = 4'd0;
        ones_count_table[233] = 4'd1;
        ones_count_table[234] = 4'd0;
        ones_count_table[235] = 4'd2;
        ones_count_table[236] = 4'd0;
        ones_count_table[237] = 4'd1;
        ones_count_table[238] = 4'd0;
        ones_count_table[239] = 4'd4;
        ones_count_table[240] = 4'd0;
        ones_count_table[241] = 4'd1;
        ones_count_table[242] = 4'd0;
        ones_count_table[243] = 4'd2;
        ones_count_table[244] = 4'd0;
        ones_count_table[245] = 4'd1;
        ones_count_table[246] = 4'd0;
        ones_count_table[247] = 4'd3;
        ones_count_table[248] = 4'd0;
        ones_count_table[249] = 4'd1;
        ones_count_table[250] = 4'd0;
        ones_count_table[251] = 4'd2;
        ones_count_table[252] = 4'd0;
        ones_count_table[253] = 4'd1;
        ones_count_table[254] = 4'd0;
        ones_count_table[255] = 4'd8;
        log2_table[0] = 8'h00;
        log2_table[1] = 8'h01;
        log2_table[2] = 8'h03;
        log2_table[3] = 8'h04;
        log2_table[4] = 8'h06;
        log2_table[5] = 8'h07;
        log2_table[6] = 8'h09;
        log2_table[7] = 8'h0a;
        log2_table[8] = 8'h0b;
        log2_table[9] = 8'h0d;
        log2_table[10] = 8'h0e;
        log2_table[11] = 8'h10;
        log2_table[12] = 8'h11;
        log2_table[13] = 8'h12;
        log2_table[14] = 8'h14;
        log2_table[15] = 8'h15;
        log2_table[16] = 8'h16;
        log2_table[17] = 8'h18;
        log2_table[18] = 8'h19;
        log2_table[19] = 8'h1a;
        log2_table[20] = 8'h1c;
        log2_table[21] = 8'h1d;
        log2_table[22] = 8'h1e;
        log2_table[23] = 8'h20;
        log2_table[24] = 8'h21;
        log2_table[25] = 8'h22;
        log2_table[26] = 8'h24;
        log2_table[27] = 8'h25;
        log2_table[28] = 8'h26;
        log2_table[29] = 8'h28;
        log2_table[30] = 8'h29;
        log2_table[31] = 8'h2a;
        log2_table[32] = 8'h2c;
        log2_table[33] = 8'h2d;
        log2_table[34] = 8'h2e;
        log2_table[35] = 8'h2f;
        log2_table[36] = 8'h31;
        log2_table[37] = 8'h32;
        log2_table[38] = 8'h33;
        log2_table[39] = 8'h34;
        log2_table[40] = 8'h36;
        log2_table[41] = 8'h37;
        log2_table[42] = 8'h38;
        log2_table[43] = 8'h39;
        log2_table[44] = 8'h3b;
        log2_table[45] = 8'h3c;
        log2_table[46] = 8'h3d;
        log2_table[47] = 8'h3e;
        log2_table[48] = 8'h3f;
        log2_table[49] = 8'h41;
        log2_table[50] = 8'h42;
        log2_table[51] = 8'h43;
        log2_table[52] = 8'h44;
        log2_table[53] = 8'h45;
        log2_table[54] = 8'h47;
        log2_table[55] = 8'h48;
        log2_table[56] = 8'h49;
        log2_table[57] = 8'h4a;
        log2_table[58] = 8'h4b;
        log2_table[59] = 8'h4d;
        log2_table[60] = 8'h4e;
        log2_table[61] = 8'h4f;
        log2_table[62] = 8'h50;
        log2_table[63] = 8'h51;
        log2_table[64] = 8'h52;
        log2_table[65] = 8'h54;
        log2_table[66] = 8'h55;
        log2_table[67] = 8'h56;
        log2_table[68] = 8'h57;
        log2_table[69] = 8'h58;
        log2_table[70] = 8'h59;
        log2_table[71] = 8'h5a;
        log2_table[72] = 8'h5c;
        log2_table[73] = 8'h5d;
        log2_table[74] = 8'h5e;
        log2_table[75] = 8'h5f;
        log2_table[76] = 8'h60;
        log2_table[77] = 8'h61;
        log2_table[78] = 8'h62;
        log2_table[79] = 8'h63;
        log2_table[80] = 8'h64;
        log2_table[81] = 8'h66;
        log2_table[82] = 8'h67;
        log2_table[83] = 8'h68;
        log2_table[84] = 8'h69;
        log2_table[85] = 8'h6a;
        log2_table[86] = 8'h6b;
        log2_table[87] = 8'h6c;
        log2_table[88] = 8'h6d;
        log2_table[89] = 8'h6e;
        log2_table[90] = 8'h6f;
        log2_table[91] = 8'h70;
        log2_table[92] = 8'h71;
        log2_table[93] = 8'h72;
        log2_table[94] = 8'h74;
        log2_table[95] = 8'h75;
        log2_table[96] = 8'h76;
        log2_table[97] = 8'h77;
        log2_table[98] = 8'h78;
        log2_table[99] = 8'h79;
        log2_table[100] = 8'h7a;
        log2_table[101] = 8'h7b;
        log2_table[102] = 8'h7c;
        log2_table[103] = 8'h7d;
        log2_table[104] = 8'h7e;
        log2_table[105] = 8'h7f;
        log2_table[106] = 8'h80;
        log2_table[107] = 8'h81;
        log2_table[108] = 8'h82;
        log2_table[109] = 8'h83;
        log2_table[110] = 8'h84;
        log2_table[111] = 8'h85;
        log2_table[112] = 8'h86;
        log2_table[113] = 8'h87;
        log2_table[114] = 8'h88;
        log2_table[115] = 8'h89;
        log2_table[116] = 8'h8a;
        log2_table[117] = 8'h8b;
        log2_table[118] = 8'h8c;
        log2_table[119] = 8'h8d;
        log2_table[120] = 8'h8e;
        log2_table[121] = 8'h8f;
        log2_table[122] = 8'h90;
        log2_table[123] = 8'h91;
        log2_table[124] = 8'h92;
        log2_table[125] = 8'h93;
        log2_table[126] = 8'h94;
        log2_table[127] = 8'h95;
        log2_table[128] = 8'h96;
        log2_table[129] = 8'h97;
        log2_table[130] = 8'h98;
        log2_table[131] = 8'h99;
        log2_table[132] = 8'h9a;
        log2_table[133] = 8'h9b;
        log2_table[134] = 8'h9b;
        log2_table[135] = 8'h9c;
        log2_table[136] = 8'h9d;
        log2_table[137] = 8'h9e;
        log2_table[138] = 8'h9f;
        log2_table[139] = 8'ha0;
        log2_table[140] = 8'ha1;
        log2_table[141] = 8'ha2;
        log2_table[142] = 8'ha3;
        log2_table[143] = 8'ha4;
        log2_table[144] = 8'ha5;
        log2_table[145] = 8'ha6;
        log2_table[146] = 8'ha7;
        log2_table[147] = 8'ha8;
        log2_table[148] = 8'ha9;
        log2_table[149] = 8'ha9;
        log2_table[150] = 8'haa;
        log2_table[151] = 8'hab;
        log2_table[152] = 8'hac;
        log2_table[153] = 8'had;
        log2_table[154] = 8'hae;
        log2_table[155] = 8'haf;
        log2_table[156] = 8'hb0;
        log2_table[157] = 8'hb1;
        log2_table[158] = 8'hb2;
        log2_table[159] = 8'hb2;
        log2_table[160] = 8'hb3;
        log2_table[161] = 8'hb4;
        log2_table[162] = 8'hb5;
        log2_table[163] = 8'hb6;
        log2_table[164] = 8'hb7;
        log2_table[165] = 8'hb8;
        log2_table[166] = 8'hb9;
        log2_table[167] = 8'hb9;
        log2_table[168] = 8'hba;
        log2_table[169] = 8'hbb;
        log2_table[170] = 8'hbc;
        log2_table[171] = 8'hbd;
        log2_table[172] = 8'hbe;
        log2_table[173] = 8'hbf;
        log2_table[174] = 8'hc0;
        log2_table[175] = 8'hc0;
        log2_table[176] = 8'hc1;
        log2_table[177] = 8'hc2;
        log2_table[178] = 8'hc3;
        log2_table[179] = 8'hc4;
        log2_table[180] = 8'hc5;
        log2_table[181] = 8'hc6;
        log2_table[182] = 8'hc6;
        log2_table[183] = 8'hc7;
        log2_table[184] = 8'hc8;
        log2_table[185] = 8'hc9;
        log2_table[186] = 8'hca;
        log2_table[187] = 8'hcb;
        log2_table[188] = 8'hcb;
        log2_table[189] = 8'hcc;
        log2_table[190] = 8'hcd;
        log2_table[191] = 8'hce;
        log2_table[192] = 8'hcf;
        log2_table[193] = 8'hd0;
        log2_table[194] = 8'hd0;
        log2_table[195] = 8'hd1;
        log2_table[196] = 8'hd2;
        log2_table[197] = 8'hd3;
        log2_table[198] = 8'hd4;
        log2_table[199] = 8'hd4;
        log2_table[200] = 8'hd5;
        log2_table[201] = 8'hd6;
        log2_table[202] = 8'hd7;
        log2_table[203] = 8'hd8;
        log2_table[204] = 8'hd8;
        log2_table[205] = 8'hd9;
        log2_table[206] = 8'hda;
        log2_table[207] = 8'hdb;
        log2_table[208] = 8'hdc;
        log2_table[209] = 8'hdc;
        log2_table[210] = 8'hdd;
        log2_table[211] = 8'hde;
        log2_table[212] = 8'hdf;
        log2_table[213] = 8'he0;
        log2_table[214] = 8'he0;
        log2_table[215] = 8'he1;
        log2_table[216] = 8'he2;
        log2_table[217] = 8'he3;
        log2_table[218] = 8'he4;
        log2_table[219] = 8'he4;
        log2_table[220] = 8'he5;
        log2_table[221] = 8'he6;
        log2_table[222] = 8'he7;
        log2_table[223] = 8'he7;
        log2_table[224] = 8'he8;
        log2_table[225] = 8'he9;
        log2_table[226] = 8'hea;
        log2_table[227] = 8'hea;
        log2_table[228] = 8'heb;
        log2_table[229] = 8'hec;
        log2_table[230] = 8'hed;
        log2_table[231] = 8'hee;
        log2_table[232] = 8'hee;
        log2_table[233] = 8'hef;
        log2_table[234] = 8'hf0;
        log2_table[235] = 8'hf1;
        log2_table[236] = 8'hf1;
        log2_table[237] = 8'hf2;
        log2_table[238] = 8'hf3;
        log2_table[239] = 8'hf4;
        log2_table[240] = 8'hf4;
        log2_table[241] = 8'hf5;
        log2_table[242] = 8'hf6;
        log2_table[243] = 8'hf7;
        log2_table[244] = 8'hf7;
        log2_table[245] = 8'hf8;
        log2_table[246] = 8'hf9;
        log2_table[247] = 8'hf9;
        log2_table[248] = 8'hfa;
        log2_table[249] = 8'hfb;
        log2_table[250] = 8'hfc;
        log2_table[251] = 8'hfc;
        log2_table[252] = 8'hfd;
        log2_table[253] = 8'hfe;
        log2_table[254] = 8'hff;
        log2_table[255] = 8'hff;
        exp2_table[0] = 8'h00;
        exp2_table[1] = 8'h01;
        exp2_table[2] = 8'h01;
        exp2_table[3] = 8'h02;
        exp2_table[4] = 8'h03;
        exp2_table[5] = 8'h03;
        exp2_table[6] = 8'h04;
        exp2_table[7] = 8'h05;
        exp2_table[8] = 8'h06;
        exp2_table[9] = 8'h06;
        exp2_table[10] = 8'h07;
        exp2_table[11] = 8'h08;
        exp2_table[12] = 8'h08;
        exp2_table[13] = 8'h09;
        exp2_table[14] = 8'h0a;
        exp2_table[15] = 8'h0b;
        exp2_table[16] = 8'h0b;
        exp2_table[17] = 8'h0c;
        exp2_table[18] = 8'h0d;
        exp2_table[19] = 8'h0e;
        exp2_table[20] = 8'h0e;
        exp2_table[21] = 8'h0f;
        exp2_table[22] = 8'h10;
        exp2_table[23] = 8'h10;
        exp2_table[24] = 8'h11;
        exp2_table[25] = 8'h12;
        exp2_table[26] = 8'h13;
        exp2_table[27] = 8'h13;
        exp2_table[28] = 8'h14;
        exp2_table[29] = 8'h15;
        exp2_table[30] = 8'h16;
        exp2_table[31] = 8'h16;
        exp2_table[32] = 8'h17;
        exp2_table[33] = 8'h18;
        exp2_table[34] = 8'h19;
        exp2_table[35] = 8'h19;
        exp2_table[36] = 8'h1a;
        exp2_table[37] = 8'h1b;
        exp2_table[38] = 8'h1c;
        exp2_table[39] = 8'h1d;
        exp2_table[40] = 8'h1d;
        exp2_table[41] = 8'h1e;
        exp2_table[42] = 8'h1f;
        exp2_table[43] = 8'h20;
        exp2_table[44] = 8'h20;
        exp2_table[45] = 8'h21;
        exp2_table[46] = 8'h22;
        exp2_table[47] = 8'h23;
        exp2_table[48] = 8'h24;
        exp2_table[49] = 8'h24;
        exp2_table[50] = 8'h25;
        exp2_table[51] = 8'h26;
        exp2_table[52] = 8'h27;
        exp2_table[53] = 8'h28;
        exp2_table[54] = 8'h28;
        exp2_table[55] = 8'h29;
        exp2_table[56] = 8'h2a;
        exp2_table[57] = 8'h2b;
        exp2_table[58] = 8'h2c;
        exp2_table[59] = 8'h2c;
        exp2_table[60] = 8'h2d;
        exp2_table[61] = 8'h2e;
        exp2_table[62] = 8'h2f;
        exp2_table[63] = 8'h30;
        exp2_table[64] = 8'h30;
        exp2_table[65] = 8'h31;
        exp2_table[66] = 8'h32;
        exp2_table[67] = 8'h33;
        exp2_table[68] = 8'h34;
        exp2_table[69] = 8'h35;
        exp2_table[70] = 8'h35;
        exp2_table[71] = 8'h36;
        exp2_table[72] = 8'h37;
        exp2_table[73] = 8'h38;
        exp2_table[74] = 8'h39;
        exp2_table[75] = 8'h3a;
        exp2_table[76] = 8'h3a;
        exp2_table[77] = 8'h3b;
        exp2_table[78] = 8'h3c;
        exp2_table[79] = 8'h3d;
        exp2_table[80] = 8'h3e;
        exp2_table[81] = 8'h3f;
        exp2_table[82] = 8'h40;
        exp2_table[83] = 8'h41;
        exp2_table[84] = 8'h41;
        exp2_table[85] = 8'h42;
        exp2_table[86] = 8'h43;
        exp2_table[87] = 8'h44;
        exp2_table[88] = 8'h45;
        exp2_table[89] = 8'h46;
        exp2_table[90] = 8'h47;
        exp2_table[91] = 8'h48;
        exp2_table[92] = 8'h48;
        exp2_table[93] = 8'h49;
        exp2_table[94] = 8'h4a;
        exp2_table[95] = 8'h4b;
        exp2_table[96] = 8'h4c;
        exp2_table[97] = 8'h4d;
        exp2_table[98] = 8'h4e;
        exp2_table[99] = 8'h4f;
        exp2_table[100] = 8'h50;
        exp2_table[101] = 8'h51;
        exp2_table[102] = 8'h51;
        exp2_table[103] = 8'h52;
        exp2_table[104] = 8'h53;
        exp2_table[105] = 8'h54;
        exp2_table[106] = 8'h55;
        exp2_table[107] = 8'h56;
        exp2_table[108] = 8'h57;
        exp2_table[109] = 8'h58;
        exp2_table[110] = 8'h59;
        exp2_table[111] = 8'h5a;
        exp2_table[112] = 8'h5b;
        exp2_table[113] = 8'h5c;
        exp2_table[114] = 8'h5d;
        exp2_table[115] = 8'h5e;
        exp2_table[116] = 8'h5e;
        exp2_table[117] = 8'h5f;
        exp2_table[118] = 8'h60;
        exp2_table[119] = 8'h61;
        exp2_table[120] = 8'h62;
        exp2_table[121] = 8'h63;
        exp2_table[122] = 8'h64;
        exp2_table[123] = 8'h65;
        exp2_table[124] = 8'h66;
        exp2_table[125] = 8'h67;
        exp2_table[126] = 8'h68;
        exp2_table[127] = 8'h69;
        exp2_table[128] = 8'h6a;
        exp2_table[129] = 8'h6b;
        exp2_table[130] = 8'h6c;
        exp2_table[131] = 8'h6d;
        exp2_table[132] = 8'h6e;
        exp2_table[133] = 8'h6f;
        exp2_table[134] = 8'h70;
        exp2_table[135] = 8'h71;
        exp2_table[136] = 8'h72;
        exp2_table[137] = 8'h73;
        exp2_table[138] = 8'h74;
        exp2_table[139] = 8'h75;
        exp2_table[140] = 8'h76;
        exp2_table[141] = 8'h77;
        exp2_table[142] = 8'h78;
        exp2_table[143] = 8'h79;
        exp2_table[144] = 8'h7a;
        exp2_table[145] = 8'h7b;
        exp2_table[146] = 8'h7c;
        exp2_table[147] = 8'h7d;
        exp2_table[148] = 8'h7e;
        exp2_table[149] = 8'h7f;
        exp2_table[150] = 8'h80;
        exp2_table[151] = 8'h81;
        exp2_table[152] = 8'h82;
        exp2_table[153] = 8'h83;
        exp2_table[154] = 8'h84;
        exp2_table[155] = 8'h85;
        exp2_table[156] = 8'h87;
        exp2_table[157] = 8'h88;
        exp2_table[158] = 8'h89;
        exp2_table[159] = 8'h8a;
        exp2_table[160] = 8'h8b;
        exp2_table[161] = 8'h8c;
        exp2_table[162] = 8'h8d;
        exp2_table[163] = 8'h8e;
        exp2_table[164] = 8'h8f;
        exp2_table[165] = 8'h90;
        exp2_table[166] = 8'h91;
        exp2_table[167] = 8'h92;
        exp2_table[168] = 8'h93;
        exp2_table[169] = 8'h95;
        exp2_table[170] = 8'h96;
        exp2_table[171] = 8'h97;
        exp2_table[172] = 8'h98;
        exp2_table[173] = 8'h99;
        exp2_table[174] = 8'h9a;
        exp2_table[175] = 8'h9b;
        exp2_table[176] = 8'h9c;
        exp2_table[177] = 8'h9d;
        exp2_table[178] = 8'h9f;
        exp2_table[179] = 8'ha0;
        exp2_table[180] = 8'ha1;
        exp2_table[181] = 8'ha2;
        exp2_table[182] = 8'ha3;
        exp2_table[183] = 8'ha4;
        exp2_table[184] = 8'ha5;
        exp2_table[185] = 8'ha6;
        exp2_table[186] = 8'ha8;
        exp2_table[187] = 8'ha9;
        exp2_table[188] = 8'haa;
        exp2_table[189] = 8'hab;
        exp2_table[190] = 8'hac;
        exp2_table[191] = 8'had;
        exp2_table[192] = 8'haf;
        exp2_table[193] = 8'hb0;
        exp2_table[194] = 8'hb1;
        exp2_table[195] = 8'hb2;
        exp2_table[196] = 8'hb3;
        exp2_table[197] = 8'hb4;
        exp2_table[198] = 8'hb6;
        exp2_table[199] = 8'hb7;
        exp2_table[200] = 8'hb8;
        exp2_table[201] = 8'hb9;
        exp2_table[202] = 8'hba;
        exp2_table[203] = 8'hbc;
        exp2_table[204] = 8'hbd;
        exp2_table[205] = 8'hbe;
        exp2_table[206] = 8'hbf;
        exp2_table[207] = 8'hc0;
        exp2_table[208] = 8'hc2;
        exp2_table[209] = 8'hc3;
        exp2_table[210] = 8'hc4;
        exp2_table[211] = 8'hc5;
        exp2_table[212] = 8'hc6;
        exp2_table[213] = 8'hc8;
        exp2_table[214] = 8'hc9;
        exp2_table[215] = 8'hca;
        exp2_table[216] = 8'hcb;
        exp2_table[217] = 8'hcd;
        exp2_table[218] = 8'hce;
        exp2_table[219] = 8'hcf;
        exp2_table[220] = 8'hd0;
        exp2_table[221] = 8'hd2;
        exp2_table[222] = 8'hd3;
        exp2_table[223] = 8'hd4;
        exp2_table[224] = 8'hd6;
        exp2_table[225] = 8'hd7;
        exp2_table[226] = 8'hd8;
        exp2_table[227] = 8'hd9;
        exp2_table[228] = 8'hdb;
        exp2_table[229] = 8'hdc;
        exp2_table[230] = 8'hdd;
        exp2_table[231] = 8'hde;
        exp2_table[232] = 8'he0;
        exp2_table[233] = 8'he1;
        exp2_table[234] = 8'he2;
        exp2_table[235] = 8'he4;
        exp2_table[236] = 8'he5;
        exp2_table[237] = 8'he6;
        exp2_table[238] = 8'he8;
        exp2_table[239] = 8'he9;
        exp2_table[240] = 8'hea;
        exp2_table[241] = 8'hec;
        exp2_table[242] = 8'hed;
        exp2_table[243] = 8'hee;
        exp2_table[244] = 8'hf0;
        exp2_table[245] = 8'hf1;
        exp2_table[246] = 8'hf2;
        exp2_table[247] = 8'hf4;
        exp2_table[248] = 8'hf5;
        exp2_table[249] = 8'hf6;
        exp2_table[250] = 8'hf8;
        exp2_table[251] = 8'hf9;
        exp2_table[252] = 8'hfa;
        exp2_table[253] = 8'hfc;
        exp2_table[254] = 8'hfd;
        exp2_table[255] = 8'hff;
    end

    // --- Bit reader instantiation ---
    // getbit / getn results come from the reader rc2 selects (the read-code states run on either); peek8 only on the main one
    wire       getbit_valid1, getbit_data1, getn_valid1, br_error1;
    wire [7:0] getn_data1;
    wire       getbit_valid2, getbit_data2, getn_valid2, br_error2;
    wire [7:0] getn_data2;
    reg        rc2;
    wire       getbit_valid = rc2 ? getbit_valid2 : getbit_valid1;
    wire       getbit_data  = rc2 ? getbit_data2  : getbit_data1;
    wire       getn_valid   = rc2 ? getn_valid2   : getn_valid1;
    wire [7:0] getn_data    = rc2 ? getn_data2    : getn_data1;
    wire       br_error     = rc2 ? br_error2     : br_error1;
    wire       peek8_valid;
    wire [7:0] peek8_data;
    wire       br_busy;

    reg                        br_start;
    reg  [BYTE_ADDR_WIDTH-1:0] br_start_byte_addr;
    reg  [3:0]                 br_start_bit_offset;
    reg  [15:0]                br_start_sr_value;
    reg  [BYTE_ADDR_WIDTH:0]   br_valid_byte_count;
    reg                        br_getbit_req, br_peek8_req, br_getn_req;
    reg  [3:0]                 br_getn_cnt;

    wire [BYTE_ADDR_WIDTH:0] br_end_byte_addr;
    wire [3:0]               br_end_bit_offset;
    wire [15:0]              br_end_sr_value;

    gw_bitreader #(.MAX_BYTES(MAX_BYTES)) u_bitreader (
        .clk(clk), .rst_n(rst_n),
        .buf_wr_en(buf_wr_en), .buf_wr_addr(buf_wr_addr), .buf_wr_data(buf_wr_data),
        .start(br_start), .start_byte_addr(br_start_byte_addr), .ring_base(ring_base),
        .start_bit_offset(br_start_bit_offset), .start_sr_value(br_start_sr_value),
        .valid_byte_count(br_valid_byte_count),
        .crc_in(32'hFFFFFFFF),
        .getbit_req(br_getbit_req && !rc2), .getbit_valid(getbit_valid1), .getbit_data(getbit_data1),
        .peek8_req(br_peek8_req), .peek8_valid(peek8_valid), .peek8_data(peek8_data),
        .getn_req(br_getn_req && !rc2), .getn_count(br_getn_cnt), .getn_valid(getn_valid1), .getn_data(getn_data1),
        .busy(br_busy), .error(br_error1),
        .end_byte_addr(br_end_byte_addr), .end_bit_offset(br_end_bit_offset), .end_sr_value(br_end_sr_value),
        .byte_crc()
    );

    wire [BYTE_ADDR_WIDTH:0] br2_end_byte_addr;
    wire [3:0]               br2_end_bit_offset;
    wire [15:0]              br2_end_sr_value;
    wire [31:0]              br2_crc;
    gw_bitreader #(.MAX_BYTES(MAX_BYTES)) u_cbitreader (
        .clk(clk), .rst_n(rst_n),
        .buf_wr_en(buf2_wr_en), .buf_wr_addr(buf2_wr_addr), .buf_wr_data(buf2_wr_data),
        .start(br_start), .start_byte_addr({BYTE_ADDR_WIDTH{1'b0}}), .ring_base(ring2_base),
        .start_bit_offset(start2_bit_offset), .start_sr_value(start2_sr_value),
        .valid_byte_count(valid2_byte_count),
        .crc_in(crc2_in),
        .getbit_req(br_getbit_req && rc2), .getbit_valid(getbit_valid2), .getbit_data(getbit_data2),
        .peek8_req(1'b0), .peek8_valid(), .peek8_data(),
        .getn_req(br_getn_req && rc2), .getn_count(br_getn_cnt), .getn_valid(getn_valid2), .getn_data(getn_data2),
        .busy(), .error(br_error2),
        .end_byte_addr(br2_end_byte_addr), .end_bit_offset(br2_end_bit_offset), .end_sr_value(br2_end_sr_value),
        .byte_crc(br2_crc)
    );
    reg        wvc_rd_r;            // wvc_rd latched at start
    reg        csign;               // the sample's sign bit (for the correction)
    reg [31:0] cval;                // read_code result on the correction bitstream (+ low)

    // --- Output value memory ---
    reg signed [31:0] out_mem [0:MAX_SAMPLES-1];
    reg [SAMPLE_ADDR_WIDTH-1:0] out_wr_addr;
    reg                          out_wr_en;
    reg signed [31:0]            out_wr_data;
    wire [SAMPLE_ADDR_WIDTH-1:0] shared_rd_addr = (busy && !RD_STREAM) ? out_wr_addr : out_rd_addr;
    reg signed [31:0]            out_rd_data_reg;

    always @(posedge clk) begin
        if (out_wr_en)
            out_mem[out_wr_addr] <= out_wr_data;
        out_rd_data_reg <= out_mem[shared_rd_addr];
    end
    assign out_rd_data = out_rd_data_reg;

    // --- Entropy state (persistent across the whole call) ---
    reg [31:0] c0_median [0:2];
    reg [31:0] c1_median [0:2];
    reg        holding_one, holding_zero;
    reg [31:0] zeros_acc;
    reg signed [31:0] c0_error_limit, c1_error_limit;
    reg signed [31:0] exp2s_arg0, exp2s_arg1;
    reg               error_limit0_is_zero, error_limit1_is_zero;
    reg signed [31:0] slow_log_0_r, slow_log_1_r;
    reg signed [31:0] bitrate_0_raw_r, bitrate_1_raw_r;
    reg signed [31:0] balance_r;
    reg [31:0] c0_slow_level, c1_slow_level;
    reg signed [31:0] bitrate_delta [0:1];
    reg signed [31:0] bitrate_acc [0:1];
    reg        channel;

    wire [31:0] get_med0 = ((channel ? c1_median[0] : c0_median[0]) >> 4) + 1;
    wire [31:0] get_med1 = ((channel ? c1_median[1] : c0_median[1]) >> 4) + 1;
    wire [31:0] get_med2 = ((channel ? c1_median[2] : c0_median[2]) >> 4) + 1;

    wire [31:0] c0_median0_div5in = (c0_median[0] + 128) / 128;
    wire [31:0] c1_median0_div5in = (c1_median[0] + 128) / 128;
    wire [31:0] c0_median1_div5in = (c0_median[1] + 64) / 64;
    wire [31:0] c1_median1_div5in = (c1_median[1] + 64) / 64;
    wire [31:0] c0_median2_div5in = (c0_median[2] + 32) / 32;
    wire [31:0] c1_median2_div5in = (c1_median[2] + 32) / 32;

    // --- Working registers ---
    reg [SAMPLE_ADDR_WIDTH:0] out_total;
    reg [SAMPLE_ADDR_WIDTH:0] out_count;
    reg [7:0]                 next8;
    reg [31:0]                ones_count;
    reg [31:0]                low, high, mid;

    // Strength-reduced (ones_count - 2) * get_med2: ones_count is bounded to [0, 17] by this module's control logic, so a shift-add table
    // replaces the multiplier. It matches the original 32-bit unsigned wraparound result (ones_count 0 or 1 gives a "negative" product);
    // checked with 3.6 million trials over all 18 values. Larger ones_count (via escape2) takes the multi-cycle multiplier below (reference 15.7).
    function [31:0] ones_med2_product;
        input [31:0] oc;
        input [31:0] g;
        begin
            case (oc)
                6'd0:  ones_med2_product = -(g << 1);
                6'd1:  ones_med2_product = -g;
                6'd2:  ones_med2_product = 32'sd0;
                6'd3:  ones_med2_product = g;
                6'd4:  ones_med2_product = (g << 1);
                6'd5:  ones_med2_product = (g << 1) + g;
                6'd6:  ones_med2_product = (g << 2);
                6'd7:  ones_med2_product = (g << 2) + g;
                6'd8:  ones_med2_product = (g << 2) + (g << 1);
                6'd9:  ones_med2_product = (g << 3) - g;
                6'd10: ones_med2_product = (g << 3);
                6'd11: ones_med2_product = (g << 3) + g;
                6'd12: ones_med2_product = (g << 3) + (g << 1);
                6'd13: ones_med2_product = (g << 3) + (g << 1) + g;
                6'd14: ones_med2_product = (g << 3) + (g << 2);
                6'd15: ones_med2_product = (g << 3) + (g << 2) + g;
                6'd16: ones_med2_product = (g << 3) + (g << 2) + (g << 1);
                6'd17: ones_med2_product = (g << 4) - g;
                default: ones_med2_product = 32'sd0;
            endcase
        end
    endfunction

    // Registered copies of get_med0/1/2, get_med0 + get_med1 and get_med2 - 1 per channel, for S_COMPUTE_LOWHIGH (for 75 MHz timing,
    // the median -> get_med -> product -> four-term sum chain was the main clock's critical path). The medians change
    // only in the init states and in S_COMPUTE_LOWHIGH itself, and the decoder passes many states before it computes the next
    // low / high (sign bit, the next sample's unary bits), so these registers (one clock behind) always hold the current values.
    // Checked in simulation (below): a run stops if a registered value ever differs from the direct one where it is used.
    reg [31:0] gm_r [0:1][0:2];          // [channel][median]: (median >> 4) + 1
    reg [31:0] gs01_r [0:1];             // get_med0 + get_med1
    reg [31:0] gm2m1_r [0:1];            // get_med2 - 1 = median2 >> 4
    always @(posedge clk) begin
        gm_r[0][0] <= (c0_median[0] >> 4) + 1; gm_r[0][1] <= (c0_median[1] >> 4) + 1; gm_r[0][2] <= (c0_median[2] >> 4) + 1;
        gm_r[1][0] <= (c1_median[0] >> 4) + 1; gm_r[1][1] <= (c1_median[1] >> 4) + 1; gm_r[1][2] <= (c1_median[2] >> 4) + 1;
        gs01_r[0]  <= ((c0_median[0] >> 4) + 1) + ((c0_median[1] >> 4) + 1);
        gs01_r[1]  <= ((c1_median[0] >> 4) + 1) + ((c1_median[1] >> 4) + 1);
        gm2m1_r[0] <= c0_median[2] >> 4;
        gm2m1_r[1] <= c1_median[2] >> 4;
    end
    wire [31:0] gmr0  = gm_r[channel][0];
    wire [31:0] gmr1  = gm_r[channel][1];
    wire [31:0] gmr2  = gm_r[channel][2];
    wire [31:0] gs01  = gs01_r[channel];
    wire [31:0] gm2m1 = gm2m1_r[channel];

    wire [31:0] ones_med2_prod_fast = ones_med2_product(ones_count, gmr2);

    reg  [31:0] med2_mult_a, med2_mult_b, med2_mult_acc;
    reg  [31:0] ones_med2_prod_big;
    wire [31:0] new_ones_count = holding_one ? ((ones_count >> 1) + 32'd1) : (ones_count >> 1);
    wire        med2_mult_needed = (new_ones_count > 32'd17);
    wire [31:0] ones_med2_prod = (ones_count > 32'd17) ? ones_med2_prod_big : ones_med2_prod_fast;

    reg [3:0]                 consume_count;
    reg [5:0]                 cbits;
    reg [31:0]                extras, code, mask;
    reg [7:0]                 getn_result;
    reg [5:0]                 cshift;          // read code: bit position of the next chunk
    reg [3:0]                 last_n;          // read code: bits in the chunk being read
    reg [5:0]                 cbits_remaining;
    reg                       bit_result;
    reg                       took_holding_zero_skip;
    reg [5:0]                 return_state;
    reg [5:0]                 consume_done_state;

    wire [31:0] av = high - low;
    reg  [31:0] av_r, om2p_r;      // S_READCODE_PRE / S_LOWHIGH_PRE registers (for 75 MHz timing)
    reg  [5:0]  dbits_r;
    wire [5:0]  dbits = (av < 256)       ? nbits_table[av] :
                        (av < 65536)     ? nbits_table[av >> 8]  + 6'd8  :
                        (av < 16777216)  ? nbits_table[av >> 16] + 6'd16 :
                                           nbits_table[av >> 24] + 6'd24;

    localparam SLS = 8;
    localparam SLO = (1 << (SLS - 1));

    function [31:0] gw_mylog2;
        input [31:0] avalue_in;
        reg   [31:0] avalue;
        reg   [5:0]  mdbits;
        begin
            avalue = avalue_in + (avalue_in >> 9);
            if (avalue < 256) begin
                mdbits = nbits_table[avalue];
                gw_mylog2 = ({26'b0, mdbits} << 8) + {24'b0, log2_table[(avalue << (9 - mdbits)) & 32'hff]};
            end else if (avalue < 65536) begin
                mdbits = nbits_table[avalue >> 8] + 6'd8;
                gw_mylog2 = ({26'b0, mdbits} << 8) + {24'b0, log2_table[(avalue >> (mdbits - 9)) & 32'hff]};
            end else if (avalue < 16777216) begin
                mdbits = nbits_table[avalue >> 16] + 6'd16;
                gw_mylog2 = ({26'b0, mdbits} << 8) + {24'b0, log2_table[(avalue >> (mdbits - 9)) & 32'hff]};
            end else begin
                mdbits = nbits_table[avalue >> 24] + 6'd24;
                gw_mylog2 = ({26'b0, mdbits} << 8) + {24'b0, log2_table[(avalue >> (mdbits - 9)) & 32'hff]};
            end
        end
    endfunction

    // gw_mylog2(mid) for the hybrid bitrate update in S_SIGNBIT_CAPTURE, as a 3-stage pipeline (for 75 MHz timing).
    // In one cycle it was the main clock's critical path (34 logic levels: add, range compare, two table lookups with a variable
    // shift between them, adds). mid is final when S_SIGNBIT_ISSUE is entered and is not written again before S_SIGNBIT_CAPTURE,
    // which comes at least 3 clocks later (S_SIGNBIT_ISSUE, S_GETBIT_ISSUE, S_GETBIT_WAIT >= 1 clock), so lg_val holds
    // gw_mylog2(mid) in that state. Same arithmetic as gw_mylog2, split: av -> (nbits, av) -> table + shift.
    reg [31:0] lg_av, lg_av2, lg_val;
    reg [5:0]  lg_md;
    always @(posedge clk) begin
        lg_av  <= mid + (mid >> 9);
        lg_av2 <= lg_av;
        lg_md  <= (lg_av < 256)      ? {2'b0, nbits_table[lg_av[7:0]]} :
                  (lg_av < 65536)    ? {2'b0, nbits_table[lg_av[15:8]]}  + 6'd8  :
                  (lg_av < 16777216) ? {2'b0, nbits_table[lg_av[23:16]]} + 6'd16 :
                                       {2'b0, nbits_table[lg_av[31:24]]} + 6'd24;
        lg_val <= ({26'b0, lg_md} << 8) +
                  {24'b0, log2_table[(lg_av2 < 256) ? ((lg_av2 << (9 - lg_md)) & 32'hff) : ((lg_av2 >> (lg_md - 9)) & 32'hff)]};
    end

    function signed [31:0] gw_exp2s;
        input signed [31:0] log_in;
        reg   [31:0]        abs_log;
        reg   [31:0]        value;
        reg   [31:0]        log_shifted;
        reg   signed [31:0] result;
        begin
            abs_log     = (log_in < 0) ? (-log_in) : log_in;
            value       = {24'b0, exp2_table[abs_log[7:0]]} | 32'h100;
            log_shifted = abs_log >> 8;
            if (log_shifted <= 9)
                result = value >> (9 - log_shifted);
            else
                result = value << (log_shifted - 9);
            gw_exp2s = (log_in < 0) ? (-result) : result;
        end
    endfunction

    // gw_exp2s split over two clocks (for 75 MHz timing): S_UPDATE_ERROR_LIMIT3 registers |x|'s table value, shift count and sign,
    // S_UPDATE_ERROR_LIMIT4 does the variable shift and the final negate. Same arithmetic as gw_exp2s.
    reg  [31:0] ex_val0, ex_val1;
    reg  [23:0] ex_sh0, ex_sh1;
    reg         ex_neg0, ex_neg1, ex_zero0, ex_zero1;
    wire [31:0] ex_abs0 = (exp2s_arg0 < 0) ? (-exp2s_arg0) : exp2s_arg0;
    wire [31:0] ex_abs1 = (exp2s_arg1 < 0) ? (-exp2s_arg1) : exp2s_arg1;
    reg  [31:0] ex_mag0, ex_mag1;    // shifted magnitude, registered in S_UPDATE_ERROR_LIMIT4
    function [31:0] ex_shift;
        input [31:0] value; input [23:0] sh;
        begin
            if (sh <= 9) ex_shift = value >> (9 - sh);
            else         ex_shift = value << (sh - 9);
        end
    endfunction
    function signed [31:0] ex_finish;
        input [31:0] value; input [23:0] sh; input neg;
        reg   [31:0] result;
        begin
            if (sh <= 9) result = value >> (9 - sh);
            else         result = value << (sh - 9);
            ex_finish = neg ? -$signed(result) : $signed(result);
        end
    endfunction

    wire signed [31:0] bitrate_acc0_next = bitrate_acc[0] + bitrate_delta[0];
    wire signed [31:0] bitrate_acc1_next = bitrate_acc[1] + bitrate_delta[1];
    wire signed [31:0] bitrate_0_raw = bitrate_acc[0] >>> 16;
    wire signed [31:0] bitrate_1_raw = bitrate_acc[1] >>> 16;

    wire signed [31:0] slow_log_0 = $signed(c0_slow_level + 32'd128) >>> SLS;
    wire signed [31:0] slow_log_1 = $signed(c1_slow_level + 32'd128) >>> SLS;

    wire signed [31:0] balance = (slow_log_1 - slow_log_0 + bitrate_1_raw + 32'sd1) >>> 1;

    wire signed [31:0] bitrate_0_bal =
        (balance_r > bitrate_0_raw_r)  ? 32'sd0 :
        (-balance_r > bitrate_0_raw_r) ? (bitrate_0_raw_r <<< 1) :
                                          (bitrate_0_raw_r - balance_r);
    wire signed [31:0] bitrate_1_bal =
        (balance_r > bitrate_0_raw_r)  ? (bitrate_0_raw_r <<< 1) :
        (-balance_r > bitrate_0_raw_r) ? 32'sd0 :
                                          (bitrate_0_raw_r + balance_r);

    wire signed [31:0] bitrate_0_final = hybrid_balance ? bitrate_0_bal : bitrate_0_raw_r;
    wire signed [31:0] bitrate_1_final = hybrid_balance ? bitrate_1_bal : bitrate_1_raw_r;

    // S_UPDATE_ERROR_LIMIT2 registers the balanced bitrates (bitrate_*_final_r), S_UPDATE_ERROR_LIMIT2B uses them (for 75 MHz timing).
    reg  signed [31:0] bitrate_0_final_r, bitrate_1_final_r;
    wire signed [31:0] exp2s_arg0_next = hybrid_bitrate ?
        (slow_log_0_r - bitrate_0_final_r + 32'sd256) : bitrate_0_raw_r;
    wire signed [31:0] exp2s_arg1_next = hybrid_bitrate ?
        (slow_log_1_r - bitrate_1_final_r + 32'sd256) : bitrate_1_raw_r;
    wire error_limit0_is_zero_next = hybrid_bitrate && (slow_log_0_r - bitrate_0_final_r <= -32'sd256);
    wire error_limit1_is_zero_next = hybrid_bitrate && (slow_log_1_r - bitrate_1_final_r <= -32'sd256);

    wire do_update_error_limit = hybrid_flag && (mono || !out_count[0]);

    localparam
        S_IDLE                       = 0,
        S_CHECK_DONE                 = 1,
        S_CHECK_HOLDING_ZERO         = 2,
        S_PEEK8_ISSUE                = 3,
        S_PEEK8_WAIT                 = 4,
        S_ONES_COUNT_LOOKUP          = 5,
        S_CONSUME_CHECK              = 6,
        S_GETBIT_ISSUE               = 7,
        S_GETBIT_WAIT                = 8,
        S_HOLDING_ADJUST             = 9,
        S_COMPUTE_LOWHIGH            = 10,
        S_READCODE_SETUP             = 11,
        S_READCODE_CHECK             = 12,
        S_READCODE_BIT_CAPTURE       = 13,
        S_READCODE_CHECK_EXTRA       = 14,
        S_READCODE_EXTRA_CAPTURE     = 15,
        S_SIGNBIT_ISSUE              = 16,
        S_SIGNBIT_CAPTURE            = 17,
        S_DONE                       = 18,
        S_ERROR                      = 19,
        S_CHECK_ZERO_TRIGGER         = 20,
        S_ZERO_ACTIVE                = 21,
        S_ZERO_DISCOVER_UNARY_CHECK  = 22,
        S_ZERO_DISCOVER_UNARY_CAPTURE= 23,
        S_ZERO_DISCOVER_EXTRA_CHECK  = 24,
        S_ZERO_DISCOVER_EXTRA_CAPTURE= 25,
        S_OUTPUT_ZERO                = 26,
        S_ESCAPE1_LOOP_CHECK         = 27,
        S_ESCAPE1_LOOP_CAPTURE       = 28,
        S_ESCAPE2_UNARY_CHECK        = 29,
        S_ESCAPE2_UNARY_CAPTURE      = 30,
        S_ESCAPE2_EXTRA_CHECK        = 31,
        S_ESCAPE2_EXTRA_CAPTURE      = 32,
        S_UPDATE_ERROR_LIMIT         = 33,
        S_UPDATE_ERROR_LIMIT2        = 34,
        S_UPDATE_ERROR_LIMIT3        = 35,
        S_BISECTION_SETUP            = 36,
        S_BISECTION                  = 37,
        S_BISECTION_CAPTURE          = 38,
        S_ONES_MED2_MULT_STEP        = 39,
        S_UPDATE_ERROR_LIMIT1B       = 40,
        S_GETN_ISSUE                 = 41,   // getn: 1..8 bits in one bit-reader operation
        S_GETN_WAIT                  = 42,
        S_UPDATE_ERROR_LIMIT4        = 43,   // gw_exp2s second half (for 75 MHz timing)
        S_LOWHIGH_PRE                = 44,   // registers ones_med2_prod before S_COMPUTE_LOWHIGH (for 75 MHz timing)
        S_READCODE_PRE               = 45,   // registers av = high - low and dbits before S_READCODE_SETUP (for 75 MHz timing)
        S_UPDATE_ERROR_LIMIT2B       = 46,   // exp2s argument from the registered balanced bitrates (for 75 MHz timing)
        S_UPDATE_ERROR_LIMIT5        = 47,   // gw_exp2s final negate (for 75 MHz timing)
        S_CORR_WRITE                 = 48;   // correction = sign ? mid - cval : cval - mid (hybrid lossless)

    localparam LIMIT_ONES = 16;

    reg [5:0] state;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= S_IDLE;
            busy          <= 1'b0;
            done          <= 1'b0;
            error         <= 1'b0;
            error_code    <= 3'd0;
            br_start      <= 1'b0;
            br_getbit_req <= 1'b0;
            br_peek8_req  <= 1'b0;
            br_getn_req   <= 1'b0;
            out_wr_en     <= 1'b0;
            corr_wr_en    <= 1'b0;
            rc2           <= 1'b0;
        end else begin
            done          <= 1'b0;
            br_start      <= 1'b0;
            br_getbit_req <= 1'b0;
            br_peek8_req  <= 1'b0;
            br_getn_req   <= 1'b0;
            out_wr_en     <= 1'b0;
            corr_wr_en    <= 1'b0;

            case (state)

                S_IDLE: begin
                    if (start) begin
                        c0_median[0] <= c0_median0_in; c0_median[1] <= c0_median1_in; c0_median[2] <= c0_median2_in;
                        c1_median[0] <= c1_median0_in; c1_median[1] <= c1_median1_in; c1_median[2] <= c1_median2_in;
                        holding_one  <= holding_one_in;
                        holding_zero <= holding_zero_in;
                        zeros_acc    <= zeros_acc_in;
                        c0_error_limit <= c0_error_limit_in;
                        c1_error_limit <= c1_error_limit_in;
                        c0_slow_level  <= c0_slow_level_in;
                        c1_slow_level  <= c1_slow_level_in;
                        bitrate_delta[0] <= bitrate_delta0_in;
                        bitrate_delta[1] <= bitrate_delta1_in;
                        bitrate_acc[0]   <= bitrate_acc0_in;
                        bitrate_acc[1]   <= bitrate_acc1_in;
                        channel      <= 1'b0;
                        out_total    <= sample_count;
                        out_count    <= 0;

                        br_start            <= 1'b1;
                        br_start_byte_addr  <= start_byte_addr;
                        br_start_bit_offset <= start_bit_offset;
                        br_start_sr_value   <= start_sr_value;
                        br_valid_byte_count <= valid_byte_count;
                        wvc_rd_r            <= wvc_rd;
                        rc2                 <= 1'b0;

                        busy  <= 1'b1;
                        error <= 1'b0;
                        error_code <= 3'd0;
                        state <= S_CHECK_DONE;
                    end
                end

                S_CHECK_DONE: begin
                    if (out_count >= out_total) begin
                        c0_median0_out <= c0_median[0]; c0_median1_out <= c0_median[1]; c0_median2_out <= c0_median[2];
                        c1_median0_out <= c1_median[0]; c1_median1_out <= c1_median[1]; c1_median2_out <= c1_median[2];
                        holding_one_out  <= holding_one;
                        holding_zero_out <= holding_zero;
                        zeros_acc_out    <= zeros_acc;
                        c0_error_limit_out <= c0_error_limit;
                        c1_error_limit_out <= c1_error_limit;
                        c0_slow_level_out  <= c0_slow_level;
                        c1_slow_level_out  <= c1_slow_level;
                        bitrate_acc0_out   <= bitrate_acc[0];
                        bitrate_acc1_out   <= bitrate_acc[1];
                        end_byte_addr  <= br_end_byte_addr;
                        end_bit_offset <= br_end_bit_offset;
                        end_sr_value   <= br_end_sr_value;
                        end2_byte_addr  <= br2_end_byte_addr;
                        end2_bit_offset <= br2_end_bit_offset;
                        end2_sr_value   <= br2_end_sr_value;
                        crc2_out        <= br2_crc;
                        busy  <= 1'b0;
                        done  <= 1'b1;
                        state <= S_IDLE;
                    end else begin
                        state <= S_CHECK_ZERO_TRIGGER;
                    end
                end

                S_CHECK_ZERO_TRIGGER: begin
                    if ((c0_median[0][31:1] == 0) && !holding_zero && !holding_one &&
                        (c1_median[0][31:1] == 0)) begin
                        if (zeros_acc != 0) begin
                            state <= S_ZERO_ACTIVE;
                        end else begin
                            cbits <= 6'd0;
                            state <= S_ZERO_DISCOVER_UNARY_CHECK;
                        end
                    end else begin
                        state <= S_CHECK_HOLDING_ZERO;
                    end
                end

                S_ZERO_ACTIVE: begin
                    zeros_acc <= zeros_acc - 1;
                    if ((zeros_acc - 1) != 0) begin
                        state <= S_OUTPUT_ZERO;
                    end else begin
                        state <= S_CHECK_HOLDING_ZERO;
                    end
                end

                S_ZERO_DISCOVER_UNARY_CHECK: begin
                    if (cbits == 33) begin
                        error <= 1'b1;
                        error_code <= 3'd1;
                        busy  <= 1'b0;
                        state <= S_ERROR;
                    end else begin
                        return_state  <= S_ZERO_DISCOVER_UNARY_CAPTURE;
                        br_getbit_req <= 1'b1;
                        state         <= S_GETBIT_ISSUE;
                    end
                end

                S_ZERO_DISCOVER_UNARY_CAPTURE: begin
                    if (bit_result) begin
                        cbits <= cbits + 6'd1;
                        state <= S_ZERO_DISCOVER_UNARY_CHECK;
                    end else if (cbits < 2) begin
                        zeros_acc <= {31'b0, cbits[0]};
                        if (cbits != 0) begin
                            c0_median[0] <= 0; c0_median[1] <= 0; c0_median[2] <= 0;
                            c1_median[0] <= 0; c1_median[1] <= 0; c1_median[2] <= 0;
                            state <= S_OUTPUT_ZERO;
                        end else begin
                            state <= S_CHECK_HOLDING_ZERO;
                        end
                    end else begin
                        mask      <= 1;
                        zeros_acc <= 0;
                        cbits     <= cbits - 6'd1;
                        state     <= S_ZERO_DISCOVER_EXTRA_CHECK;
                    end
                end

                S_ZERO_DISCOVER_EXTRA_CHECK: begin
                    if (cbits == 0) begin
                        zeros_acc    <= zeros_acc | mask;
                        c0_median[0] <= 0; c0_median[1] <= 0; c0_median[2] <= 0;
                        c1_median[0] <= 0; c1_median[1] <= 0; c1_median[2] <= 0;
                        state        <= S_OUTPUT_ZERO;
                    end else begin
                        return_state  <= S_ZERO_DISCOVER_EXTRA_CAPTURE;
                        br_getbit_req <= 1'b1;
                        state         <= S_GETBIT_ISSUE;
                    end
                end

                S_ZERO_DISCOVER_EXTRA_CAPTURE: begin
                    if (bit_result) zeros_acc <= zeros_acc | mask;
                    mask  <= mask << 1;
                    cbits <= cbits - 6'd1;
                    state <= S_ZERO_DISCOVER_EXTRA_CHECK;
                end

                S_OUTPUT_ZERO: begin
                    out_wr_addr <= out_count[SAMPLE_ADDR_WIDTH-1:0];
                    out_wr_data <= 32'sd0;
                    out_wr_en   <= 1'b1;
                    corr_wr_addr <= out_count[SAMPLE_ADDR_WIDTH-1:0];
                    corr_wr_data <= 32'sd0;
                    corr_wr_en   <= 1'b1;
                    out_count   <= out_count + 1;
                    // The reference decays slow_level on every zero output, unconditionally (not gated on hybrid_bitrate like the normal path).
                    if (channel) c1_slow_level <= c1_slow_level - ((c1_slow_level + SLO) >> SLS);
                    else         c0_slow_level <= c0_slow_level - ((c0_slow_level + SLO) >> SLS);
                    if (!mono) channel <= ~channel;
                    state <= S_CHECK_DONE;
                end

                S_CHECK_HOLDING_ZERO: begin
                    if (holding_zero) begin
                        ones_count             <= 4'd0;
                        holding_zero           <= 1'b0;
                        took_holding_zero_skip <= 1'b1;
                        state                  <= do_update_error_limit ? S_UPDATE_ERROR_LIMIT : S_LOWHIGH_PRE;
                    end else begin
                        took_holding_zero_skip <= 1'b0;
                        br_peek8_req           <= 1'b1;
                        state                  <= S_PEEK8_ISSUE;
                    end
                end

                S_PEEK8_ISSUE: begin
                    state <= S_PEEK8_WAIT;
                end

                S_PEEK8_WAIT: begin
                    if (peek8_valid) begin
                        if (br_error) begin
                            error <= 1'b1;
                            error_code <= 3'd2;
                            busy  <= 1'b0;
                            state <= S_ERROR;
                        end else begin
                            next8 <= peek8_data;
                            state <= S_ONES_COUNT_LOOKUP;
                        end
                    end
                end

                S_ONES_COUNT_LOOKUP: begin
                    if (next8 == 8'hff) begin
                        ones_count         <= 6'd8;
                        consume_count      <= 4'd8;
                        consume_done_state <= S_ESCAPE1_LOOP_CHECK;
                        state              <= S_CONSUME_CHECK;
                    end else begin
                        ones_count         <= ones_count_table[next8];
                        consume_count      <= ones_count_table[next8] + 4'd1;
                        consume_done_state <= S_HOLDING_ADJUST;
                        state              <= S_CONSUME_CHECK;
                    end
                end

                S_CONSUME_CHECK: begin
                    if (consume_count == 0) begin
                        state <= consume_done_state;
                    end else begin
                        // all of them in one bit-reader operation (was one getbit per bit); peek8 has just made >= 8 bits available
                        br_getn_cnt   <= consume_count;
                        consume_count <= 4'd0;
                        return_state  <= S_CONSUME_CHECK;
                        br_getn_req   <= 1'b1;
                        state         <= S_GETN_ISSUE;
                    end
                end

                S_GETBIT_ISSUE: begin
                    state <= S_GETBIT_WAIT;
                end

                S_GETN_ISSUE: begin
                    state <= S_GETN_WAIT;
                end

                S_GETN_WAIT: begin
                    if (getn_valid) begin
                        if (br_error) begin
                            error <= 1'b1;
                            error_code <= rc2 ? 3'd6 : 3'd3;
                            busy  <= 1'b0;
                            state <= S_ERROR;
                        end else begin
                            getn_result <= getn_data;
                            state       <= return_state;
                        end
                    end
                end

                S_GETBIT_WAIT: begin
                    if (getbit_valid) begin
                        if (br_error) begin
                            error <= 1'b1;
                            error_code <= rc2 ? 3'd6 : 3'd3;
                            busy  <= 1'b0;
                            state <= S_ERROR;
                        end else begin
                            bit_result <= getbit_data;
                            state      <= return_state;
                        end
                    end
                end

                S_ESCAPE1_LOOP_CHECK: begin
                    if (ones_count == (LIMIT_ONES + 1)) begin
                        error <= 1'b1;
                        error_code <= 3'd4;
                        busy  <= 1'b0;
                        state <= S_ERROR;
                    end else begin
                        return_state  <= S_ESCAPE1_LOOP_CAPTURE;
                        br_getbit_req <= 1'b1;
                        state         <= S_GETBIT_ISSUE;
                    end
                end

                S_ESCAPE1_LOOP_CAPTURE: begin
                    if (bit_result) begin
                        ones_count <= ones_count + 6'd1;
                        state      <= S_ESCAPE1_LOOP_CHECK;
                    end else if (ones_count == LIMIT_ONES) begin
                        cbits <= 6'd0;
                        state <= S_ESCAPE2_UNARY_CHECK;
                    end else begin
                        state <= S_HOLDING_ADJUST;
                    end
                end

                S_ESCAPE2_UNARY_CHECK: begin
                    if (cbits == 33) begin
                        error <= 1'b1;
                        error_code <= 3'd5;
                        busy  <= 1'b0;
                        state <= S_ERROR;
                    end else begin
                        return_state  <= S_ESCAPE2_UNARY_CAPTURE;
                        br_getbit_req <= 1'b1;
                        state         <= S_GETBIT_ISSUE;
                    end
                end

                S_ESCAPE2_UNARY_CAPTURE: begin
                    if (bit_result) begin
                        cbits <= cbits + 6'd1;
                        state <= S_ESCAPE2_UNARY_CHECK;
                    end else if (cbits < 2) begin
                        ones_count <= cbits + LIMIT_ONES;
                        state      <= S_HOLDING_ADJUST;
                    end else begin
                        mask       <= 1;
                        ones_count <= 0;
                        cbits      <= cbits - 6'd1;
                        state      <= S_ESCAPE2_EXTRA_CHECK;
                    end
                end

                S_ESCAPE2_EXTRA_CHECK: begin
                    if (cbits == 0) begin
                        ones_count <= (ones_count | mask) + LIMIT_ONES;
                        state      <= S_HOLDING_ADJUST;
                    end else begin
                        return_state  <= S_ESCAPE2_EXTRA_CAPTURE;
                        br_getbit_req <= 1'b1;
                        state         <= S_GETBIT_ISSUE;
                    end
                end

                S_ESCAPE2_EXTRA_CAPTURE: begin
                    if (bit_result) ones_count <= ones_count | mask;
                    mask  <= mask << 1;
                    cbits <= cbits - 6'd1;
                    state <= S_ESCAPE2_EXTRA_CHECK;
                end

                S_HOLDING_ADJUST: begin
                    if (holding_one) begin
                        holding_one <= ones_count[0];
                        ones_count  <= (ones_count >> 1) + 4'd1;
                    end else begin
                        holding_one <= ones_count[0];
                        ones_count  <= ones_count >> 1;
                    end

                    // ones_count can exceed 17 via escape2: detour through the small shift-add multiplier instead of using a zeroed product (reference 15.7).
                    if (med2_mult_needed) begin
                        med2_mult_a   <= get_med2;
                        med2_mult_b   <= new_ones_count - 32'd2;
                        med2_mult_acc <= 32'd0;
                        state         <= S_ONES_MED2_MULT_STEP;
                    end else begin
                        state <= do_update_error_limit ? S_UPDATE_ERROR_LIMIT : S_LOWHIGH_PRE;
                    end
                end

                S_ONES_MED2_MULT_STEP: begin
                    if (med2_mult_b == 0) begin
                        ones_med2_prod_big <= med2_mult_acc;
                        state <= do_update_error_limit ? S_UPDATE_ERROR_LIMIT : S_LOWHIGH_PRE;
                    end else begin
                        if (med2_mult_b[0]) med2_mult_acc <= med2_mult_acc + med2_mult_a;
                        med2_mult_a <= med2_mult_a << 1;
                        med2_mult_b <= med2_mult_b >> 1;
                    end
                end

                S_UPDATE_ERROR_LIMIT: begin
                    bitrate_acc[0] <= bitrate_acc0_next;
                    if (!mono) bitrate_acc[1] <= bitrate_acc1_next;
                    state <= S_UPDATE_ERROR_LIMIT1B;
                end

                S_UPDATE_ERROR_LIMIT1B: begin
                    slow_log_0_r    <= slow_log_0;
                    bitrate_0_raw_r <= bitrate_0_raw;
                    balance_r       <= balance;
                    if (!mono) begin
                        slow_log_1_r    <= slow_log_1;
                        bitrate_1_raw_r <= bitrate_1_raw;
                    end
                    state <= S_UPDATE_ERROR_LIMIT2;
                end

                S_UPDATE_ERROR_LIMIT2: begin
                    bitrate_0_final_r <= bitrate_0_final;
                    bitrate_1_final_r <= bitrate_1_final;
                    state <= S_UPDATE_ERROR_LIMIT2B;
                end

                S_UPDATE_ERROR_LIMIT2B: begin
                    exp2s_arg0           <= exp2s_arg0_next;
                    error_limit0_is_zero <= error_limit0_is_zero_next;
                    if (!mono) begin
                        exp2s_arg1           <= exp2s_arg1_next;
                        error_limit1_is_zero <= error_limit1_is_zero_next;
                    end
                    state <= S_UPDATE_ERROR_LIMIT3;
                end

                S_UPDATE_ERROR_LIMIT3: begin
                    ex_val0  <= {24'b0, exp2_table[ex_abs0[7:0]]} | 32'h100;
                    ex_sh0   <= ex_abs0[31:8];
                    ex_neg0  <= exp2s_arg0 < 0;
                    ex_zero0 <= error_limit0_is_zero;
                    ex_val1  <= {24'b0, exp2_table[ex_abs1[7:0]]} | 32'h100;
                    ex_sh1   <= ex_abs1[31:8];
                    ex_neg1  <= exp2s_arg1 < 0;
                    ex_zero1 <= error_limit1_is_zero;
                    state <= S_UPDATE_ERROR_LIMIT4;
                end

                S_UPDATE_ERROR_LIMIT4: begin
                    ex_mag0 <= ex_shift(ex_val0, ex_sh0);
                    ex_mag1 <= ex_shift(ex_val1, ex_sh1);
                    state <= S_UPDATE_ERROR_LIMIT5;
                end

                S_UPDATE_ERROR_LIMIT5: begin
                    c0_error_limit <= ex_zero0 ? 32'sd0 : (ex_neg0 ? -$signed(ex_mag0) : $signed(ex_mag0));
                    if (!mono) c1_error_limit <= ex_zero1 ? 32'sd0 : (ex_neg1 ? -$signed(ex_mag1) : $signed(ex_mag1));
                    state <= S_LOWHIGH_PRE;
                end

                S_LOWHIGH_PRE: begin
                    om2p_r <= ones_med2_prod;
                    state  <= S_COMPUTE_LOWHIGH;
                end

                S_COMPUTE_LOWHIGH: begin
                    if (!took_holding_zero_skip)
                        holding_zero <= ~holding_one;

                    if (ones_count == 0) begin
                        low  <= 0;
                        high <= gmr0 - 1;
                        if (channel) c1_median[0] <= c1_median[0] - ((c1_median[0] + 126) / 128) * 2;
                        else         c0_median[0] <= c0_median[0] - ((c0_median[0] + 126) / 128) * 2;
                    end else begin
                        if (channel) c1_median[0] <= c1_median[0] + ((c1_median0_div5in << 2) + c1_median0_div5in);
                        else         c0_median[0] <= c0_median[0] + ((c0_median0_div5in << 2) + c0_median0_div5in);

                        if (ones_count == 1) begin
                            low  <= gmr0;
                            high <= gs01 - 1;
                            if (channel) c1_median[1] <= c1_median[1] - ((c1_median[1] + 62) / 64) * 2;
                            else         c0_median[1] <= c0_median[1] - ((c0_median[1] + 62) / 64) * 2;
                        end else begin
                            if (ones_count == 2) begin
                                low  <= gs01;
                                high <= gs01 + gm2m1;
                                if (channel) c1_median[2] <= c1_median[2] - ((c1_median[2] + 30) / 32) * 2;
                                else         c0_median[2] <= c0_median[2] - ((c0_median[2] + 30) / 32) * 2;
                            end else begin
                                low  <= gs01 + om2p_r;
                                high <= gs01 + om2p_r + gm2m1;
                                if (channel) c1_median[2] <= c1_median[2] + ((c1_median2_div5in << 2) + c1_median2_div5in);
                                else         c0_median[2] <= c0_median[2] + ((c0_median2_div5in << 2) + c0_median2_div5in);
                            end
                            if (channel) c1_median[1] <= c1_median[1] + ((c1_median1_div5in << 2) + c1_median1_div5in);
                            else         c0_median[1] <= c0_median[1] + ((c0_median1_div5in << 2) + c0_median1_div5in);
                        end
                    end
                    state <= ((channel ? c1_error_limit : c0_error_limit) != 0) ?
                             S_BISECTION_SETUP : S_READCODE_PRE;
                end

                S_BISECTION_SETUP: begin
                    mid   <= (high + low + 1) >> 1;
                    state <= S_BISECTION;
                end

                S_BISECTION: begin
                    if ((high - low) > (channel ? c1_error_limit : c0_error_limit)) begin
                        return_state  <= S_BISECTION_CAPTURE;
                        br_getbit_req <= 1'b1;
                        state         <= S_GETBIT_ISSUE;
                    end else begin
                        state <= S_SIGNBIT_ISSUE;
                    end
                end

                S_BISECTION_CAPTURE: begin
                    if (bit_result) begin
                        low <= mid;
                        mid <= (high + mid + 1) >> 1;
                    end else begin
                        high <= mid - 1;
                        mid  <= (mid + low) >> 1;
                    end
                    state <= S_BISECTION;
                end

                S_READCODE_PRE: begin
                    av_r    <= av;
                    dbits_r <= dbits;
                    state   <= S_READCODE_SETUP;
                end

                S_READCODE_SETUP: begin
                    if (dbits_r == 0) begin
                        if (rc2) begin cval <= low; state <= S_CORR_WRITE; end
                        else begin mid <= low; state <= S_SIGNBIT_ISSUE; end
                    end else begin
                        extras          <= (32'b1 << dbits_r) - av_r - 1;
                        code            <= 0;
                        cshift          <= 6'd0;
                        cbits_remaining <= dbits_r - 6'd1;
                        state           <= S_READCODE_CHECK;
                    end
                end

                S_READCODE_CHECK: begin
                    if (cbits_remaining == 0) begin
                        state <= S_READCODE_CHECK_EXTRA;
                    end else begin
                        // up to 8 code bits per bit-reader operation, LSB first (was one getbit per bit)
                        br_getn_cnt     <= (cbits_remaining > 6'd8) ? 4'd8 : cbits_remaining[3:0];
                        last_n          <= (cbits_remaining > 6'd8) ? 4'd8 : cbits_remaining[3:0];
                        cbits_remaining <= (cbits_remaining > 6'd8) ? cbits_remaining - 6'd8 : 6'd0;
                        return_state    <= S_READCODE_BIT_CAPTURE;
                        br_getn_req     <= 1'b1;
                        state           <= S_GETN_ISSUE;
                    end
                end

                S_READCODE_BIT_CAPTURE: begin
                    code   <= code | ({24'd0, getn_result} << cshift);
                    cshift <= cshift + {2'd0, last_n};
                    state  <= S_READCODE_CHECK;
                end

                S_READCODE_CHECK_EXTRA: begin
                    if (code >= extras) begin
                        return_state  <= S_READCODE_EXTRA_CAPTURE;
                        br_getbit_req <= 1'b1;
                        state         <= S_GETBIT_ISSUE;
                    end else if (rc2) begin
                        cval  <= code + low;
                        state <= S_CORR_WRITE;
                    end else begin
                        mid   <= code + low;
                        state <= S_SIGNBIT_ISSUE;
                    end
                end

                S_READCODE_EXTRA_CAPTURE: begin
                    if (rc2) begin
                        cval  <= ((code << 1) - extras) + (bit_result ? 32'd1 : 32'd0) + low;
                        state <= S_CORR_WRITE;
                    end else begin
                        mid   <= ((code << 1) - extras) + (bit_result ? 32'd1 : 32'd0) + low;
                        state <= S_SIGNBIT_ISSUE;
                    end
                end

                // hybrid lossless: the sample's correction (rc2 ends here; low / high / mid are untouched until the next sample)
                S_CORR_WRITE: begin
                    corr_wr_data <= csign ? $signed(mid - cval) : $signed(cval - mid);
                    corr_wr_en   <= 1'b1;
                    rc2          <= 1'b0;
                    state        <= S_CHECK_DONE;
                end

                S_SIGNBIT_ISSUE: begin
                    return_state  <= S_SIGNBIT_CAPTURE;
                    br_getbit_req <= 1'b1;
                    state         <= S_GETBIT_ISSUE;
                end

                S_SIGNBIT_CAPTURE: begin
                    out_wr_addr  <= out_count[SAMPLE_ADDR_WIDTH-1:0];
                    out_wr_data  <= bit_result ? (~mid) : mid;
                    out_wr_en    <= 1'b1;
                    out_count    <= out_count + 1;
                    corr_wr_addr <= out_count[SAMPLE_ADDR_WIDTH-1:0];
                    csign        <= bit_result;
                    if (hybrid_bitrate) begin
                        if (channel)
                            c1_slow_level <= c1_slow_level - ((c1_slow_level + SLO) >> SLS) + lg_val;
                        else
                            c0_slow_level <= c0_slow_level - ((c0_slow_level + SLO) >> SLS) + lg_val;
                    end
                    if (!mono) channel <= ~channel;
                    // hybrid lossless: read this sample's correction (read_code(high - low) on the correction bitstream), else 0
                    if (wvc_rd_r && ((channel ? c1_error_limit : c0_error_limit) != 0)) begin
                        rc2   <= 1'b1;
                        state <= S_READCODE_PRE;
                    end else begin
                        corr_wr_data <= 32'sd0;
                        corr_wr_en   <= 1'b1;
                        state <= S_CHECK_DONE;
                    end
                end

                S_DONE: state <= S_DONE;
                // Return to S_IDLE so the next start works; busy and error are already set and the wrapper has read them.
                S_ERROR: state <= S_IDLE;

                default: state <= S_IDLE;
            endcase
        end
    end


`ifndef SYNTHESIS
    // the registered median terms (see gm_r) must equal the direct ones wherever S_COMPUTE_LOWHIGH uses them
    always @(posedge clk) begin
        if (state == S_COMPUTE_LOWHIGH && (gmr0 !== get_med0 || gmr1 !== get_med1 || gmr2 !== get_med2 ||
                                           gs01 !== get_med0 + get_med1 || gm2m1 !== get_med2 - 1)) begin
            $display("ERROR: gw_decoder_common: registered median terms stale in S_COMPUTE_LOWHIGH (t=%0t)", $time);
            $finish;
        end
    end
`endif
endmodule
