// SPDX-License-Identifier: BSD-3-Clause
// dsd_sink.v   (DSD clock domain: 22.58 MHz from its own MMCM, Edge Artix-7)   native DSD on the 1-bit jack pins
//
// The native counterpart of audio_sink5: it takes frames from its own async FIFO (filled by m5_play's ring mover with the frames
// of a native-DSD track), shifts them out on the two jack pins, and is the "virtual consumer" of those frames (count, CRC-32,
// underruns, snapshot handshake to the main domain), exactly like audio_sink5 for PCM, so m5_host checks native playback bit-exact.
//
// Frame = {tag[31:0], left[31:0], right[31:0]}: 32 DSD bits per channel, bit 31 first in time. tag[1:0] = bit-clock divider code
// (1: /8 = DSD64, 2: /4 = DSD128, 3: /2 = DSD256), tag[31:2] = 0 (a PCM frame's phase step is never this small; m5_play routes by it).
// One frame lasts 32 bit periods; this side sets the pace (the 22.58 MHz clock is exact for the DSD bit rates).
//
// Pins: `on` = this sink owns the jack pins (m5_play's mux), out_l / out_r the bits. Start: the pin density ramps from 0 (0 V, as
// the PCM path leaves it) to 50 % (mid-supply, DSD silence) over about 0.37 s, then the data plays; at the end (all frames played,
// play stopped or RESET) it ramps back down to 0: no thump. Underrun: the silence pattern 0x69 is played and counted.
// The board's volume does not apply (a 1-bit stream cannot be attenuated without remodulating it); m5_host warns about it.
//
// Cross-domain: play_en, clr, total_known are levels (2-flop synchronised); total_frames is quasi-static; snapshot values are
// stable from snap_ack_tgl changing until the next snap_req_tgl change (as audio_sink5).
module dsd_sink #(
    parameter integer RAMP_LOG2 = 7,         // ramp step every 2^RAMP_LOG2 clocks: 2^16 steps = 0.37 s at 22.58 MHz
    parameter [16:0]  RAMP_TOP  = 17'h10000, // ramp end = 50 % density (smaller only for the formal checks' cover traces)
    parameter [2:0]   CDIV0     = 3'd7       // clocks per bit - 1 of the idle pattern before the first frame (7: DSD64; formal covers: 1)
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        play_en,
    input  wire        clr,
    input  wire        total_known,
    input  wire [31:0] total_frames,
    input  wire [95:0] rdata,
    input  wire        rempty,
    output wire        rinc,
    output reg         on,
    output reg         out_l,
    output reg         out_r,
    input  wire        snap_req_tgl,
    output reg         snap_ack_tgl,
    output reg  [31:0] snap_frames,
    output reg  [31:0] snap_crc,
    output reg  [31:0] snap_under,
    output reg         snap_done
);
    (* ASYNC_REG = "TRUE" *) reg [1:0] play_s, clr_s, tk_s, req_s;
    always @(posedge clk) begin
        play_s <= {play_s[0], play_en};
        clr_s  <= {clr_s[0],  clr};
        tk_s   <= {tk_s[0],   total_known};
        req_s  <= {req_s[0],  snap_req_tgl};
    end
    wire play = play_s[1];
    wire clrq = clr_s[1];
    wire tk   = tk_s[1];

    localparam S_OFF = 2'd0, S_UP = 2'd1, S_PLAY = 2'd2, S_DOWN = 2'd3;
    reg  [1:0]  st;
    reg  [16:0] ramp;                         // pin density = ramp / 2^17 (0 .. 50 %)
    reg  [16:0] racc;                         // first-order modulator for the ramp
    reg  [RAMP_LOG2-1:0] rdiv;
    reg  [31:0] frames, under, crc;
    reg         done;
    reg  [31:0] sl, sr;                       // bits being shifted out
    reg  [4:0]  bitn;                         // bits left in sl / sr - 1
    reg  [2:0]  ccnt;                         // clocks left in this bit - 1
    reg  [2:0]  cdiv;                         // clocks per bit - 1 (7, 3, 1)
    wire        have   = !rempty;
    wire        at_end = tk && (frames == total_frames);
    wire        bit_end = (ccnt == 3'd0);
    wire        frame_end = bit_end && (bitn == 5'd0);
    wire        take   = (st == S_PLAY) && frame_end && have && !at_end;
    assign rinc = take || (clrq && have);
    wire [2:0]  cdiv_f = (rdata[65:64] == 2'd3) ? 3'd1 : (rdata[65:64] == 2'd2) ? 3'd3 : 3'd7;   // tag = rdata[95:64]

    // CRC of the frames taken (one clock later, as audio_sink5)
    wire [31:0] crc_next;
    reg         upd_q;
    reg  [31:0] l_q, r_q;
    crc32_frame u_crc (.crc_in(crc), .left(l_q), .right(r_q), .crc_out(crc_next));

    wire [17:0] racc_n = {1'b0, racc} + {1'b0, ramp};

    always @(posedge clk) begin
        if (!rst_n) begin
            st <= S_OFF; ramp <= 17'd0; racc <= 17'd0; rdiv <= 0; on <= 1'b0; out_l <= 1'b0; out_r <= 1'b0;
            frames <= 32'd0; under <= 32'd0; crc <= 32'hFFFFFFFF; done <= 1'b0; upd_q <= 1'b0;
            sl <= {4{8'h69}}; sr <= {4{8'h69}}; bitn <= 5'd31; ccnt <= CDIV0; cdiv <= CDIV0; l_q <= 32'd0; r_q <= 32'd0;
        end else begin
            upd_q <= take && !clrq;
            l_q <= rdata[63:32]; r_q <= rdata[31:0];
            if (upd_q) begin frames <= frames + 32'd1; crc <= crc_next; end
            if (at_end && play) done <= 1'b1;
            rdiv <= rdiv + 1'b1;
            racc <= racc_n[16:0];

            // bit timing (runs all the time; only S_PLAY uses the bits)
            if (bit_end) begin
                ccnt <= cdiv;
                if (bitn == 5'd0) begin
                    bitn <= 5'd31;
                    if (take) begin sl <= rdata[63:32]; sr <= rdata[31:0]; cdiv <= cdiv_f; ccnt <= cdiv_f; end
                    else begin
                        sl <= {4{8'h69}}; sr <= {4{8'h69}};
                        if (st == S_PLAY && !at_end && !have) under <= under + 32'd1;
                    end
                end else begin
                    bitn <= bitn - 5'd1; sl <= {sl[30:0], 1'b0}; sr <= {sr[30:0], 1'b0};
                end
            end else ccnt <= ccnt - 3'd1;

            case (st)
                S_OFF: begin
                    on <= 1'b0; out_l <= 1'b0; out_r <= 1'b0; ramp <= 17'd0;
                    if (play && !clrq && !done && have) st <= S_UP;      // a native frame is waiting
                end
                S_UP: begin
                    on <= 1'b1; out_l <= racc_n[17]; out_r <= racc_n[17];
                    if (rdiv == 0 && ramp != RAMP_TOP) ramp <= ramp + 17'd1;
                    if (clrq || !play) st <= S_DOWN;
                    else if (ramp == RAMP_TOP && frame_end) st <= S_PLAY;   // start on a frame boundary
                end
                S_PLAY: begin
                    on <= 1'b1; out_l <= sl[31]; out_r <= sr[31];
                    if (clrq || !play || (done && frame_end)) st <= S_DOWN;
                end
                S_DOWN: begin
                    on <= 1'b1; out_l <= racc_n[17]; out_r <= racc_n[17];
                    if (rdiv == 0 && ramp != 17'd0) ramp <= ramp - 17'd1;
                    if (ramp == 17'd0) st <= S_OFF;
                end
            endcase

            if (clrq) begin
                frames <= 32'd0; under <= 32'd0; crc <= 32'hFFFFFFFF; done <= 1'b0; upd_q <= 1'b0;
            end
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            snap_ack_tgl <= 1'b0; snap_frames <= 32'd0; snap_crc <= 32'hFFFFFFFF; snap_under <= 32'd0; snap_done <= 1'b0;
        end else if (req_s[1] != snap_ack_tgl) begin
            snap_frames <= frames; snap_crc <= crc; snap_under <= under; snap_done <= done;
            snap_ack_tgl <= req_s[1];
        end
    end
`ifdef FORMAL
    // the formal specification: common/formal/dsd_sink.sby
    `include "dsd_sink_fv.vh"
`endif
endmodule
