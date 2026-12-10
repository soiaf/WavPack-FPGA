// SPDX-License-Identifier: BSD-3-Clause
// gbpk_gate.v   Game Bub pack core: the frame gate (main clock domain, between the pack reader's byte stream and m5_core's
// frame receiver). BSD (as common/rtl).
//
// On the other boards the sender (the PC's m5_host, the ESP32's or BL616's player engine) never sends a frame the FPGA has no
// room for: it keeps a credit window from STATUS. In the pack core the stream comes straight off the card, so this gate does that
// job, exactly: it reads each frame's header, waits until the receiver can take the whole frame (DATA: its length <= FIFO 1's
// free bytes; DATA2: FIFO 2's; BLOCK: a free descriptor slot) and until the previous frame has settled in the receiver, then
// passes the frame on. The receiver's own checks (stream_frame_rx.v, at the LEN byte) see the same numbers, which only grow
// while the gate waits (the decoder empties the FIFOs), so no frame is ever dropped for room.
//
// Pause / resume: the player pauses on a CONTROL PAUSE / RESUME frame, which is sequenced. As the player engine does
// (common/c/m5_player.c m5p_pause), the gate puts that frame in between two frames of the stream with the next sequence number
// and numbers every later frame one higher (`off`); the frames it changes get a new CRC (and a frame whose CRC was already wrong
// gets a wrong one again, so damage on the card is still seen). A RESET sets the receiver's number to its own, so `off` restarts
// at 0 there.
//
// Flush (a jump to another track; flush_tgl from the reader): what is in the pipe is thrown away. A frame already partly passed
// on is completed with zero bytes and a wrong CRC (the receiver drops it as bad), so the receiver is between frames when the
// jump's RESET comes; then the input is drained until it has been empty for a while, and flush_ack follows flush_tgl.
module gbpk_gate #(
    parameter integer FIFO_AW = 16,
    parameter integer SETTLE  = 16,        // clocks after a frame before the next one's room is judged
    parameter integer RESET_WAIT = 1024    // clocks after a RESET (m5_play clears its ring over 255 clocks)
) (
    input  wire        clk,
    input  wire        rst_n,
    // the byte stream (the async FIFO's read side): a byte is taken when in_take
    input  wire        in_valid,
    input  wire [7:0]  in_data,
    output wire        in_take,
    // to m5_core's receiver
    output reg         rx_valid,
    output reg  [7:0]  rx_data,
    input  wire [FIFO_AW:0] fifo_free,
    input  wire [FIFO_AW:0] fifo2_free,
    input  wire        dq_space,
    // control (this clock domain)
    input  wire        pause,              // level: 1 paused (a PAUSE frame is sent when it rises, RESUME when it falls)
    input  wire        flush_tgl,          // toggles: flush (synchronised by the caller)
    output reg         flush_ack,          // = flush_tgl once done
    output reg         rst_tgl,            // toggles each time a RESET is passed on
    output reg  [31:0] n_frames,           // frames passed on (diagnostics)
    output reg  [31:0] n_wait               // clocks spent waiting for room (diagnostics)
);
    localparam [7:0] T_CONFIG = 8'h01, T_BLOCK = 8'h02, T_DATA = 8'h03, T_CONTROL = 8'h04, T_PING = 8'h05, T_RESET = 8'h06,
                     T_DATA2 = 8'h07, T_SREAD = 8'h09, T_TEXT = 8'h0A, T_IMG = 8'h0B;
    function [15:0] crc16_byte; input [15:0] c; input [7:0] d; reg [15:0] x; integer i;
        begin x = c ^ {d, 8'h00}; for (i = 0; i < 8; i = i + 1) x = x[15] ? ((x << 1) ^ 16'h1021) : (x << 1); crc16_byte = x; end
    endfunction

    localparam [3:0] S_HDR = 4'd0, S_CHECK = 4'd1, S_FH = 4'd2, S_FP = 4'd3, S_FC0 = 4'd4, S_FC1 = 4'd5, S_INJ = 4'd6,
                     S_PAD = 4'd7, S_DRAIN = 4'd8, S_GAP = 4'd9;
    reg  [3:0]  st;
    reg  [7:0]  h [0:5];                    // the header as read
    reg  [2:0]  hn;                          // header bytes read
    reg  [11:0] cnt;                         // bytes of the payload still to pass / pad
    reg  [15:0] crc_in, crc_out;
    reg  [7:0]  crc_lo;
    reg  [15:0] off;                         // added to sequenced frames' numbers
    reg  [15:0] nseq;                        // the receiver's next expected number (after what was passed on)
    reg         have_seq;                    // nseq is known (a RESET has passed)
    reg         paused_sent;                 // the player is paused by what was sent (a PAUSE last, since the START)
    reg         started;                     // a CONTROL START has passed since the RESET (START unpauses: m5_core)
    reg  [10:0] gap;                         // settle counter
    reg  [5:0]  dry;                         // drain: clocks the input has been empty
    reg  [3:0]  ix;                          // header / injected frame byte index
    reg         fl_s1, fl_s2, fl_seen;
    reg  [7:0]  inj [0:12];                  // the injected CONTROL frame
    reg         inj_ret;                     // after it, back to the frame waiting in S_CHECK

    wire [15:0] flen = {h[5], h[4]};
    wire [7:0]  ftype = h[1];
    wire        sequenced = !(ftype == T_PING || ftype == T_SREAD || ftype == T_TEXT || ftype == T_IMG || ftype == T_RESET);
    wire [15:0] seq_out = sequenced ? ({h[3], h[2]} + off) : {h[3], h[2]};
    wire [17:0] need = {2'b00, flen};
    wire        room = (ftype == T_DATA)  ? ({{(17-FIFO_AW){1'b0}}, fifo_free}  >= need) :
                       (ftype == T_DATA2) ? ({{(17-FIFO_AW){1'b0}}, fifo2_free} >= need) :
                       (ftype == T_BLOCK) ? dq_space : 1'b1;
    wire        flush_now = (flush_tgl != flush_ack) && !fl_seen;
    wire        inj_due = have_seq && started && pause != paused_sent;

    // the byte taken from the input this clock
    assign in_take = in_valid && (
                         (st == S_HDR && !flush_now && !inj_due && gap == 0) ||
                         (st == S_FP && cnt != 0) || st == S_FC0 || st == S_FC1 || st == S_DRAIN ||
                         (st == S_PAD));

    // the header byte passed on in S_FH
    reg [7:0] hb;
    always @(*) begin
        case (ix)
            4'd0: hb = h[0];
            4'd1: hb = h[1];
            4'd2: hb = seq_out[7:0];
            4'd3: hb = seq_out[15:8];
            4'd4: hb = h[4];
            default: hb = h[5];
        endcase
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_HDR; hn <= 3'd0; cnt <= 12'd0; crc_in <= 16'hFFFF; crc_out <= 16'hFFFF; crc_lo <= 8'd0; off <= 16'd0;
            nseq <= 16'd0; have_seq <= 1'b0; paused_sent <= 1'b0; started <= 1'b0; inj_ret <= 1'b0; gap <= 11'd0; dry <= 6'd0; ix <= 4'd0;
            fl_s1 <= 1'b0; fl_s2 <= 1'b0; fl_seen <= 1'b0; flush_ack <= 1'b0;
            rx_valid <= 1'b0; rx_data <= 8'd0; rst_tgl <= 1'b0; n_frames <= 32'd0; n_wait <= 32'd0;
        end else begin
            rx_valid <= 1'b0;
            if (gap != 0) gap <= gap - 11'd1;
            case (st)
                // ---- read the next header (nothing passed on yet), or put a PAUSE / RESUME in between ----
                S_HDR: begin
                    if (flush_now) begin
                        fl_seen <= 1'b1; dry <= 6'd0; st <= S_DRAIN; hn <= 3'd0;
                    end else if (gap == 0 && hn == 3'd0 && inj_due) begin
                        // CONTROL (cmd 2 PAUSE / 3 RESUME, arg 0) with the next number
                        inj[0] <= 8'hA5; inj[1] <= T_CONTROL; inj[2] <= nseq[7:0]; inj[3] <= nseq[15:8]; inj[4] <= 8'd5; inj[5] <= 8'd0;
                        inj[6] <= pause ? 8'd2 : 8'd3; inj[7] <= 8'd0; inj[8] <= 8'd0; inj[9] <= 8'd0; inj[10] <= 8'd0;
                        paused_sent <= pause; nseq <= nseq + 16'd1; off <= off + 16'd1;
                        crc_out <= 16'hFFFF; ix <= 4'd0; inj_ret <= 1'b0; st <= S_INJ;
                    end else if (in_take) begin
                        if (hn == 3'd0 && in_data != 8'hA5) begin
                            rx_valid <= 1'b1; rx_data <= in_data;       // not a frame start (should not happen): the receiver hunts
                        end else begin
                            h[hn] <= in_data;
                            if (hn == 3'd5) begin hn <= 3'd0; st <= S_CHECK; end else hn <= hn + 3'd1;
                        end
                    end
                end
                // ---- wait for room (and for the previous frame to settle) ----
                S_CHECK: begin
                    if (flush_now) begin
                        fl_seen <= 1'b1; dry <= 6'd0; st <= S_DRAIN;
                    end else if (flen > 16'd2048) begin
                        // not a frame the receiver takes: pass the header on, it drops it and hunts (should not happen)
                        ix <= 4'd0; cnt <= 12'd0; st <= S_FH;
                    end else if (gap == 0 && inj_due) begin
                        // a PAUSE / RESUME while this frame waits for room: it goes first (nothing of this frame has been passed on;
                        // it is renumbered after it). A RESUME must not wait here: the paused player makes no room.
                        inj[0] <= 8'hA5; inj[1] <= T_CONTROL; inj[2] <= nseq[7:0]; inj[3] <= nseq[15:8]; inj[4] <= 8'd5; inj[5] <= 8'd0;
                        inj[6] <= pause ? 8'd2 : 8'd3; inj[7] <= 8'd0; inj[8] <= 8'd0; inj[9] <= 8'd0; inj[10] <= 8'd0;
                        paused_sent <= pause; nseq <= nseq + 16'd1; off <= off + 16'd1;
                        crc_out <= 16'hFFFF; ix <= 4'd0; inj_ret <= 1'b1; st <= S_INJ;
                    end else if (gap == 0 && room) begin
                        ix <= 4'd0; cnt <= flen[11:0]; crc_in <= 16'hFFFF; crc_out <= 16'hFFFF; st <= S_FH;
                    end else n_wait <= n_wait + 32'd1;
                end
                // ---- pass the header on (sequence number renumbered) ----
                S_FH: begin
                    rx_valid <= 1'b1; rx_data <= hb;
                    if (ix != 4'd0) begin
                        crc_out <= crc16_byte(crc_out, hb);
                        crc_in <= crc16_byte(crc_in, h[ix]);
                    end
                    if (ix == 4'd5) begin
                        if (flen > 16'd2048) begin st <= S_HDR; gap <= SETTLE; end
                        else st <= (flen == 16'd0) ? S_FC0 : S_FP;
                    end
                    ix <= ix + 4'd1;
                    if (sequenced && ix == 4'd5) begin nseq <= seq_out + 16'd1; end
                    if (ftype == T_RESET && ix == 4'd5) begin nseq <= {h[3], h[2]}; have_seq <= 1'b1; off <= 16'd0; started <= 1'b0; paused_sent <= 1'b0; rst_tgl <= ~rst_tgl; end
                end
                // ---- the payload ----
                S_FP: begin
                    if (flush_now) begin fl_seen <= 1'b1; st <= S_PAD; end
                    else if (in_take) begin
                        rx_valid <= 1'b1; rx_data <= in_data;
                        crc_in <= crc16_byte(crc_in, in_data); crc_out <= crc16_byte(crc_out, in_data);
                        if (ftype == T_CONTROL && cnt == flen[11:0] && in_data == 8'd1) started <= 1'b1;
                        cnt <= cnt - 12'd1;
                        if (cnt == 12'd1) st <= S_FC0;
                    end
                end
                // ---- the CRC: checked as it comes, the new one sent ----
                S_FC0: begin
                    if (flush_now) begin fl_seen <= 1'b1; st <= S_PAD; cnt <= 12'd0; end
                    else if (in_take) begin crc_lo <= in_data; st <= S_FC1; end
                end
                S_FC1: begin
                    if (flush_now) begin fl_seen <= 1'b1; st <= S_PAD; cnt <= 12'd0; end
                    else if (in_take) begin
                        // two bytes out in two clocks: the low one now, the high one in S_GAP's first clock
                        rx_valid <= 1'b1;
                        rx_data <= ({in_data, crc_lo} == crc_in) ? crc_out[7:0] : ~crc_out[7:0];
                        crc_lo <= ({in_data, crc_lo} == crc_in) ? crc_out[15:8] : ~crc_out[15:8];
                        n_frames <= n_frames + 32'd1;
                        gap <= (ftype == T_RESET) ? RESET_WAIT : SETTLE;
                        ix <= 4'd0; st <= S_GAP;
                    end
                end
                S_GAP: begin                    // the CRC's high byte, then back to the headers
                    rx_valid <= 1'b1; rx_data <= crc_lo; st <= S_HDR;
                end
                // ---- an injected CONTROL frame ----
                S_INJ: begin
                    rx_valid <= 1'b1;
                    if (ix < 4'd11) begin
                        rx_data <= inj[ix];
                        if (ix != 4'd0) crc_out <= crc16_byte(crc_out, inj[ix]);
                    end else if (ix == 4'd11) rx_data <= crc_out[7:0];
                    else rx_data <= crc_out[15:8];
                    ix <= ix + 4'd1;
                    if (ix == 4'd12) begin gap <= SETTLE; n_frames <= n_frames + 32'd1; st <= inj_ret ? S_CHECK : S_HDR; end
                end
                // ---- flush: finish the frame in the receiver with zeros and a wrong CRC, then drain ----
                S_PAD: begin
                    rx_valid <= 1'b1;
                    if (cnt != 0) begin rx_data <= 8'd0; cnt <= cnt - 12'd1; end
                    else if (ix != 4'd14) begin rx_data <= ~crc_out[7:0]; ix <= 4'd14; end
                    else begin rx_data <= ~crc_out[15:8]; dry <= 6'd0; st <= S_DRAIN; end
                end
                S_DRAIN: begin
                    if (in_valid) dry <= 6'd0; else dry <= dry + 6'd1;
                    if (dry == 6'd40) begin
                        flush_ack <= flush_tgl; fl_seen <= 1'b0; hn <= 3'd0; have_seq <= 1'b0; off <= 16'd0; started <= 1'b0; paused_sent <= 1'b0;
                        gap <= SETTLE; st <= S_HDR;
                    end
                end
                default: st <= S_HDR;
            endcase
        end
    end
endmodule
