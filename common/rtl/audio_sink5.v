// SPDX-License-Identifier: BSD-3-Clause
// audio_sink5.v   (audio clock domain)   -- the player's audio output stage
//
// Same job as the M1 sink: clock-enable divider, I2S transmitter, the
// "virtual consumer" (counts the real frames the I2S transmitter takes, CRC-32 of
// them, counts underruns) and a snapshot handshake to the main domain.
// Changes for M5, where the stream length is only known when the stream ends:
//   * total_known (level, main -> audio): total_frames is valid. The consumer is
//     "done" when it has consumed total_frames frames. Underruns are only counted
//     while not done, so the tail of the stream never counts as an underrun.
//   * clr (level, main -> audio, held for many clocks by the main domain): a
//     RESET frame. Counters return to their initial values and the input FIFO
//     is drained (frames left over from the previous run must not be played).
//
// Rate: Fs = f(clk) * step / (256 * 2^32), any rate (see the sample-rate generator below).
// Cross-domain: play_en, clr, total_known are levels (2-flop synchronised here);
// div and total_frames are quasi-static (stable before the level that qualifies them rises);
// snapshot values are stable from snap_ack_tgl changing until the next snap_req_tgl change.

module audio_sink5 #(
    parameter integer FAMILY = 44,
    parameter integer JACK_BITS = 4,     // 4 = ULX3S resistor ladder, 1 = single RC-filtered pin (Edge Artix-7)
    parameter integer EXACT = 0,         // 1 = exact clock division for rates f(clk) / (256 x {1,2,4,8}) (see the rate generator)
    parameter integer DUAL  = 0          // 1 = two audio clocks and a DAC that is reprogrammed per rate (Game Bub; below)
) (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        play_en,
    input  wire        clr,
    input  wire        total_known,
    input  wire [31:0] total_frames,

    input  wire [95:0] rdata,            // {step[31:0], left, right}: every frame carries the phase step (= the rate) of its own track
    input  wire        rempty,
    output wire        rinc,

    output wire        bck,
    output wire        lrck,
    output wire        sdata,

    input  wire [4:0]  vol,
    input  wire        tone_en,
    output wire [3:0]  dac_l,
    output wire [3:0]  dac_r,

    input  wire        snap_req_tgl,
    output reg         snap_ack_tgl,
    output reg  [31:0] snap_frames,
    output reg  [31:0] snap_crc,
    output reg  [31:0] snap_under,
    output reg         snap_done,

    // DUAL: rate change handshake with whoever programs the DAC, and the audio clock family select
    output reg         rate_req_tgl,
    output reg  [31:0] rate_req_code,
    input  wire        rate_ack_tgl,
    output wire        fam_sel
);

    (* ASYNC_REG = "TRUE" *) reg [1:0] play_s, clr_s, tk_s, req_s, rack_s;
    always @(posedge clk) begin
        rack_s <= {rack_s[0], rate_ack_tgl};
        play_s <= {play_s[0], play_en};
        clr_s  <= {clr_s[0],  clr};
        tk_s   <= {tk_s[0],   total_known};
        req_s  <= {req_s[0],  snap_req_tgl};
    end
    wire play = play_s[1];
    wire clrq = clr_s[1];
    wire tk   = tk_s[1];

    // Sample-rate generator: a 32-bit phase accumulator makes the 256*Fs clock enable `ce` from the fixed audio master clock:
    // ce rate = f_aud * step / 2^32.  The step comes with each audio frame (the first frame of a track switches the rate: gapless,
    // any rate); before the first frame it is the 48 kHz default.  The enable is registered (timing at 49 MHz); its jitter is one clock.
    localparam integer F_AUD  = (FAMILY == 44) ? 22580645 : (FAMILY == 48) ? 12288136 : (FAMILY == 192) ? 49166667 : 24579832;
    localparam [31:0]  STEP48 = ((64'd48000 << 40) + F_AUD / 2) / F_AUD;
    // EXACT: the idle rate (between tracks) is an exactly divided one too, so an MCLK-clocked DAC stays locked: FAMILY 44 -> 44.1 kHz
    // (N = 2), FAMILY 192 -> 48 kHz (N = 4), FAMILY 48 -> 48 kHz (N = 1)
    localparam [31:0]  STEP_IDLE = (FAMILY == 44) ? 32'h8000_0000 : (FAMILY == 192) ? 32'h4000_0000 : 32'hFFFF_FFFF;
    reg [31:0] step_cur, acc;
    wire [32:0] acc_n = {1'b0, acc} + {1'b0, step_cur};
    reg  ce;
    // Exact division (EXACT = 1, for DACs clocked by MCLK such as the CS4344 on the Pmod I2S2): when the step is within
    // 1/512 of 2^32 / N (N = 1, 2, 4, 8), ce comes from a divide-by-N counter instead of the accumulator, so every sample frame is
    // exactly 256 x N clocks of this (= MCLK) clock and MCLK / LRCK is a constant 256 x N. The rate is then f(clk) / (256 x N), i.e.
    // the audio clock's own offset (FAMILY 44: +64 ppm at 44.1 / 88.2 kHz). Other rates keep the accumulator.
    // DUAL (Game Bub): the step field is a code {1, family, 25'd0, N-1}: the clock is f_family (45.1584 MHz for the
    // 44.1 kHz family, 49.152 MHz for the 48 kHz one, chosen by fam_sel) and every frame is exactly 256 x N clocks (N = 1 .. 32).
    // A track whose code differs from the one playing is not started until the new rate is acknowledged: the sink holds (sends
    // zeros, counts no underruns), toggles rate_req_tgl with the new code and switches fam_sel; whoever programs the DAC for that
    // rate (the Game Bub's MCU) toggles rate_ack_tgl back, and the track starts at the new rate. The rate is kept across RESET /
    // stop (the DAC stays programmed for it), so only real changes need the handshake.
    reg        ex_ok; reg [4:0] ex_nm1, dcnt;
    always @(posedge clk) begin
        ex_ok  <= 1'b0; ex_nm1 <= 5'd0;
        if (DUAL) begin
            ex_ok <= 1'b1; ex_nm1 <= step_cur[4:0];
        end else if (EXACT) begin
            if (step_cur >= 32'hFF80_0000)                                          begin ex_ok <= 1'b1; ex_nm1 <= 5'd0; end   // N = 1
            else if (step_cur > 32'h7FC0_0000 && step_cur < 32'h8040_0000)            begin ex_ok <= 1'b1; ex_nm1 <= 5'd1; end   // N = 2
            else if (step_cur > 32'h3FE0_0000 && step_cur < 32'h4020_0000)            begin ex_ok <= 1'b1; ex_nm1 <= 5'd3; end   // N = 4
            else if (step_cur > 32'h1FF0_0000 && step_cur < 32'h2010_0000)            begin ex_ok <= 1'b1; ex_nm1 <= 5'd7; end   // N = 8
        end
    end
    always @(posedge clk) begin
        if (!rst_n) begin acc <= 32'd0; ce <= 1'b0; dcnt <= 5'd0; end
        else begin
            acc  <= acc_n[31:0];
            dcnt <= (dcnt >= ex_nm1) ? 5'd0 : dcnt + 5'd1;
            ce   <= ex_ok ? (dcnt >= ex_nm1) : acc_n[32];
        end
    end

    reg         done;
    reg  [31:0] frames, under, crc;
    wire        at_end  = tk && (frames == total_frames);
    wire        running = play && !done && !clrq;

    wire        sample_req;
    wire        have = !rempty;
    reg         rhold;                                   // DUAL: waiting for a rate change to be acknowledged
    wire        newrate = (DUAL != 0) && have && (rdata[95:64] != step_cur);
    wire        take = running && have && !at_end && !rhold && !newrate;
    assign rinc = (sample_req && take) || (clrq && have);

    // DUAL idle rate: 48 kHz in the 48 kHz family (N = 4)
    localparam [31:0] CODE_IDLE = {1'b1, 1'b1, 25'd0, 5'd3};
    generate if (DUAL != 0) begin : g_dual
        always @(posedge clk) begin
            if (!rst_n) begin
                step_cur <= CODE_IDLE; rhold <= 1'b0; rate_req_tgl <= 1'b0; rate_req_code <= CODE_IDLE;
            end else if (rhold) begin
                if (rack_s[1] == rate_req_tgl) begin step_cur <= rate_req_code; rhold <= 1'b0; end
            end else if (running && newrate && !clrq) begin
                rhold <= 1'b1; rate_req_code <= rdata[95:64]; rate_req_tgl <= ~rate_req_tgl;
            end
        end
        // registered (CDC review): the select of the Game Bub's clock BUFGMUX_CTRL; the mux of registers that change
        // on the same edge could glitch, and a glitch would start a clock switch (glitch-free, but a pause in the audio clock)
        reg fam_q = CODE_IDLE[30];
        always @(posedge clk) fam_q <= rhold ? rate_req_code[30] : step_cur[30];
        assign fam_sel = fam_q;
    end else begin : g_single
        always @(posedge clk) begin
            if (!rst_n || clrq || !play) step_cur <= EXACT ? STEP_IDLE : STEP48;
            else if (sample_req && take) step_cur <= rdata[95:64];
        end
        always @(posedge clk) begin rhold <= 1'b0; rate_req_tgl <= 1'b0; rate_req_code <= 32'd0; end
        assign fam_sel = 1'b0;
    end endgenerate
    wire [31:0] left  = take ? rdata[63:32] : 32'd0;
    wire [31:0] right = take ? rdata[31:0]  : 32'd0;

    wire [31:0] crc_next;
    reg         upd_q;
    reg  [31:0] l_q, r_q;
    always @(posedge clk) begin
        l_q <= left; r_q <= right;
        upd_q <= (!rst_n || clrq) ? 1'b0 : (sample_req && take);      // take = running && have && !at_end (DUAL: and not holding for a rate change)
    end
    crc32_frame u_crc (.crc_in(crc), .left(l_q), .right(r_q), .crc_out(crc_next));

    i2s_tx_ce u_i2s (
        .clk(clk), .rst_n(rst_n), .ce(ce),
        .left(left), .right(right), .sample_req(sample_req),
        .bck(bck), .lrck(lrck), .sdata(sdata)
    );

    audio_jack #(.FAMILY(FAMILY), .JACK_BITS(JACK_BITS), .RAMP_TICKS((FAMILY == 192) ? 17 : (FAMILY == 96) ? 9 : (FAMILY == 48) ? 4 : 8)) u_jack (
        .clk(clk), .rst_n(rst_n), .sample_req(sample_req), .left(left), .right(right),
        .vol(vol), .tone_en(tone_en), .active(running),
        .dac_l(dac_l), .dac_r(dac_r)
    );

    always @(posedge clk) begin
        if (!rst_n || clrq) begin
            done   <= 1'b0;
            frames <= 32'd0;
            under  <= 32'd0;
            crc    <= 32'hFFFFFFFF;
        end else begin
            if (at_end && play) done <= 1'b1;
            if (upd_q) begin
                frames <= frames + 32'd1;
                crc    <= crc_next;
            end
            if (sample_req && running && !at_end && !have && !rhold) under <= under + 32'd1;
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            snap_ack_tgl <= 1'b0;
            snap_frames  <= 32'd0;
            snap_crc     <= 32'hFFFFFFFF;
            snap_under   <= 32'd0;
            snap_done    <= 1'b0;
        end else if (req_s[1] != snap_ack_tgl) begin
            snap_frames  <= frames;
            snap_crc     <= crc;
            snap_under   <= under;
            snap_done    <= done;
            snap_ack_tgl <= req_s[1];
        end
    end

endmodule
