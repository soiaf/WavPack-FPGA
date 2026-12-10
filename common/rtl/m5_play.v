// SPDX-License-Identifier: BSD-3-Clause
// m5_play.v   (main clock domain, plus the audio domain through audio_sink5)
//
// Playback path for milestone M5: decoder output words -> audio frames -> ring
// (BRAM) -> mover -> async FIFO -> audio_sink5 (I2S pins + virtual consumer).
//
// CONFIG handling (cfg_ev pulse; the cfg_* values are valid at that moment):
//   PLAY is requested by mode bit0 with a non-zero sample_rate (a rate of 0 is a VERIFY-only
//   CONFIG, which leaves this block idle).  The request is accepted if
//     * sample_rate is between 6 kHz and f_aud/256 of this build's audio PLL (FAMILY parameter: 192 -> 192 kHz, any rate in between),
//     * bits_per_sample is 8/16/24/32, channels is 1/2, and flags bits 1:0 (float, int32-special) are 0.
//   Otherwise cfg_refused is set and block_run goes high, which keeps the decoder from starting.
//
// Frames: words arrive as L,R,L,R (stereo) or one per frame (mono, duplicated to both channels);
// each is shifted left by 32-bits so the sample is left-justified, which is what the I2S
// transmitter and the consumer CRC use.
//
// Space: the decoder starts a chunk only if out_space (words) is available. out_space is
// derived from the ring's free frames minus a safety margin.
//
// Start of playback (play_en) once START was received, CONFIG was accepted and either the ring holds
// START_FILL frames or the stream has been fully decoded (fin).
// total_frames (the number of frames pushed) is published to the consumer when the stream has
// been fully decoded; the consumer then knows when it is finished and stops counting underruns.
//
// Native DSD (NATIVE = 1, Edge board; CONFIG flags bits 2 and 3): the words are 32 DSD bits per channel (bits = 32, rate =
// DSD rate / 32). The 6 kHz .. f_aud/256 rate check does not apply; instead of the phase step every frame carries a small tag
// {30'd0, divider code} (1 DSD64, 2 DSD128, 3 DSD256), the ring mover sends tagged frames to a second async FIFO read by dsd_sink
// on clk_dsd (which paces them), and the jack pins come from dsd_sink while it is on. The PCM sink is held off during a native
// track (switching between PCM and native inside one gapless stream is not supported: m5_host sends a RESET between files).
// With NATIVE = 0 (ULX3S) a native CONFIG is refused.
//
// DUAL = 1 (Game Bub): two audio clocks (45.1584 / 49.152 MHz, picked by fam_sel) and a DAC programmed per rate.
// Accepted rates are exactly f_family / (256 x N): 176.4 / 88.2 / 44.1 / 22.05 / 11.025 kHz and 192 / 96 / 64 / 48 / 32 / 24 / 16 /
// 12 / 8 / 6 kHz; others are refused. Frames carry the code {1, family (1 = 48 kHz), 25'd0, N-1} instead of a phase step, and the
// sink asks for each rate change through rate_req / rate_ack (audio_sink5).

module m5_play #(
    parameter FAMILY     = 44,
    parameter RING_AW    = 13,
    parameter START_FILL = 4096,
    parameter AFIFO_AW   = 4,
    parameter SNAP_GAP   = 1000,
    parameter JACK_BITS  = 4,
    parameter NATIVE     = 0,
    parameter I2S_EXACT  = 0,        // 1: exact clock division for MCLK-clocked DACs (audio_sink5 EXACT)
    parameter DUAL       = 0         // 1: Game Bub audio (see above)
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clear,

    input  wire        cfg_ev,
    input  wire [7:0]  cfg_mode,
    input  wire [31:0] cfg_rate,
    input  wire [7:0]  cfg_bits,
    input  wire [7:0]  cfg_ch,
    input  wire [7:0]  cfg_flags,

    input  wire        running,
    input  wire        fin,

    input  wire        out_valid,
    input  wire [31:0] out_data,
    output wire [15:0] out_space,

    output reg         play_mode,
    output wire        block_run,          // PLAY requested but CONFIG refused: do not run the decoder
    output reg         cfg_ok,
    output reg         cfg_refused,

    input  wire        clk_aud,
    input  wire        rst_aud_n,
    input  wire        clk_dsd,            // native DSD bit clock domain (22.58 MHz; unused when NATIVE = 0)
    input  wire        rst_dsd_n,
    output wire        i2s_bck,
    output wire        i2s_lrck,
    output wire        i2s_sdata,
    input  wire [4:0]  vol,
    input  wire        tone_en,
    output wire [3:0]  dac_l,
    output wire [3:0]  dac_r,

    output wire [191:0] play_status,
    output wire        play_en_o,
    output wire        done_o,
    output wire        under_seen_o,

    // DUAL (audio clock domain): rate change handshake and clock family select (audio_sink5)
    output wire        rate_req_tgl,
    output wire [31:0] rate_req_code,
    input  wire        rate_ack_tgl,
    output wire        fam_sel
);

    // ---------------- CONFIG decode ----------------
    // Any sample rate from RATE_MIN up to f_aud/256 is accepted: the audio side (audio_sink5) makes the exact rate with a phase
    // accumulator, step = rate * 256 * 2^32 / f_aud, computed here once per CONFIG and carried with every audio frame.
    localparam integer F_AUD    = (FAMILY == 44) ? 22580645 : (FAMILY == 48) ? 12288136 : (FAMILY == 192) ? 49166667 : 24579832;
    localparam integer RATE_MIN = 6000;
    localparam integer RATE_MAX = F_AUD / 256;
    localparam [39:0]  C_FIX    = ((64'd1 << 60) + F_AUD / 2) / F_AUD;
    localparam [31:0]  STEP48   = ((64'd48000 << 40) + F_AUD / 2) / F_AUD;
    // DUAL: the exact rates and their codes
    reg        d_ok; reg d_fam; reg [4:0] d_nm1;
    always @* begin
        d_ok = 1'b1; d_fam = 1'b1; d_nm1 = 5'd0;
        case (cfg_rate)
            32'd176400: begin d_fam = 1'b0; d_nm1 = 5'd0;  end
            32'd88200:  begin d_fam = 1'b0; d_nm1 = 5'd1;  end
            32'd44100:  begin d_fam = 1'b0; d_nm1 = 5'd3;  end
            32'd22050:  begin d_fam = 1'b0; d_nm1 = 5'd7;  end
            32'd11025:  begin d_fam = 1'b0; d_nm1 = 5'd15; end
            32'd192000: d_nm1 = 5'd0;
            32'd96000:  d_nm1 = 5'd1;
            32'd64000:  d_nm1 = 5'd2;
            32'd48000:  d_nm1 = 5'd3;
            32'd32000:  d_nm1 = 5'd5;
            32'd24000:  d_nm1 = 5'd7;
            32'd16000:  d_nm1 = 5'd11;
            32'd12000:  d_nm1 = 5'd15;
            32'd8000:   d_nm1 = 5'd23;
            32'd6000:   d_nm1 = 5'd31;
            default:    d_ok = 1'b0;
        endcase
    end
    wire [31:0] d_code = {1'b1, d_fam, 25'd0, d_nm1};
    wire rate_ok = DUAL ? d_ok : ((cfg_rate >= RATE_MIN) && (cfg_rate <= RATE_MAX));
    wire fmt_ok = (cfg_bits == 8'd8 || cfg_bits == 8'd16 || cfg_bits == 8'd24 || cfg_bits == 8'd32) &&
                  (cfg_ch == 8'd1 || cfg_ch == 8'd2) && (cfg_flags[1:0] == 2'b00);
    wire play_req = cfg_mode[0] && (cfg_rate != 32'd0);
    wire nat_req  = (cfg_flags[3:2] == 2'b11);                  // native DSD track
    wire nat_fmt  = (NATIVE != 0) && (cfg_bits == 8'd32) && (cfg_ch == 8'd2 || cfg_ch == 8'd1) &&
                    (cfg_rate == 32'd88200 || cfg_rate == 32'd176400 || cfg_rate == 32'd352800);
    wire [1:0] nat_div = (cfg_rate == 32'd352800) ? 2'd3 : (cfg_rate == 32'd176400) ? 2'd2 : 2'd1;

    reg [31:0] step_r;               // audio-side phase step of the current track
    reg        step_busy;
    reg [17:0] rsh;
    reg [57:0] cm, prod;
    reg [4:0]  scnt;
    reg [4:0] shift_r;
    reg       mono_r;
    reg [7:0] bits_r, ch_r;
    reg       native_r;
    reg [1:0] ndiv_r;
    assign block_run = play_mode && !cfg_ok;

    // ---------------- stretched clear (ring reset in main domain, drain in audio domain) ----------------
    reg [7:0] clr_cnt;
    wire      clr_main = (clr_cnt != 8'd0);
    always @(posedge clk) begin
        if (!rst_n)      clr_cnt <= 8'd0;
        else if (clear)  clr_cnt <= 8'd255;
        else if (clr_cnt != 8'd0) clr_cnt <= clr_cnt - 8'd1;
    end

    always @(posedge clk) begin
        if (!rst_n || clear) begin
            play_mode <= 1'b0; cfg_ok <= 1'b0; cfg_refused <= 1'b0;
            shift_r <= 5'd8; mono_r <= 1'b0; bits_r <= 8'd0; ch_r <= 8'd0; native_r <= 1'b0; ndiv_r <= 2'd1;
        end else if (cfg_ev) begin
            play_mode   <= play_req;
            cfg_ok      <= play_req && (nat_req ? nat_fmt : (rate_ok && fmt_ok));
            cfg_refused <= play_req && !(nat_req ? nat_fmt : (rate_ok && fmt_ok));
            native_r    <= nat_req;
            ndiv_r      <= nat_div;
            shift_r     <= (6'd32 - cfg_bits[5:0]);
            mono_r      <= (cfg_ch == 8'd1);
            bits_r      <= cfg_bits;
            ch_r        <= cfg_ch;
        end
    end

    always @(posedge clk) begin
        if (!rst_n || clear) begin
            step_r <= STEP48; step_busy <= 1'b0; rsh <= 18'd0; cm <= 58'd0; prod <= 58'd0; scnt <= 5'd0;
        end else if (cfg_ev && DUAL) begin
            step_r <= d_code;
        end else if (cfg_ev) begin
            rsh <= cfg_rate[17:0]; cm <= {18'd0, C_FIX}; prod <= 58'd0; scnt <= 5'd0; step_busy <= 1'b1;
        end else if (step_busy) begin
            if (scnt == 5'd18) begin
                step_r <= native_r ? {30'd0, ndiv_r} : (prod + 58'h80000) >> 20; step_busy <= 1'b0;
            end else begin
                if (rsh[0]) prod <= prod + cm;
                rsh <= rsh >> 1; cm <= cm << 1; scnt <= scnt + 5'd1;
            end
        end
    end

    // ---------------- packer: words -> frames ----------------
    reg         wr_valid;
    reg  [95:0] wr_data;
    reg  [31:0] lreg;
    reg         have_l;
    reg  [31:0] pushed;
    reg         ring_ovf;
    wire        wr_ready;
    wire [31:0] shifted = out_data << shift_r;
    always @(posedge clk) begin
        if (!rst_n || clear) begin
            wr_valid <= 1'b0; have_l <= 1'b0; pushed <= 32'd0; ring_ovf <= 1'b0; wr_data <= 96'd0; lreg <= 32'd0;
        end else begin
            wr_valid <= 1'b0;
            if (out_valid) begin
                if (mono_r) begin
                    wr_valid <= 1'b1; wr_data <= {step_r, shifted, shifted};
                end else if (!have_l) begin
                    lreg <= shifted; have_l <= 1'b1;
                end else begin
                    wr_valid <= 1'b1; wr_data <= {step_r, lreg, shifted}; have_l <= 1'b0;
                end
            end
            if (wr_valid) begin
                pushed <= pushed + 32'd1;
                if (!wr_ready) ring_ovf <= 1'b1;
            end
        end
    end

    // ---------------- ring, async FIFO ----------------
    wire [RING_AW:0] level;
    wire        fifo_wfull, fifo_winc;
    wire [95:0] fifo_wdata;
    audio_ring #(.AW(RING_AW), .DW(96)) u_ring (
        .clk(clk), .rst_n(rst_n & ~clr_main),
        .wr_valid(wr_valid), .wr_data(wr_data), .wr_ready(wr_ready),
        .fifo_wfull(fifo_wfull), .fifo_winc(fifo_winc), .fifo_wdata(fifo_wdata),
        .level(level)
    );

    localparam [RING_AW+1:0] DEPTH = (1 << RING_AW);
    wire [RING_AW+1:0] free_fr = DEPTH - {1'b0, level};
    wire [RING_AW+1:0] usable  = (free_fr > 8) ? (free_fr - 8) : 0;
    wire [RING_AW+2:0] words   = mono_r ? {1'b0, usable} : {usable, 1'b0};
    wire [15:0] words16 = words;
    assign out_space = (play_mode && !step_busy) ? words16 : 16'd0;

    wire [95:0] fifo_rdata;
    wire        fifo_rempty, fifo_rinc, p_wfull, n_wfull;
    wire        nat_head = (fifo_wdata[95:66] == 30'd0);         // a native-DSD frame (tag instead of a phase step)
    assign      fifo_wfull = p_wfull | n_wfull;                  // (only the active sink's FIFO ever fills)
    async_fifo #(.DATA_W(96), .ADDR_W(AFIFO_AW)) u_afifo (
        .wclk(clk),     .wrst_n(rst_n),     .winc(fifo_winc & ~nat_head), .wdata(fifo_wdata), .wfull(p_wfull),
        .rclk(clk_aud), .rrst_n(rst_aud_n), .rinc(fifo_rinc), .rdata(fifo_rdata), .rempty(fifo_rempty)
    );

    // ---------------- stream end and playback start ----------------
    reg [3:0] fin_sr;
    always @(posedge clk) begin
        if (!rst_n || clear) fin_sr <= 4'd0;
        else                 fin_sr <= {fin_sr[2:0], fin & play_mode & cfg_ok};
    end
    wire fin_d = fin_sr[3];

    reg        play_en, total_known;
    reg [31:0] total_r;
    always @(posedge clk) begin
        if (!rst_n || clear) begin
            play_en <= 1'b0; total_known <= 1'b0; total_r <= 32'd0;
        end else begin
            if (play_mode && cfg_ok && running && !play_en && (level >= START_FILL || fin_d)) play_en <= 1'b1;
            if (fin_d && !total_known) begin total_r <= pushed; total_known <= 1'b1; end
        end
    end

    // ---------------- audio side + snapshots ----------------
    // The levels the sinks synchronise come straight from registers (CDC review common/tools/cdc_check.py): logic in
    // front of a synchroniser can glitch (clr_main is a compare of a counting-down counter: 128 -> 127 may pass 0 for an instant;
    // play_en & ~native_r has a hazard when both change), and the sink may catch the glitch. One clock later than before.
    reg play_p_q, play_n_q, clr_q;
    always @(posedge clk) begin
        play_p_q <= play_en & ~native_r;
        play_n_q <= play_en & native_r;
        clr_q    <= clr_main;
    end
    reg snap_req_tgl;
    wire snap_ack_tgl;
    wire [31:0] s_frames, s_crc, s_under;
    wire        s_done;
    wire [3:0]  p_dac_l, p_dac_r;
    audio_sink5 #(.FAMILY(FAMILY), .JACK_BITS(JACK_BITS), .EXACT(I2S_EXACT), .DUAL(DUAL)) u_sink (
        .clk(clk_aud), .rst_n(rst_aud_n),
        .play_en(play_p_q), .clr(clr_q), .total_known(total_known), .total_frames(total_r),
        .rdata(fifo_rdata), .rempty(fifo_rempty), .rinc(fifo_rinc),
        .bck(i2s_bck), .lrck(i2s_lrck), .sdata(i2s_sdata),
        .vol(vol), .tone_en(tone_en), .dac_l(p_dac_l), .dac_r(p_dac_r),
        .snap_req_tgl(snap_req_tgl), .snap_ack_tgl(snap_ack_tgl),
        .snap_frames(s_frames), .snap_crc(s_crc), .snap_under(s_under), .snap_done(s_done),
        .rate_req_tgl(rate_req_tgl), .rate_req_code(rate_req_code), .rate_ack_tgl(rate_ack_tgl), .fam_sel(fam_sel)
    );

    // ---------------- native DSD sink (its own FIFO and clock) ----------------
    wire        n_ack_tgl, n_done, n_on, n_l, n_r;
    wire [31:0] n_frames, n_crc, n_under;
    generate
        if (NATIVE != 0) begin : g_nat
            wire [95:0] n_rdata;
            wire        n_rempty, n_rinc;
            async_fifo #(.DATA_W(96), .ADDR_W(AFIFO_AW)) u_nfifo (
                .wclk(clk),     .wrst_n(rst_n),     .winc(fifo_winc & nat_head), .wdata(fifo_wdata), .wfull(n_wfull),
                .rclk(clk_dsd), .rrst_n(rst_dsd_n), .rinc(n_rinc), .rdata(n_rdata), .rempty(n_rempty)
            );
            dsd_sink u_nsink (
                .clk(clk_dsd), .rst_n(rst_dsd_n),
                .play_en(play_n_q), .clr(clr_q), .total_known(total_known), .total_frames(total_r),
                .rdata(n_rdata), .rempty(n_rempty), .rinc(n_rinc),
                .on(n_on), .out_l(n_l), .out_r(n_r),
                .snap_req_tgl(snap_req_tgl), .snap_ack_tgl(n_ack_tgl),
                .snap_frames(n_frames), .snap_crc(n_crc), .snap_under(n_under), .snap_done(n_done)
            );
        end else begin : g_nonat
            assign n_wfull = 1'b0; assign n_ack_tgl = 1'b0; assign n_done = 1'b0; assign n_on = 1'b0; assign n_l = 1'b0; assign n_r = 1'b0;
            assign n_frames = 32'd0; assign n_crc = 32'hFFFFFFFF; assign n_under = 32'd0;
        end
    endgenerate
    // jack pins: the native sink while it is on (ramp, data, ramp), else the PCM modulator
    assign dac_l = n_on ? {3'b000, n_l} : p_dac_l;
    assign dac_r = n_on ? {3'b000, n_r} : p_dac_r;

    (* ASYNC_REG = "TRUE" *) reg [1:0] ack_s, nack_s;
    reg        ack_prev, snap_wait, p_got, n_got;
    reg [15:0] gap;
    reg [31:0] m_frames, m_crc, m_under;
    reg        m_done;
    always @(posedge clk) begin
        if (!rst_n) begin
            snap_req_tgl <= 1'b0; ack_s <= 2'b00; nack_s <= 2'b00; ack_prev <= 1'b0; snap_wait <= 1'b0; gap <= 16'd0; p_got <= 1'b0; n_got <= 1'b0;
            m_frames <= 32'd0; m_crc <= 32'hFFFFFFFF; m_under <= 32'd0; m_done <= 1'b0;
        end else begin
            ack_s    <= {ack_s[0], snap_ack_tgl};
            nack_s   <= {nack_s[0], n_ack_tgl};
            ack_prev <= ack_s[1];
            // a snapshot is complete when the PCM sink (and with NATIVE also the DSD sink) answered; the active one is shown
            if (snap_wait && ack_s[1] == snap_req_tgl) p_got <= 1'b1;
            if (snap_wait && (NATIVE == 0 || nack_s[1] == snap_req_tgl)) n_got <= 1'b1;
            if (snap_wait && p_got && n_got) begin
                if (!clr_main) begin
                    if (native_r) begin m_frames <= n_frames; m_crc <= n_crc; m_under <= n_under; m_done <= n_done; end
                    else          begin m_frames <= s_frames; m_crc <= s_crc; m_under <= s_under; m_done <= s_done; end
                end
                snap_wait <= 1'b0; gap <= 16'd0; p_got <= 1'b0; n_got <= 1'b0;
            end else if (!snap_wait) begin
                gap <= gap + 16'd1;
                if (gap == SNAP_GAP) begin snap_req_tgl <= ~snap_req_tgl; snap_wait <= 1'b1; end
            end
            if (clear) begin                               // do not show the previous run's numbers
                m_frames <= 32'd0; m_crc <= 32'hFFFFFFFF; m_under <= 32'd0; m_done <= 1'b0;
            end
        end
    end

    // ---------------- ring statistics ----------------
    reg [RING_AW:0] ring_min;
    always @(posedge clk) begin
        if (!rst_n || clear) ring_min <= {(RING_AW+1){1'b1}};
        else if (play_en && !total_known && level < ring_min) ring_min <= level;
    end

    wire [15:0] lvl16 = {{(15-RING_AW){1'b0}}, level};
    wire [15:0] min16 = {{(15-RING_AW){1'b0}}, ring_min};
    wire [7:0]  pflags = {total_known, ring_ovf, fin_d, m_done, play_en, cfg_refused, cfg_ok, play_mode};
    assign play_status = {pushed, ch_r, bits_r, step_r[31:24], pflags, min16, lvl16, m_under, m_crc, m_frames};
    assign play_en_o = play_en;
    assign done_o = m_done;
    reg us;
    always @(posedge clk) begin
        if (!rst_n || clear) us <= 1'b0;
        else if (m_under != 32'd0) us <= 1'b1;
    end
    assign under_seen_o = us;
endmodule
