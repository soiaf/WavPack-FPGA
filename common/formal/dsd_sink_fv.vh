// SPDX-License-Identifier: BSD-3-Clause
// dsd_sink_fv.vh -- formal specification of dsd_sink, the native-DSD output (BSD, like common/).
// Included at the end of the module body when FORMAL is defined (common/formal/dsd_sink.sby). Not used by any build.
//
// Environment (assumptions):
//   * reset in the first clock only; the synchronisers (no reset) start at 0, the FPGA's configuration value;
//   * the async FIFO's read side (async_fifo.v): an entry that is there (!rempty) stays there, unchanged, until it is taken
//     (rinc); after a take the next entry, or empty, is free;
//   * total_frames is quasi-static: it does not change while total_known (or its synchronised copy) is high; total_known only
//     falls together with clr (m5_play clears both), and clr lasts at least 4 clocks (m5_play: 255 main clocks); when total_known rises, no more frames have been taken than the total;
//   * the frame counters do not wrap (2^32 frames: 3.4 hours of native DSD256);
//   * the snapshot requester toggles snap_req_tgl only after the previous request was acknowledged (m5_play's handshake).
//   play_en, clr, total_known and the FIFO's contents are otherwise free.
// Properties, for every input sequence (k-induction):
//   * the FIFO is read only when it holds an entry, and each read either plays the frame or (during clr) discards it;
//   * every frame taken is shifted out completely, bit 31 first, left and right together, at the bit rate in its own tag;
//     a frame period with nothing to take plays the 0x69 idle pattern; the pins show the shift register's top bits one clock
//     later while playing, and are low (and not driven: on = 0) while off;
//   * frames / crc are the count and CRC-32 of exactly the frames played since the last clr; never more than total_frames;
//     done only once all of them have been taken; under counts exactly the idle frame periods while playing before the end;
//   * the ramp stays in 0 .. RAMP_TOP and is at RAMP_TOP while playing; the bit timing counters stay consistent;
//   * a snapshot carries the counters of the clock it was taken in, and is acknowledged once per request.

    reg f_first = 1'b1;
    always @(posedge clk) f_first <= 1'b0;
    always @(*) assume (rst_n == !f_first);

    // ---- environment ----
    always @(posedge clk) if (!f_first) begin
        if ($past(!rempty) && !$past(rinc)) assume (!rempty && rdata == $past(rdata));
        if ($past(total_known) || $past(tk_s[0]) || $past(tk_s[1])) assume (total_frames == $past(total_frames));
        if ($past(total_known) && !total_known) assume (clr);
        if ($past(clr) && !$past(clr, 2) || $past(clr) && !$past(clr, 3) || $past(clr) && !$past(clr, 4)) assume (clr);   // clr lasts >= 4 clocks (m5_play: 255 main clocks)
        if (snap_req_tgl != $past(snap_req_tgl)) assume ($past(snap_ack_tgl) == $past(snap_req_tgl) && $past(req_s[1]) == $past(snap_req_tgl));
    end
    // the synchronisers have no reset: they start at the FPGA's configuration value, 0
    always @(*) if (f_first) assume (play_s == 2'b00 && clr_s == 2'b00 && tk_s == 2'b00 && req_s == 2'b00);
    always @(*) assume (rdata[95:66] == 30'd0);      // a native frame's tag (m5_play routes PCM frames elsewhere)

    // ---- the frames taken, as the specification counts them ----
    reg [31:0] f_takes, f_under, f_crc;
    wire [31:0] f_crc_n;
    crc32_frame f_crcu (.crc_in(f_crc), .left(rdata[63:32]), .right(rdata[31:0]), .crc_out(f_crc_n));
    reg        f_data;                 // the frame being shifted out came from the FIFO (else: the idle pattern)
    reg [31:0] f_l, f_r;               // ... and its bits
    reg [2:0]  f_div;                  // its clocks per bit - 1
    always @(posedge clk) begin
        if (!rst_n) begin
            f_takes <= 0; f_under <= 0; f_crc <= 32'hFFFFFFFF; f_data <= 0; f_l <= {4{8'h69}}; f_r <= {4{8'h69}}; f_div <= CDIV0;
        end else begin
            if (take && !clrq) begin f_takes <= f_takes + 1; f_crc <= f_crc_n; end
            if (frame_end) begin
                if (take) begin f_data <= 1; f_l <= rdata[63:32]; f_r <= rdata[31:0]; f_div <= (rdata[65:64] == 2'd3) ? 3'd1 : (rdata[65:64] == 2'd2) ? 3'd3 : 3'd7; end   // tag 3 / 2 / 1: DSD256 / 128 / 64 = 2 / 4 / 8 clocks per bit
                else begin
                    f_data <= 0; f_l <= {4{8'h69}}; f_r <= {4{8'h69}};
                    if (st == S_PLAY && !at_end && !have) f_under <= f_under + 1;
                end
            end
            if (clrq) begin f_takes <= 0; f_under <= 0; f_crc <= 32'hFFFFFFFF; end
        end
    end
    always @(posedge clk) if (!f_first && tk && !$past(tk)) assume (f_takes <= total_frames);
    always @(*) assume (f_takes != 32'hFFFFFFFF);    // the 32-bit counters do not wrap (3.4 hours of native DSD256)

    // ---- properties ----
    always @(*) if (rst_n) begin
        assert (!rinc || have);                                       // the FIFO is never read empty
        assert (!take || (st == S_PLAY && frame_end && !at_end));     // frames are taken at frame boundaries while playing only
        assert (cdiv == 3'd1 || cdiv == 3'd3 || cdiv == 3'd7);
        assert (ccnt <= cdiv && cdiv == f_div);                       // each bit lasts cdiv + 1 clocks of the frame's own rate
        assert (sl == (f_l << (5'd31 - bitn)) && sr == (f_r << (5'd31 - bitn)));   // bit 31 first, all 32 bits, L and R together
        assert (frames + {31'd0, upd_q} == f_takes);                  // counted once each
        assert (upd_q || crc == f_crc);                               // CRC-32 of exactly the frames played
        assert (under == f_under);
        assert (!tk || f_takes <= total_frames);                      // never more than the track has
        assert (!done || (tk && frames == total_frames) || clr_s != 2'b00 || clrq);   // done only at the end (or a clr is on its way)
        assert (ramp <= RAMP_TOP);
        assert (st != S_PLAY || ramp == RAMP_TOP);
        assert (st != S_OFF || ramp == 17'd0);
    end
    always @(posedge clk) if (!f_first && $past(rst_n)) begin
        if ($past(upd_q)) assert ($past(take, 2) && !$past(clrq, 2) || $past(clrq));
        // the pins: one clock behind the state and the shift registers
        if ($past(st) == S_PLAY) assert (on && out_l == $past(sl[31]) && out_r == $past(sr[31]));
        if ($past(st) == S_OFF)  assert (!on && !out_l && !out_r);
        // snapshot: the counters of the clock it was taken in; one acknowledgement per request; stable in between
        if (snap_ack_tgl != $past(snap_ack_tgl))
            assert (snap_ack_tgl == $past(req_s[1]) && snap_frames == $past(frames) && snap_crc == $past(crc) && snap_under == $past(under) && snap_done == $past(done));
        else assert (snap_frames == $past(snap_frames) && snap_crc == $past(snap_crc) && snap_under == $past(snap_under) && snap_done == $past(snap_done));
    end

    // ---- cover: the interesting things happen ----
    reg f_seen_data, f_seen_under;
    always @(posedge clk) if (!rst_n || clrq) begin f_seen_data <= 0; f_seen_under <= 0; end
        else begin if (take) f_seen_data <= 1; if (frame_end && st == S_PLAY && !have && !at_end) f_seen_under <= 1; end
    always @(posedge clk) if (rst_n && !f_first) begin
        cover (st == S_PLAY && f_data && bitn == 5'd16);                     // a data frame half played
        cover (f_seen_data && f_seen_under && st == S_PLAY);                 // data, then an underrun, still playing
        cover (done && st == S_DOWN);                                        // the end of a track
        cover (f_seen_data && $past(st) == S_DOWN && st == S_OFF);           // ramped down after playing
        cover (snap_ack_tgl != $past(snap_ack_tgl) && snap_frames != 0);     // a snapshot with frames in it
    end
