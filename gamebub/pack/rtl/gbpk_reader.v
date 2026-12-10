// SPDX-License-Identifier: BSD-3-Clause
// gbpk_reader.v   Game Bub pack core: the pack reader (system clock domain). BSD (as common/rtl).
//
// Reads the pack file (gamebub/pack/wvpak.h) through the Game Bub 1.1 firmware's FileRead (core -> host command 0x0402: the core
// writes the command and its five parameters into its own registers at 0xF000_1000, raises commandCore.request, and the MCU reads
// the card and writes the bytes over QSPI into the core's address space, 32 bits at a time, little-endian, then writes the status
// and byte count back into the same registers and sets done; firmware src/core/files_on_demand.rs, command.rs) and turns it into
// the byte stream the ESP32 firmware sends today: m5_core's link frames (through gbpk_gate.v, which adds the flow control).
//
//   - the header (128 bytes) and a track's entry (256 bytes) are read into the META window (a small RAM here, 0x0004_0000);
//   - the stream is read into the RX FIFO (16 KB of 32-bit words, its window at 0x0000_0000): a read of L bytes (a multiple of 4,
//     at most 16 KB, at least 4 KB unless less is left) is asked for only when the FIFO has room for all of it, and the bytes of
//     each read that are wanted (reads start at a 4-byte boundary and end at one, the stream's pieces do not) are picked out by a
//     descriptor per read: skip the first `skip` bytes, keep `keep`;
//   - playing on: at a segment's end (wvpak.h: the next one starts with a RESET, which would cut the music short) it waits until
//     the player has played everything out (play_done; or the format was refused), then goes on with the next segment's first
//     track (the entry's next_trk), without a gap in the reading;
//   - a jump (ctl_play: play track ctl_track): the track's entry is read, everything not yet passed to the player is thrown away
//     (the FIFO here; the gate's pipe through flush_tgl / flush_ack), the entry's prologue (RESET [, START]) goes out, then the
//     stream from the entry point.
module gbpk_reader #(
    parameter [15:0] FILE_ID   = 16'd0,
    parameter [31:0] RX_BASE   = 32'h0000_0000,
    parameter [31:0] META_BASE = 32'h0004_0000,
    parameter integer AW       = 12,           // RX FIFO: 2^AW words (16 KB)
    parameter integer AUTOPLAY = 1,            // 1: start with track 0 once the header is read
    parameter integer DONE_WAIT = 2048         // clocks after a segment's last byte before play_done is believed
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        go,                     // level: the firmware has the core running (the file can be read)
    // host bus writes (decoded by the top level)
    input  wire        rx_we,                  // the RX window
    input  wire [31:0] rx_wd,
    input  wire        meta_we,                // the META window, word address
    input  wire [7:0]  meta_wa,
    input  wire [31:0] meta_wd,
    input  wire        creg_we,                // the command registers 0xF000_1000 + 4 i
    input  wire [2:0]  creg_wa,
    input  wire [31:0] creg_wd,
    input  wire [2:0]  creg_ra,
    output reg  [31:0] creg_rd,
    // commandCore
    output reg         cmdc_request,
    input  wire        cmdc_done,
    input  wire        cmdc_error,
    // control
    input  wire        ctl_play,               // pulse: play track ctl_track
    input  wire [15:0] ctl_track,
    // a spare FileRead for the menu (gbpk_menu.v): aux_len bytes from aux_off to aux_addr in the core's address space, between
    // the stream's reads (once the header is read)
    input  wire        aux_req,
    input  wire [31:0] aux_addr,
    input  wire [31:0] aux_off,
    input  wire [31:0] aux_len,
    output wire        aux_busy,
    output reg         aux_err,
    output reg  [31:0] aux_got,
    output reg  [15:0] runs,                   // runs started (a jump, or the next segment)
    // the player (synchronised to this clock by the caller)
    input  wire        play_done,
    input  wire        cfg_refused,
    input  wire        rst_seen,               // toggles each time the gate passes a RESET to the player (synchronised)
    // the byte stream (to the async FIFO towards gbpk_gate.v)
    output reg         out_valid,
    output reg  [7:0]  out_data,
    input  wire        out_full,
    output reg         flush_tgl,
    input  wire        flush_ack,              // synchronised by the caller
    // status
    output reg  [4:0]  state_o,
    output reg  [3:0]  err,
    output reg  [15:0] track,                  // the track whose entry was loaded last (its segment is being read)
    output reg  [15:0] ntracks,
    output reg         rx_ovf,
    output reg  [31:0] n_reads,
    // the loaded entry, for the core's menu: the track's first frame in its segment (WT_SEG_FRAME) and frames (WT_FRAMES)
    output reg  [31:0] ent_seg_frame,
    output reg  [31:0] ent_frames
);
    localparam integer DEPTH = 1 << AW;

    // ---------------- the command registers ----------------
    reg [31:0] creg [0:5];
    integer ci;
    always @(*) creg_rd = (creg_ra < 3'd6) ? creg[creg_ra] : 32'd0;

    // ---------------- the META window ----------------
    reg [31:0] meta [0:255];
    reg [7:0]  meta_ra;
    reg [31:0] meta_q;
    always @(posedge clk) begin
        if (meta_we) meta[meta_wa] <= meta_wd;
        meta_q <= meta[meta_ra];
    end

    // ---------------- the RX FIFO ----------------
    reg         wf_clear, wf_re;
    wire        wf_full;
    wire [31:0] wf_rd;
    wire [AW:0] wf_count, wf_avail;
    gbpk_wfifo #(.W(32), .AW(AW)) u_wf (
        .clk(clk), .rst_n(rst_n), .clear(wf_clear), .we(rx_we), .wd(rx_wd), .full(wf_full),
        .re(wf_re), .rd(wf_rd), .count(wf_count), .avail(wf_avail)
    );
    wire [AW:0] wf_free = DEPTH[AW:0] - wf_count;
    wire [17:0] free_bytes = {wf_free, 2'b00};

    // ---------------- the descriptors (one per read, and one for a prologue) ----------------
    reg  [33:0] dq [0:7];                    // {kind, nbytes[14:0], skip[1:0], keep[15:0]}: kind 1 = prologue (keep bytes)
    reg  [3:0]  dq_wp, dq_rp;
    wire        dq_empty = (dq_wp == dq_rp);
    wire        dq_full  = (dq_wp - dq_rp) == 4'd8;
    reg         dq_push;
    reg  [33:0] dq_in;

    // ---------------- the byte stage ----------------
    reg         act, kind, have_w, pop_bub;
    reg  [14:0] nb, bi;
    reg  [1:0]  skip;
    reg  [15:0] keep;
    reg  [31:0] cur;
    reg  [7:0]  pro [0:31];                  // entry bytes 24..55: [0] the prologue's length, [1..] the prologue
    wire [15:0] bi16 = {1'b0, bi};
    wire        want = (bi16 >= {14'd0, skip}) && (bi16 < {14'd0, skip} + keep);
    wire [7:0]  wbyte = cur[8 * bi[1:0] +: 8];
    wire        stage_idle = !act && dq_empty;
    // out_valid is registered and the async FIFO's full flag shows a write one clock late: a byte is put out only when none was in
    // the previous clock, so `full` is never stale (one byte per two clocks: 8 MB/s at the system clock)
    wire        can_out = !out_full && !out_valid;
    reg         st_clear;                    // from the FSM: throw everything away
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            act <= 1'b0; kind <= 1'b0; have_w <= 1'b0; pop_bub <= 1'b0; nb <= 15'd0; bi <= 15'd0; skip <= 2'd0; keep <= 16'd0;
            cur <= 32'd0; dq_wp <= 4'd0; dq_rp <= 4'd0; out_valid <= 1'b0; out_data <= 8'd0; wf_re <= 1'b0;
        end else begin
            out_valid <= 1'b0; wf_re <= 1'b0;
            pop_bub <= wf_re;
            if (dq_push) begin dq[dq_wp[2:0]] <= dq_in; dq_wp <= dq_wp + 4'd1; end
            if (st_clear) begin
                act <= 1'b0; have_w <= 1'b0; dq_rp <= 4'd0; dq_wp <= 4'd0;
            end else if (!act) begin
                if (!dq_empty) begin
                    {kind, nb, skip, keep} <= dq[dq_rp[2:0]]; dq_rp <= dq_rp + 4'd1; bi <= 15'd0; have_w <= 1'b0;
                    act <= (dq[dq_rp[2:0]][15:0] != 16'd0) || !dq[dq_rp[2:0]][33];
                end
            end else if (kind) begin                       // prologue bytes
                if (can_out) begin
                    out_valid <= 1'b1; out_data <= pro[bi[4:0] + 5'd1];
                    bi <= bi + 15'd1;
                    if (bi16 + 16'd1 == keep) act <= 1'b0;
                end
            end else if (!have_w) begin                    // the next word of the read
                if (wf_avail != 0 && !pop_bub && !wf_re) begin cur <= wf_rd; wf_re <= 1'b1; have_w <= 1'b1; end
            end else if (!want || can_out) begin
                if (want) begin out_valid <= 1'b1; out_data <= wbyte; end
                bi <= bi + 15'd1;
                if (bi[1:0] == 2'd3) have_w <= 1'b0;
                if (bi + 15'd1 == nb) begin act <= 1'b0; have_w <= 1'b0; end
            end
        end
    end

    // ---------------- the FSM ----------------
    localparam [4:0] S_IDLE = 5'd0, S_FR_REQ = 5'd1, S_FR_WAIT = 5'd2, S_FR_END = 5'd3, S_HDR = 5'd4, S_HDR_CHK = 5'd5,
                     S_ENT = 5'd6, S_ENT_CHK = 5'd7, S_FLUSH = 5'd8, S_FLUSH_W = 5'd9, S_START = 5'd10, S_STREAM = 5'd11,
                     S_READ_DONE = 5'd12, S_SEGEND = 5'd13, S_END = 5'd14, S_ERR = 5'd15, S_WAITCMD = 5'd16, S_AUX_DONE = 5'd17;
    reg  [4:0]  st, fr_ret;
    reg  [31:0] fr_addr, fr_off, fr_len;
    reg  [31:0] res0, res1;
    reg  [3:0]  gapc;
    reg  [3:0]  mi;                          // META read sequencer
    reg  [31:0] trk_off, seg_end, entry_off, fp, rd_keep;
    reg  [15:0] next_trk, want_trk;
    reg         jump_pend, jump_flush, hdr_ok;
    reg  [15:0] jump_trk;
    reg  [31:0] mw [0:15];                   // META words read by the sequencer
    reg  [12:0] dwait;
    reg         aux_pend, fr_aux;
    reg  [4:0]  aux_ret;
    assign aux_busy = aux_pend;
    reg         rst_at, stop_after;
    wire        live = (rst_seen != rst_at);     // this segment's RESET has reached the player (play_done / cfg_refused are its)
    reg  [6:0]  live_cnt;
    // the next read: from fp's word, up to lim; L = min(what is left (rounded up to words), free room, 16 KB)
    wire [31:0] a0     = {fp[31:2], 2'b00};
    wire [31:0] left   = seg_end - a0;
    wire [31:0] left4  = (left + 32'd3) & ~32'd3;
    wire [31:0] room   = {14'd0, free_bytes};
    wire [31:0] l1     = (left4 < room) ? left4 : room;
    wire [31:0] rlen   = (l1 < 32'd16384) ? l1 : 32'd16384;
    wire [31:0] kept   = ((seg_end - fp) < (rlen - {30'd0, fp[1:0]})) ? (seg_end - fp) : (rlen - {30'd0, fp[1:0]});
    wire        read_ok = (rlen != 0) && (rlen >= 32'd4096 || rlen == left4) && !dq_full;
    // the META words each step reads: the header's, then the entry's (entry at word 64)
    function [7:0] hdr_w; input [3:0] i;
        case (i) 4'd0: hdr_w = 8'd0; 4'd1: hdr_w = 8'd1; 4'd2: hdr_w = 8'd2; 4'd3: hdr_w = 8'd4; 4'd4: hdr_w = 8'd6; default: hdr_w = 8'd7; endcase
    endfunction
    function [7:0] ent_w; input [3:0] i;
        // 0 seg_end lo, 1 hi, 2 entry lo, 3 hi, 4..11 bytes 24..55 (prologue), 12 next_trk, 13 frames, 14 seg_frame
        case (i) 4'd0: ent_w = 8'd66; 4'd1: ent_w = 8'd67; 4'd2: ent_w = 8'd68; 4'd3: ent_w = 8'd69;
                 4'd12: ent_w = 8'd126; 4'd13: ent_w = 8'd79; 4'd14: ent_w = 8'd80; default: ent_w = 8'd66 + {4'd0, i};
        endcase
    endfunction
    integer pi;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; fr_ret <= S_IDLE; cmdc_request <= 1'b0; err <= 4'd0; track <= 16'd0; ntracks <= 16'd0; rx_ovf <= 1'b0;
            n_reads <= 32'd0; gapc <= 4'd0; mi <= 4'd0; meta_ra <= 8'd0; jump_pend <= 1'b0; jump_flush <= 1'b0; jump_trk <= 16'd0;
            hdr_ok <= 1'b0; flush_tgl <= 1'b0; aux_pend <= 1'b0; fr_aux <= 1'b0; aux_ret <= 5'd0; aux_err <= 1'b0; aux_got <= 32'd0; runs <= 16'd0; rst_at <= 1'b0; stop_after <= 1'b0; live_cnt <= 7'd0; dq_push <= 1'b0; wf_clear <= 1'b0; st_clear <= 1'b0; dwait <= 13'd0;
            fp <= 32'd0; seg_end <= 32'd0; entry_off <= 32'd0; trk_off <= 32'd0; next_trk <= 16'd0; want_trk <= 16'd0;
            state_o <= 5'd0;
            for (ci = 0; ci < 6; ci = ci + 1) creg[ci] <= 32'd0;
        end else begin
            dq_push <= 1'b0; wf_clear <= 1'b0; st_clear <= 1'b0;
            state_o <= st;
            if (!live) live_cnt <= 7'd0; else if (live_cnt != 7'd127) live_cnt <= live_cnt + 7'd1;
            if (rx_we && wf_full) rx_ovf <= 1'b1;
            if (creg_we && creg_wa < 3'd6) creg[creg_wa] <= creg_wd;
            if (ctl_play && hdr_ok) begin jump_pend <= 1'b1; jump_trk <= ctl_track; end
            if (aux_req) aux_pend <= 1'b1;
            case (st)
                S_IDLE: if (go) begin
                    fr_addr <= META_BASE; fr_off <= 32'd0; fr_len <= 32'd128; fr_ret <= S_HDR; st <= S_FR_REQ;
                end
                // ---- FileRead (fr_addr, fr_off, fr_len) then fr_ret; res0 = status, res1 = bytes ----
                S_FR_REQ: begin
                    creg[0] <= 32'h0000_0402; creg[1] <= {16'd0, FILE_ID}; creg[2] <= fr_addr; creg[3] <= fr_off; creg[4] <= 32'd0;
                    creg[5] <= fr_len;
                    st <= S_WAITCMD; gapc <= 4'd0;
                end
                S_WAITCMD: begin                           // the registers settle, the previous command's done is gone
                    gapc <= gapc + 4'd1;
                    if (gapc == 4'd3 && !cmdc_done && !cmdc_error) begin cmdc_request <= 1'b1; st <= S_FR_WAIT; end
                end
                S_FR_WAIT: if (cmdc_done || cmdc_error) begin
                    res0 <= cmdc_error ? (creg[0] != 32'd0 ? creg[0] : 32'd2) : creg[0]; res1 <= creg[1];
                    cmdc_request <= 1'b0; n_reads <= n_reads + 32'd1; gapc <= 4'd0; st <= S_FR_END;
                end
                S_FR_END: begin
                    gapc <= gapc + 4'd1;
                    if (gapc == 4'd3) begin
                        if (fr_aux) begin fr_aux <= 1'b0; st <= S_AUX_DONE; end
                        else if (res0 != 32'd0) begin err <= 4'd1; st <= S_ERR; end
                        else begin st <= fr_ret; mi <= 4'd0; end
                    end
                end
                // ---- the header ----
                S_HDR: begin
                    if (res1 < 32'd32) begin err <= 4'd3; st <= S_ERR; end
                    else begin meta_ra <= hdr_w(4'd0); mi <= 4'd1; st <= S_HDR_CHK; end
                end
                S_HDR_CHK: begin
                    if (mi < 4'd6) meta_ra <= hdr_w(mi);
                    if (mi >= 4'd2) mw[mi - 4'd2] <= meta_q;
                    mi <= mi + 4'd1;
                    if (mi == 4'd7) begin
                        if (mw[0] != 32'h4150_5657 || mw[1] != 32'h1A0A_0D4B || (mw[2] != 32'd1 && mw[2] != 32'd2)) begin err <= 4'd2; st <= S_ERR; end   // (1: no album table: the stream is the same, the menu says it is old)
                        else if (mw[4] == 32'd0 || mw[3] == 32'd0 || mw[3][31:16] != 16'd0) begin err <= 4'd5; st <= S_ERR; end
                        else begin
                            ntracks <= mw[3][15:0]; trk_off <= mw[4]; hdr_ok <= 1'b1;
                            if (AUTOPLAY != 0 && !jump_pend) begin jump_pend <= 1'b1; jump_trk <= 16'd0; end
                            st <= S_END;
                        end
                    end
                end
                // ---- a track's entry (want_trk) ----
                S_ENT: begin
                    if (res1 < 32'd256) begin err <= 4'd3; st <= S_ERR; end
                    else begin meta_ra <= ent_w(4'd0); mi <= 4'd1; st <= S_ENT_CHK; end
                end
                S_ENT_CHK: begin
                    meta_ra <= ent_w(mi);
                    if (mi >= 4'd2) mw[mi - 4'd2] <= meta_q;
                    mi <= mi + 4'd1;
                    if (mi == 4'd15) begin                 // words 0..12 are in mw (13 and 14 arrive in the next two clocks)
                        if (mw[1] != 32'd0 || mw[3] != 32'd0 || mw[2] >= mw[0]) begin err <= 4'd5; st <= S_ERR; end
                        else begin
                            seg_end <= mw[0]; entry_off <= mw[2]; next_trk <= mw[12][15:0]; track <= want_trk;
                            for (pi = 0; pi < 32; pi = pi + 1) pro[pi] <= mw[4 + pi / 4][8 * (pi % 4) +: 8];
                            st <= jump_flush ? S_FLUSH : S_START;
                        end
                    end
                end
                // ---- a jump: throw away what is buffered, here and in the gate ----
                S_FLUSH: begin
                    wf_clear <= 1'b1; st_clear <= 1'b1; flush_tgl <= ~flush_tgl; st <= S_FLUSH_W;
                end
                S_FLUSH_W: if (flush_ack == flush_tgl) begin st <= stop_after ? S_END : S_START; stop_after <= 1'b0; end
                // ---- the prologue, then the stream from the entry point ----
                S_START: begin
                    if (pro[0] != 8'd0) begin dq_in <= {1'b1, 15'd0, 2'd0, 8'd0, pro[0]}; dq_push <= 1'b1; end
                    fp <= entry_off; jump_flush <= 1'b0; rst_at <= rst_seen; runs <= runs + 16'd1; st <= S_STREAM;
                end
                S_STREAM: begin
                    if (aux_pend && !jump_pend) begin
                        fr_aux <= 1'b1; aux_ret <= S_STREAM;
                        fr_addr <= aux_addr; fr_off <= aux_off; fr_len <= aux_len; st <= S_FR_REQ;
                    end else if (jump_pend) begin
                        jump_pend <= 1'b0; jump_flush <= 1'b1; want_trk <= jump_trk;
                        fr_addr <= META_BASE + 32'd256; fr_off <= trk_off + {8'd0, jump_trk, 8'd0}; fr_len <= 32'd256;
                        fr_ret <= S_ENT; st <= S_FR_REQ;
                    end else if (live && live_cnt == 7'd127 && cfg_refused) begin
                        // the player refused the segment's format: it will take no more of it; on with the next segment
                        if (next_trk < ntracks) begin jump_pend <= 1'b1; jump_trk <= next_trk; end
                        else begin stop_after <= 1'b1; st <= S_FLUSH; end
                    end else if (fp >= seg_end) begin
                        dwait <= 13'd0; st <= S_SEGEND;
                    end else if (read_ok && !dq_push) begin
                        dq_in <= {1'b0, rlen[14:0], fp[1:0], kept[15:0]}; dq_push <= 1'b1;
                        rd_keep <= kept;
                        fr_addr <= RX_BASE; fr_off <= a0; fr_len <= rlen; fr_ret <= S_READ_DONE; st <= S_FR_REQ;
                    end
                end
                S_AUX_DONE: begin
                    aux_err <= (res0 != 32'd0); aux_got <= res1; aux_pend <= 1'b0; st <= aux_ret;
                end
                S_READ_DONE: begin
                    // the bytes asked for must all have come (only the file's last read may stop short, inside its padding)
                    if (res1 < {30'd0, fp[1:0]} + rd_keep) begin err <= 4'd3; st <= S_ERR; end
                    else begin fp <= fp + rd_keep; st <= S_STREAM; end
                end
                // ---- the segment's end: wait for the player to play it out, then the next segment ----
                S_SEGEND: begin
                    if (jump_pend) st <= S_STREAM;
                    else if (aux_pend) begin fr_aux <= 1'b1; aux_ret <= S_SEGEND; fr_addr <= aux_addr; fr_off <= aux_off; fr_len <= aux_len; st <= S_FR_REQ; end
                    else if (!stage_idle) dwait <= 13'd0;
                    else if (dwait != DONE_WAIT[12:0]) dwait <= dwait + 13'd1;
                    else if (live && live_cnt == 7'd127 && (play_done || cfg_refused)) begin
                        if (next_trk >= ntracks) st <= S_END;
                        else begin
                            want_trk <= next_trk; jump_flush <= 1'b0;
                            fr_addr <= META_BASE + 32'd256; fr_off <= trk_off + {8'd0, next_trk, 8'd0}; fr_len <= 32'd256;
                            fr_ret <= S_ENT; st <= S_FR_REQ;
                        end
                    end
                end
                S_END: if (jump_pend) st <= S_STREAM;      // (S_STREAM takes the jump)
                       else if (aux_pend) begin fr_aux <= 1'b1; aux_ret <= S_END; fr_addr <= aux_addr; fr_off <= aux_off; fr_len <= aux_len; st <= S_FR_REQ; end
                S_ERR: if (jump_pend && hdr_ok) begin err <= 4'd0; st <= S_STREAM; end
                       else if (aux_pend && hdr_ok) begin fr_aux <= 1'b1; aux_ret <= S_ERR; fr_addr <= aux_addr; fr_off <= aux_off; fr_len <= aux_len; st <= S_FR_REQ; end
                default: st <= S_IDLE;
            endcase
        end
    end
    // the last two entry words (frames, seg_frame) land after the check above: word 13's read was set at mi = 13, 14's at 14
    reg cap14 = 1'b0;
    initial begin ent_frames = 32'd0; ent_seg_frame = 32'd0; end
    always @(posedge clk) begin
        cap14 <= (st == S_ENT_CHK && mi == 4'd15);
        if (st == S_ENT_CHK && mi == 4'd15) ent_frames <= meta_q;
        if (cap14) ent_seg_frame <= meta_q;
    end
endmodule
