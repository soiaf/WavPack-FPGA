// SPDX-License-Identifier: BSD-3-Clause
// stream_frame_rx.v
//
// Frame receiver for the streaming protocol (design doc section 5):
//
//   [0] 0xA5  [1] type  [2:3] seq  [4:5] len  [6..6+len) payload  crc16(LE)
//   CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over bytes [1 .. 5+len].
//
// One input byte per clock at most (rx_valid), which is what the UART CDC
// bridge delivers.  Payload bytes of DATA and BLOCK frames are written
// PROVISIONALLY into the data FIFO / descriptor queue while the frame is
// being received and published (commit) or discarded (abort) when the CRC
// has been checked.  CONFIG/CONTROL/RESET payloads (first 16 bytes) are
// captured in a small register file and acted on after the CRC check.
//
// Acceptance rules (identical to the C model in m2_model.h):
//   * CRC bad, or len > 2048                      -> frames_bad++, dropped
//   * PING  : answered with STATUS, no seq check  -> frames_ok++
//   * RESET : expected_seq := frame seq, counters preloaded from the
//             payload (0 or 8 bytes: consumed u32, descs u32) -> frames_ok++
//   * seq != expected_seq                          -> drop_seq++, dropped
//   * DATA with len > free bytes / BLOCK with no free slot
//                                                  -> drop_ovf++, dropped
//   * otherwise accepted: expected_seq++, frames_ok++
//   * DATA2 (0x07, correction-file bytes) exactly like DATA, into the second FIFO (fifo2_*, its own room check);
//     RESET's third word (12-byte payload) preloads consumed2 (reset_c2, 0 if shorter)
//   * DATA_REF (0x08, the Tang's card reader): sequenced like DATA, but its
//     payload names the bytes on the microSD card instead of carrying them: [0] FIFO (1 or 2), [1:4] first sector (LBA),
//     [5:6] bytes to skip in it, [7:10] length. Accepted only while the reference queue has room (ref_space; else drop_ovf),
//     then ref_ev with the fields. Payloads shorter than 11 bytes are dropped as bad.
//   * SECTOR_READ (0x09): not sequenced (like PING): [0:3] first sector, [4] count; sread_ev with the fields. The card reader
//     answers with SECTOR frames (0x84) on the uplink.
//   * TEXT (0x0A): not sequenced, no effect here (frames_ok++): text for the board's screen, which the top level
//     picks out of the byte stream itself (the Tang standalone player's HDMI text, tang/m5/text_frames.v).
// After a bad frame the receiver simply hunts for the next 0xA5.
// RX_TIMEOUT: if a frame is in progress and no byte arrives for RX_TIMEOUT
// clocks the frame is abandoned (counted as bad); 0 disables.

module stream_frame_rx #(
    parameter FIFO_AW    = 16,
    parameter RX_TIMEOUT = 50000
) (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              rx_valid,
    input  wire [7:0]        rx_data,
    output reg               fifo_wr_en,
    output reg  [7:0]        fifo_wr_data,
    output reg               fifo_commit,
    output reg               fifo_abort,
    input  wire [FIFO_AW:0]  fifo_free,
    output reg               fifo2_wr_en,
    output reg               fifo2_commit,
    output reg               fifo2_abort,
    input  wire [FIFO_AW:0]  fifo2_free,
    output reg  [31:0]       reset_c2,
    output reg               dq_wr_start,
    output reg               dq_wr_en,
    output reg  [7:0]        dq_wr_data,
    output reg               dq_commit,
    output reg  [11:0]       dq_len,
    output reg               dq_abort,
    input  wire              dq_has_space,
    output reg               ping_ev,
    output reg               reset_ev,
    output reg  [31:0]       reset_c,
    output reg  [31:0]       reset_d,
    output reg               cfg_ev,
    output reg  [7:0]        cfg_mode,
    output reg  [31:0]       cfg_rate,
    output reg  [7:0]        cfg_bits,
    output reg  [7:0]        cfg_ch,
    output reg  [7:0]        cfg_flags,
    output reg  [15:0]       cfg_ext,           // CONFIG payload bytes 10:9 (DSD: half-band plan, multiplier log2), 0 if shorter
    output reg               ctl_ev,
    output reg  [7:0]        ctl_cmd,
    output reg  [31:0]       ctl_arg,
    output reg               drop_ev,
    output reg               ref_ev,            // DATA_REF accepted (one clock), with:
    output reg  [7:0]        ref_fifo,
    output reg  [31:0]       ref_lba,
    output reg  [15:0]       ref_skip,
    output reg  [31:0]       ref_len,
    input  wire              ref_space,         // the reference queue can take one more (0: DATA_REF is refused, drop_ovf)
    output reg               sread_ev,          // SECTOR_READ (one clock), with:
    output reg  [31:0]       sread_lba,
    output reg  [7:0]        sread_n,
    output reg  [15:0]       expected_seq,
    output reg  [31:0]       frames_ok,
    output reg  [31:0]       frames_bad,
    output reg  [31:0]       drop_seq,
    output reg  [31:0]       drop_ovf
);
    localparam T_CONFIG  = 8'h01;
    localparam T_BLOCK   = 8'h02;
    localparam T_DATA    = 8'h03;
    localparam T_CONTROL = 8'h04;
    localparam T_PING    = 8'h05;
    localparam T_RESET   = 8'h06;
    localparam T_DATA2   = 8'h07;
    localparam T_DREF    = 8'h08;
    localparam T_SREAD   = 8'h09;
    localparam T_TEXT    = 8'h0A;
    localparam T_IMG     = 8'h0B;    // the Tang player's cover picture rows: not sequenced, for the screen only

    localparam S_HUNT = 4'd0, S_TYPE = 4'd1, S_SEQ0 = 4'd2, S_SEQ1 = 4'd3,
               S_LEN0 = 4'd4, S_LEN1 = 4'd5, S_PAY  = 4'd6,
               S_CRC0 = 4'd7, S_CRC1 = 4'd8;

    function [15:0] crc16_byte;
        input [15:0] c;
        input [7:0]  d;
        reg   [15:0] x;
        integer i;
        begin
            x = c ^ {d, 8'h00};
            for (i = 0; i < 8; i = i + 1)
                x = x[15] ? ((x << 1) ^ 16'h1021) : (x << 1);
            crc16_byte = x;
        end
    endfunction

    reg [3:0]  st;
    reg [7:0]  ftype;
    reg [15:0] fseq;
    reg [7:0]  len_lo;
    reg [11:0] flen;
    reg [11:0] cnt;
    reg [15:0] crc;
    reg [7:0]  crc_lo;
    reg        wr_ok;
    reg [7:0]  pl [0:15];
    reg [31:0] idle_cnt;

    wire [15:0] len16 = {rx_data, len_lo};
    wire [15:0] crc_rx = {rx_data, crc_lo};
    wire        seq_ok = (fseq == expected_seq);

    wire [17:0] free18   = fifo_free;
    wire        room_data = (free18 >= {2'b00, len16});
    wire [17:0] free2_18  = fifo2_free;
    wire        room_data2 = (free2_18 >= {2'b00, len16});

    wire timeout_hit = (RX_TIMEOUT != 0) && (st != S_HUNT) && !rx_valid && (idle_cnt >= RX_TIMEOUT);

    task bad_frame;
        begin
            frames_bad <= frames_bad + 1'b1;
            drop_ev    <= 1'b1;
            fifo_abort <= 1'b1;
            fifo2_abort <= 1'b1;
            dq_abort   <= 1'b1;
            st         <= S_HUNT;
        end
    endtask

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_HUNT; ftype <= 8'd0; fseq <= 16'd0; len_lo <= 8'd0; flen <= 12'd0; cnt <= 12'd0;
            crc <= 16'hFFFF; crc_lo <= 8'd0; wr_ok <= 1'b0; idle_cnt <= 32'd0;
            fifo_wr_en <= 1'b0; fifo_wr_data <= 8'd0; fifo_commit <= 1'b0; fifo_abort <= 1'b0;
            dq_wr_start <= 1'b0; dq_wr_en <= 1'b0; dq_wr_data <= 8'd0; dq_commit <= 1'b0; dq_len <= 12'd0; dq_abort <= 1'b0;
            ping_ev <= 1'b0; reset_ev <= 1'b0; reset_c <= 32'd0; reset_d <= 32'd0; reset_c2 <= 32'd0;
            fifo2_wr_en <= 1'b0; fifo2_commit <= 1'b0; fifo2_abort <= 1'b0;
            cfg_ev <= 1'b0; ctl_ev <= 1'b0; ctl_cmd <= 8'd0; ctl_arg <= 32'd0; drop_ev <= 1'b0;
            ref_ev <= 1'b0; ref_fifo <= 8'd0; ref_lba <= 32'd0; ref_skip <= 16'd0; ref_len <= 32'd0;
            sread_ev <= 1'b0; sread_lba <= 32'd0; sread_n <= 8'd0;
            cfg_mode <= 8'd0; cfg_rate <= 32'd0; cfg_bits <= 8'd0; cfg_ch <= 8'd0; cfg_flags <= 8'd0; cfg_ext <= 16'd0;
            expected_seq <= 16'd0; frames_ok <= 32'd0; frames_bad <= 32'd0; drop_seq <= 32'd0; drop_ovf <= 32'd0;
        end else begin
            fifo_wr_en <= 1'b0; fifo_commit <= 1'b0; fifo_abort <= 1'b0;
            fifo2_wr_en <= 1'b0; fifo2_commit <= 1'b0; fifo2_abort <= 1'b0;
            dq_wr_start <= 1'b0; dq_wr_en <= 1'b0; dq_commit <= 1'b0; dq_abort <= 1'b0;
            ping_ev <= 1'b0; reset_ev <= 1'b0; cfg_ev <= 1'b0; ctl_ev <= 1'b0; drop_ev <= 1'b0; ref_ev <= 1'b0; sread_ev <= 1'b0;

            if (rx_valid || st == S_HUNT) idle_cnt <= 32'd0;
            else if (idle_cnt != 32'hFFFFFFFF) idle_cnt <= idle_cnt + 1'b1;

            if (timeout_hit) begin
                bad_frame;
            end else if (rx_valid) begin
                case (st)
                S_HUNT: begin
                    if (rx_data == 8'hA5) begin
                        crc <= 16'hFFFF;
                        st  <= S_TYPE;
                    end
                end
                S_TYPE: begin
                    ftype <= rx_data; crc <= crc16_byte(crc, rx_data); st <= S_SEQ0;
                end
                S_SEQ0: begin
                    fseq[7:0] <= rx_data; crc <= crc16_byte(crc, rx_data); st <= S_SEQ1;
                end
                S_SEQ1: begin
                    fseq[15:8] <= rx_data; crc <= crc16_byte(crc, rx_data); st <= S_LEN0;
                end
                S_LEN0: begin
                    len_lo <= rx_data; crc <= crc16_byte(crc, rx_data); st <= S_LEN1;
                end
                S_LEN1: begin
                    crc <= crc16_byte(crc, rx_data);
                    if (len16 > 16'd2048) begin
                        bad_frame;
                    end else begin
                        flen <= len16[11:0];
                        cnt  <= 12'd0;
                        if (ftype == T_DATA)
                            wr_ok <= seq_ok && room_data;
                        else if (ftype == T_DATA2)
                            wr_ok <= seq_ok && room_data2;
                        else if (ftype == T_BLOCK)
                            wr_ok <= seq_ok && dq_has_space;
                        else
                            wr_ok <= 1'b0;
                        if (ftype == T_BLOCK && seq_ok && dq_has_space) dq_wr_start <= 1'b1;
                        st <= (len16 == 16'd0) ? S_CRC0 : S_PAY;
                    end
                end
                S_PAY: begin
                    crc <= crc16_byte(crc, rx_data);
                    if (cnt < 12'd16) pl[cnt[3:0]] <= rx_data;
                    if (wr_ok && ftype == T_DATA)  begin fifo_wr_en <= 1'b1; fifo_wr_data <= rx_data; end
                    if (wr_ok && ftype == T_DATA2) begin fifo2_wr_en <= 1'b1; fifo_wr_data <= rx_data; end
                    if (wr_ok && ftype == T_BLOCK) begin dq_wr_en   <= 1'b1; dq_wr_data   <= rx_data; end
                    cnt <= cnt + 1'b1;
                    if (cnt + 1'b1 == flen) st <= S_CRC0;
                end
                S_CRC0: begin
                    crc_lo <= rx_data; st <= S_CRC1;
                end
                S_CRC1: begin
                    st <= S_HUNT;
                    if (crc_rx != crc) begin
                        frames_bad <= frames_bad + 1'b1;
                        drop_ev <= 1'b1; fifo_abort <= 1'b1; fifo2_abort <= 1'b1; dq_abort <= 1'b1;
                    end else if (ftype == T_PING) begin
                        ping_ev <= 1'b1; frames_ok <= frames_ok + 1'b1;
                    end else if (ftype == T_TEXT || ftype == T_IMG) begin
                        frames_ok <= frames_ok + 1'b1;
                    end else if (ftype == T_SREAD) begin
                        if (flen >= 12'd5) begin
                            sread_ev <= 1'b1; sread_lba <= {pl[3], pl[2], pl[1], pl[0]}; sread_n <= pl[4];
                            frames_ok <= frames_ok + 1'b1;
                        end else begin frames_bad <= frames_bad + 1'b1; drop_ev <= 1'b1; end
                    end else if (ftype == T_RESET) begin
                        reset_ev <= 1'b1;
                        expected_seq <= fseq;
                        reset_c <= (flen >= 12'd8) ? {pl[3], pl[2], pl[1], pl[0]} : 32'd0;
                        reset_d <= (flen >= 12'd8) ? {pl[7], pl[6], pl[5], pl[4]} : 32'd0;
                        reset_c2 <= (flen >= 12'd12) ? {pl[11], pl[10], pl[9], pl[8]} : 32'd0;
                        frames_ok <= 32'd1; frames_bad <= 32'd0; drop_seq <= 32'd0; drop_ovf <= 32'd0;
                    end else if (!seq_ok) begin
                        drop_seq <= drop_seq + 1'b1; drop_ev <= 1'b1;
                        fifo_abort <= 1'b1; fifo2_abort <= 1'b1; dq_abort <= 1'b1;
                    end else if ((ftype == T_DATA || ftype == T_DATA2 || ftype == T_BLOCK) && !wr_ok) begin
                        drop_ovf <= drop_ovf + 1'b1; drop_ev <= 1'b1;
                        fifo_abort <= 1'b1; fifo2_abort <= 1'b1; dq_abort <= 1'b1;
                    end else if (ftype == T_DREF && flen < 12'd11) begin
                        frames_bad <= frames_bad + 1'b1; drop_ev <= 1'b1;
                    end else if (ftype == T_DREF && !ref_space) begin
                        drop_ovf <= drop_ovf + 1'b1; drop_ev <= 1'b1;
                    end else begin
                        expected_seq <= expected_seq + 1'b1;
                        frames_ok    <= frames_ok + 1'b1;
                        if (ftype == T_DATA)  fifo_commit <= 1'b1;
                        if (ftype == T_DATA2) fifo2_commit <= 1'b1;
                        if (ftype == T_BLOCK) begin dq_commit <= 1'b1; dq_len <= flen; end
                        if (ftype == T_DREF) begin
                            ref_ev <= 1'b1; ref_fifo <= pl[0]; ref_lba <= {pl[4], pl[3], pl[2], pl[1]};
                            ref_skip <= {pl[6], pl[5]}; ref_len <= {pl[10], pl[9], pl[8], pl[7]};
                        end
                        if (ftype == T_CONFIG) begin
                            cfg_ev <= 1'b1;
                            if (flen >= 12'd9) begin
                                cfg_mode  <= pl[1];
                                cfg_rate  <= {pl[5], pl[4], pl[3], pl[2]};
                                cfg_bits  <= pl[6];
                                cfg_ch    <= pl[7];
                                cfg_flags <= pl[8];
                                cfg_ext   <= (flen >= 12'd11) ? {pl[10], pl[9]} : 16'd0;
                            end else begin
                                cfg_mode <= pl[1]; cfg_rate <= 32'd0; cfg_bits <= 8'd0; cfg_ch <= 8'd0; cfg_flags <= 8'd0; cfg_ext <= 16'd0;
                            end
                        end
                        if (ftype == T_CONTROL && flen >= 12'd5) begin
                            ctl_ev  <= 1'b1;
                            ctl_cmd <= pl[0];
                            ctl_arg <= {pl[4], pl[3], pl[2], pl[1]};
                        end
                    end
                end
                default: st <= S_HUNT;
                endcase
            end
        end
    end
`ifdef FORMAL
    // the formal specification: common/formal/frame_rx.sby
    `include "stream_frame_rx_fv.vh"
`endif
endmodule
