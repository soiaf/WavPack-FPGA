// SPDX-License-Identifier: BSD-3-Clause
// stream_frame_rx_fv.vh -- formal specification of stream_frame_rx (BSD, like common/).
// Included at the end of the module body when FORMAL is defined (common/formal/frame_rx.sby). Not used by any build.
//
// An independent model of the link protocol (written from the header comment, not from the state machine): it counts the
// bytes of a frame instead of naming states, computes the CRC with the byte-wise CCITT formula instead of the bit loop, and
// decides each frame's fate from the spec's acceptance rules. The assertions say that the RTL's outputs are exactly the
// model's, every cycle, for ANY input sequence (bytes, gaps, room in the FIFOs / queue), proven by k-induction, so they hold
// for frames of every length (0 to 2048), not just those a simulation reaches:
//   * every event (commit, abort, CONFIG / CONTROL / RESET / PING, drop) happens exactly when the spec says, and only then;
//   * nothing is committed unless the frame's CRC is good, its sequence number is the expected one (PING / RESET aside) and
//     there was room when its header arrived; every provisional write is committed or aborted by the end of its frame;
//   * the payload bytes reach the FIFO / queue unchanged and in order, exactly len of them; dq_len is the frame's length;
//   * the counters and expected_seq follow the spec; the CONFIG / CONTROL / RESET fields are the frame's bytes;
//   * the receiver never hangs: it is back hunting for 0xA5 at most 2056 bytes (len + 8) after a frame starts, or after
//     RX_TIMEOUT idle clocks.

    // ---- environment: one reset at the start, then anything ----
    reg f_first = 1'b1;
    always @(posedge clk) f_first <= 1'b0;
    always @(*) assume (rst_n == !f_first);

    // ---- the model ----
    function [15:0] g_crc_byte;            // CRC-16/CCITT-FALSE, the byte-at-once formulation
        input [15:0] c;
        input [7:0]  d;
        reg   [7:0]  x;
        begin
            x = c[15:8] ^ d;
            x = x ^ (x >> 4);
            g_crc_byte = {c[7:0], 8'h00} ^ ({8'h00, x} << 12) ^ ({8'h00, x} << 5) ^ {8'h00, x};
        end
    endfunction

    reg        g_in;                       // a frame is in progress (0xA5 seen)
    reg [11:0] g_n;                        // bytes of it received after the 0xA5
    reg [7:0]  g_type;
    reg [15:0] g_seq;
    reg [15:0] g_len;                      // the header's length (valid once 5 bytes are in)
    reg [15:0] g_crc;                      // CRC over type .. last payload byte
    reg [7:0]  g_crclo;
    reg        g_wr;                       // payload goes to its FIFO / queue (decided at the header)
    reg [7:0]  g_pl [0:15];
    reg [31:0] g_idle;
    reg [15:0] g_exp;
    reg [31:0] g_ok, g_bad, g_dseq, g_dovf;

    // expected registered outputs (all pulses are compared every cycle)
    reg x_fwr, x_f2wr, x_dqwr, x_dqstart, x_fcommit, x_f2commit, x_dqcommit, x_abort, x_ping, x_reset, x_cfg, x_ctl, x_drop;
    reg [7:0] x_data;

    wire [15:0] b_len = {rx_data, g_len[7:0]};               // the length, when its second byte is arriving
    wire        b_last_hdr = g_in && rx_valid && g_n == 12'd4;
    wire        b_pay  = g_in && rx_valid && g_n >= 12'd5 && g_n < 12'd5 + g_len[11:0];
    wire        b_crc0 = g_in && rx_valid && g_n >= 12'd5 && g_n == 12'd5 + g_len[11:0];
    wire        b_crc1 = g_in && rx_valid && g_n >= 12'd5 && g_n == 12'd6 + g_len[11:0];
    wire        b_timeout = (RX_TIMEOUT != 0) && g_in && !rx_valid && g_idle >= RX_TIMEOUT;
    wire        b_crc_good = ({rx_data, g_crclo} == g_crc);
    wire        b_is_data = (g_type == 8'h03) || (g_type == 8'h07) || (g_type == 8'h02);
    wire [11:0] b_pidx = g_n - 12'd5;

    integer k;
    always @(posedge clk) begin
        x_fwr <= 0; x_f2wr <= 0; x_dqwr <= 0; x_dqstart <= 0; x_fcommit <= 0; x_f2commit <= 0; x_dqcommit <= 0;
        x_abort <= 0; x_ping <= 0; x_reset <= 0; x_cfg <= 0; x_ctl <= 0; x_drop <= 0;
        if (!rst_n) begin
            g_in <= 0; g_n <= 0; g_idle <= 0; g_exp <= 0; g_ok <= 0; g_bad <= 0; g_dseq <= 0; g_dovf <= 0;
            g_crclo <= 0; g_wr <= 0; g_type <= 0; g_seq <= 0; g_len <= 0; g_crc <= 16'hFFFF;
            for (k = 0; k < 16; k = k + 1) g_pl[k] <= pl[k];      // pl has no reset: the model starts from the same bytes
        end else begin
            g_idle <= (rx_valid || !g_in) ? 32'd0 : (g_idle == 32'hFFFFFFFF ? g_idle : g_idle + 1);
            if (b_timeout) begin
                g_in <= 0; g_bad <= g_bad + 1; x_abort <= 1; x_drop <= 1;
            end else if (rx_valid && !g_in) begin
                if (rx_data == 8'hA5) begin g_in <= 1; g_n <= 0; g_crc <= 16'hFFFF; end
            end else if (rx_valid) begin
                g_n <= g_n + 1;
                if (g_n < 12'd5 + g_len[11:0] || g_n < 12'd5) g_crc <= g_crc_byte(g_crc, rx_data);
                case (g_n)
                    12'd0: g_type <= rx_data;
                    12'd1: g_seq[7:0] <= rx_data;
                    12'd2: g_seq[15:8] <= rx_data;
                    12'd3: g_len[7:0] <= rx_data;
                    default: ;
                endcase
                if (b_last_hdr) begin
                    g_len <= b_len;
                    if (b_len > 16'd2048) begin
                        g_in <= 0; g_bad <= g_bad + 1; x_abort <= 1; x_drop <= 1;
                    end else begin
                        g_wr <= (g_seq == g_exp) && (g_type == 8'h03 ? fifo_free >= b_len :
                                                     g_type == 8'h07 ? fifo2_free >= b_len :
                                                     g_type == 8'h02 ? dq_has_space : 1'b0);
                        x_dqstart <= (g_type == 8'h02) && (g_seq == g_exp) && dq_has_space;
                    end
                end
                if (b_pay) begin
                    if (b_pidx < 12'd16) g_pl[b_pidx[3:0]] <= rx_data;
                    x_data <= rx_data;
                    x_fwr  <= g_wr && g_type == 8'h03;
                    x_f2wr <= g_wr && g_type == 8'h07;
                    x_dqwr <= g_wr && g_type == 8'h02;
                end
                if (b_crc0) g_crclo <= rx_data;
                if (b_crc1) begin
                    g_in <= 0;
                    if (!b_crc_good) begin
                        g_bad <= g_bad + 1; x_abort <= 1; x_drop <= 1;
                    end else if (g_type == 8'h05) begin
                        g_ok <= g_ok + 1; x_ping <= 1;
                    end else if (g_type == 8'h06) begin
                        g_exp <= g_seq; g_ok <= 1; g_bad <= 0; g_dseq <= 0; g_dovf <= 0; x_reset <= 1;
                    end else if (g_seq != g_exp) begin
                        g_dseq <= g_dseq + 1; x_abort <= 1; x_drop <= 1;
                    end else if (b_is_data && !g_wr) begin
                        g_dovf <= g_dovf + 1; x_abort <= 1; x_drop <= 1;
                    end else begin
                        g_exp <= g_exp + 1; g_ok <= g_ok + 1;
                        x_fcommit  <= g_type == 8'h03;
                        x_f2commit <= g_type == 8'h07;
                        x_dqcommit <= g_type == 8'h02;
                        x_cfg      <= g_type == 8'h01;
                        x_ctl      <= g_type == 8'h04 && g_len >= 16'd5;
                    end
                end
            end
        end
    end

    // the fields the events carry: the model's copy of the first payload bytes at the moment of the event
    reg [7:0] h_pl [0:15];
    reg [15:0] h_len, h_seq;
    always @(posedge clk) if (b_crc1) begin
        for (k = 0; k < 16; k = k + 1) h_pl[k] <= g_pl[k];
        h_len <= g_len; h_seq <= g_seq;
    end

    // ---- the RTL against the model ----
    always @(posedge clk) if (!f_first && rst_n) begin
        // events: exactly the model's
        assert (fifo_wr_en  == x_fwr);
        assert (fifo2_wr_en == x_f2wr);
        assert (dq_wr_en    == x_dqwr);
        assert (dq_wr_start == x_dqstart);
        assert (fifo_commit  == x_fcommit);
        assert (fifo2_commit == x_f2commit);
        assert (dq_commit    == x_dqcommit);
        assert (fifo_abort == x_abort && fifo2_abort == x_abort && dq_abort == x_abort);
        assert (ping_ev == x_ping && reset_ev == x_reset && cfg_ev == x_cfg && ctl_ev == x_ctl && drop_ev == x_drop);
        // the payload bytes, in order
        if (x_fwr || x_f2wr) assert (fifo_wr_data == x_data);
        if (x_dqwr) assert (dq_wr_data == x_data);
        // the fields
        if (x_dqcommit) assert (dq_len == h_len[11:0]);
        if (x_reset) begin
            assert (reset_c  == (h_len >= 8  ? {h_pl[3], h_pl[2], h_pl[1], h_pl[0]} : 32'd0));
            assert (reset_d  == (h_len >= 8  ? {h_pl[7], h_pl[6], h_pl[5], h_pl[4]} : 32'd0));
            assert (reset_c2 == (h_len >= 12 ? {h_pl[11], h_pl[10], h_pl[9], h_pl[8]} : 32'd0));
        end
        if (x_cfg) begin
            if (h_len >= 2) assert (cfg_mode == h_pl[1]);
            assert (cfg_rate  == (h_len >= 9 ? {h_pl[5], h_pl[4], h_pl[3], h_pl[2]} : 32'd0));
            assert (cfg_bits  == (h_len >= 9 ? h_pl[6] : 8'd0));
            assert (cfg_ch    == (h_len >= 9 ? h_pl[7] : 8'd0));
            assert (cfg_flags == (h_len >= 9 ? h_pl[8] : 8'd0));
            assert (cfg_ext   == (h_len >= 11 ? {h_pl[10], h_pl[9]} : 16'd0));
        end
        if (x_ctl) assert (ctl_cmd == h_pl[0] && ctl_arg == {h_pl[4], h_pl[3], h_pl[2], h_pl[1]});
    end
    always @(*) if (!f_first && rst_n) begin
        // counters and the expected sequence number: the model's, always
        assert (expected_seq == g_exp);
        assert (frames_ok == g_ok && frames_bad == g_bad && drop_seq == g_dseq && drop_ovf == g_dovf);
        // never stuck: a frame ends within len + 8 bytes (the model's frame position is bounded)
        assert (!g_in || g_n <= 12'd6 + (g_n >= 12'd5 ? g_len[11:0] : 12'd0));
        if (g_in && g_n >= 12'd5) assert (g_len <= 16'd2048);
    end

    // ---- induction strengthening: the RTL's state in the model's terms ----
    always @(*) if (!f_first && rst_n) begin
        assert ((st == S_HUNT) == !g_in);
        if (g_in) begin
            assert (st == (g_n == 0 ? S_TYPE : g_n == 1 ? S_SEQ0 : g_n == 2 ? S_SEQ1 : g_n == 3 ? S_LEN0 : g_n == 4 ? S_LEN1 :
                           g_n < 12'd5 + g_len[11:0] ? S_PAY : g_n == 12'd5 + g_len[11:0] ? S_CRC0 : S_CRC1));
            assert (crc == g_crc);
            if (g_n >= 1) assert (ftype == g_type);
            if (g_n >= 3) assert (fseq == g_seq);
            if (g_n >= 4) assert (len_lo == g_len[7:0]);
            if (g_n >= 5) begin
                assert (flen == g_len[11:0]); assert (wr_ok == g_wr);
                if (g_n < 12'd5 + g_len[11:0]) assert (cnt == g_n - 12'd5);
            end
            if (g_n == 12'd6 + g_len[11:0] && g_n >= 5) assert (crc_lo == g_crclo);
            assert (idle_cnt == g_idle);
        end
        assert (wr_ok == g_wr || !g_in || g_n < 5);
    end
    genvar gi;
    generate for (gi = 0; gi < 16; gi = gi + 1) begin : g_plc
        always @(*) if (!f_first && rst_n) assert (pl[gi] == g_pl[gi]);
    end endgenerate

    // ---- reachability (cover): each kind of frame can complete ----
    always @(posedge clk) if (!f_first && rst_n) begin
        cover (fifo_commit);
        cover (dq_commit);
        cover (cfg_ev && cfg_rate != 0);
        cover (reset_ev);
        cover (ctl_ev);
        cover (frames_bad == 2);
        cover (drop_seq != 0);
        cover (drop_ovf != 0);
    end
