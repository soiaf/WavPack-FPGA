// SPDX-License-Identifier: BSD-3-Clause
// ddr_link.v -- the player's link to a Linux program on the DE10-Nano's ARM (MiSTer), through the board's DDR3. BSD.
// Replaces the UART / USB bridge of the other boards: the same byte streams (frames to m5_core's rx, its tx frames back), carried
// by two byte rings in the HPS DDR3 that both sides map (the core through MiSTer's DDRAM port, Linux through /dev/mem).
//
// Layout at BASE (a byte address in the 512 MB that MiSTer leaves to cores, 0x20000000-0x3FFFFFFF), 64-bit little-endian words:
//   +0x00  Linux:  [31:0] magic 0x314D5657 ("WVM1"), [63:32] session (Linux picks a new one each time it starts)
//   +0x08  Linux:  down_wr  bytes written into the down ring so far (32 bits, wraps)
//   +0x10  core:   down_rd  bytes the core has taken
//   +0x18  core:   up_wr    bytes the core has written into the up ring
//   +0x20  Linux:  up_rd    bytes Linux has taken
//   +0x28  core:   [31:0] magic, [63:32] the session it has accepted (Linux waits for this before sending)
//   +DOWN_OFF  the down ring, 2^DOWN_LOG2 bytes;  +UP_OFF  the up ring, 2^UP_LOG2 bytes
// A ring's byte at count p is at ring + (p mod size). Each side writes only its own words; a pointer is written after the bytes
// it covers (one Avalon port, so the writes land in order; Linux maps the area uncached and uses barriers).
// Session: when the core sees the magic with a session other than the one it accepted, it takes down_rd = down_wr and
// up_wr = up_rd (nothing old is replayed), writes both, then the acknowledgement. Without the magic the link is idle and the
// core's uplink bytes are dropped (so a player with no Linux program behind it never stalls).
// The header is polled every POLL clocks; down bytes are read in bursts of up to BURST words into a small FIFO and handed to
// the core one every second clock; up bytes are gathered into words and written when a word fills or the FIFO has been empty for
// 64 clocks (then with byte enables), and only while the up ring has room.
module ddr_link #(
    parameter [31:0] BASE      = 32'h3800_0000,
    parameter [31:0] DOWN_OFF  = 32'h0001_0000,
    parameter integer DOWN_LOG2 = 20,            // 1 MB
    parameter [31:0] UP_OFF    = 32'h0011_0000,
    parameter integer UP_LOG2   = 18,            // 256 KB
    parameter integer POLL      = 1024,
    parameter integer BURST     = 16             // words per read burst (<= 64)
) (
    input  wire        clk,
    input  wire        rst_n,
    // MiSTer DDRAM (Avalon-MM, 64-bit; the address is in 8-byte words)
    input  wire        ddr_busy,
    output reg  [7:0]  ddr_burstcnt = 8'd1,
    output reg  [28:0] ddr_addr = 29'd0,
    input  wire [63:0] ddr_dout,
    input  wire        ddr_dout_ready,
    output reg         ddr_rd = 1'b0,
    output reg  [63:0] ddr_din = 64'd0,
    output reg  [7:0]  ddr_be = 8'hFF,
    output reg         ddr_we = 1'b0,
    // to / from the player core
    output reg         rx_valid = 1'b0,
    output reg  [7:0]  rx_data = 8'd0,
    input  wire [7:0]  tx_data,
    input  wire        tx_send,
    output wire        tx_busy,
    // status
    output reg         active = 1'b0,        // a Linux program is connected
    output reg  [31:0] session = 32'd0
);
    localparam [31:0] MAGIC = 32'h314D5657;
    localparam [31:0] DMASK = (32'd1 << DOWN_LOG2) - 32'd1;
    localparam [31:0] UMASK = (32'd1 << UP_LOG2) - 32'd1;
    function [28:0] wa(input [31:0] byte_addr); wa = byte_addr[31:3]; endfunction

    // ---------------- the down FIFO: bytes read from the ring, to the core ----------------
    localparam integer DF_AW = 10;                     // 1 KB
    reg  [7:0]  df [0:(1<<DF_AW)-1];
    reg  [DF_AW:0] df_w = 0, df_r = 0;
    wire [DF_AW:0] df_n = df_w - df_r;                 // the FSM's view (room)
    reg         df_we = 1'b0;
    reg  [DF_AW-1:0] df_wa = 0;
    reg  [7:0]  df_wd = 8'd0;
    reg  [DF_AW:0] df_w1 = 0, df_w2 = 0;               // df_w once the RAM write has landed and can be read back
    always @(posedge clk) begin if (df_we) df[df_wa] <= df_wd; df_w1 <= df_w; df_w2 <= df_w1; end
    wire [DF_AW:0] df_av = df_w2 - df_r;               // the consumer's view (bytes readable)
    reg         give = 1'b0;                           // a byte to the core every second clock
    reg  [7:0]  df_q;
    always @(posedge clk) df_q <= df[df_r[DF_AW-1:0]];
    reg         df_q_ok = 1'b0;                        // df_q holds df[df_r] (the read address was stable last clock)

    // ---------------- the up FIFO: the core's bytes, to the ring ----------------
    localparam integer UF_AW = 10;
    reg  [7:0]  uf [0:(1<<UF_AW)-1];
    reg  [UF_AW:0] uf_w = 0, uf_r = 0;
    wire [UF_AW:0] uf_n = uf_w - uf_r;
    assign tx_busy = uf_n[UF_AW];                      // full
    always @(posedge clk) if (tx_send && !tx_busy && active) uf[uf_w[UF_AW-1:0]] <= tx_data;
    reg  [7:0]  uf_q;
    always @(posedge clk) uf_q <= uf[uf_r[UF_AW-1:0]];

    // ---------------- the controller ----------------
    localparam S_IDLE = 4'd0, S_HRD = 4'd1, S_HDAT = 4'd2, S_SESS = 4'd3, S_DRD = 4'd4, S_DDAT = 4'd5, S_DPTR = 4'd6,
               S_UGET = 4'd7, S_UGET2 = 4'd8, S_UWR = 4'd9, S_UPTR = 4'd10, S_ACK = 4'd11, S_WR = 4'd12;
    reg  [3:0]  st = S_IDLE, after_wr = S_IDLE;
    reg  [15:0] poll_t = 16'd0;
    reg  [2:0]  hi = 3'd0;                             // header word being received
    reg  [63:0] h0 = 64'd0;
    reg  [31:0] down_wr = 32'd0, up_rd = 32'd0;        // Linux's, from the last poll
    reg  [31:0] down_rd = 32'd0, up_wr = 32'd0;        // ours
    reg  [31:0] new_sess = 32'd0;
    reg         sess_new = 1'b0;
    reg  [6:0]  nw = 7'd0, wi = 7'd0;                  // burst words, words received
    reg  [31:0] p0 = 32'd0;                            // down: count of the burst's first byte (word-aligned)
    reg  [31:0] take_lo = 32'd0, take_hi = 32'd0;      // down: counts to keep [take_lo, take_hi)
    reg  [63:0] bw = 64'd0;                            // down: the word being unpacked
    reg  [3:0]  bi = 4'd8;                             // down: its next byte (8 = none)
    reg  [31:0] bpos = 32'd0;                          // down: the count of byte bi
    reg  [6:0]  wq = 7'd0;                             // down: words buffered from the burst
    reg  [63:0] wbuf [0:63];                           // down: the burst's words
    reg  [63:0] uw = 64'd0;                            // up: the word being filled
    reg  [7:0]  ube = 8'd0;                            // up: its bytes filled (byte enables)
    reg  [6:0]  u_idle = 7'd0;
    reg         ufl = 1'b0;                            // up: the partial word has been flushed
    wire [31:0] up_free = (32'd1 << UP_LOG2) - (up_wr - up_rd);
    reg  [63:0] wr_d = 64'd0;
    reg  [7:0]  wr_be = 8'd0;
    reg  [31:0] wr_a = 32'd0;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; ddr_rd <= 1'b0; ddr_we <= 1'b0; active <= 1'b0; session <= 32'd0; poll_t <= 16'd0;
            down_rd <= 32'd0; up_wr <= 32'd0; df_w <= 0; df_r <= 0; uf_r <= 0; uf_w <= 0; rx_valid <= 1'b0; give <= 1'b0;
            ube <= 8'd0; u_idle <= 7'd0; bi <= 4'd8; df_q_ok <= 1'b0; ufl <= 1'b0;
        end else begin
            df_we <= 1'b0; rx_valid <= 1'b0;
            if (tx_send && !tx_busy && active) uf_w <= uf_w + 1'b1;
            // hand down bytes to the core, one every second clock
            give <= !give;
            df_q_ok <= 1'b1;
            if (give && df_av != 0 && df_av[DF_AW] == 1'b0 && df_q_ok) begin rx_valid <= 1'b1; rx_data <= df_q; df_r <= df_r + 1'b1; df_q_ok <= 1'b0; end
            if (poll_t != 16'hFFFF) poll_t <= poll_t + 16'd1;

            case (st)
            S_IDLE: begin
                if (poll_t >= POLL[15:0]) begin
                    poll_t <= 16'd0;
                    ddr_addr <= wa(BASE); ddr_burstcnt <= 8'd5; ddr_rd <= 1'b1; hi <= 3'd0; st <= S_HRD;
                end else if (active && down_wr != down_rd && df_n <= (1 << DF_AW) - 8 * BURST) begin
                    // a burst from the down ring: the words holding [down_rd, min(down_wr, ring end, BURST words))
                    begin : dsz
                        reg [31:0] a0, avail, endw, n;
                        a0 = down_rd & ~32'd7;
                        avail = down_wr - a0;                                              // bytes from the aligned start
                        n = (avail + 32'd7) >> 3; if (n > BURST) n = BURST;
                        endw = ((DMASK - (a0 & DMASK)) >> 3) + 32'd1;                      // words to the ring's end
                        if (n > endw) n = endw;
                        nw <= n[6:0]; p0 <= a0;
                        take_lo <= down_rd;
                        take_hi <= (a0 + (n << 3)) - down_wr > 32'h7FFF_FFFF ? a0 + (n << 3) : down_wr;   // min(burst end, down_wr)
                        ddr_addr <= wa(BASE + DOWN_OFF + (a0 & DMASK)); ddr_burstcnt <= n[7:0]; ddr_rd <= 1'b1;
                    end
                    wi <= 7'd0; wq <= 7'd0; st <= S_DRD;
                end else if (active && uf_n != 0 && up_free > 32'd8) begin
                    st <= S_UGET;                                                          // up bytes waiting
                end else if (active && ube != 8'd0 && !ufl && uf_n == 0 && u_idle == 7'd64) begin
                    // flush the partial word, then the pointer
                    wr_a <= BASE + UP_OFF + (up_wr & UMASK & ~32'd7); wr_d <= uw; wr_be <= ube; ufl <= 1'b1; after_wr <= S_UPTR; st <= S_WR;
                end
                if (uf_n == 0 && ube != 8'd0) begin if (u_idle != 7'd64) u_idle <= u_idle + 7'd1; end else u_idle <= 7'd0;
                if (!active && uf_n != 0) uf_r <= uf_w;                                     // no Linux program: drop
            end
            // ---- the header ----
            S_HRD: if (!ddr_busy) begin ddr_rd <= 1'b0; st <= S_HDAT; end
            S_HDAT: if (ddr_dout_ready) begin
                hi <= hi + 3'd1;
                case (hi)
                3'd0: h0 <= ddr_dout;
                3'd1: down_wr <= ddr_dout[31:0];
                3'd4: up_rd <= ddr_dout[31:0];
                default: ;
                endcase
                if (hi == 3'd4) begin
                    if (h0[31:0] != MAGIC) begin active <= 1'b0; st <= S_IDLE; end
                    else if (!active || h0[63:32] != session) begin new_sess <= h0[63:32]; st <= S_SESS; end
                    else st <= S_IDLE;
                end
            end
            // ---- a new session: skip what is old, then acknowledge ----
            S_SESS: begin
                active <= 1'b0; session <= new_sess;
                down_rd <= down_wr; up_wr <= up_rd; ube <= 8'd0; uw <= 64'd0; ufl <= 1'b0; uf_r <= uf_w; df_r <= df_w2; df_w <= df_w2;
                wr_a <= BASE + 32'h10; wr_d <= {32'd0, down_wr}; wr_be <= 8'hFF; after_wr <= S_UPTR; sess_new <= 1'b1; st <= S_WR;
            end
            S_ACK: begin
                wr_a <= BASE + 32'h28; wr_d <= {session, MAGIC}; wr_be <= 8'hFF; after_wr <= S_IDLE; sess_new <= 1'b0; active <= 1'b1;
                st <= S_WR;
            end
            // ---- a down burst ----
            S_DRD: if (!ddr_busy) begin ddr_rd <= 1'b0; st <= S_DDAT; end
            S_DDAT: begin
                if (ddr_dout_ready) begin wbuf[wi[5:0]] <= ddr_dout; wi <= wi + 7'd1; end
                // unpack the buffered words into the FIFO, one byte a clock
                if (bi == 4'd8) begin
                    if (wq < wi) begin bw <= wbuf[wq[5:0]]; bi <= 4'd0; bpos <= p0 + {wq, 3'd0}; wq <= wq + 7'd1; end
                    else if (wq == nw) begin
                        down_rd <= take_hi; wr_a <= BASE + 32'h10; wr_d <= {32'd0, take_hi}; wr_be <= 8'hFF; after_wr <= S_IDLE; st <= S_WR;
                    end
                end else begin
                    if (bpos - take_lo < 32'h8000_0000 && take_hi - bpos - 32'd1 < 32'h8000_0000) begin   // take_lo <= bpos < take_hi
                        df_we <= 1'b1; df_wa <= df_w[DF_AW-1:0]; df_wd <= bw[7:0]; df_w <= df_w + 1'b1;
                    end
                    bw <= {8'd0, bw[63:8]}; bpos <= bpos + 32'd1; bi <= bi + 4'd1;
                end
            end
            // ---- up bytes into the word, a word to the ring when full ----
            S_UGET: st <= S_UGET2;                                                         // uf_q settles
            S_UGET2: begin
                begin : ub
                    reg [2:0] o; o = up_wr[2:0];
                    uw[8*o +: 8] <= uf_q; ube[o] <= 1'b1; ufl <= 1'b0;
                end
                uf_r <= uf_r + 1'b1; up_wr <= up_wr + 32'd1;
                if (up_wr[2:0] == 3'd7) st <= S_UWR;
                else if (uf_n > 1 && up_free > 32'd8) st <= S_UGET;
                else st <= S_IDLE;
            end
            S_UWR: begin
                wr_a <= BASE + UP_OFF + ((up_wr - 32'd1) & UMASK & ~32'd7); wr_d <= uw; wr_be <= ube; ube <= 8'd0; uw <= 64'd0;
                after_wr <= (uf_n != 0 && up_free > 32'd8) ? S_UGET : S_UPTR; st <= S_WR;
            end
            S_UPTR: begin
                wr_a <= BASE + 32'h18; wr_d <= {32'd0, up_wr}; wr_be <= 8'hFF; after_wr <= sess_new ? S_ACK : S_IDLE; st <= S_WR;
            end
            // ---- one 64-bit write ----
            S_WR: begin
                if (!ddr_we) begin ddr_addr <= wa(wr_a); ddr_din <= wr_d; ddr_be <= wr_be; ddr_burstcnt <= 8'd1; ddr_we <= 1'b1; end
                else if (!ddr_busy) begin ddr_we <= 1'b0; st <= after_wr; end
            end
            default: st <= S_IDLE;
            endcase
        end
    end
endmodule
