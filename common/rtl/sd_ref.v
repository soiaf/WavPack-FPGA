// SPDX-License-Identifier: BSD-3-Clause
// sd_ref.v -- the player's microSD card reader (the Tang Console standalone player).
// BSD, like common/.
//
// The BL616 (the player's microcontroller) cannot reach the card on this board, so the FPGA reads it (sd_spi.v) for two users:
//  * DATA_REF frames (stream_frame_rx ref_ev): "copy `len` bytes, starting `skip` bytes into sector `lba`, into compressed-data
//    FIFO 1 or 2". The stream's bitstream bytes then go from the card straight into the stream buffer, never over the UART
//    (the frames carry descriptors only). References queue here (2^QAW deep; ref_space tells the frame receiver) and are
//    executed in order, at most MAXSEC sectors per card command so the other user is not kept waiting long. Bytes are written
//    one at a time when the FIFO has room (the card waits meanwhile) and committed the next clock. The host keeps its credit
//    accounting as for DATA (it counts a reference's length as sent), so the FIFO always has room for what is queued.
//  * SECTOR_READ frames (sread_ev): `n` sectors from `lba` sent back on the uplink, one SECTOR frame (0x84) each:
//      A5 84 seq_lo seq_hi 05 02 | lba (4, LE) | 512 data bytes | status | crc16
//    Up to 4 requests wait; they are answered in order.
//    status 0 = good; otherwise sd_spi's status (data zero), and the rest of the request is not sent. The BL616's file system
//    (FatFs: directories, tags, album art, the block headers the stream builder reads) works through these.
// The card is initialised at start-up and again after any error (retried every RETRY clocks while it fails). A failed read
// of a reference is resumed where it stopped after the new initialisation. `clear` (RESET) empties the reference queue; a
// card command in progress is finished with its bytes dropped.
module sd_ref #(
    parameter        QAW       = 7,         // reference queue: 2^QAW entries (m5_player.c keeps at most REF_MAX = 120 waiting)
    parameter        AW        = 16,        // the FIFOs' free-count width (stream_byte_fifo*: AW + 1 bits)
    parameter [7:0]  SLOW_HALF = 8'd150,    // sd_spi clock divider (clocks per half SCK) while initialising: <= 400 kHz
    parameter [7:0]  FAST_HALF = 8'd4,      // ... and afterwards: <= 25 MHz (2 is the least)
    parameter [8:0]  MAXSEC    = 9'd64,     // sectors per card command for a reference
    parameter [31:0] RETRY     = 32'd12000000   // clocks between initialisation attempts while the card fails
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clear,
    // from stream_frame_rx
    input  wire        ref_ev,
    input  wire [7:0]  ref_fifo,
    input  wire [31:0] ref_lba,
    input  wire [15:0] ref_skip,
    input  wire [31:0] ref_len,
    output wire        ref_space,
    input  wire        sread_ev,
    input  wire [31:0] sread_lba,
    input  wire [7:0]  sread_n,
    // compressed-data FIFO writes (provisional write, then commit)
    output reg         f1_wr_en,
    output reg         f2_wr_en,
    output reg  [7:0]  f_wr_data,
    output reg         f1_commit,
    output reg         f2_commit,
    input  wire [AW:0] f1_free,
    input  wire [AW:0] f2_free,
    // uplink sender (the transmit arbiter's go / want / sending, as stream_bd_tx)
    input  wire        go,
    output wire        want,
    output wire        sending,
    output reg  [7:0]  tx_data,
    output reg         tx_send,
    input  wire        tx_busy,
    // the card
    output wire        sd_sck,
    output wire        sd_mosi,
    output wire        sd_cs,
    input  wire        sd_miso,
    // diagnostics
    output wire        card_ready,
    output reg  [31:0] refs_done,
    output reg  [31:0] ref_bytes,
    output reg  [15:0] card_errors,
    output reg  [3:0]  last_error
);
    function [15:0] crc16_byte;
        input [15:0] c; input [7:0] d; reg [15:0] x; integer i;
        begin
            x = c ^ {d, 8'h00};
            for (i = 0; i < 8; i = i + 1) x = x[15] ? ((x << 1) ^ 16'h1021) : (x << 1);
            crc16_byte = x;
        end
    endfunction

    // ---------------- the card ----------------
    reg         c_go = 1'b0, c_op = 1'b0;
    reg  [31:0] c_lba = 32'd0, c_n = 32'd0;
    wire        c_busy, c_done, c_ready, c_hc, c_v2, c_dv;
    wire [3:0]  c_st;
    wire [7:0]  c_r1, c_dout;
    wire [31:0] c_ocr;
    wire        c_dready;
    sd_spi #(.SLOW_HALF(SLOW_HALF), .FAST_HALF(FAST_HALF)) u_spi (
        .clk(clk), .rst(!rst_n), .go(c_go), .op(c_op), .lba(c_lba), .count(c_n), .busy(c_busy), .done(c_done), .status(c_st),
        .r1(c_r1), .ocr(c_ocr), .ready(c_ready), .hc(c_hc), .v2(c_v2), .dout(c_dout), .dvalid(c_dv), .dready(c_dready),
        .sd_sck(sd_sck), .sd_mosi(sd_mosi), .sd_cs(sd_cs), .sd_miso(sd_miso));
    assign card_ready = c_ready;

    // ---------------- reference queue (block RAM: synchronous read) ----------------
    reg  [80:0]  rq [0:(1<<QAW)-1];          // {fifo2, lba, skip, len}
    reg  [QAW:0] rq_w = 0, rq_r = 0;
    wire [QAW:0] rq_n = rq_w - rq_r;
    assign ref_space = (rq_n < (1 << QAW) - 2);
    reg  [80:0]  rq_q;
    reg          rq_pop = 1'b0;
    always @(posedge clk) begin
        if (ref_ev && !clear) rq[rq_w[QAW-1:0]] <= {ref_fifo == 8'd2, ref_lba, ref_skip, ref_len};
        rq_q <= rq[rq_r[QAW-1:0]];
    end

    // ---------------- who has the card ----------------
    localparam [2:0] A_IDLE = 3'd0, A_INIT = 3'd1, A_WAIT = 3'd2, A_REF = 3'd3, A_SEC = 3'd4;
    reg  [2:0]  a = A_IDLE;
    reg         need_init = 1'b1;
    reg  [31:0] retry = 32'd0;
    reg         last_sec = 1'b0;            // round robin between the two users
    reg         x_want = 1'b0;              // the reference executor has a command to run
    reg         s_want = 1'b0;              // the sector service has a request
    reg         x_disc = 1'b0;              // drop the bytes of the reference command in flight (clear)
    wire        c_fin = c_done;

    // ---------------- reference executor state ----------------
    reg         x_on = 1'b0;                // a reference is loaded
    reg         x_f2 = 1'b0;
    reg  [31:0] x_lba = 32'd0, x_left = 32'd0;
    reg  [31:0] x_skip = 32'd0;             // bytes still to drop before the reference's bytes
    reg  [8:0]  x_pis = 9'd0;               // position in the current sector
    reg         x_wpend = 1'b0;             // a byte was written: commit it next clock
    reg  [1:0]  x_load = 2'd0;
    wire [31:0] x_need = x_skip + x_left;
    wire [31:0] x_secs = (x_need + 32'd511) >> 9;
    wire        x_fifo_room = x_f2 ? (f2_free != 0) : (f1_free != 0);

    // ---------------- sector service state ----------------
    // SECTOR_READ requests wait in a 4-entry queue (one arriving while it is full is ignored: the BL616 retries on a timeout)
    reg  [39:0] sq [0:3];                   // {count, lba}
    reg  [2:0]  sq_w = 3'd0, sq_r = 3'd0;
    wire        s_pend = (sq_w != sq_r);
    wire [31:0] s_lba = sq[sq_r[1:0]][31:0];
    wire [7:0]  s_n = sq[sq_r[1:0]][39:32];
    localparam [3:0] U_IDLE = 4'd0, U_GRANT = 4'd1, U_HEAD = 4'd2, U_DATA = 4'd3, U_STAT = 4'd4, U_CRC0 = 4'd5, U_CRC1 = 4'd6,
                     U_NEXT = 4'd7;
    reg  [3:0]  u = U_IDLE;
    reg  [3:0]  u_i = 4'd0;
    reg  [9:0]  u_bc = 10'd0;
    reg  [15:0] u_crc = 16'hFFFF, u_seq = 16'd0;
    reg  [31:0] u_lba = 32'd0;
    reg  [7:0]  u_left = 8'd0;
    reg  [7:0]  u_stat = 8'd0;
    reg         u_pad = 1'b0;               // the card stopped (error): zeros instead of data
    reg         u_rel = 1'b0;               // between frames: let the transmit arbiter take its grant back first (STATUS and
                                            // BLOCK_DONE go between a request's frames)
    reg         s_run = 1'b0;               // the card is reading for the sector service
    reg         s_cfin = 1'b0;              // ... and has finished (with c_st)
    reg  [3:0]  s_cst = 4'd0;
    assign want = (u == U_GRANT);
    assign sending = (u != U_IDLE) && (u != U_GRANT);
    wire        tx_ok = !tx_busy && !tx_send;

    // the card's bytes go to whoever owns it
    wire x_take = (a == A_REF) && c_dv && (x_disc || x_skip != 0 || x_left == 0 || (x_fifo_room && !x_wpend));
    wire s_take = (a == A_SEC) && c_dv && (u == U_DATA) && tx_ok;
    assign c_dready = x_take || s_take;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            a <= A_IDLE; need_init <= 1'b1; retry <= 32'd0; c_go <= 1'b0; last_sec <= 1'b0;
            rq_w <= 0; rq_r <= 0; rq_pop <= 1'b0; x_on <= 1'b0; x_load <= 2'd0; x_disc <= 1'b0; x_wpend <= 1'b0;
            f1_wr_en <= 1'b0; f2_wr_en <= 1'b0; f1_commit <= 1'b0; f2_commit <= 1'b0; f_wr_data <= 8'd0;
            sq_w <= 3'd0; sq_r <= 3'd0; u <= U_IDLE; u_seq <= 16'd0; tx_send <= 1'b0; tx_data <= 8'd0; s_run <= 1'b0; s_cfin <= 1'b0;
            refs_done <= 32'd0; ref_bytes <= 32'd0; card_errors <= 16'd0; last_error <= 4'd0;
        end else begin
            c_go <= 1'b0; f1_wr_en <= 1'b0; f2_wr_en <= 1'b0; f1_commit <= 1'b0; f2_commit <= 1'b0; tx_send <= 1'b0;
            rq_pop <= 1'b0;

            // ---- queue in ----
            if (clear) begin rq_w <= 0; rq_r <= 0; end
            else if (ref_ev && ref_space) rq_w <= rq_w + 1'b1;

            // ---- commits: the byte written last clock ----
            if (x_wpend) begin x_wpend <= 1'b0; if (x_f2) f2_commit <= 1'b1; else f1_commit <= 1'b1; end

            // ---- load the next reference (queue read is synchronous: two clocks) ----
            if (clear) begin
                x_on <= 1'b0; x_load <= 2'd0;
                if (a == A_REF) x_disc <= 1'b1;
            end else if (!x_on && x_load == 2'd0 && rq_n != 0 && a != A_REF) begin
                x_load <= 2'd1;
            end else if (x_load == 2'd1) x_load <= 2'd2;
            else if (x_load == 2'd2) begin
                x_load <= 2'd0; x_on <= 1'b1; rq_r <= rq_r + 1'b1;
                x_f2 <= rq_q[80]; x_lba <= rq_q[79:48]; x_skip <= {16'd0, rq_q[47:32]}; x_left <= rq_q[31:0]; x_pis <= 9'd0;
            end
            // a reference with nothing to copy is done at once
            if (x_on && a != A_REF && x_left == 32'd0 && !clear) begin x_on <= 1'b0; refs_done <= refs_done + 1'b1; end

            // ---- sector requests ----
            if (sread_ev && (sq_w - sq_r) != 3'd4) begin
                sq[sq_w[1:0]] <= {(sread_n == 8'd0) ? 8'd1 : (sread_n > 8'd64) ? 8'd64 : sread_n, sread_lba}; sq_w <= sq_w + 3'd1;
            end

            // ---- the card ----
            case (a)
                A_IDLE: begin
                    if (need_init) begin
                        if (retry != 32'd0) retry <= retry - 32'd1;
                        else if (!c_busy) begin c_op <= 1'b0; c_go <= 1'b1; a <= A_INIT; end
                    end else if (!c_busy) begin
                        // round robin: the sector service and the executor take turns when both wait
                        if (s_pend && (!(x_on && x_left != 0) || !last_sec)) begin
                            sq_r <= sq_r + 3'd1; last_sec <= 1'b1;
                            c_op <= 1'b1; c_lba <= s_lba; c_n <= {24'd0, s_n}; c_go <= 1'b1; a <= A_SEC;
                            u <= U_GRANT; u_rel <= 1'b0; u_lba <= s_lba; u_left <= s_n; u_pad <= 1'b0; u_stat <= 8'd0; s_run <= 1'b1; s_cfin <= 1'b0;
                        end else if (x_on && x_left != 0 && !clear) begin
                            last_sec <= 1'b0;
                            c_op <= 1'b1; c_lba <= x_lba; c_n <= (x_secs > {23'd0, MAXSEC}) ? {23'd0, MAXSEC} : x_secs;
                            c_go <= 1'b1; a <= A_REF; x_pis <= 9'd0;
                        end
                    end
                end
                A_INIT: if (c_fin) begin
                    if (c_st == 4'd0) need_init <= 1'b0;
                    else begin retry <= RETRY; card_errors <= card_errors + 1'b1; last_error <= c_st; end
                    a <= A_IDLE;
                end
                A_REF: begin
                    if (x_take) begin
                        x_pis <= x_pis + 9'd1;
                        if (x_pis == 9'd511) x_lba <= x_lba + 32'd1;
                        if (x_disc) ;
                        else if (x_skip != 0) x_skip <= x_skip - 32'd1;
                        else if (x_left != 0) begin
                            f_wr_data <= c_dout; x_wpend <= 1'b1; x_left <= x_left - 32'd1; ref_bytes <= ref_bytes + 32'd1;
                            if (x_f2) f2_wr_en <= 1'b1; else f1_wr_en <= 1'b1;
                        end
                    end
                    if (c_fin) begin
                        a <= A_IDLE;
                        if (x_disc) x_disc <= 1'b0;
                        else begin
                            if (c_st != 4'd0) begin
                                // resume after a new initialisation: drop again what this sector had before the failure
                                need_init <= 1'b1; card_errors <= card_errors + 1'b1; last_error <= c_st;
                                x_skip <= x_skip + {23'd0, x_pis};
                            end
                            if (c_st == 4'd0 && x_left == 32'd0) begin x_on <= 1'b0; refs_done <= refs_done + 1'b1; end
                        end
                    end
                end
                A_SEC: if (s_cfin && u == U_IDLE) begin
                    a <= A_IDLE; s_run <= 1'b0;
                    if (s_cst != 4'd0) begin need_init <= 1'b1; card_errors <= card_errors + 1'b1; last_error <= s_cst; end
                end
                default: a <= A_IDLE;
            endcase
            if (a == A_SEC && c_fin) begin s_cfin <= 1'b1; s_cst <= c_st; end

            // ---- SECTOR frames ----
            case (u)
                U_IDLE: ;
                U_GRANT: if (!go) u_rel <= 1'b0;
                         else if (!u_rel) begin u <= U_HEAD; u_i <= 4'd0; u_crc <= 16'hFFFF; end
                U_HEAD: if (tx_ok) begin
                    case (u_i)
                        4'd0: tx_data <= 8'hA5;      4'd1: tx_data <= 8'h84;
                        4'd2: tx_data <= u_seq[7:0]; 4'd3: tx_data <= u_seq[15:8];
                        4'd4: tx_data <= 8'h05;      4'd5: tx_data <= 8'h02;
                        4'd6: tx_data <= u_lba[7:0]; 4'd7: tx_data <= u_lba[15:8];
                        4'd8: tx_data <= u_lba[23:16];
                        default: tx_data <= u_lba[31:24];
                    endcase
                    tx_send <= 1'b1;
                    if (u_i != 4'd0) u_crc <= crc16_byte(u_crc, (u_i == 4'd1) ? 8'h84 : (u_i == 4'd2) ? u_seq[7:0] : (u_i == 4'd3) ? u_seq[15:8] :
                                                       (u_i == 4'd4) ? 8'h05 : (u_i == 4'd5) ? 8'h02 : (u_i == 4'd6) ? u_lba[7:0] :
                                                       (u_i == 4'd7) ? u_lba[15:8] : (u_i == 4'd8) ? u_lba[23:16] : u_lba[31:24]);
                    if (u_i == 4'd9) begin u <= U_DATA; u_bc <= 10'd0; end else u_i <= u_i + 4'd1;
                end
                U_DATA: begin
                    // the card's byte (s_take), or a zero once the card has stopped with an error
                    if (s_take || (u_pad && tx_ok)) begin
                        tx_data <= u_pad ? 8'h00 : c_dout; tx_send <= 1'b1;
                        u_crc <= crc16_byte(u_crc, u_pad ? 8'h00 : c_dout);
                        if (u_bc == 10'd511) u <= U_STAT; else u_bc <= u_bc + 10'd1;
                    end else if (s_cfin && !c_dv && !u_pad) begin
                        u_pad <= 1'b1; u_stat <= {4'd0, (s_cst == 4'd0) ? 4'd15 : s_cst};    // stopped early (15: no error code)
                    end
                end
                U_STAT: if (tx_ok) begin
                    tx_data <= u_stat; tx_send <= 1'b1; u_crc <= crc16_byte(u_crc, u_stat); u <= U_CRC0;
                end
                U_CRC0: if (tx_ok) begin tx_data <= u_crc[7:0]; tx_send <= 1'b1; u <= U_CRC1; end
                U_CRC1: if (tx_ok) begin
                    tx_data <= u_crc[15:8]; tx_send <= 1'b1; u_seq <= u_seq + 16'd1;
                    u_left <= u_left - 8'd1; u_lba <= u_lba + 32'd1;
                    u <= (u_left == 8'd1 || u_stat != 8'd0) ? U_NEXT : U_GRANT;
                    u_i <= 4'd0; u_crc <= 16'hFFFF; u_rel <= 1'b1;
                end
                U_NEXT: begin
                    // the request is over: wait until the card has finished too (the arbiter frees it), then idle
                    if (s_cfin || !s_run) u <= U_IDLE;
                end
                default: u <= U_IDLE;
            endcase
        end
    end
endmodule
