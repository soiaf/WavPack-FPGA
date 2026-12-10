// SPDX-License-Identifier: BSD-3-Clause
// ddr_phys_bridge.v -- the stream buffers' 16-bit SDRAM channel interface (sdram_ctrl's ch0 / ch1 contract, as driven by
// stream_byte_fifo_sd) on a wide-burst DDR controller's user interface (Gowin DDR3 Memory Interface IP, 1:4: one command moves
// one LINE_BITS-bit burst, with a byte mask for writes). BSD, like common/. First user: the Tang Console 138K,
// both DDR3 chips, LINE_BITS = 256 (32 bytes = 16 words per burst), user clock 100 MHz.
//
//   main clock (the player)                           |  DDR user clock (clk_ddr)
//   ch0 / ch1: req .. ready (+ rd_valid / rd_data)     |
//      -> arbiter (round robin, one at a time)         |
//      -> read cache per channel: one line (tag, data) |
//         hit: answered from the cache (2 clocks)      |
//         miss / write: request registers + req_tgl ---+--> ddr side: one command (read: the whole line; write: one word
//                                                      |    with a byte mask), then ack_tgl
//      <- line register (read data) <------------------+--- ack_tgl
//
//   * Port contract per channel (sdram_ctrl's): hold req (and addr / wr_en / wr_data / wr_mask) until ready pulses for one
//     clock; a read's rd_valid / rd_data pulse in that same clock. wr_mask: 1 = do not write that byte (bit 0 = data[7:0]).
//     After ready there is one clock in which no new request is taken (the requester sees ready and drops req).
//   * Word address: CHAN_AW bits (16-bit words); the line is addr[CHAN_AW-1:4], the word in the line addr[3:0], at bits
//     [16 * addr[3:0] +: 16] of the burst (byte b of the line under mask bit b). The DDR address of the line is
//     {line, 3'b000} (the IP addresses 32-bit columns; one burst = 8 columns), zero-extended to DDR_AW.
//   * Coherence: transactions are strictly one at a time, so a read that misses is issued after every earlier write has been
//     handed to the controller, which executes its commands in order. A write also updates any cached line it falls in.
//   * The handshake (req_tgl / ack_tgl, two-phase) is never reset: a player reset (rst_n) can come with a transaction in flight,
//     and the next transaction waits until the DDR side has answered the last one. rst_n clears the caches and the arbiter.
//   * Before the controller is calibrated (calib in the DDR domain) the DDR side takes no request; requests wait.
//   * Synthesis: GowinSynthesis built zeros from wide variable part-selects (stream_status_tx), so the word / byte
//     selection below uses loops with constant indices.
module ddr_phys_bridge #(
    parameter CHAN_AW   = 23,         // word address width of the channels (sdram_ctrl's 23: 16 MB)
    parameter DDR_AW    = 29,         // the DDR IP's address width
    parameter LINE_BITS = 256,
    parameter CACHE     = 1           // 0: every read goes to the DDR (tests: makes the write masks visible to the checks)
) (
    input  wire                 clk,          // main clock
    input  wire                 rst_n,
    input  wire                 ch0_req,
    input  wire                 ch0_wr_en,
    input  wire [CHAN_AW-1:0]   ch0_addr,
    input  wire [15:0]          ch0_wr_data,
    input  wire [1:0]           ch0_wr_mask,
    output reg                  ch0_ready,
    output reg                  ch0_rd_valid,
    output reg  [15:0]          ch0_rd_data,
    input  wire                 ch1_req,
    input  wire                 ch1_wr_en,
    input  wire [CHAN_AW-1:0]   ch1_addr,
    input  wire [15:0]          ch1_wr_data,
    input  wire [1:0]           ch1_wr_mask,
    output reg                  ch1_ready,
    output reg                  ch1_rd_valid,
    output reg  [15:0]          ch1_rd_data,
    // statistics (main clock): transactions, read misses (DDR reads)
    output reg  [31:0]          n_trans,
    output reg  [31:0]          n_miss,

    // DDR user interface (clk_ddr)
    input  wire                 clk_ddr,
    input  wire                 calib,
    input  wire                 cmd_ready,
    output reg  [2:0]           cmd,
    output reg                  cmd_en,
    output reg  [DDR_AW-1:0]    addr,
    input  wire                 wr_rdy,
    output reg  [LINE_BITS-1:0] wr_data,
    output reg                  wr_en,
    output reg  [LINE_BITS/8-1:0] wr_mask,
    input  wire [LINE_BITS-1:0] rd_data,
    input  wire                 rd_valid
);
    localparam LW  = LINE_BITS / 16;          // words per line (16)
    localparam LWB = $clog2(LW);              // 4
    localparam TW  = CHAN_AW - LWB;           // line tag width

    function [15:0] word_of(input [LINE_BITS-1:0] line, input [LWB-1:0] i);
        integer k;
        begin
            word_of = 16'd0;
            for (k = 0; k < LW; k = k + 1) if (i == k) word_of = line[16*k +: 16];
        end
    endfunction
    function [LINE_BITS-1:0] merge(input [LINE_BITS-1:0] line, input [LWB-1:0] i, input [15:0] d, input [1:0] m);
        integer k;
        begin
            merge = line;
            for (k = 0; k < LW; k = k + 1) if (i == k) begin
                if (!m[0]) merge[16*k +: 8]     = d[7:0];
                if (!m[1]) merge[16*k + 8 +: 8] = d[15:8];
            end
        end
    endfunction

    // ================= main clock =================
    reg               req_tgl = 1'b0;          // flips once per DDR transaction (never reset)
    reg               ack_tgl = 1'b0;          // DDR side: = req_tgl of the last transaction done (never reset)
    reg               r_wr = 1'b0;             // the transaction (stable while req_tgl != ack seen)
    reg  [TW-1:0]     r_line = {TW{1'b0}};
    reg  [LWB-1:0]    r_word = {LWB{1'b0}};
    reg  [15:0]       r_data = 16'd0;
    reg  [1:0]        r_mask = 2'b11;
    wire              ack_m;                   // ack_tgl synchronised
    (* ASYNC_REG = "TRUE" *) reg [1:0] ack_s = 2'b00;
    always @(posedge clk) ack_s <= {ack_s[0], ack_tgl};
    assign ack_m = ack_s[1];
    wire              hs_idle = (ack_m == req_tgl);

    reg               c0_v, c1_v;              // read caches: one line per channel
    reg  [TW-1:0]     c0_tag, c1_tag;
    reg  [LINE_BITS-1:0] c0_d, c1_d;
    reg  [LINE_BITS-1:0] line_reg;             // DDR side's read result (stable after ack)

    localparam [1:0] M_IDLE = 2'd0, M_WAIT = 2'd1, M_GAP = 2'd2;
    reg  [1:0]        m_st;
    reg               m_ch;                    // channel being served
    reg               rr;                      // round robin: 1 = ch1 had the last turn
    wire              pick1 = ch1_req && (!ch0_req || !rr);
    wire              any_req = ch0_req || ch1_req;
    wire              s_wr   = pick1 ? ch1_wr_en   : ch0_wr_en;
    wire [CHAN_AW-1:0] s_addr = pick1 ? ch1_addr    : ch0_addr;
    wire [15:0]       s_data = pick1 ? ch1_wr_data : ch0_wr_data;
    wire [1:0]        s_mask = pick1 ? ch1_wr_mask : ch0_wr_mask;
    wire [TW-1:0]     s_line = s_addr[CHAN_AW-1:LWB];
    wire [LWB-1:0]    s_word = s_addr[LWB-1:0];
    wire              hit0 = (CACHE != 0) && c0_v && (c0_tag == s_line);
    wire              hit1 = (CACHE != 0) && c1_v && (c1_tag == s_line);
    wire              s_hit = pick1 ? hit1 : hit0;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            m_st <= M_IDLE; m_ch <= 1'b0; rr <= 1'b0;
            c0_v <= 1'b0; c1_v <= 1'b0; c0_tag <= {TW{1'b0}}; c1_tag <= {TW{1'b0}};
            ch0_ready <= 1'b0; ch0_rd_valid <= 1'b0; ch0_rd_data <= 16'd0;
            ch1_ready <= 1'b0; ch1_rd_valid <= 1'b0; ch1_rd_data <= 16'd0;
            n_trans <= 32'd0; n_miss <= 32'd0;
        end else begin
            ch0_ready <= 1'b0; ch0_rd_valid <= 1'b0; ch1_ready <= 1'b0; ch1_rd_valid <= 1'b0;
            case (m_st)
                M_IDLE: if (any_req && hs_idle) begin
                    m_ch <= pick1; rr <= pick1; n_trans <= n_trans + 32'd1;
                    if (s_wr) begin
                        // a write updates any cached copy of its line, then goes to the DDR
                        if (hit0) c0_d <= merge(c0_d, s_word, s_data, s_mask);
                        if (hit1) c1_d <= merge(c1_d, s_word, s_data, s_mask);
                        r_wr <= 1'b1; r_line <= s_line; r_word <= s_word; r_data <= s_data; r_mask <= s_mask;
                        req_tgl <= ~req_tgl; m_st <= M_WAIT;
                    end else if (s_hit) begin
                        if (pick1) begin ch1_ready <= 1'b1; ch1_rd_valid <= 1'b1; ch1_rd_data <= word_of(c1_d, s_word); end
                        else       begin ch0_ready <= 1'b1; ch0_rd_valid <= 1'b1; ch0_rd_data <= word_of(c0_d, s_word); end
                        m_st <= M_GAP;
                    end else begin
                        r_wr <= 1'b0; r_line <= s_line; r_word <= s_word; r_mask <= 2'b11;
                        n_miss <= n_miss + 32'd1;
                        req_tgl <= ~req_tgl; m_st <= M_WAIT;
                    end
                end
                M_WAIT: if (hs_idle) begin
                    if (r_wr) begin
                        if (m_ch) ch1_ready <= 1'b1; else ch0_ready <= 1'b1;
                    end else if (m_ch) begin
                        c1_v <= 1'b1; c1_tag <= r_line; c1_d <= line_reg;
                        ch1_ready <= 1'b1; ch1_rd_valid <= 1'b1; ch1_rd_data <= word_of(line_reg, r_word);
                    end else begin
                        c0_v <= 1'b1; c0_tag <= r_line; c0_d <= line_reg;
                        ch0_ready <= 1'b1; ch0_rd_valid <= 1'b1; ch0_rd_data <= word_of(line_reg, r_word);
                    end
                    m_st <= M_GAP;
                end
                default: m_st <= M_IDLE;                 // M_GAP: the requester drops req in this clock
            endcase
        end
    end

    // ================= DDR user clock =================
    (* ASYNC_REG = "TRUE" *) reg [1:0] req_s = 2'b00;
    (* ASYNC_REG = "TRUE" *) reg [1:0] cal_s = 2'b00;      // calib is in this domain already; two flops anyway (cheap)
    always @(posedge clk_ddr) begin req_s <= {req_s[0], req_tgl}; cal_s <= {cal_s[0], calib}; end
    localparam [1:0] D_IDLE = 2'd0, D_CMD = 2'd1, D_RD = 2'd2, D_DONE = 2'd3;
    reg  [1:0]        d_st = D_IDLE;
    reg               d_tgl = 1'b0;
    // the write's data on every word of the burst, the mask open only for its bytes
    function [LINE_BITS/8-1:0] wmask(input [LWB-1:0] i, input [1:0] m);
        integer k;
        begin
            wmask = {(LINE_BITS/8){1'b1}};
            for (k = 0; k < LW; k = k + 1) if (i == k) begin wmask[2*k] = m[0]; wmask[2*k+1] = m[1]; end
        end
    endfunction
    initial begin cmd = 3'd0; cmd_en = 1'b0; addr = {DDR_AW{1'b0}}; wr_data = {LINE_BITS{1'b0}}; wr_en = 1'b0;
                  wr_mask = {(LINE_BITS/8){1'b1}}; line_reg = {LINE_BITS{1'b0}}; end
    always @(posedge clk_ddr) begin
        cmd_en <= 1'b0; wr_en <= 1'b0;
        case (d_st)
            D_IDLE: if (cal_s[1] && req_s[1] != ack_tgl) begin
                d_tgl <= req_s[1];                     // the request registers are stable from here until ack_tgl
                addr  <= {{(DDR_AW-TW-3){1'b0}}, r_line, 3'b000};
                cmd   <= r_wr ? 3'b000 : 3'b001;
                wr_data <= {LW{r_data}};
                wr_mask <= wmask(r_word, r_mask);
                d_st <= D_CMD;
            end
            D_CMD: if (cmd_ready && (!r_wr || wr_rdy)) begin
                cmd_en <= 1'b1; wr_en <= r_wr;
                d_st <= r_wr ? D_DONE : D_RD;
            end
            D_RD: if (rd_valid) begin line_reg <= rd_data; d_st <= D_DONE; end
            default: begin ack_tgl <= d_tgl; d_st <= D_IDLE; end   // D_DONE (line_reg written a clock before the ack)
        endcase
    end
endmodule
