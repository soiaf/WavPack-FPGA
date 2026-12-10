// SPDX-License-Identifier: BSD-3-Clause
// sdram_ctrl.v   SDR SDRAM controller for the ULX3S onboard SDRAM (two logical channels)
//
// ch0 = correction-file byte ring (FIFO 2; was the SDRAM sample buffer option), ch1 = compressed-byte ring. Round robin when both request, decided once per idle
// cycle and latched for the transaction. No row is kept open: each access is ACTIVATE -> READ/WRITE with auto-precharge (A10) -> wait, so there is
// no explicit PRECHARGE state. A refresh counter forces AUTO_REFRESH at an absolute priority at the next transaction boundary
// (REFRESH_INTERVAL_CYCLES is below the 7.8 us requirement by more than one transaction; reference 15.15).
// RASCAS_DELAY / CAS_LATENCY are the proven values of lawrie/ulx3s_mac128's sdram.v. Read capture is a plain count of CAS_WAIT_TOTAL cycles after
// the command (reference 15.1: 2 is hardware-confirmed, 5 was wrong and 1 is too early). Reference 15.2 covers the clock phase of the SDRAM pin.
// Geometry: ROW/BANK/COL = 12/2/9 (16 MB addressable), deliberately smaller than any of the board's four known chips.
// Timing parameters (RECOVER_CYCLES, REFRESH_CYCLES, INIT_WAIT_CYCLES) were written for 25 MHz and only gain margin at the current clock.
// Port contract per channel: hold req (and addr / wr_en / wr_data) until `ready` pulses for one cycle; a read's rd_valid / rd_data pulse in that same
// cycle. After ready the controller stays busy for RECOVER_CYCLES-1 more cycles, so the next request may be presented from the cycle after ready.
// wr_mask is DQM (1 = do not write that byte; bit0 = D[7:0]); tie to 2'b00 for full 16-bit writes.

module sdram_ctrl #(
    parameter CLK_FREQ_HZ           = 25_000_000,
    parameter ROW_WIDTH             = 12,
    parameter BANK_WIDTH            = 2,
    parameter COL_WIDTH             = 9,
    parameter CHAN_ADDR_WIDTH       = ROW_WIDTH + BANK_WIDTH + COL_WIDTH,
    parameter DATA_WIDTH            = 16,

    parameter RASCAS_DELAY          = 3,
    parameter CAS_LATENCY           = 3,
    // Measured on hardware, not derived: with burst length 2 the right beat is valid on the bus for only 1-2 cycles after the CAS command, so 5
    // (CAS_LATENCY+2) sampled the wrong beat. Do not go below 2; if a similar symptom returns, take a per-cycle bus trace first (reference 15.1).
    parameter CAS_WAIT_TOTAL        = 2,
    parameter RECOVER_CYCLES        = 3,
                                            // auto-precharge before next
                                            // ACTIVATE (covers tWR + tRP
                                            // with margin)
    parameter REFRESH_CYCLES        = 3,
                                            // AUTO_REFRESH before another
                                            // command (covers tRFC with
                                            // margin)
    parameter REFRESH_INTERVAL_CYCLES = 150,
                                              // requirement is ~195
                                              // cycles at 25MHz (7.8us) --
                                              // see header comment

    // Power-up: JEDEC requires >=100us of stable clock/NOP before the
    // first command, then precharge-all, then >=2 auto-refresh cycles,
    // then load mode register. At 25MHz, 100us = 2500 cycles.
    parameter INIT_WAIT_CYCLES      = 2500,

    // Inverting sd_data[0] on reads: a workaround for a mis-timed sample point (CAS_WAIT_TOTAL); off (reference manual 15.1).
    parameter WORKAROUND_DQ0_INVERT_ON_READ = 0,
    parameter SPLIT_DQ              = 0
) (
    input  wire        clk,
    input  wire        rst_n,

    // Physical SDRAM pins
    inout  wire [DATA_WIDTH-1:0] sd_data,
    // SPLIT_DQ = 1 (Game Bub, its platform owns the tristate buffer): sd_data is unused, the data pins are these three
    output wire [DATA_WIDTH-1:0] sd_data_o,
    output wire                  sd_data_oe,
    input  wire [DATA_WIDTH-1:0] sd_data_i,
    // IOB attributes: Vivado packs these registers into the I/O blocks (fixed pin timing on Artix-7); yosys / nextpnr-ecp5 ignore them
    (* IOB = "TRUE" *) output reg  [12:0] sd_addr,
    (* IOB = "TRUE" *) output reg  [1:0]  sd_dqm,
    (* IOB = "TRUE" *) output reg  [BANK_WIDTH-1:0] sd_ba,
    output wire        sd_cs,
    output wire        sd_we,
    output wire        sd_ras,
    output wire        sd_cas,
    output wire        sd_cke,
    output wire        sd_clk,

    input  wire                        ch0_req,
    input  wire                        ch0_wr_en,
    input  wire [CHAN_ADDR_WIDTH-1:0]  ch0_addr,
    input  wire [DATA_WIDTH-1:0]       ch0_wr_data,
    input  wire [1:0]                  ch0_wr_mask,
    output reg                         ch0_ready,
    output reg                         ch0_rd_valid,
    output reg  [DATA_WIDTH-1:0]       ch0_rd_data,

    // Channel 1: compressed byte buffer backing gw_bitreader_stream.v's
    // FIFO storage
    input  wire                        ch1_req,
    input  wire                        ch1_wr_en,
    input  wire [CHAN_ADDR_WIDTH-1:0]  ch1_addr,
    input  wire [DATA_WIDTH-1:0]       ch1_wr_data,
    input  wire [1:0]                  ch1_wr_mask,
    output reg                         ch1_ready,
    output reg                         ch1_rd_valid,
    output reg  [DATA_WIDTH-1:0]       ch1_rd_data
);

    // ------------------------------------------------------------------
    // All declarations up front (Icarus enforces declare-before-use).
    // ------------------------------------------------------------------
    localparam CMD_INHIBIT         = 4'b1111;
    localparam CMD_NOP             = 4'b0111;
    localparam CMD_ACTIVE          = 4'b0011;
    localparam CMD_READ            = 4'b0101;
    localparam CMD_WRITE           = 4'b0100;
    localparam CMD_PRECHARGE       = 4'b0010;
    localparam CMD_AUTO_REFRESH    = 4'b0001;
    localparam CMD_LOAD_MODE       = 4'b0000;

    // Mode register: burst length 1, sequential, CAS latency as above,
    // standard operation, single-access writes (no write burst) --
    // mirrors sdram.v's own MODE construction.
    // Burst length 2, not 1: a burst-length-1 read drives valid data for
    // exactly ONE cycle, which turns CAS-latency capture timing into a
    // hit-the-exact-cycle problem with no room for a safety margin
    // either direction (see the long comment at CAS_WAIT_TOTAL above).
    // With burst length 2, valid data is held for TWO consecutive
    // cycles, so a small margin in CAS_WAIT_TOTAL is genuinely safe
    // again rather than a coin flip -- we only want the first word and
    // simply ignore the second beat (the chip auto-increments the
    // column address internally; we don't need to do anything to
    // discard it, we just don't act on it).
    localparam BURST_LENGTH   = 3'b001;
    localparam ACCESS_TYPE    = 1'b0;
    localparam OP_MODE        = 2'b00;
    localparam NO_WRITE_BURST = 1'b1;
    localparam [12:0] MODE = {3'b000, NO_WRITE_BURST, OP_MODE,
                               CAS_LATENCY[2:0], ACCESS_TYPE, BURST_LENGTH};

    localparam S_INIT_WAIT      = 0;
    localparam S_INIT_PRECHARGE = 1;
    localparam S_INIT_PRE_WAIT  = 2;
    localparam S_INIT_REFRESH1  = 3;
    localparam S_INIT_REF1_WAIT = 4;
    localparam S_INIT_REFRESH2  = 5;
    localparam S_INIT_REF2_WAIT = 6;
    localparam S_INIT_MODE      = 7;
    localparam S_INIT_MODE_WAIT = 8;
    localparam S_IDLE           = 9;
    localparam S_ACTIVATE       = 10;
    localparam S_RASCAS_WAIT    = 11;
    localparam S_CAS            = 12;
    localparam S_CAS_WAIT       = 13;
    localparam S_CAPTURE        = 14;
    localparam S_RECOVER        = 15;
    localparam S_REFRESH        = 16;
    localparam S_REFRESH_WAIT   = 17;

    reg [4:0]  state;
    reg [15:0] wait_ctr;
    reg [4:0]  init_refresh_count;

    (* IOB = "TRUE" *) reg [3:0]  sd_cmd;
    assign sd_cs  = sd_cmd[3];
    assign sd_ras = sd_cmd[2];
    assign sd_cas = sd_cmd[1];
    assign sd_we  = sd_cmd[0];
    assign sd_cke = 1'b1;
    assign sd_clk = ~clk;

    // Scheduled refresh: free-running counter, saturates at the trigger
    // threshold rather than wrapping, so "due" stays asserted until an
    // actual refresh is issued and clears it.
    reg [15:0] refresh_ctr;
    wire       refresh_due = (refresh_ctr >= REFRESH_INTERVAL_CYCLES);

    // Arbitration: round robin when both request (see chan_sel), decided once per idle cycle
    // and latched for the duration of that transaction so it can't
    // change mid-transaction if the other channel asserts req partway
    // through.
    reg        cur_is_write;
    reg        cur_chan;
    reg [CHAN_ADDR_WIDTH-1:0] cur_addr;
    reg [DATA_WIDTH-1:0]      cur_wr_data;
    reg [1:0]                 cur_wr_mask;

    wire chan_req = ch0_req || ch1_req;
    // both channels requesting: the one not served last (the correction-file FIFO on ch0 must not starve ch1); one
    // channel alone is served
    wire chan_sel = (ch0_req && ch1_req) ? ~cur_chan : (ch0_req ? 1'b0 : 1'b1);
                                                  // whenever chan_req

    // Split the logical channel address into bank/row/col.
    wire [BANK_WIDTH-1:0] cur_bank = cur_addr[ROW_WIDTH+COL_WIDTH +: BANK_WIDTH];
    wire [ROW_WIDTH-1:0]  cur_row  = cur_addr[COL_WIDTH +: ROW_WIDTH];
    wire [COL_WIDTH-1:0]  cur_col  = cur_addr[0 +: COL_WIDTH];

    // Tri-state data bus: drive during the CAS cycle on a write, high-Z
    // otherwise. Read capture is a plain registered sample -- simpler
    // and easier to reason about by hand than sdram.v's IFS1P3BX
    // primitive-based capture; costs nothing given we are nowhere near
    // throughput-bound (see header comment).
    reg                    sd_data_drive;
    (* IOB = "TRUE" *) reg [DATA_WIDTH-1:0]   sd_data_out;
    generate if (SPLIT_DQ == 0) begin : g_tri
        assign sd_data = sd_data_drive ? sd_data_out : {DATA_WIDTH{1'bz}};
    end endgenerate
    assign sd_data_o  = sd_data_out;
    assign sd_data_oe = sd_data_drive;
    wire [DATA_WIDTH-1:0] sd_dq_in = (SPLIT_DQ != 0) ? sd_data_i : sd_data;

    (* IOB = "TRUE" *) reg [DATA_WIDTH-1:0] captured_data;   // read capture straight from the pad (input register in the IOB)

    // ------------------------------------------------------------------
    // Main sequencer.
    // ------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= S_INIT_WAIT;
            wait_ctr       <= 0;
            init_refresh_count <= 0;
            sd_cmd         <= CMD_INHIBIT;
            sd_addr        <= 13'd0;
            sd_ba          <= {BANK_WIDTH{1'b0}};
            sd_dqm         <= 2'b00;
            sd_data_drive  <= 1'b0;
            refresh_ctr    <= 16'd0;
            ch0_ready      <= 1'b0;
            ch0_rd_valid   <= 1'b0;
            ch1_ready      <= 1'b0;
            ch1_rd_valid   <= 1'b0;
            cur_is_write   <= 1'b0;
            cur_chan       <= 1'b0;
            cur_addr       <= {CHAN_ADDR_WIDTH{1'b0}};
            cur_wr_data    <= {DATA_WIDTH{1'b0}};
            cur_wr_mask    <= 2'b00;
        end else begin
            // Defaults every cycle; explicit assignments below override.
            sd_cmd        <= CMD_INHIBIT;
            sd_data_drive <= 1'b0;
            ch0_ready     <= 1'b0;
            ch0_rd_valid  <= 1'b0;
            ch1_ready     <= 1'b0;
            ch1_rd_valid  <= 1'b0;

            // Free-running refresh counter: holds at the threshold
            // (doesn't wrap) once due, only cleared when a refresh is
            // actually issued (S_REFRESH below).
            if (!refresh_due)
                refresh_ctr <= refresh_ctr + 16'd1;

            case (state)
                // ---------------- power-up init sequence ----------------
                S_INIT_WAIT: begin
                    if (wait_ctr == INIT_WAIT_CYCLES - 1) begin
                        wait_ctr <= 0;
                        state    <= S_INIT_PRECHARGE;
                    end else
                        wait_ctr <= wait_ctr + 1;
                end

                S_INIT_PRECHARGE: begin
                    sd_cmd       <= CMD_PRECHARGE;
                    sd_addr[10]  <= 1'b1;
                    wait_ctr     <= 0;
                    state        <= S_INIT_PRE_WAIT;
                end

                S_INIT_PRE_WAIT: begin
                    if (wait_ctr == RECOVER_CYCLES - 1) begin
                        wait_ctr <= 0;
                        state    <= S_INIT_REFRESH1;
                    end else
                        wait_ctr <= wait_ctr + 1;
                end

                S_INIT_REFRESH1: begin
                    sd_cmd   <= CMD_AUTO_REFRESH;
                    wait_ctr <= 0;
                    state    <= S_INIT_REF1_WAIT;
                end

                S_INIT_REF1_WAIT: begin
                    if (wait_ctr == REFRESH_CYCLES - 1) begin
                        wait_ctr <= 0;
                        state    <= S_INIT_REFRESH2;
                    end else
                        wait_ctr <= wait_ctr + 1;
                end

                S_INIT_REFRESH2: begin
                    sd_cmd   <= CMD_AUTO_REFRESH;
                    wait_ctr <= 0;
                    state    <= S_INIT_REF2_WAIT;
                end

                S_INIT_REF2_WAIT: begin
                    if (wait_ctr == REFRESH_CYCLES - 1) begin
                        wait_ctr <= 0;
                        state    <= S_INIT_MODE;
                    end else
                        wait_ctr <= wait_ctr + 1;
                end

                S_INIT_MODE: begin
                    sd_cmd   <= CMD_LOAD_MODE;
                    sd_addr  <= MODE;
                    sd_ba    <= {BANK_WIDTH{1'b0}};
                    wait_ctr <= 0;
                    state    <= S_INIT_MODE_WAIT;
                end

                S_INIT_MODE_WAIT: begin
                    // tMRD is typically 2 cycles; RECOVER_CYCLES is
                    // already >= that with margin.
                    if (wait_ctr == RECOVER_CYCLES - 1) begin
                        wait_ctr    <= 0;
                        refresh_ctr <= 16'd0;
                        state       <= S_IDLE;
                    end else
                        wait_ctr <= wait_ctr + 1;
                end

                // ---------------------- normal operation -----------------
                S_IDLE: begin
                    if (refresh_due) begin
                        state <= S_REFRESH;
                    end else if (chan_req) begin
                        cur_chan     <= chan_sel;
                        cur_is_write <= chan_sel ? ch1_wr_en   : ch0_wr_en;
                        cur_addr     <= chan_sel ? ch1_addr    : ch0_addr;
                        cur_wr_data  <= chan_sel ? ch1_wr_data : ch0_wr_data;
                        cur_wr_mask  <= chan_sel ? ch1_wr_mask : ch0_wr_mask;
                        state        <= S_ACTIVATE;
                    end
                end

                S_ACTIVATE: begin
                    sd_cmd   <= CMD_ACTIVE;
                    sd_ba    <= cur_bank;
                    sd_addr  <= { {(13-ROW_WIDTH){1'b0}}, cur_row };
                    wait_ctr <= 0;
                    state    <= S_RASCAS_WAIT;
                end

                S_RASCAS_WAIT: begin
                    if (wait_ctr == RASCAS_DELAY - 1) begin
                        wait_ctr <= 0;
                        state    <= S_CAS;
                    end else
                        wait_ctr <= wait_ctr + 1;
                end

                S_CAS: begin
                    sd_cmd  <= cur_is_write ? CMD_WRITE : CMD_READ;
                    sd_ba   <= cur_bank;
                    // A10 = auto-precharge; column address in the low
                    // bits. Built as "default all zero, then override
                    // specific fields" rather than one concatenation
                    // expression, deliberately -- easier to check by eye
                    // than width arithmetic across parameterized field
                    // sizes (multiple non-blocking writes to
                    // non-overlapping bit ranges of the same reg in one
                    // always block is well-defined in Verilog and a
                    // common, synthesizable idiom).
                    sd_addr             <= 13'd0;
                    sd_addr[10]         <= 1'b1;
                    sd_addr[COL_WIDTH-1:0] <= cur_col;
                    // DQM: on a write, apply the requesting channel's
                    // byte mask (lets a byte-oriented consumer write a
                    // single byte without a read-modify-write cycle);
                    // on a read, always enable both bytes -- the
                    // consumer picks whichever byte it wanted out of
                    // the full word that comes back.
                    sd_dqm  <= cur_is_write ? cur_wr_mask : 2'b00;
                    if (cur_is_write) begin
                        sd_data_drive <= 1'b1;
                        sd_data_out   <= cur_wr_data;
                    end
                    wait_ctr <= 0;
                    if (cur_is_write) begin
                        // No CAS-latency wait needed for a write; go
                        // straight to recovery.
                        state <= S_RECOVER;
                    end else begin
                        state <= S_CAS_WAIT;
                    end
                end

                // A plain count of CAS_WAIT_TOTAL cycles from the command cycle (no CAS_LATENCY - N arithmetic: getting it wrong captures garbage silently).
                S_CAS_WAIT: begin
                    if (wait_ctr == CAS_WAIT_TOTAL - 1) begin
                        wait_ctr <= 0;
                        state    <= S_CAPTURE;
                    end else
                        wait_ctr <= wait_ctr + 1;
                end

                S_CAPTURE: begin
                    // See WORKAROUND_DQ0_INVERT_ON_READ's declaration
                    // above for the full rationale. Defaults to a
                    // no-op (plain capture) so this stays a faithful
                    // match to ideal SDRAM behavior for simulation.
                    captured_data <= WORKAROUND_DQ0_INVERT_ON_READ
                                      ? {sd_dq_in[15:1], ~sd_dq_in[0]}
                                      : sd_dq_in;
                    wait_ctr      <= 0;
                    state         <= S_RECOVER;
                end

                S_RECOVER: begin
                    // Deliver the result / ack to whichever channel this
                    // transaction belonged to, exactly once, then hold
                    // for RECOVER_CYCLES (covers tWR/tRP with margin)
                    // before the bank can be activated again.
                    if (wait_ctr == 0) begin
                        if (cur_chan == 1'b0) begin
                            ch0_ready    <= 1'b1;
                            ch0_rd_valid <= !cur_is_write;
                            ch0_rd_data  <= captured_data;
                        end else begin
                            ch1_ready    <= 1'b1;
                            ch1_rd_valid <= !cur_is_write;
                            ch1_rd_data  <= captured_data;
                        end
                    end

                    if (wait_ctr == RECOVER_CYCLES - 1) begin
                        wait_ctr <= 0;
                        state    <= S_IDLE;
                    end else
                        wait_ctr <= wait_ctr + 1;
                end

                S_REFRESH: begin
                    sd_cmd      <= CMD_AUTO_REFRESH;
                    refresh_ctr <= 16'd0;
                    wait_ctr    <= 0;
                    state       <= S_REFRESH_WAIT;
                end

                S_REFRESH_WAIT: begin
                    if (wait_ctr == REFRESH_CYCLES - 1) begin
                        wait_ctr <= 0;
                        state    <= S_IDLE;
                    end else
                        wait_ctr <= wait_ctr + 1;
                end

                default: state <= S_INIT_WAIT;
            endcase
        end
    end

endmodule
