// SPDX-License-Identifier: BSD-3-Clause
// ddc_edid.v -- the HDMI screen's EDID over DDC (I2C, address 0x50), for the Tang standalone player. BSD, like common/.
// Reads the first 256 bytes (the base block and the first extension, where the CEA-861 block with the audio formats lives) after
// configuration, whenever hot-plug detect rises, and again every 2 s while a read fails. The bytes go to the BL616 two at a time
// in STATUS [100:103] (m5_core AUX2, capability bit 14): the window steps through the 128 byte pairs, one step every STEP clocks
// (twice the STATUS period, so every pair is seen), about 1.7 s for all of them.
//   win = {flags[7:0], byte index[7:0] (even), edid[index], edid[index + 1]}
//   flags: [7] the 256 bytes are valid  [6] hot-plug detect  [5] the DDC pins were swapped (see below)  [4:3] hdmi_div (the
//          HDMI audio rate divider in use, passed through: 0 none, 1 / 2, 2 / 4)  [2:0] read generation (+1 per good read)
// The board's DDC pins are M13 and L13 (schematic 32001B), but which is SCL and which SDA is not written down anywhere we could
// read; so the first try uses ddc_a as SCL, and if the EEPROM does not acknowledge its address, the next tries use ddc_b. Both
// pins are open drain (driven low or released; the board / the screen pull them up). The bus runs at about 80 kHz, clock
// stretching allowed.
module ddc_edid #(
    parameter CLK_HZ = 37_500_000,
    parameter STEP   = 500_000,            // clocks per window step
    parameter T_START = CLK_HZ / 4,        // first read after configuration / hot plug
    parameter T_2S   = CLK_HZ * 2          // retry after a failed read
) (
    input  wire        clk,
    input  wire        rst_n,
    inout  wire        ddc_a,
    inout  wire        ddc_b,
    input  wire        hpd,                // hot-plug detect (asynchronous)
    input  wire [1:0]  hdmi_div,           // (quasi-static) shown in the flags
    output reg  [31:0] win = 32'd0
);
    localparam integer QT = CLK_HZ / 320_000;               // a quarter of an I2C bit

    // ---------------- pins ----------------
    reg  scl_o = 1'b1, sda_o = 1'b1, swap = 1'b0;            // 1 = released
    wire a_o = swap ? sda_o : scl_o, b_o = swap ? scl_o : sda_o;
    assign ddc_a = a_o ? 1'bz : 1'b0;
    assign ddc_b = b_o ? 1'bz : 1'b0;
    (* ASYNC_REG = "TRUE" *) reg [1:0] a_s = 2'b11, b_s = 2'b11, h_s = 2'b00;
    always @(posedge clk) begin a_s <= {a_s[0], ddc_a}; b_s <= {b_s[0], ddc_b}; h_s <= {h_s[0], hpd}; end
    wire scl_i = swap ? b_s[1] : a_s[1];
    wire sda_i = swap ? a_s[1] : b_s[1];

    // ---------------- the bit engine: one command at a time ----------------
    reg        go = 1'b0;
    reg  [2:0] go_cmd = 3'd0;
    reg  [7:0] go_dat = 8'd0;
    reg        go_ack = 1'b0;
    localparam C_START = 3'd1, C_STOP = 3'd2, C_WR = 3'd3, C_RD = 3'd4, C_CLEAR = 3'd5;
    reg  [2:0]  cmd = 3'd0;               // 0 idle
    reg  [7:0]  cdat = 8'd0;              // byte to write / byte read
    reg         cack = 1'b0;              // write: the slave's ACK (1 = acknowledged); read: send ACK (1) or NACK (0)
    reg  [3:0]  bit_n = 4'd0;             // bit (0..8; 9 = the ACK bit)
    reg  [1:0]  ph = 2'd0;
    reg  [15:0] qc = 16'd0;
    wire        q = (qc == QT - 1);
    reg  [7:0]  sh = 8'd0;
    wire        busy = (cmd != 3'd0);
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin cmd <= 3'd0; scl_o <= 1'b1; sda_o <= 1'b1; qc <= 16'd0; ph <= 2'd0; bit_n <= 4'd0; end
        else if (cmd != 3'd0) begin
            // a quarter-bit step; a released SCL that is still low (stretching) holds the step
            if (!q) qc <= qc + 16'd1;
            else if (!(scl_o && !scl_i)) begin
                qc <= 16'd0; ph <= ph + 2'd1;
                case (cmd)
                C_START: case (ph)                        // SDA, SCL high -> SDA low -> SCL low
                    2'd0: begin sda_o <= 1'b1; end
                    2'd1: begin scl_o <= 1'b1; end
                    2'd2: begin sda_o <= 1'b0; end
                    2'd3: begin scl_o <= 1'b0; cmd <= 3'd0; end
                    endcase
                C_STOP: case (ph)                         // SDA low, SCL high, SDA high
                    2'd0: begin scl_o <= 1'b0; sda_o <= 1'b0; end
                    2'd1: begin scl_o <= 1'b1; end
                    2'd2: begin sda_o <= 1'b1; end
                    2'd3: begin cmd <= 3'd0; end
                    endcase
                C_CLEAR: case (ph)                        // nine clocks with SDA released (frees a slave stuck mid-byte)
                    2'd0: begin scl_o <= 1'b0; sda_o <= 1'b1; end
                    2'd1: begin scl_o <= 1'b1; end
                    2'd2: ;
                    2'd3: begin scl_o <= 1'b0; bit_n <= bit_n + 4'd1; if (bit_n == 4'd8) begin bit_n <= 4'd0; cmd <= 3'd0; end end
                    endcase
                default: case (ph)                        // C_WR / C_RD: 8 data bits and the ACK bit, MSB first
                    2'd0: begin
                        scl_o <= 1'b0;
                        if (bit_n < 4'd8) sda_o <= (cmd == C_WR) ? sh[7] : 1'b1;
                        else              sda_o <= (cmd == C_WR) ? 1'b1 : !cack;
                    end
                    2'd1: scl_o <= 1'b1;
                    2'd2: begin
                        if (bit_n < 4'd8) sh <= {sh[6:0], (cmd == C_WR) ? 1'b0 : sda_i};
                        else if (cmd == C_WR) cack <= !sda_i;
                    end
                    2'd3: begin
                        scl_o <= 1'b0;
                        if (bit_n == 4'd8) begin bit_n <= 4'd0; cmd <= 3'd0; if (cmd == C_RD) cdat <= sh; sda_o <= 1'b1; end
                        else bit_n <= bit_n + 4'd1;
                    end
                    endcase
                endcase
            end
        end else begin
            qc <= 16'd0; ph <= 2'd0;
            if (go) begin cmd <= go_cmd; sh <= go_dat; cack <= go_ack; bit_n <= 4'd0; end
        end
    end

    // ---------------- the read ----------------
    localparam S_WAIT = 4'd0, S_CLR = 4'd1, S_ST = 4'd2, S_AW = 4'd3, S_OFF = 4'd4, S_RS = 4'd5, S_AR = 4'd6, S_RD = 4'd7,
               S_SP = 4'd8, S_DONE = 4'd9, S_FAIL = 4'd10;
    reg  [3:0]  st = S_WAIT;
    reg         issued = 1'b0;            // the current state's command has gone to the engine
    reg  [31:0] tmr = 32'd0;
    reg  [31:0] when = T_START;           // start the next read when tmr reaches it
    reg         ok = 1'b0, tried_b = 1'b0;
    reg  [2:0]  gen = 3'd0;
    reg  [7:0]  n = 8'd0;                 // bytes read
    reg  [7:0]  lo = 8'd0;
    reg  [15:0] ram [0:127];
    reg         we = 1'b0;
    reg  [6:0]  wa = 7'd0;
    reg  [15:0] wd = 16'd0;
    always @(posedge clk) if (we) ram[wa] <= wd;
    reg         h_d = 1'b0;
    // a state's command: issue it once, then wait for the engine
    task issue(input [2:0] c, input [7:0] d, input a); begin go <= 1'b1; go_cmd <= c; go_dat <= d; go_ack <= a; issued <= 1'b1; end endtask
    wire step_done = issued && !go && !busy;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin st <= S_WAIT; go <= 1'b0; issued <= 1'b0; tmr <= 32'd0; when <= T_START; ok <= 1'b0; tried_b <= 1'b0;
                          swap <= 1'b0; n <= 8'd0; h_d <= 1'b0; end
        else begin
            go <= 1'b0; we <= 1'b0;
            tmr <= tmr + 32'd1;
            h_d <= h_s[1];
            if (h_s[1] && !h_d && st == S_WAIT) begin tmr <= 32'd0; when <= T_START; end   // a screen plugged in: read in 0.25 s
            case (st)
            S_WAIT:  if (tmr >= when && when != 32'hFFFFFFFF) begin st <= S_CLR; issued <= 1'b0; end
            S_CLR:   if (!issued) issue(C_CLEAR, 8'd0, 1'b0); else if (step_done) begin issued <= 1'b0; st <= S_ST; end
            S_ST:    if (!issued) issue(C_START, 8'd0, 1'b0); else if (step_done) begin issued <= 1'b0; st <= S_AW; end
            S_AW:    if (!issued) issue(C_WR, 8'hA0, 1'b0);
                     else if (step_done) begin
                         issued <= 1'b0;
                         if (cack) st <= S_OFF;
                         else if (!tried_b) begin tried_b <= 1'b1; swap <= ~swap; st <= S_SP; end   // the other pin order
                         else st <= S_FAIL;
                     end
            S_OFF:   if (!issued) issue(C_WR, 8'h00, 1'b0); else if (step_done) begin issued <= 1'b0; st <= cack ? S_RS : S_FAIL; end
            S_RS:    if (!issued) issue(C_START, 8'd0, 1'b0); else if (step_done) begin issued <= 1'b0; st <= S_AR; end   // repeated START
            S_AR:    if (!issued) issue(C_WR, 8'hA1, 1'b0); else if (step_done) begin issued <= 1'b0; n <= 8'd0; st <= cack ? S_RD : S_FAIL; end
            S_RD:    if (!issued) issue(C_RD, 8'd0, n != 8'd255);
                     else if (step_done) begin
                         issued <= 1'b0;
                         if (!n[0]) lo <= cdat; else begin we <= 1'b1; wa <= n[7:1]; wd <= {lo, cdat}; end
                         n <= n + 8'd1;
                         if (n == 8'd255) st <= S_DONE;
                     end
            S_DONE:  if (!issued) issue(C_STOP, 8'd0, 1'b0);
                     else if (step_done) begin issued <= 1'b0; ok <= 1'b1; gen <= gen + 3'd1; tried_b <= 1'b0; tmr <= 32'd0; when <= 32'hFFFFFFFF; st <= S_WAIT; end
            S_SP:    if (!issued) issue(C_STOP, 8'd0, 1'b0); else if (step_done) begin issued <= 1'b0; st <= S_CLR; end   // then again, swapped
            S_FAIL:  if (!issued) issue(C_STOP, 8'd0, 1'b0);
                     else if (step_done) begin issued <= 1'b0; ok <= 1'b0; tried_b <= 1'b0; tmr <= 32'd0; when <= T_2S; st <= S_WAIT; end
            default: st <= S_WAIT;
            endcase
            // a screen unplugged: the bytes are no longer its
            if (!h_s[1] && h_d) ok <= 1'b0;
        end
    end

    // ---------------- the window for STATUS ----------------
    reg  [6:0]  wi = 7'd0;
    reg  [31:0] wt = 32'd0;
    reg  [15:0] rd = 16'd0;
    reg  [6:0]  wi_d = 7'd0;
    always @(posedge clk) begin
        rd <= ram[wi]; wi_d <= wi;
        if (wt >= STEP - 1) begin wt <= 32'd0; wi <= wi + 7'd1; end else wt <= wt + 32'd1;
        win <= {ok, h_s[1], swap, hdmi_div, gen, wi_d, 1'b0, rd};
    end
endmodule
