// SPDX-License-Identifier: BSD-3-Clause
// tang_tone_top.v -- Tang Console 138K bring-up: test tones through an I2S DAC on a PMOD port (Digilent Pmod I2S2, CS4344).
//
// Checks, before any decoder work: the Gowin build (device, PLLs, pins), and that the DAC plays cleanly with its MCLK on a short
// PMOD connection (on the Edge board the same DAC crackled over long jumper wires: edge_a7/README_EDGE_A7.md).
//
// Clocks: 50 MHz board clock -> pll_aud44 (22.5806 MHz, 512 x 44.1 kHz) and pll_aud48 (24.5763 MHz, 512 x 48 kHz). Each family
// has its own tone generator and I2S transmitter (common/rtl/i2s_tx_ce.v, the player's own) running at f / 512 per sample:
// BCK = 64 x Fs, MCLK = f / 2 = 256 x Fs (11.29 / 12.29 MHz), a valid CS4344 ratio; every sample frame is exactly 256 MCLK
// periods. The keys and the pin selection run on the 50 MHz clock.
//
// Keys (polarity found at power-up: hold no key while the bitstream loads):
//   key0 (S0, AA13): next test   0 1 kHz 44.1 kHz -> 1 1 kHz 48 kHz -> 2 1 kHz on / off -> 3 silence -> 4 440 Hz left / right -> 0
//   key1 (S1, AB13): PMOD pin layout A <-> B (see below)
//
// PMOD pins. The Pmod I2S2's DAC is its top row: pin 1 MCLK, 2 LRCK, 3 SCLK (BCK), 4 SDIN, 5 GND, 6 VCC; the bottom row is the ADC
// (pin 10 is the ADC's data output). Sipeed's pin files name the connector's signals IO0..IO7 without the physical order, so:
//   layout A (default): IO0 MCLK, IO2 LRCK, IO4 BCK, IO6 SDIN   (IO0 / 2 / 4 / 6 on one row, as Sipeed's dual-controller module
//                       uses them: the likely order)
//   layout B:           IO0 MCLK, IO1 LRCK, IO2 BCK, IO3 SDIN   (IO0..3 on one row)
// Pins not used by the selected layout are left floating (inputs). IO7 is never driven. The same signals go to PMOD0 and PMOD1,
// so the DAC works on either connector: plug nothing else into the other one.
module tang_tone_top #(
    parameter integer HALF_SEC_44 = 22050,     // 0.5 s in samples (simulation shortens these)
    parameter integer HALF_SEC_48 = 24000,
    parameter integer DEBOUNCE    = 1000000    // 20 ms at 50 MHz
) (
    input  wire       sys_clk,                 // 50 MHz (V22)
    input  wire       key0,
    input  wire       key1,
    inout  wire [7:0] pmod0,
    inout  wire [7:0] pmod1
);
    // ---------------- clocks ----------------
    wire clk44, clk48, lock44, lock48;
    pll_aud44 u_pll44 (.clkin(sys_clk), .clkout0(clk44), .lock(lock44));
    pll_aud48 u_pll48 (.clkin(sys_clk), .clkout0(clk48), .lock(lock48));

    // ---------------- keys and settings (50 MHz) ----------------
    reg [3:0]  por = 4'd0;
    always @(posedge sys_clk) if (!por[3]) por <= por + 4'd1;
    wire rst50_n = por[3];

    reg [1:0] k0_s = 2'b00, k1_s = 2'b00;
    always @(posedge sys_clk) begin k0_s <= {k0_s[0], key0}; k1_s <= {k1_s[0], key1}; end

    reg        idle0, idle1;                   // the level of a released key, taken just after power-up
    reg [20:0] db0, db1;
    reg        st0, st1;                       // debounced "pressed"
    reg [2:0]  mode;
    reg        layout_b;

    always @(posedge sys_clk) begin
        if (!rst50_n) begin
            idle0 <= k0_s[1]; idle1 <= k1_s[1]; db0 <= 21'd0; db1 <= 21'd0; st0 <= 1'b0; st1 <= 1'b0;
            mode <= 3'd0; layout_b <= 1'b0;
        end else begin
            if ((k0_s[1] != idle0) == st0) db0 <= 21'd0;
            else if (db0 == DEBOUNCE) begin
                db0 <= 21'd0; st0 <= ~st0;
                if (!st0) mode <= (mode == 3'd4) ? 3'd0 : mode + 3'd1;      // on the press
            end else db0 <= db0 + 21'd1;
            if ((k1_s[1] != idle1) == st1) db1 <= 21'd0;
            else if (db1 == DEBOUNCE) begin
                db1 <= 21'd0; st1 <= ~st1;
                if (!st1) layout_b <= ~layout_b;
            end else db1 <= db1 + 21'd1;
        end
    end

    // ---------------- one audio family: reset, tone, I2S, MCLK ----------------
    // 44.1 kHz family
    reg [2:0] r44 = 3'd0;                      // reset released a few clocks after the PLL locks
    always @(posedge clk44 or negedge lock44) if (!lock44) r44 <= 3'd0; else if (!r44[2]) r44 <= r44 + 3'd1;
    wire rst44_n = r44[2];
    reg [2:0] m44_a, m44_b;                    // the mode, into this clock (quasi-static)
    always @(posedge clk44) begin m44_a <= mode; m44_b <= m44_a; end
    reg ce44 = 1'b0, mclk44 = 1'b0;
    always @(posedge clk44) begin ce44 <= ~ce44; mclk44 <= ~mclk44; end
    wire [31:0] l44, rr44;
    wire        req44, bck44, lrck44, din44;
    tone_gen #(.FS(44100), .HALF_SEC(HALF_SEC_44)) u_tone44 (
        .clk(clk44), .rst_n(rst44_n), .sample_req(req44), .mode(m44_b), .left(l44), .right(rr44));
    i2s_tx_ce u_i2s44 (.clk(clk44), .rst_n(rst44_n), .ce(ce44), .left(l44), .right(rr44), .sample_req(req44),
                       .bck(bck44), .lrck(lrck44), .sdata(din44));

    // 48 kHz family
    reg [2:0] r48 = 3'd0;
    always @(posedge clk48 or negedge lock48) if (!lock48) r48 <= 3'd0; else if (!r48[2]) r48 <= r48 + 3'd1;
    wire rst48_n = r48[2];
    reg ce48 = 1'b0, mclk48 = 1'b0;
    always @(posedge clk48) begin ce48 <= ~ce48; mclk48 <= ~mclk48; end
    wire [31:0] l48, rr48;
    wire        req48, bck48, lrck48, din48;
    tone_gen #(.FS(48000), .HALF_SEC(HALF_SEC_48)) u_tone48 (
        .clk(clk48), .rst_n(rst48_n), .sample_req(req48), .mode(3'd1), .left(l48), .right(rr48));
    i2s_tx_ce u_i2s48 (.clk(clk48), .rst_n(rst48_n), .ce(ce48), .left(l48), .right(rr48), .sample_req(req48),
                       .bck(bck48), .lrck(lrck48), .sdata(din48));

    // ---------------- to the pins ----------------
    wire use48 = (mode == 3'd1);
    wire o_mclk = use48 ? mclk48 : mclk44;
    wire o_lrck = use48 ? lrck48 : lrck44;
    wire o_bck  = use48 ? bck48  : bck44;
    wire o_din  = use48 ? din48  : din44;

    wire [7:0] drv_a = {1'b0, o_din, 1'b0, o_bck, 1'b0, o_lrck, 1'b0, o_mclk};     // IO7..IO0 (positions not enabled are 0)
    wire [7:0] drv_b = {4'b0000, o_din, o_bck, o_lrck, o_mclk};
    wire [7:0] en    = layout_b ? 8'b0000_1111 : 8'b0101_0101;
    wire [7:0] val   = layout_b ? drv_b : drv_a;

    genvar i;
    generate
        for (i = 0; i < 8; i = i + 1) begin : g_pmod
            assign pmod0[i] = en[i] ? val[i] : 1'bz;
            assign pmod1[i] = en[i] ? val[i] : 1'bz;
        end
    endgenerate
endmodule
