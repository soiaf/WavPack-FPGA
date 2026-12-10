// SPDX-License-Identifier: BSD-3-Clause
// clocks_a7.v   Edge Artix-7 (XC7A100T / XC7A35T): every clock of the M5 design from the board's 50 MHz oscillator
//
// Same frequency plan as the ULX3S build (reference 11.1), made with two MMCME2_BASE instead of two ECP5 EHXPLLL:
//
//   MMCM 0: 50 MHz x 12 / 1 = VCO 600 MHz (all outputs exact, integer dividers)
//     CLKOUT0 /16 = 37.5 MHz   main clock (MAIN37 = 1; MAIN37 = 2: /8 = 75 MHz, with the SDRAM chip clock /8 too)
//     CLKOUT1 /25 = 24.0 MHz   button clock (btn_polarity)
//     CLKOUT2 /16 = 37.5 MHz   SDRAM chip clock, static phase SD_PHASE degrees (to the pin through an ODDR in edge_a7_top.v)
//                  (MAIN37 = 0: /24 = 25 MHz, default 180 degrees = the inverted clock the ULX3S 25 MHz build uses)
//     CLKOUT3 /24 = 25.0 MHz   main clock of the 25 MHz fallback (MAIN37 = 0)
//     CLKOUT4 /5  = 120.0 MHz  fast UART clock: an exact 10 / 15 / 20 / 40 clocks per bit at 12 / 8 / 6 / 3 Mbaud (the FT2232H's
//                  exact rates), used by edge_a7_top.v for the PC link
//
//   MMCM 1: audio master clock, identical frequencies to pll_audio_fam.v so m5_play / audio_sink5 (F_AUD, C_FIX) are unchanged
//     FAMILY 192: 50 / 3 x 59 = VCO 983.333 MHz, /20 = 49.166667 MHz   (any rate 6..192 kHz; the default)
//     FAMILY  44: 50 / 1 x 14 = VCO 700.000 MHz, /31 = 22.580645 MHz
//     FAMILY  48: 50 / 2 x 29 = VCO 725.000 MHz, /59 = 12.288136 MHz
//   MMCM 2: native DSD bit clock domain: 50 / 1 x 14 = VCO 700 MHz, /31 = 22.580645 MHz (FAMILY 44's setting; 64 ppm above
//     22.5792). DSD64 / DSD128 / DSD256 bit clocks are /8, /4, /2 of it (dsd_sink.v): exact divisions, jitter-free edges.
//     FAMILY  96: not provided. On the ECP5 it only existed to ease timing; its 24.579832 MHz is not reachable from 50 MHz with
//                 the MMCM's integer limits, and the Artix-7 meets 49.17 MHz easily. Use FAMILY 192.
//
// SD_PHASE: 157.5 degrees = 11.67 ns at 37.5 MHz, the centre of the window measured on the Edge board (sweep built with
// the openXC7 flow): pass from 3.75 ns to 19.79 ns (points 18..94 of 128), 16.0 ns wide, almost exactly the ULX3S's 2.7..18.8 ns
// (reference 15.2). Legal steps at /16 are 2.8125 degrees. Re-measure with edge_a7/sdram_sweep_top.v if the board or the
// toolchain changes (the open flow keeps the SDRAM registers in the fabric, so their delay can differ slightly between builds).
// At 75 MHz (MAIN37 = 2, sweep): read capture 3 clocks (sdram_ctrl CAS_WAIT_TOTAL), window 7.3 ns .. 0.4 ns into the next
// period (6.9 ns, centre about 284 degrees). The build uses 292.5 degrees (10.83 ns, about 3 ns margin each side) rather than the
// centre: openXC7 leaves the MMCM power register (DRP 0x28) clear, and with it clear only phases whose PHASE_MUX is 0 or 4
// work (multiples of 4 steps; 157.5 at 37.5 MHz is one too). The sweep writes the register itself, so it measures every step.
//
// `locked` = both MMCMs locked. Outputs go through BUFGs.
module clocks_a7 #(
    parameter integer FAMILY   = 192,
    parameter integer MAIN37   = 1,
    parameter real    SD_PHASE = 157.5
) (
    input  wire clk_50,
    output wire clk_main,     // 37.5 MHz (MAIN37=1) or 25 MHz (MAIN37=0)
    output wire clk_24,
    output wire clk_uart,     // 120 MHz
    output wire clk_sd,       // SDRAM chip clock source (same frequency as clk_main, phase SD_PHASE)
    output wire clk_aud,
    output wire clk_dsd,      // 22.58 MHz, native DSD (MMCM 2)
    output wire locked
);
    // ---------------- MMCM 0: main, UART, SDRAM ----------------
    wire fb0, c0_37, c0_24, c0_sd, c0_25, c0_120, lk0;
    MMCME2_BASE #(
        .BANDWIDTH("OPTIMIZED"),
        .CLKIN1_PERIOD(20.000),
        .DIVCLK_DIVIDE(1),
        .CLKFBOUT_MULT_F(12.000),
        .CLKFBOUT_PHASE(0.0),
        .CLKOUT0_DIVIDE_F(MAIN37 == 2 ? 8.000 : 16.000),
        .CLKOUT0_PHASE(0.0),
        .CLKOUT1_DIVIDE(25),
        .CLKOUT1_PHASE(0.0),
        .CLKOUT2_DIVIDE(MAIN37 == 2 ? 8 : MAIN37 ? 16 : 24),
        .CLKOUT2_PHASE(SD_PHASE),
        .CLKOUT3_DIVIDE(24),
        .CLKOUT3_PHASE(0.0),
        .CLKOUT4_DIVIDE(5),
        .CLKOUT4_PHASE(0.0),
        .STARTUP_WAIT("FALSE")
    ) u_mmcm0 (
        .CLKIN1(clk_50), .CLKFBIN(fb0), .CLKFBOUT(fb0), .CLKFBOUTB(),
        .CLKOUT0(c0_37), .CLKOUT0B(), .CLKOUT1(c0_24), .CLKOUT1B(), .CLKOUT2(c0_sd), .CLKOUT2B(),
        .CLKOUT3(c0_25), .CLKOUT3B(), .CLKOUT4(c0_120), .CLKOUT5(), .CLKOUT6(),
        .LOCKED(lk0), .PWRDWN(1'b0), .RST(1'b0)
    );
    BUFG u_bg_main (.I(MAIN37 ? c0_37 : c0_25), .O(clk_main));
    BUFG u_bg_24   (.I(c0_24), .O(clk_24));
    BUFG u_bg_sd   (.I(c0_sd), .O(clk_sd));
    BUFG u_bg_uart (.I(c0_120), .O(clk_uart));

    // ---------------- MMCM 1: audio master clock ----------------
    localparam integer A_D = (FAMILY == 192) ? 3  : (FAMILY == 48) ? 2  : 1;
    localparam real    A_M = (FAMILY == 192) ? 59.0 : (FAMILY == 48) ? 29.0 : 14.0;
    localparam real    A_O = (FAMILY == 192) ? 20.0 : (FAMILY == 48) ? 59.0 : 31.0;
    generate
        if (FAMILY != 192 && FAMILY != 44 && FAMILY != 48) begin : g_bad_family
            // deliberate elaboration error: FAMILY 96 (or any other value) has no clock plan on this board
            FAMILY_must_be_192_44_or_48_on_Artix7 u_error ();
        end
    endgenerate
    wire fb1, c1_aud, lk1;
    MMCME2_BASE #(
        .BANDWIDTH("OPTIMIZED"),
        .CLKIN1_PERIOD(20.000),
        .DIVCLK_DIVIDE(A_D),
        .CLKFBOUT_MULT_F(A_M),
        .CLKFBOUT_PHASE(0.0),
        .CLKOUT0_DIVIDE_F(A_O),
        .CLKOUT0_PHASE(0.0),
        .STARTUP_WAIT("FALSE")
    ) u_mmcm1 (
        .CLKIN1(clk_50), .CLKFBIN(fb1), .CLKFBOUT(fb1), .CLKFBOUTB(),
        .CLKOUT0(c1_aud), .CLKOUT0B(), .CLKOUT1(), .CLKOUT1B(), .CLKOUT2(), .CLKOUT2B(),
        .CLKOUT3(), .CLKOUT3B(), .CLKOUT4(), .CLKOUT5(), .CLKOUT6(),
        .LOCKED(lk1), .PWRDWN(1'b0), .RST(1'b0)
    );
    BUFG u_bg_aud (.I(c1_aud), .O(clk_aud));

    // ---------------- MMCM 2: native DSD ----------------
    wire fb2, c2_dsd, lk2;
    MMCME2_BASE #(
        .BANDWIDTH("OPTIMIZED"),
        .CLKIN1_PERIOD(20.000),
        .DIVCLK_DIVIDE(1),
        .CLKFBOUT_MULT_F(14.0),
        .CLKFBOUT_PHASE(0.0),
        .CLKOUT0_DIVIDE_F(31.0),
        .CLKOUT0_PHASE(0.0),
        .STARTUP_WAIT("FALSE")
    ) u_mmcm2 (
        .CLKIN1(clk_50), .CLKFBIN(fb2), .CLKFBOUT(fb2), .CLKFBOUTB(),
        .CLKOUT0(c2_dsd), .CLKOUT0B(), .CLKOUT1(), .CLKOUT1B(), .CLKOUT2(), .CLKOUT2B(),
        .CLKOUT3(), .CLKOUT3B(), .CLKOUT4(), .CLKOUT5(), .CLKOUT6(),
        .LOCKED(lk2), .PWRDWN(1'b0), .RST(1'b0)
    );
    BUFG u_bg_dsd (.I(c2_dsd), .O(clk_dsd));

    assign locked = lk0 & lk1 & lk2;
endmodule
