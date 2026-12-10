// SPDX-License-Identifier: BSD-3-Clause
// tang_m5_top.v -- Tang Console 138K (GW5AST-LV138PG484A): the M5 player (m5_core, term pipeline) on this board.
//
// Board layer (the rest is common/ unchanged, configured as the Edge board's Pmod build):
//   clocks   pll_main.v: 37.5 MHz main (MAIN75 = 0, default; 75 MHz with 1), 60 MHz UART clock, SDRAM chip clock (phase SD_COARSE);
//            pll_aud45.v / pll_aud49.v: the audio clocks of the two families (45.14 / 49.17 MHz), switched by clk_mux_gf (DUAL)
//   link     LINK_USB = 1 (default): USB full speed on the USB-C port marked FPGA (usb_cdc_bridge: the ulixxe core,
//            soft PHY at 48 MHz; D+ J19, D- H19, pull-up control M17), a COM port on the PC (VID 1209 PID 0001), about 0.88 MB/s
//            to the board (tang/usb_test). LINK_USB = 0: the BL616's UART (its second USB serial port, "USB Converter B"),
//            UART_BAUD from 60 MHz; the BL616 passes only 115200 / 230400 baud, too slow for the stream.
//   DDR3     BUF_DDR3 (define, build.tcl's default once the DDR3 IP is generated): the stream buffers (FIFO 1 and the
//            correction-file FIFO 2, 4 MB rings each, the host's default window) in the board's DDR3: Gowin's DDR3 IP as
//            tang/ddr3_test (both chips, 400 MHz, 100 MHz user clock, the controller refreshing by itself; board-tested there),
//            pll_ddr3_400 (tang/ddr3_test), and common/rtl/ddr_phys_bridge.v between the stream buffers' 16-bit SDRAM channels
//            and the DDR3's 256-bit bursts (a one-line read cache per channel). Without BUF_DDR3 there are no DDR3 ports.
//   SDRAM    only with SD_FIFO = 1 and no BUF_DDR3 (default 0: the stream buffer is block RAM): the optional 32 MB module on the 40-pin header (Tang SDRAM v1.2: 16-bit, 8K rows, 512 columns, 4 banks, the same geometry
//            as the ULX3S / Edge chip); pins from nand2mario's TangCore console.cst. The module has no CKE pin (tied high).
//   I2S      Pmod I2S2, layout A (IO0 MCLK, IO2 LRCK, IO4 BCK, IO6 SDIN), driven on both PMOD connectors; the DAC used here is on PMOD1.
//            MCLK = clk_aud / 2 (22.6 / 24.6 MHz); DUAL = 1: every frame is 256 x N audio clocks, both families, 6 - 192 kHz
//            (the Edge's Pmod build). 48 kHz-family rates play through the phase accumulator (not exact for this DAC yet).
//   keys     S0 (AA13) held = reset; S1 (AB13) toggles a 1 kHz test tone on the DAC (board self-test, independent of the player).
//            Polarity learned at power-up (hold no key). 1 s of 1 kHz plays at power-up.
//   no jack, no native DSD output (NATIVE = 0), no LEDs.
//   STANDALONE (define; build.tcl STANDALONE=1, the standalone player):
//            the link is the BL616's UART1 at 10 Mbit/s (our BL616 firmware, tang/player_fw, not the debugger: the BL616 builds
//            the stream from the microSD card itself), the card reader (m5_core REF = 1, common/rtl/sd_ref.v) on the card's
//            FPGA pins in SPI mode, and an 80 x 30 text screen on HDMI showing the BL616's TEXT frames (text_frames.v, and the
//            BL616 link test's dvi_tx.v / text_term.v / font8x16.v / pll_link.v).
module tang_m5_top #(
`ifdef BUF_DDR3
    parameter SD_FIFO        = 1,           // BUF_DDR3: the stream buffers in DDR3 (4 MB rings, 32 block slots, the host's default window)
`else
    parameter SD_FIFO        = 0,           // 0: compressed-stream buffer in block RAM, 64 KB + 4 block slots, the host's --bram window
                                            // (no SDRAM module: the default); 1: the optional 32 MB Tang SDRAM module on the
                                            // 40-pin header (not fitted on the test board), 32 block slots
`endif
    parameter FIFO_AW        = 16,
    parameter NS_LOG2        = SD_FIFO ? 5 : 2,
    parameter SF_AW          = 12,
`ifdef STANDALONE
    parameter LINK_USB       = 0,           // STANDALONE: the BL616 UART (our firmware's UART1 at 10 Mbit/s)
`else
    parameter LINK_USB       = 1,           // 1: the FPGA USB-C port (USB full speed); 0: the BL616 UART
`endif
    parameter RX_TIMEOUT     = LINK_USB ? 37_500_000 : 250000,   // in 37.5 MHz clocks (doubled at 75 MHz); USB: 1 s, as the
                                            // Game Bub's USB link (the PC's USB stack can pause inside a frame)
    parameter STATUS_PERIOD  = 250000,
    parameter MAIN75         = 0,           // 0: 37.5 MHz main clock (DSD up to DSD128); 1: 75 MHz (DSD256; synthesis estimated 49 MHz)
    parameter SD_CAS         = 2,           // sdram_ctrl CAS_WAIT_TOTAL: to be measured on this board
    parameter RING_AW        = 13,
    parameter START_FILL     = 4096,
    parameter SD_RING_AW     = 22,
`ifdef STANDALONE
    parameter UART_BAUD      = 10_000_000,  // our BL616 firmware's UART1 (exact from its 160 MHz clock; 6 clocks per bit here)
`else
    parameter UART_BAUD      = 2_000_000,   // the BL616 bridge's rate: 3 Mbaud does not get through it, 115200 does; 2 M is exact from 60 MHz
`endif
    parameter KEY_LEARN      = 1000000      // main clocks before the key levels are taken (13 ms at 75 MHz)
) (
    input  wire        sys_clk,             // 50 MHz
    input  wire        key0,
    input  wire        key1,
    input  wire        uart_rx,             // from the BL616
    output wire        uart_tx,             // to the BL616
    inout  wire        usb_dp,              // FPGA USB-C port: D+ (J19)
    inout  wire        usb_dn,              //                  D- (H19)
    output wire        usb_pu,              //                  1.5 kohm D+ pull-up control (M17)
    input  wire        usb_rxdp_p, usb_rxdp_n, usb_rxdn_p, usb_rxdn_n, usb_term_p, usb_term_n,   // the high-speed PHY's pins on the
                                            // same lines: plain inputs, not used at full speed
    output wire        i2s_mclk,
    output wire        i2s_lrck,
    output wire        i2s_bck,
    output wire        i2s_din,
    output wire        i2s1_mclk,           // the same four signals on PMOD1 (as the tone test, which drives both connectors)
    output wire        i2s1_lrck,
    output wire        i2s1_bck,
    output wire        i2s1_din,
    inout  wire [15:0] sdram_dq,
    output wire [12:0] sdram_addr,
    output wire [1:0]  sdram_ba,
    output wire [1:0]  sdram_dqm,
    output wire        sdram_clk,
    output wire        sdram_cs_n,
    output wire        sdram_we_n,
    output wire        sdram_ras_n,
    output wire        sdram_cas_n
`ifdef STANDALONE
    ,
    // the microSD card in SPI mode (CLK V15, CMD Y16, D0 AA15, D3 W15) and the HDMI port (DVI, as tang/bl616_link)
    output wire        sd_clk,
    output wire        sd_cmd,
    input  wire        sd_d0,
    output wire        sd_d3,
    output wire        tmds_clk_p, output wire tmds_clk_n,
    output wire [2:0]  tmds_d_p,   output wire [2:0]  tmds_d_n,
    // the two bottom USB-A ports (gamepads; usb1 = left: D+ H13, D- G13; usb2: D+ M15, D- M16; tang/gamepad_test)
    inout  wire        usb1_dp, inout wire usb1_dn,
    inout  wire        usb2_dp, inout wire usb2_dn,
    // the HDMI connector's DDC (I2C to the screen's EDID; M13 / L13, which is SCL is found at run time) and hot-plug detect (K13)
    inout  wire        ddc_a, inout wire ddc_b,
    input  wire        hdmi_hpd
`endif
`ifdef BUF_DDR3
    ,
    // DDR3, both chips (pins: tang_m5_ddr3.cst, from Sipeed's example as tang/ddr3_test)
    output wire [14:0] ddr_addr,
    output wire [2:0]  ddr_bank,
    output wire        ddr_cs,
    output wire        ddr_ras,
    output wire        ddr_cas,
    output wire        ddr_we,
    output wire        ddr_ck,
    output wire        ddr_ck_n,
    output wire        ddr_cke,
    output wire        ddr_odt,
    output wire        ddr_reset_n,
    output wire [3:0]  ddr_dm,
    inout  wire [31:0] ddr_dq,
    inout  wire [3:0]  ddr_dqs,
    inout  wire [3:0]  ddr_dqs_n
`endif
);
    localparam integer UART_CLK_FREQ = 60_000_000;
    generate
        // 6 clocks per bit is the least: enough for an exact rate at both ends (the BL616's 10 Mbit/s; uart.v samples each bit
        // at about 58 %), not for a PC's adapter with an error of a few per cent (those use 8 or more)
        if (UART_CLK_FREQ % UART_BAUD != 0 || UART_CLK_FREQ / UART_BAUD < 6) begin : g_bad_baud
            UART_BAUD_must_divide_60MHz_by_6_or_more u_error ();
        end
    endgenerate

    // ---------------- clocks ----------------
    wire clk, clk_uart, clk_sd, clk_usb, clk_aud, lock_main, lock_aud;
`ifndef NO_MAINPLL
    pll_main #(.ODIV_MAIN(MAIN75 ? 16 : 32)) u_pll_main (
        .clkin(sys_clk), .clk_main(clk), .clk_uart(clk_uart), .clk_sd(clk_sd), .clk_usb(clk_usb), .lock(lock_main));
`else
    // bring-up experiment (DEFINES=NO_MAINPLL): no main PLL; the main and UART logic run on the 50 MHz board clock
    assign clk = sys_clk; assign clk_uart = sys_clk; assign clk_sd = 1'b0; assign clk_usb = sys_clk; assign lock_main = 1'b1;
`endif
    // Audio: both families (DUAL = 1, as on the Game Bub). Two PLLs run all the time; clk_mux_gf switches between
    // them glitch-free on the player's fam_sel (0: 44.1 kHz family, 1: 48 kHz family). Every sample frame is 256 x N audio clocks
    // (N = 1 at 176.4 / 192 kHz); MCLK = clk_aud / 2, so the CS4344 sees 128 x / 256 x / 512 x LRCK, all modes it accepts.
    wire clk_a45, clk_a49, lk45, lk49, fam_sel;
    pll_aud45 u_pll_a45 (.clkin(sys_clk), .clkout0(clk_a45), .lock(lk45));
    pll_aud49 u_pll_a49 (.clkin(sys_clk), .clkout0(clk_a49), .lock(lk49));
    clk_mux_gf u_aud_mux (.clk0(clk_a45), .clk1(clk_a49), .sel(fam_sel), .clk_out(clk_aud));
    wire lock_aud_raw = lk45 & lk49;
    // The audio PLLs' LOCK can flicker after the first lock while the music plays on. Resetting the player on every flicker
    // would also reset the gamepad hosts, beep and switch the DAC to the fallback tone, so lock_aud holds once both have
    // locked: the reset, the beep and the fallback wait only for the first lock. The raw signal is still counted (STATUS diagnostics).
    // (Both VCOs run at 700 / 725 MHz: in Gowin PnR's range, 650 - 1300, but under the data sheet's 800; the likely cause.)
    // (first lock = both locked for 2^16 board clocks, 1.3 ms, without a drop)
    reg  [1:0] la_m = 2'b00; reg [16:0] la_n = 17'd0;
    always @(posedge sys_clk) begin
        la_m <= {la_m[0], lock_aud_raw};
        if (!la_n[16]) la_n <= la_m[1] ? la_n + 17'd1 : 17'd0;
    end
    assign lock_aud = la_n[16];
    wire clk_dsd = clk_aud;                 // NATIVE = 0: the native DSD domain is not used

    // ---------------- keys (main clock): S0 held = reset, S1 = test tone ----------------
    reg [1:0]  k0_s = 2'b00, k1_s = 2'b00;
    always @(posedge clk) begin k0_s <= {k0_s[0], key0}; k1_s <= {k1_s[0], key1}; end
    reg [20:0] learn = 21'd0;
    reg        keys_ready = 1'b0, idle0 = 1'b1, idle1 = 1'b1;
    always @(posedge clk) begin
        if (!keys_ready) begin
            learn <= learn + 21'd1;
            if (learn == KEY_LEARN) begin keys_ready <= 1'b1; idle0 <= k0_s[1]; idle1 <= k1_s[1]; end
        end
    end
    // Debounced: a key counts as pressed only once it has read pressed for 2^20 clocks (28 ms at 37.5 MHz).
    // (A single-clock glitch on S0, AA13, would otherwise reset the player: noise on the pin with the gamepad in use.) key0_raw is kept for the diagnostics below.
    wire key0_raw = keys_ready && (k0_s[1] != idle0);
    wire key1_raw = keys_ready && (k1_s[1] != idle1);
    reg [20:0] kd0 = 21'd0, kd1 = 21'd0;
    always @(posedge clk) begin
        kd0 <= !key0_raw ? 21'd0 : (kd0[20] ? kd0 : kd0 + 21'd1);
        kd1 <= !key1_raw ? 21'd0 : (kd1[20] ? kd1 : kd1 + 21'd1);
    end
    wire key0_down = kd0[20];
    wire key1_down = kd1[20];

    // ---------------- resets: one flip-flop drives every domain's synchroniser (as the Edge top) ----------------
    reg [1:0] lk = 2'b00;
    reg rst_async_q = 1'b0;
    always @(posedge clk) begin
        lk <= {lk[0], lock_main & lock_aud};
`ifdef STANDALONE
        // S0 resets nothing in the standalone player: the BL616 starts and stops streams itself, and S0 on this
        // board picks up noise (with the gamepad in use; and its idle level is learned once at start-up, so one bad reading
        // there would hold the player in reset). Board: card "no answer", no gamepad, clicks on an idle player - the player
        // being reset over and over. S0 is still counted (gamepad word bits 27 / 11) for the diagnostics.
        rst_async_q <= keys_ready & lk[1];
`else
        rst_async_q <= keys_ready & ~key0_down & lk[1];
`endif
    end
    wire rst_async_n = rst_async_q;
    reg [2:0] rst_m = 3'b000, rst_u = 3'b000, rst_a = 3'b000, rst_s = 3'b000;
    always @(posedge clk      or negedge rst_async_n) if (!rst_async_n) rst_m <= 3'b000; else rst_m <= {rst_m[1:0], 1'b1};
    always @(posedge clk_uart or negedge rst_async_n) if (!rst_async_n) rst_u <= 3'b000; else rst_u <= {rst_u[1:0], 1'b1};
    always @(posedge clk_aud  or negedge rst_async_n) if (!rst_async_n) rst_a <= 3'b000; else rst_a <= {rst_a[1:0], 1'b1};
`ifndef STANDALONE
    always @(posedge clk_usb  or negedge rst_async_n) if (!rst_async_n) rst_s <= 3'b000; else rst_s <= {rst_s[1:0], 1'b1};
`endif                                      // (STANDALONE: no USB, so the 48 MHz clock clocks nothing: a global clock line less)
`ifdef TOP_RST_BUFG  // needs a BUFG module: GowinSynthesis has none (use cst_exp/rst_bufg.cst instead)
    // build experiment: the main reset (about 20k flip-flops) on a global clock line instead of a long wire
    wire rst_n;
    BUFG u_rst_bufg (.I(rst_m[2]), .O(rst_n));
`else
    wire rst_n      = rst_m[2];
`endif
    wire rst_n_uart = rst_u[2];
    wire rst_n_usb  = rst_s[2];
    wire rst_aud_n  = rst_a[2];
    wire rst_dsd_n  = rst_a[2];

    // ---------------- UART bridge ----------------
    wire [7:0] br_rx_data, br_tx_data;
    wire       br_rx_valid, br_tx_send, br_tx_busy;
    wire       st_rx_ovf, st_tx_ovf, st_ferr, st_txfull;
    wire       core_txd;
`ifdef UART_HELLO
    // bring-up experiment (DEFINES=UART_HELLO): the transmit pin sends a status line at 115200 baud every 0.1 s, from the 50 MHz
    // board clock alone (no PLL, no reset), while the player runs with its transmitter disconnected:
    //   M<lock_main> A<lock_aud> R<player reset released>
    //   C / U / K <hex, 5 digits>: the main / UART / audio clock measured against the 50 MHz clock: rising edges of the clock / 8
    //                              in 0.1 s, so frequency = value x 80 Hz (37.5 MHz = 0x7270E, 60 MHz = 0xB71B0, 22.58 MHz = 0x44EA0)
    //   T<hex>: player TX line edges in the 0.1 s;  W<hex>: the shortest TX pulse in 50 MHz clocks (one bit; 2 Mbaud = 0x19)
    reg [2:0]  d_lm = 3'd0, d_la = 3'd0, d_r = 3'd0, d_tx = 3'd0;
    always @(posedge sys_clk) begin
        d_lm <= {d_lm[1:0], lock_main}; d_la <= {d_la[1:0], lock_aud}; d_r <= {d_r[1:0], rst_n}; d_tx <= {d_tx[1:0], core_txd};
    end
    reg [2:0] dv_c = 3'd0, dv_u = 3'd0, dv_k = 3'd0;  // each clock / 8 (bit 2 has a period of 8 clocks)
    always @(posedge clk)      dv_c <= dv_c + 3'd1;
    always @(posedge clk_uart) dv_u <= dv_u + 3'd1;
    always @(posedge clk_aud)  dv_k <= dv_k + 3'd1;
    reg [2:0]  s_c = 3'd0, s_u = 3'd0, s_k = 3'd0;
    always @(posedge sys_clk) begin s_c <= {s_c[1:0], dv_c[2]}; s_u <= {s_u[1:0], dv_u[2]}; s_k <= {s_k[1:0], dv_k[2]}; end
    reg [19:0] w_c = 20'd0, w_u = 20'd0, w_k = 20'd0;  // counters for the current window
    reg [15:0] w_tx = 16'd0;
    reg [7:0]  w_w = 8'hFF, w_run = 8'd0;
    reg [19:0] r_c = 20'd0, r_u = 20'd0, r_k = 20'd0;  // the last window, reported
    reg [15:0] r_tx = 16'd0;
    reg [7:0]  r_w = 8'hFF;
    reg        r_lm = 1'b0, r_la = 1'b0, r_r = 1'b0;
    reg [8:0]  h_div = 9'd0;                      // 50 MHz / 434 = 115207 baud
    reg        h_tick = 1'b0;
    always @(posedge sys_clk) begin h_tick <= (h_div == 9'd433); h_div <= (h_div == 9'd433) ? 9'd0 : h_div + 9'd1; end
    reg [22:0] h_gap = 23'd0;
    reg [5:0]  h_ch = 6'd63;                      // character index; 63 = waiting
    reg [3:0]  h_bit = 4'd0;
    reg [9:0]  h_sh = 10'h3FF;
    reg        h_tx = 1'b1;
    reg [7:0]  h_c;
    function [7:0] hexc(input [3:0] v); hexc = (v < 4'd10) ? (8'h30 + v) : (8'h37 + v); endfunction
    always @(*) begin
        case (h_ch)
            6'd0: h_c = "M";
            6'd1: h_c = 8'h30 + r_lm;
            6'd2: h_c = " ";
            6'd3: h_c = "A";
            6'd4: h_c = 8'h30 + r_la;
            6'd5: h_c = " ";
            6'd6: h_c = "R";
            6'd7: h_c = 8'h30 + r_r;
            6'd8: h_c = " ";
            6'd9: h_c = "C";
            6'd10: h_c = hexc(r_c[19:16]);
            6'd11: h_c = hexc(r_c[15:12]);
            6'd12: h_c = hexc(r_c[11:8]);
            6'd13: h_c = hexc(r_c[7:4]);
            6'd14: h_c = hexc(r_c[3:0]);
            6'd15: h_c = " ";
            6'd16: h_c = "U";
            6'd17: h_c = hexc(r_u[19:16]);
            6'd18: h_c = hexc(r_u[15:12]);
            6'd19: h_c = hexc(r_u[11:8]);
            6'd20: h_c = hexc(r_u[7:4]);
            6'd21: h_c = hexc(r_u[3:0]);
            6'd22: h_c = " ";
            6'd23: h_c = "K";
            6'd24: h_c = hexc(r_k[19:16]);
            6'd25: h_c = hexc(r_k[15:12]);
            6'd26: h_c = hexc(r_k[11:8]);
            6'd27: h_c = hexc(r_k[7:4]);
            6'd28: h_c = hexc(r_k[3:0]);
            6'd29: h_c = " ";
            6'd30: h_c = "T";
            6'd31: h_c = hexc(r_tx[15:12]);
            6'd32: h_c = hexc(r_tx[11:8]);
            6'd33: h_c = hexc(r_tx[7:4]);
            6'd34: h_c = hexc(r_tx[3:0]);
            6'd35: h_c = " ";
            6'd36: h_c = "W";
            6'd37: h_c = hexc(r_w[7:4]);
            6'd38: h_c = hexc(r_w[3:0]);
            6'd39: h_c = 8'h0D;
            6'd40: h_c = 8'h0A;
            default: h_c = 8'h0A;
        endcase
    end
    wire tx_edge = (d_tx[2] != d_tx[1]);
    always @(posedge sys_clk) begin
        if (tx_edge && w_tx != 16'hFFFF) w_tx <= w_tx + 16'd1;
        if (s_c[2] == 1'b0 && s_c[1] == 1'b1) w_c <= w_c + 20'd1;
        if (s_u[2] == 1'b0 && s_u[1] == 1'b1) w_u <= w_u + 20'd1;
        if (s_k[2] == 1'b0 && s_k[1] == 1'b1) w_k <= w_k + 20'd1;
        if (tx_edge) begin
            if (w_run != 8'd0 && w_run < w_w) w_w <= w_run;     // the first edge after a window start has an unknown run: skipped
            w_run <= 8'd1;
        end else if (w_run != 8'd0 && w_run != 8'hFF) w_run <= w_run + 8'd1;
        if (h_ch == 6'd63) begin
            h_gap <= h_gap + 23'd1;
            if (h_gap == 23'd5_000_000) begin
                h_gap <= 23'd0; h_ch <= 6'd0;
                r_tx <= w_tx; r_c <= w_c; r_u <= w_u; r_k <= w_k; r_w <= w_w;
                r_lm <= d_lm[2]; r_la <= d_la[2]; r_r <= d_r[2];
                w_tx <= 16'd0; w_c <= 20'd0; w_u <= 20'd0; w_k <= 20'd0; w_w <= 8'hFF; w_run <= 8'd0;
            end
        end else if (h_tick) begin
            if (h_bit == 4'd0) begin h_sh <= {1'b1, h_c, 1'b0}; h_bit <= 4'd10; end
            else begin
                h_tx <= h_sh[0]; h_sh <= {1'b1, h_sh[9:1]}; h_bit <= h_bit - 4'd1;
                if (h_bit == 4'd1) h_ch <= (h_ch == 6'd40) ? 6'd63 : h_ch + 6'd1;
            end
        end
    end
    assign uart_tx = h_tx;
`elsif UART_SWEEP
    // bring-up experiment (DEFINES=UART_SWEEP): which rates does the BL616 bridge pass? From the 50 MHz clock alone, the transmit
    // pin sends "BAUD <n> <rate>" + CR LF repeatedly, 0.5 s at each rate, then the next:
    //   n = 0 115200, 1 230400, 2 460800 (-0.4 %), 3 921600 (+0.5 %), 4 1000000, 5 1500000 (+1 %), 6 2000000, 7 3000000 (-2 %)
    reg [2:0]  sw_i = 3'd0;
    reg [24:0] sw_t = 25'd0;
    reg [8:0]  sw_div;
    always @(*) begin
        case (sw_i)
            3'd0: sw_div = 9'd433; 3'd1: sw_div = 9'd216; 3'd2: sw_div = 9'd108; 3'd3: sw_div = 9'd53;
            3'd4: sw_div = 9'd49;  3'd5: sw_div = 9'd32;  3'd6: sw_div = 9'd24;  default: sw_div = 9'd16;
        endcase
    end
    reg [8:0]  sw_d = 9'd0;
    reg        sw_tick = 1'b0;
    reg [4:0]  sw_ch = 5'd0;
    reg [3:0]  sw_bit = 4'd0;
    reg [9:0]  sw_sh = 10'h3FF;
    reg        sw_tx = 1'b1;
    reg [55:0] sw_rate;                            // the rate as 7 ASCII digits
    always @(*) begin
        case (sw_i)
            3'd0: sw_rate = "0115200"; 3'd1: sw_rate = "0230400"; 3'd2: sw_rate = "0460800"; 3'd3: sw_rate = "0921600";
            3'd4: sw_rate = "1000000"; 3'd5: sw_rate = "1500000"; 3'd6: sw_rate = "2000000"; default: sw_rate = "3000000";
        endcase
    end
    reg [7:0]  sw_c;
    always @(*) begin
        case (sw_ch)
            5'd0: sw_c = "B"; 5'd1: sw_c = "A"; 5'd2: sw_c = "U"; 5'd3: sw_c = "D"; 5'd4: sw_c = " ";
            5'd5: sw_c = 8'h30 + sw_i; 5'd6: sw_c = " ";
            5'd7: sw_c = sw_rate[55:48]; 5'd8: sw_c = sw_rate[47:40]; 5'd9: sw_c = sw_rate[39:32]; 5'd10: sw_c = sw_rate[31:24];
            5'd11: sw_c = sw_rate[23:16]; 5'd12: sw_c = sw_rate[15:8]; 5'd13: sw_c = sw_rate[7:0];
            5'd14: sw_c = 8'h0D; default: sw_c = 8'h0A;
        endcase
    end
    always @(posedge sys_clk) begin
        sw_tick <= (sw_d == sw_div); sw_d <= (sw_d == sw_div) ? 9'd0 : sw_d + 9'd1;
        if (sw_t == 25'd24_999_999 && sw_bit == 4'd0) begin      // 0.5 s, then the next rate (between characters)
            sw_t <= 25'd0; sw_i <= sw_i + 3'd1; sw_ch <= 5'd0; sw_d <= 9'd0;
        end else begin
            if (sw_t != 25'd24_999_999) sw_t <= sw_t + 25'd1;
            if (sw_tick) begin
                if (sw_bit == 4'd0) begin sw_sh <= {1'b1, sw_c, 1'b0}; sw_bit <= 4'd10; end
                else begin
                    sw_tx <= sw_sh[0]; sw_sh <= {1'b1, sw_sh[9:1]}; sw_bit <= sw_bit - 4'd1;
                    if (sw_bit == 4'd1) sw_ch <= (sw_ch == 5'd15) ? 5'd0 : sw_ch + 5'd1;
                end
            end
        end
    end
    assign uart_tx = sw_tx;
`else
    assign uart_tx = core_txd;
`endif
    wire usb_tx_en, usb_dp_tx, usb_dn_tx, usb_dp_pu, usb_configured;
`ifndef NO_UART
    generate
        if (LINK_USB != 0) begin : g_usb
            // the player's link: USB full speed on the FPGA USB-C port; the BL616 UART pin idles (the debug defines still use it)
            usb_cdc_bridge u_bridge (
                .clk_usb(clk_usb), .rst_n_usb(rst_n_usb), .clk(clk), .rst_n(rst_n),
                .dp_pu(usb_dp_pu), .tx_en(usb_tx_en), .dp_tx(usb_dp_tx), .dn_tx(usb_dn_tx), .dp_rx(usb_dp), .dn_rx(usb_dn),
                .configured(usb_configured),
                .rx_data(br_rx_data), .rx_valid(br_rx_valid),
                .tx_data(br_tx_data), .tx_send(br_tx_send), .tx_busy(br_tx_busy),
                .st_rx_ovf(st_rx_ovf), .st_tx_ovf(st_tx_ovf), .st_ferr(st_ferr), .st_txfull(st_txfull)
            );
            assign core_txd = 1'b1;
        end else begin : g_uart
            uart_cdc_bridge #(.UART_CLK_FREQ(UART_CLK_FREQ), .BAUD_RATE(UART_BAUD), .SAMPLE_ADJ(1)) u_bridge (
                .clk_uart(clk_uart), .rst_n_uart(rst_n_uart), .clk(clk), .rst_n(rst_n),
                .rxd(uart_rx), .txd(core_txd),
                .rx_data(br_rx_data), .rx_valid(br_rx_valid),
                .tx_data(br_tx_data), .tx_send(br_tx_send), .tx_busy(br_tx_busy),
                .st_rx_ovf(st_rx_ovf), .st_tx_ovf(st_tx_ovf), .st_ferr(st_ferr), .st_txfull(st_txfull)
            );
            assign usb_tx_en = 1'b0; assign usb_dp_tx = 1'b0; assign usb_dn_tx = 1'b0; assign usb_dp_pu = 1'b0;
            assign usb_configured = 1'b0;
        end
    endgenerate
`else
    // bring-up experiment (DEFINES=NO_UART): no UART logic, the transmit pin idles high
    assign core_txd = 1'b1; assign br_rx_data = 8'd0; assign br_rx_valid = 1'b0; assign br_tx_busy = 1'b0;
    assign st_rx_ovf = 1'b0; assign st_tx_ovf = 1'b0; assign st_ferr = 1'b0; assign st_txfull = 1'b0;
    assign usb_tx_en = 1'b0; assign usb_dp_tx = 1'b0; assign usb_dn_tx = 1'b0; assign usb_dp_pu = 1'b0; assign usb_configured = 1'b0;
`endif
    assign usb_dp = usb_tx_en ? usb_dp_tx : 1'bz;
    assign usb_dn = usb_tx_en ? usb_dn_tx : 1'bz;
    assign usb_pu = usb_dp_pu;

    // ---------------- test tone toggle (S1) and volume (CONTROL command only) ----------------
    reg [4:0] vol = 5'd5;
    wire       vol_set_ev;
    wire [4:0] vol_set_val;
    reg        tone_en = 1'b0, k1_prev = 1'b0;
    always @(posedge clk) begin
        if (!rst_n) begin vol <= 5'd5; tone_en <= 1'b0; k1_prev <= 1'b0; end
        else begin
            k1_prev <= key1_down;
`ifndef STANDALONE
            if (key1_down && !k1_prev) tone_en <= ~tone_en;
`endif                                      // (standalone: S1 does not switch the test tone on: noise
                                            //  on S1 would sound as beeps)
            if (vol_set_ev) vol <= vol_set_val;
        end
    end

    // ---------------- SDRAM ----------------
    wire        sd_req, sd_wr_en, sd_ready, sd_rd_valid;
    wire [22:0] sd_addr;
    wire [15:0] sd_wr_data, sd_rd_data;
    wire [1:0]  sd_wr_mask;
    wire        sd2_req, sd2_wr_en, sd2_ready, sd2_rd_valid;
    wire [22:0] sd2_addr;
    wire [15:0] sd2_wr_data, sd2_rd_data;
    wire [1:0]  sd2_wr_mask;
`ifdef BUF_DDR3
    // ---------------- DDR3 (BUF_DDR3): sd2 (FIFO 2) on bridge channel 0, sd (FIFO 1) on channel 1 ----------------
    // Instances outside any generate block, so the constraint files can name them: u_pll_ddr/PLL_inst (INS_LOC PLL_L[0], as
    // Sipeed's example), u_ddr3/gw3_top/u_ddr_phy_top/fclkdiv/CLKOUT (the 100 MHz user clock), the net memory_clk.
    wire         memory_clk, ddr_lock, ddr_pll_stop, clk_ddr, ddr_calib, ddr_cmd_ready, ddr_cmd_en, ddr_wr_rdy, ddr_wr_en, ddr_rd_valid;
    wire [2:0]   ddr_cmd;
    wire [28:0]  ddr_a;
    wire [255:0] ddr_wd, ddr_rd;
    wire [31:0]  ddr_wm;
    pll_ddr3_400 u_pll_ddr (.clkin(sys_clk), .init_clk(sys_clk), .reset(1'b0), .enclk0(1'b1), .enclk1(1'b1), .enclk2(ddr_pll_stop),
                            .clkout0(), .clkout1(), .clkout2(memory_clk), .lock(ddr_lock));
    DDR3_Memory_Interface_Top u_ddr3 (
        .memory_clk(memory_clk), .pll_stop(ddr_pll_stop), .clk(sys_clk), .rst_n(1'b1),
        .cmd_ready(ddr_cmd_ready), .cmd(ddr_cmd), .cmd_en(ddr_cmd_en), .addr(ddr_a),
        .wr_data_rdy(ddr_wr_rdy), .wr_data(ddr_wd), .wr_data_en(ddr_wr_en), .wr_data_end(ddr_wr_en), .wr_data_mask(ddr_wm),
        .rd_data(ddr_rd), .rd_data_valid(ddr_rd_valid), .rd_data_end(),
        .sr_req(1'b0), .ref_req(1'b0), .sr_ack(), .ref_ack(),
        .init_calib_complete(ddr_calib), .clk_out(clk_ddr), .pll_lock(ddr_lock), .burst(1'b0), .ddr_rst(),
        .O_ddr_addr(ddr_addr), .O_ddr_ba(ddr_bank), .O_ddr_cs_n(ddr_cs), .O_ddr_ras_n(ddr_ras), .O_ddr_cas_n(ddr_cas),
        .O_ddr_we_n(ddr_we), .O_ddr_clk(ddr_ck), .O_ddr_clk_n(ddr_ck_n), .O_ddr_cke(ddr_cke), .O_ddr_odt(ddr_odt),
        .O_ddr_reset_n(ddr_reset_n), .O_ddr_dqm(ddr_dm), .IO_ddr_dq(ddr_dq), .IO_ddr_dqs(ddr_dqs), .IO_ddr_dqs_n(ddr_dqs_n)
    );
    ddr_phys_bridge #(.CHAN_AW(23), .DDR_AW(29), .LINE_BITS(256)) u_ddr_bridge (
        .clk(clk), .rst_n(rst_n),
        .ch0_req(sd2_req), .ch0_wr_en(sd2_wr_en), .ch0_addr(sd2_addr), .ch0_wr_data(sd2_wr_data), .ch0_wr_mask(sd2_wr_mask),
        .ch0_ready(sd2_ready), .ch0_rd_valid(sd2_rd_valid), .ch0_rd_data(sd2_rd_data),
        .ch1_req(sd_req), .ch1_wr_en(sd_wr_en), .ch1_addr(sd_addr), .ch1_wr_data(sd_wr_data), .ch1_wr_mask(sd_wr_mask),
        .ch1_ready(sd_ready), .ch1_rd_valid(sd_rd_valid), .ch1_rd_data(sd_rd_data), .n_trans(), .n_miss(),
        .clk_ddr(clk_ddr), .calib(ddr_calib), .cmd_ready(ddr_cmd_ready), .cmd(ddr_cmd), .cmd_en(ddr_cmd_en), .addr(ddr_a),
        .wr_rdy(ddr_wr_rdy), .wr_data(ddr_wd), .wr_en(ddr_wr_en), .wr_mask(ddr_wm), .rd_data(ddr_rd), .rd_valid(ddr_rd_valid)
    );
    // the 40-pin header's SDRAM pins idle
    assign sdram_dq = 16'bz; assign sdram_addr = 13'd0; assign sdram_ba = 2'b00; assign sdram_dqm = 2'b11;
    assign sdram_cs_n = 1'b1; assign sdram_we_n = 1'b1; assign sdram_ras_n = 1'b1; assign sdram_cas_n = 1'b1;
    assign sdram_clk = 1'b0;
`else
    generate
        if (SD_FIFO != 0) begin : g_sdram
    wire        sd_cke_unused, ctl_sd_clk_unused;
    sdram_ctrl #(
        .CLK_FREQ_HZ(MAIN75 ? 75_000_000 : 37_500_000),
        .CAS_WAIT_TOTAL(SD_CAS),
        .INIT_WAIT_CYCLES(MAIN75 ? 15000 : 7500),
        .REFRESH_CYCLES(MAIN75 ? 6 : 3),
        .WORKAROUND_DQ0_INVERT_ON_READ(0)
    ) u_sdram (
        .clk(clk), .rst_n(rst_n),
        .sd_data(sdram_dq), .sd_data_o(), .sd_data_oe(), .sd_data_i(16'd0), .sd_addr(sdram_addr), .sd_dqm(sdram_dqm), .sd_ba(sdram_ba),
        .sd_cs(sdram_cs_n), .sd_we(sdram_we_n), .sd_ras(sdram_ras_n), .sd_cas(sdram_cas_n),
        .sd_cke(sd_cke_unused), .sd_clk(ctl_sd_clk_unused),
        .ch0_req(sd2_req), .ch0_wr_en(sd2_wr_en), .ch0_addr(sd2_addr), .ch0_wr_data(sd2_wr_data), .ch0_wr_mask(sd2_wr_mask),
        .ch0_ready(sd2_ready), .ch0_rd_valid(sd2_rd_valid), .ch0_rd_data(sd2_rd_data),
        .ch1_req(sd_req), .ch1_wr_en(sd_wr_en), .ch1_addr(sd_addr), .ch1_wr_data(sd_wr_data), .ch1_wr_mask(sd_wr_mask),
        .ch1_ready(sd_ready), .ch1_rd_valid(sd_rd_valid), .ch1_rd_data(sd_rd_data)
    );
    assign sdram_clk = clk_sd;
        end else begin : g_park
            // no SDRAM: the header pins stay at idle levels (data released, chip deselected)
`ifndef SDRAM_Z
            assign sdram_dq = 16'bz; assign sdram_addr = 13'd0; assign sdram_ba = 2'b00; assign sdram_dqm = 2'b11;
            assign sdram_cs_n = 1'b1; assign sdram_we_n = 1'b1; assign sdram_ras_n = 1'b1; assign sdram_cas_n = 1'b1;
            assign sdram_clk = 1'b0;
`else
            // bring-up experiment (DEFINES=SDRAM_Z): the 40-pin header pins not driven at all
            assign sdram_dq = 16'bz; assign sdram_addr = 13'bz; assign sdram_ba = 2'bz; assign sdram_dqm = 2'bz;
            assign sdram_cs_n = 1'bz; assign sdram_we_n = 1'bz; assign sdram_ras_n = 1'bz; assign sdram_cas_n = 1'bz;
            assign sdram_clk = 1'bz;
`endif
            assign sd_ready = 1'b0; assign sd_rd_valid = 1'b0; assign sd_rd_data = 16'd0;
            assign sd2_ready = 1'b0; assign sd2_rd_valid = 1'b0; assign sd2_rd_data = 16'd0;
        end
    endgenerate
`endif

    // ---------------- rate changes (DUAL): the CS4344 finds the rate from its clocks by itself ----------------
    // The player holds a track at a new rate until rate_ack_tgl follows rate_req_tgl; fam_sel has switched the clock by then.
    // The acknowledgement comes 2^20 audio clocks (about 22 ms) later, so the DAC has re-locked to the new MCLK / LRCK first.
    wire       rq_tgl;
    reg  [1:0] rq_d = 2'b00;
    reg        rq_ack = 1'b0, rq_pend = 1'b0;
    reg [19:0] rq_dly = 20'd0;
    always @(posedge clk_aud) begin
        rq_d <= {rq_d[0], rq_tgl};
        if (!rq_pend) begin
            if (rq_d[1] != rq_ack) begin rq_pend <= 1'b1; rq_dly <= 20'd0; end
        end else begin
            rq_dly <= rq_dly + 20'd1;
            if (&rq_dly) begin rq_ack <= rq_d[1]; rq_pend <= 1'b0; end
        end
    end

    // ---------------- the player ----------------
    reg mclk_q = 1'b0;
    always @(posedge clk_aud) mclk_q <= ~mclk_q;

    // ---------------- board self-test tone ----------------
    // The core's test tone (S1) only reaches the analogue jack (audio_jack), which this board does not have, so the DAC gets its own
    // tone here, the tone test's generator and I2S transmitter on the audio clock. It depends only on the audio PLL and the 50 MHz
    // board clock (not on the main clock, the resets or the keys' learning in the main domain):
    //   * 1 s of 1 kHz at power-up (the bitstream runs and the DAC path works), then the player's I2S;
    //   * S1 toggles the tone on / off at any time (when on, it replaces the player's output).
    wire core_bck, core_lrck, core_din;
    reg  [1:0]  t1_s = 2'b00;                     // S1 on the 50 MHz board clock, as in the tone test
    reg  [21:0] t_learn = 22'd0;
    reg         t_ready = 1'b0, t_idle = 1'b1, t_prev = 1'b0, t_on = 1'b0;
    reg  [19:0] t_deb = 20'd0;                    // 20 ms debounce
    always @(posedge sys_clk) begin
        t1_s <= {t1_s[0], key1};
        if (!t_ready) begin
            t_learn <= t_learn + 22'd1;
            if (t_learn == 22'd2_500_000) begin t_ready <= 1'b1; t_idle <= t1_s[1]; end   // 50 ms after configuration
        end else if (t_deb != 20'd0) begin
            t_deb <= t_deb - 20'd1;
        end else begin
            t_prev <= (t1_s[1] != t_idle);
            if ((t1_s[1] != t_idle) && !t_prev) begin t_on <= ~t_on; t_deb <= 20'd1_000_000; end
            else if ((t1_s[1] == t_idle) && t_prev) t_deb <= 20'd1_000_000;
        end
    end
    reg [2:0]  ta_r = 3'd0;
    always @(posedge clk_aud or negedge lock_aud) if (!lock_aud) ta_r <= 3'd0; else if (!ta_r[2]) ta_r <= ta_r + 3'd1;
    wire       ta_rst_n = ta_r[2];
    reg [1:0]  ta_on_s = 2'b00;
    always @(posedge clk_aud) ta_on_s <= {ta_on_s[0], t_on};
    reg [25:0] beep_n = 26'd0;                    // about 1 s of the audio clock (45.1 / 49.2 MHz)
    wire       beep = (beep_n < 26'd45_000_000);
    always @(posedge clk_aud or negedge ta_rst_n) if (!ta_rst_n) beep_n <= 26'd0; else if (beep) beep_n <= beep_n + 26'd1;
    reg [1:0]  tdc = 2'd0;                        // the tone's I2S: ce every 4th audio clock, so 1024 clocks per frame (44.1 / 48 kHz)
    reg        tce = 1'b0;
    always @(posedge clk_aud) begin tdc <= tdc + 2'd1; tce <= (tdc == 2'd3); end
    wire [31:0] tl, tr;
    wire        treq, t_bck, t_lrck, t_din;
    reg  [1:0] lm_s = 2'b00;                      // main PLL lock into the audio domain: tone pulses (0.5 s on / off) while it is low
    always @(posedge clk_aud) lm_s <= {lm_s[0], lock_main};
    tone_gen #(.FS(44100)) u_tone (.clk(clk_aud), .rst_n(ta_rst_n), .sample_req(treq), .mode(lm_s[1] ? 3'd0 : 3'd2), .left(tl), .right(tr));
    i2s_tx_ce u_ti2s (.clk(clk_aud), .rst_n(ta_rst_n), .ce(tce), .left(tl), .right(tr), .sample_req(treq),
                      .bck(t_bck), .lrck(t_lrck), .sdata(t_din));
    reg  use_tone = 1'b1;
    always @(posedge clk_aud) use_tone <= beep || ta_on_s[1];
    // Diagnostic: while the audio PLL is not locked, the DAC gets 440 Hz (1 s left, 1 s right) made from the 50 MHz
    // board clock alone: MCLK 12.5 MHz = 256 x 48.83 kHz, I2S on a clock enable every fourth 50 MHz clock.
    reg  [1:0] la_s = 2'b00;
    always @(posedge sys_clk) la_s <= {la_s[0], lock_aud};
    reg  [2:0] r50 = 3'd0;
    always @(posedge sys_clk) if (!r50[2]) r50 <= r50 + 3'd1;
    reg  [1:0] d50 = 2'd0;                        // the I2S runs at clk / 512 per sample with ce every 2nd clock on the audio
    reg  ce50 = 1'b0, m50 = 1'b0;                 // clock; here ce every 4th 50 MHz clock (12.5 MHz), MCLK = 50 / 4
    always @(posedge sys_clk) begin d50 <= d50 + 2'd1; ce50 <= (d50 == 2'd3); m50 <= d50[1]; end
    wire [31:0] fl, fr;
    wire        freq, f_bck, f_lrck, f_din;
    tone_gen #(.FS(48828)) u_tone50 (.clk(sys_clk), .rst_n(r50[2]), .sample_req(freq), .mode(3'd4), .left(fl), .right(fr));
    i2s_tx_ce u_fi2s (.clk(sys_clk), .rst_n(r50[2]), .ce(ce50), .left(fl), .right(fr), .sample_req(freq),
                      .bck(f_bck), .lrck(f_lrck), .sdata(f_din));
    wire no_aud = !la_s[1];
    assign i2s_mclk = no_aud ? m50    : mclk_q;
    assign i2s_bck  = no_aud ? f_bck  : use_tone ? t_bck  : core_bck;
    assign i2s_lrck = no_aud ? f_lrck : use_tone ? t_lrck : core_lrck;
    assign i2s_din  = no_aud ? f_din  : use_tone ? t_din  : core_din;
    assign i2s1_mclk = i2s_mclk; assign i2s1_lrck = i2s_lrck; assign i2s1_bck = i2s_bck; assign i2s1_din = i2s_din;

    wire [31:0] consumed_bytes, descs_consumed, data_crc, desc_crc, frames_ok, frames_bad, drop_seq, drop_ovf;
    wire [1:0]  state;
    wire [FIFO_AW:0] fifo_fill, fifo_free;
    wire [15:0] expected_seq;
    wire        drop_ev, bd_valid, out_valid, dec_busy, bd_ovf, sf_ovf, chunk_ev, dq_space;
    wire [7:0]  bd_flags;
    wire [31:0] bd_index, bd_crc, bd_frames, max_chunk_clks, work_clks;
    wire [12:0] chunk_bytes;
    wire [SF_AW:0] sf_count;
    wire [3:0]  jack_l, jack_r;
    wire        play_en, play_done, under_seen, play_mode, cfg_refused;
`ifdef STANDALONE
    // ---------------- gamepads on the USB-A ports (tang/gamepad_test passed on the board) ----------------
    // Two soft low-speed USB hosts on the 60 MHz UART clock with a 12 MHz clock enable (no clock line of their own); their
    // buttons go to the BL616 in every STATUS frame, and a STATUS goes at once when they change.
    wire [31:0] pads;
    wire        pads_ev;
    usb_pads #(.DIV(UART_CLK_FREQ / 12_000_000)) u_pads (
        .clk_u(clk_uart), .rst_u_n(rst_n_uart), .usb1_dp(usb1_dp), .usb1_dn(usb1_dn), .usb2_dp(usb2_dp), .usb2_dn(usb2_dn),
        .clk(clk), .rst_n(rst_n), .pads(pads), .pads_ev(pads_ev));
    // Why the player was reset (board run repeated resets of the player core with the gamepad build). Counted on
    // the board clock and never reset themselves: drops of lock_main and of lock_aud (saturating at 15), S0 pressed (debounced:
    // a real press, which resets the player) and S0 glitched (read pressed for even one clock without being held). They ride
    // in the gamepad word's unused bits: [31:28] lock_main drops, [15:12] lock_aud drops, [27] S0 pressed, [11] S0 glitched.
    reg [1:0] dm_lm = 2'b00, dm_la = 2'b00;    // (from 0: the first lock at start-up is not a drop)
    reg [3:0] n_lm = 4'd0, n_la = 4'd0;
    always @(posedge sys_clk) begin
        dm_lm <= {dm_lm[0], lock_main}; dm_la <= {dm_la[0], lock_aud_raw};
        if (dm_lm == 2'b10 && n_lm != 4'd15) n_lm <= n_lm + 4'd1;
        if (dm_la == 2'b10 && n_la != 4'd15) n_la <= n_la + 4'd1;
    end
    reg n_k = 1'b0, n_g = 1'b0;                 // (main clock: no reset)
    always @(posedge clk) begin if (key0_down) n_k <= 1'b1; if (key0_raw) n_g <= 1'b1; end
    (* ASYNC_REG = "TRUE" *) reg [7:0] rc_s1 = 8'd0, rc_s2 = 8'd0;
    always @(posedge clk) begin rc_s1 <= {n_lm, n_la}; rc_s2 <= rc_s1; end
    wire [31:0] aux_word = {rc_s2[7:4], n_k, pads[26:16], rc_s2[3:0], n_g, pads[10:0]};
    // the screen's EDID: STATUS [100:103], two bytes at a time (ddc_edid.v; capability bit 14); its flags also carry
    // the HDMI audio rate divider in use (hdmi_dec, audio clock: synchronised here)
    wire [31:0] edid_win;
    wire [1:0]  hd_div;
    (* ASYNC_REG = "TRUE" *) reg [1:0] hdv1 = 2'd0, hdv2 = 2'd0;
    always @(posedge clk) begin hdv1 <= hd_div; hdv2 <= hdv1; end
    ddc_edid #(.CLK_HZ(MAIN75 ? 75_000_000 : 37_500_000), .STEP(MAIN75 ? 4 * STATUS_PERIOD : 2 * STATUS_PERIOD)) u_edid (
        .clk(clk), .rst_n(rst_n), .ddc_a(ddc_a), .ddc_b(ddc_b), .hpd(hdmi_hpd), .hdmi_div(hdv2), .win(edid_win));
`endif
`ifndef NO_CORE
    m5_core #(.FIFO_AW(FIFO_AW), .NS_LOG2(NS_LOG2), .RX_TIMEOUT(MAIN75 ? 2 * RX_TIMEOUT : RX_TIMEOUT),
              .STATUS_PERIOD(MAIN75 ? 2 * STATUS_PERIOD : STATUS_PERIOD), .SF_AW(SF_AW),
              .FAMILY(192), .RING_AW(RING_AW), .START_FILL(START_FILL), .SD_FIFO(SD_FIFO), .SD_RING_AW(SD_RING_AW),
              .JACK_BITS(1), .NATIVE(0), .I2S_EXACT(0), .DUAL(1), .DSD256(MAIN75), .LINK_USB(LINK_USB)
`ifdef STANDALONE
              // the card reader: SPI at 9.4 MHz (main / 4) after initialising at 399 kHz (18.75 / 375 kHz at 75 MHz); 0.1 s between
              // initialisation attempts while the card fails (none in the slot, say)
              , .REF(1), .SDC_SLOW_HALF(MAIN75 ? 8'd94 : 8'd47), .SDC_FAST_HALF(8'd2), .SDC_RETRY(MAIN75 ? 32'd7500000 : 32'd3750000)
              , .AUX(1)                      // the gamepads' state in STATUS [96:99] (capability bit 11)
              , .TEXT_L1(1)                  // the HDMI text terminal takes Latin-1 and 0x02 / 0x03 (capability bit 12)
              , .AUX2(1)                     // the EDID window in STATUS [100:103] (capability bit 14)
`ifndef NO_HDMI
              , .HDMI_AUD(1)                 // HDMI audio, mode by IMAGE command 3 (capability bit 13)
`endif
`endif
              ) u_core (
        .clk(clk), .rst_n(rst_n),
        .rx_valid(br_rx_valid), .rx_data(br_rx_data),
        .tx_data(br_tx_data), .tx_send(br_tx_send), .tx_busy(br_tx_busy),
        .flags_ext5({st_txfull, lk[1], st_ferr, st_tx_ovf, st_rx_ovf}),
        .consumed_bytes(consumed_bytes), .descs_consumed(descs_consumed),
        .data_crc(data_crc), .desc_crc(desc_crc), .state(state), .fifo_fill(fifo_fill),
        .expected_seq(expected_seq), .frames_ok(frames_ok), .frames_bad(frames_bad),
        .drop_seq(drop_seq), .drop_ovf(drop_ovf), .drop_ev_o(drop_ev),
        .bd_valid(bd_valid), .out_valid(out_valid), .bd_index(bd_index), .bd_flags(bd_flags), .bd_crc(bd_crc), .bd_frames(bd_frames),
        .chunk_ev(chunk_ev), .chunk_bytes(chunk_bytes), .max_chunk_clks(max_chunk_clks), .work_clks(work_clks),
        .dec_busy(dec_busy), .fifo_free_o(fifo_free), .dq_has_space_o(dq_space),
        .sf_count(sf_count), .bd_ovf(bd_ovf), .sf_ovf(sf_ovf),
        .clk_aud(clk_aud), .rst_aud_n(rst_aud_n), .clk_dsd(clk_dsd), .rst_dsd_n(rst_dsd_n),
        .i2s_bck(core_bck), .i2s_lrck(core_lrck), .i2s_sdata(core_din),
        .vol(vol), .tone_en(tone_en), .dac_l(jack_l), .dac_r(jack_r), .vol_set_ev(vol_set_ev), .vol_set_val(vol_set_val),
        .play_en_o(play_en), .play_done_o(play_done), .under_seen_o(under_seen), .play_mode_o(play_mode), .cfg_refused_o(cfg_refused),
        .sd_req(sd_req), .sd_wr_en(sd_wr_en), .sd_addr(sd_addr), .sd_wr_data(sd_wr_data), .sd_wr_mask(sd_wr_mask),
        .sd_ready(sd_ready), .sd_rd_valid(sd_rd_valid), .sd_rd_data(sd_rd_data),
        .sd2_req(sd2_req), .sd2_wr_en(sd2_wr_en), .sd2_addr(sd2_addr), .sd2_wr_data(sd2_wr_data), .sd2_wr_mask(sd2_wr_mask),
        .sd2_ready(sd2_ready), .sd2_rd_valid(sd2_rd_valid), .sd2_rd_data(sd2_rd_data),
        .rate_req_tgl(rq_tgl), .rate_req_code(), .rate_ack_tgl(rq_ack), .fam_sel(fam_sel)
`ifdef STANDALONE
        , .sdc_sck(sd_clk), .sdc_mosi(sd_cmd), .sdc_cs(sd_d3), .sdc_miso(sd_d0)
        , .aux(aux_word), .aux_ev(pads_ev), .aux2(edid_win)
`endif
    );
`else
    // bring-up experiment (DEFINES=NO_CORE): the board layer without the player, to see whether the core's presence
    // is what stops the bitstream from running
    assign br_tx_data = 8'd0; assign br_tx_send = 1'b0;
    assign core_bck = 1'b0; assign core_lrck = 1'b0; assign core_din = 1'b0; assign fam_sel = 1'b0; assign rq_tgl = 1'b0;
    assign vol_set_ev = 1'b0; assign vol_set_val = 5'd0;
    assign sd_req = 1'b0; assign sd_wr_en = 1'b0; assign sd_addr = 23'd0; assign sd_wr_data = 16'd0; assign sd_wr_mask = 2'b11;
    assign sd2_req = 1'b0; assign sd2_wr_en = 1'b0; assign sd2_addr = 23'd0; assign sd2_wr_data = 16'd0; assign sd2_wr_mask = 2'b11;
`endif

`ifdef STANDALONE
`ifdef NO_HDMI
    // build experiment (DEFINES=NO_HDMI): no screen, two clocks fewer (should the clock lines run out)
    assign tmds_clk_p = 1'b0; assign tmds_clk_n = 1'b1; assign tmds_d_p = 3'b000; assign tmds_d_n = 3'b111;
    assign hd_div = 2'd0;
`else
    // ---------------- HDMI: the BL616's TEXT frames on an 80 x 30 screen (640 x 480), with audio ----------------
    // The 125 MHz serial clock from the PLL; the 25 MHz pixel clock divided from it by CLKDIV, so the OSER10s' PCLK / FCLK have a
    // fixed relation (HDMI audio test, board runs 5 / 6: with two PLL outputs on different clock networks, TMDS bit errors came
    // and went with the build).
    wire clk_5x, clk_pix, lock_v;
    pll_link #(.MDIV(20), .ODIV0(8)) u_pll_v (.clkin(sys_clk), .clkout0(clk_5x), .clkout1(), .lock(lock_v));          // 125 MHz
    CLKDIV u_clkdiv (.HCLKIN(clk_5x), .RESETN(lock_v), .CALIB(1'b0), .CLKOUT(clk_pix));
    defparam u_clkdiv.DIV_MODE = "5";
    wire [9:0] vx, vy;
    wire       vde, vhs, vvs, vpix;
    dvi_timing u_tim (.clk(clk_pix), .x(vx), .y(vy), .de(vde), .hs(vhs), .vs(vvs));
    reg  [2:0] vde_d = 3'd0, vhs_d = 3'b111, vvs_d = 3'b111;
    always @(posedge clk_pix) begin vde_d <= {vde_d[1:0], vde}; vhs_d <= {vhs_d[1:0], vhs}; vvs_d <= {vvs_d[1:0], vvs}; end
    wire [7:0] tch;
    wire       tch_v, tch_r;
    text_frames u_txt (.clk(clk), .rst_n(rst_n), .in_valid(br_rx_valid), .in_data(br_rx_data), .ch(tch), .ch_valid(tch_v), .ch_ready(tch_r));
    text_term u_term (.clk_w(clk), .ch(tch), .ch_valid(tch_v), .ch_ready(tch_r), .clk_pix(clk_pix), .x(vx), .y(vy), .pix(vpix));
    // the album cover (IMAGE frames): 120 x 120 shown doubled over the text at (384, 48)
    wire        cov_on;
    wire [15:0] cov;
    wire [1:0]  hmode;
    wire [6:0]  hmask;
    cover_frames #(.X0(384), .Y0(48)) u_cov (.clk(clk), .rst_n(rst_n), .in_valid(br_rx_valid), .in_data(br_rx_data),
                                            .clk_pix(clk_pix), .x(vx), .y(vy), .on(cov_on), .rgb(cov), .hmode(hmode), .hmask(hmask));
    wire [7:0] vr = cov_on ? {cov[15:11], cov[15:13]} : vpix ? 8'hF0 : 8'h10;   // light grey on dark blue
    wire [7:0] vg = cov_on ? {cov[10:5], cov[10:9]}   : vpix ? 8'hF0 : 8'h10;
    wire [7:0] vb = cov_on ? {cov[4:0], cov[4:2]}     : vpix ? 8'hF0 : 8'h40;
    // HDMI (tang/bl616_link/hdmi_tx.v; HDMI audio test PASS): the samples taken back from the I2S the DAC gets (audio
    // clock: the player or the test tone; not the 50 MHz fallback tone, which only plays while the audio PLLs have not locked)
    wire [47:0] h_lr;
    wire        h_tgl;
    wire [47:0] r_lr;
    wire        r_tgl;
    i2s_rx u_hrx (.clk(clk_aud), .bck(use_tone ? t_bck : core_bck), .lrck(use_tone ? t_lrck : core_lrck), .din(use_tone ? t_din : core_din),
                  .lr(r_lr), .tgl(r_tgl));
    // the rate halved / quartered for screens that do not take it (hdmi_dec.v; the screen's rates from the firmware)
    (* ASYNC_REG = "TRUE" *) reg [7:0] dm1 = 8'hFF, dm2 = 8'hFF;
    always @(posedge clk_aud) begin dm1 <= {fam_sel, hmask}; dm2 <= dm1; end
    hdmi_dec u_hdec (.clk(clk_aud), .fam(dm2[7]), .mask(dm2[6:0]), .in_lr(r_lr), .in_tgl(r_tgl), .out_lr(h_lr), .out_tgl(h_tgl), .div(hd_div));
    reg  [9:0] vx1 = 10'd0, vx2 = 10'd0, vx3 = 10'd0, vy1 = 10'd0, vy2 = 10'd0, vy3 = 10'd0;   // x / y with the pixel (3 clocks)
    (* ASYNC_REG = "TRUE" *) reg [1:0] hm1 = 2'd0, hm2 = 2'd0;
    reg  [1:0] hm = 2'd0;                                           // the output mode, changed in vertical blanking only
    always @(posedge clk_pix) begin
        vx1 <= vx; vx2 <= vx1; vx3 <= vx2; vy1 <= vy; vy2 <= vy1; vy3 <= vy2;
        hm1 <= hmode; hm2 <= hm1; if (vy == 10'd500) hm <= hm2;
    end
    wire [9:0] hq0, hq1, hq2;
    hdmi_tx u_hdmi (.clk(clk_pix), .hdmi_en(hm != 2'd2), .aud_en(hm == 2'd0), .x(vx3), .y(vy3), .de(vde_d[2]), .hs(vhs_d[2]), .vs(vvs_d[2]),
                    .r(vr), .g(vg), .b(vb), .aud(h_lr), .aud_tgl(h_tgl), .q0(hq0), .q1(hq1), .q2(hq2), .rate(), .cts(), .n_ovf());
    tmds_serial u_ser (.clk_pix(clk_pix), .clk_5x(clk_5x), .rst(!lock_v), .q0(hq0), .q1(hq1), .q2(hq2),
                       .tmds_clk_p(tmds_clk_p), .tmds_clk_n(tmds_clk_n), .tmds_d_p(tmds_d_p), .tmds_d_n(tmds_d_n));
`endif
`endif
endmodule
