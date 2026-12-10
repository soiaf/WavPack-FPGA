// SPDX-License-Identifier: BSD-3-Clause
// tang_usb_test_top.v -- Tang Console 138K: USB full-speed link test on the USB-C port marked FPGA (for the player's
// USB link; the ULX3S US2 test, ulx3s/us2_test, on this board).
//
// The ulixxe usb_cdc core (soft PHY, CDC-ACM, Windows' built-in driver) with the us2_soak checker / generator behind it, so
// ulx3s/us2_test/us2_soak.c measures each direction and checks every byte, exactly as on the ULX3S.
//
// Wiring (Console schematic V32001B, sheet PERIPHERALS "USB Soft Device", and the SOM connectors; bank 3 is 3.3 V):
//   usb_dp  J19  USB_DX_D+  (47.5 ohm series to the connector's D+)
//   usb_dn  H19  USB_DX_D-  (47.5 ohm series to D-)
//   usb_pu  M17  USB_DP_PULL: 1.5 kohm to D+; driven high = attached as a full-speed device
//   The board also wires the lines to H17 / H18 / H20 / G20 (USB_RXDP / RXDN: comparators against a 0.2 V reference) and
//   J16 / AB16 (USB_TERM_RXDP / RXDN, 3 ohm to D+ / D-) for Gowin's high-speed soft PHY. Full speed does not use them: they are
//   declared here as plain inputs with no pull, so nothing loads the lines.
//
// Status at 115200 baud on the BL616 UART (uart_tx U15, COM "USB Serial Converter B"), every 0.1 s, from the 50 MHz clock:
//   "USB L<48 MHz PLL lock> P<pull-up on> C<configured by the PC> A<activity> I<idle> E<checker error>" CR LF
module tang_usb_test_top #(
    parameter [15:0] VENDORID  = 16'h1209,     // pid.codes
    parameter [15:0] PRODUCTID = 16'h0001      // pid.codes test PID (for testing only)
) (
    input  wire sys_clk,                       // 50 MHz (V22)
    inout  wire usb_dp,
    inout  wire usb_dn,
    output wire usb_pu,
    input  wire usb_rxdp_p, usb_rxdp_n, usb_rxdn_p, usb_rxdn_n, usb_term_p, usb_term_n,   // left alone (see above)
    output wire uart_tx                        // to the BL616
);
    wire clk, locked;
`ifdef SIM
    assign clk = sys_clk;                      // the testbench drives 48 MHz here directly
    assign locked = 1'b1;
`else
    pll_usb48 u_pll (.clkin(sys_clk), .clkout0(clk), .lock(locked));
`endif

    reg [1:0] rst_sq = 2'b00;                  // reset released two clocks after the PLL locks
    always @(posedge clk or negedge locked)
        if (!locked) rst_sq <= 2'b00;
        else         rst_sq <= {1'b1, rst_sq[1]};
    wire rst_n = rst_sq[0];

    wire [7:0] out_data, in_data;
    wire       out_valid, out_ready, in_valid, in_ready;
    wire       configured, dp_pu, tx_en, dp_tx, dn_tx, dp_rx, dn_rx;

    usb_cdc #(
        .VENDORID(VENDORID), .PRODUCTID(PRODUCTID), .CHANNELS(1),
        .IN_BULK_MAXPACKETSIZE(64), .OUT_BULK_MAXPACKETSIZE(64),
        .BIT_SAMPLES(4), .USE_APP_CLK(0), .APP_CLK_FREQ(48)
    ) u_usb_cdc (
        .clk_i(clk), .rstn_i(rst_n), .app_clk_i(1'b0),
        .out_data_o(out_data), .out_valid_o(out_valid), .out_ready_i(out_ready),
        .in_data_i(in_data), .in_valid_i(in_valid), .in_ready_o(in_ready),
        .frame_o(), .configured_o(configured),
        .dp_pu_o(dp_pu), .tx_en_o(tx_en), .dp_tx_o(dp_tx), .dn_tx_o(dn_tx), .dp_rx_i(dp_rx), .dn_rx_i(dn_rx)
    );

    assign usb_dp = tx_en ? dp_tx : 1'bz;
    assign usb_dn = tx_en ? dn_tx : 1'bz;
    assign dp_rx  = usb_dp;                    // the core's receiver samples through its own registers
    assign dn_rx  = usb_dn;
    assign usb_pu = dp_pu;                     // high: 1.5 kohm to D+ (attached); low: the resistor pulls nothing up

    wire err, act, idle;
    us2_soak_app u_app (
        .clk(clk), .rst_n(rst_n),
        .out_data(out_data), .out_valid(out_valid), .out_ready(out_ready),
        .in_data(in_data), .in_valid(in_valid), .in_ready(in_ready),
        .err_sticky(err), .activity(act), .idle(idle)
    );

    // ---------------- status line at 115200 baud, from the 50 MHz clock ----------------
    reg [2:0] s_l = 3'd0, s_p = 3'd0, s_c = 3'd0, s_a = 3'd0, s_i = 3'd0, s_e = 3'd0;
    reg       act_seen = 1'b0;                 // activity at any time in the window (it is a short pulse in the 48 MHz domain)
    reg       act_t = 1'b0;                    // toggles on each activity pulse, so the 50 MHz side can see it
    always @(posedge clk) if (act) act_t <= ~act_t;
    always @(posedge sys_clk) begin
        s_l <= {s_l[1:0], locked}; s_p <= {s_p[1:0], dp_pu}; s_c <= {s_c[1:0], configured};
        s_a <= {s_a[1:0], act_t};  s_i <= {s_i[1:0], idle};  s_e <= {s_e[1:0], err};
    end
    reg       r_l = 1'b0, r_p = 1'b0, r_c = 1'b0, r_a = 1'b0, r_i = 1'b0, r_e = 1'b0;
    reg [8:0]  h_div = 9'd0;                   // 50 MHz / 434 = 115207 baud
    reg        h_tick = 1'b0;
    always @(posedge sys_clk) begin h_tick <= (h_div == 9'd433); h_div <= (h_div == 9'd433) ? 9'd0 : h_div + 9'd1; end
    reg [22:0] h_gap = 23'd0;
    reg [4:0]  h_ch = 5'd31;                   // character index; 31 = waiting
    reg [3:0]  h_bit = 4'd0;
    reg [9:0]  h_sh = 10'h3FF;
    reg        h_tx = 1'b1;
    reg [7:0]  h_c;
    always @(*) begin
        case (h_ch)
            5'd0: h_c = "U"; 5'd1: h_c = "S"; 5'd2: h_c = "B"; 5'd3: h_c = " ";
            5'd4: h_c = "L"; 5'd5: h_c = 8'h30 + r_l; 5'd6: h_c = " ";
            5'd7: h_c = "P"; 5'd8: h_c = 8'h30 + r_p; 5'd9: h_c = " ";
            5'd10: h_c = "C"; 5'd11: h_c = 8'h30 + r_c; 5'd12: h_c = " ";
            5'd13: h_c = "A"; 5'd14: h_c = 8'h30 + r_a; 5'd15: h_c = " ";
            5'd16: h_c = "I"; 5'd17: h_c = 8'h30 + r_i; 5'd18: h_c = " ";
            5'd19: h_c = "E"; 5'd20: h_c = 8'h30 + r_e;
            5'd21: h_c = 8'h0D; default: h_c = 8'h0A;
        endcase
    end
    always @(posedge sys_clk) begin
        if (s_a[2] != s_a[1]) act_seen <= 1'b1;
        if (h_ch == 5'd31) begin
            h_gap <= h_gap + 23'd1;
            if (h_gap == 23'd5_000_000) begin
                h_gap <= 23'd0; h_ch <= 5'd0;
                r_l <= s_l[2]; r_p <= s_p[2]; r_c <= s_c[2]; r_a <= act_seen; r_i <= s_i[2]; r_e <= s_e[2];
                act_seen <= 1'b0;
            end
        end else if (h_tick) begin
            if (h_bit == 4'd0) begin h_sh <= {1'b1, h_c, 1'b0}; h_bit <= 4'd10; end
            else begin
                h_tx <= h_sh[0]; h_sh <= {1'b1, h_sh[9:1]}; h_bit <= h_bit - 4'd1;
                if (h_bit == 4'd1) h_ch <= (h_ch == 5'd22) ? 5'd31 : h_ch + 5'd1;
            end
        end
    end
    assign uart_tx = h_tx;
endmodule
