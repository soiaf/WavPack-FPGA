// SPDX-License-Identifier: BSD-3-Clause
// us2_test_top.v -- ULX3S: link test over the US2 port (USB full speed run by the FPGA itself).
//
// US2 enumerates as a USB serial port (CDC-ACM; Windows 10 and later: built-in driver, a new COM port). The PC tool
// ulx3s/us2_test/us2_soak.c measures the speed each way and checks every byte (us2_soak_app.v has the commands).
// Program the board through US1 as usual (fujprog); then connect US2 too (US1 can stay connected for power).
//
// USB core: ulixxe/usb_cdc (MIT, ulx3s/us2_test/usb_cdc/), 48 MHz from pll_25_48.v, 64-byte bulk packets, the test logic in
// the same 48 MHz domain. Pins (ulx3s_v20.lpf "US2"): D+ / D- = usb_fpga_bd_dp / dn (D15 / E15, single-ended, bidirectional);
// usb_fpga_pu_dp (B12) driven high attaches the 1.5 kOhm D+ pull-up (full-speed device), left floating otherwise;
// usb_fpga_pu_dn (C12) is not driven.
//
// LEDs: led[0] USB configured by the PC (enumeration done)    led[1] toggles every 65,536 data bytes (activity)
//       led[2] a downlink test saw a wrong byte (sticky until the next downlink test)
//       led[3] waiting for a command    led[4] D+ pull-up on (attached)    led[6] PLL locked    led[7] heartbeat (~1.4 Hz)
module us2_test_top #(
    parameter [15:0] VENDORID  = 16'h1209,     // pid.codes
    parameter [15:0] PRODUCTID = 16'h0001      // pid.codes test PID (for testing only)
) (
    input  wire       clk_25mhz,
    inout  wire       usb_fpga_bd_dp,
    inout  wire       usb_fpga_bd_dn,
    inout  wire       usb_fpga_pu_dp,
    output wire [7:0] led
);
    wire clk, locked;
`ifdef SIM
    assign clk = clk_25mhz;                   // the testbench drives 48 MHz here directly
    assign locked = 1'b1;
`else
    pll_25_48 u_pll (.clki(clk_25mhz), .clk_40(), .clk_48(clk), .locked(locked));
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

    assign usb_fpga_bd_dp = tx_en ? dp_tx : 1'bz;
    assign usb_fpga_bd_dn = tx_en ? dn_tx : 1'bz;
    assign dp_rx = usb_fpga_bd_dp;             // the core's receiver samples through its own registers
    assign dn_rx = usb_fpga_bd_dn;
    assign usb_fpga_pu_dp = dp_pu ? 1'b1 : 1'bz;

    wire err, act, idle;
    us2_soak_app u_app (
        .clk(clk), .rst_n(rst_n),
        .out_data(out_data), .out_valid(out_valid), .out_ready(out_ready),
        .in_data(in_data), .in_valid(in_valid), .in_ready(in_ready),
        .err_sticky(err), .activity(act), .idle(idle)
    );

    reg [25:0] hb = 26'd0;
    always @(posedge clk) hb <= hb + 1'b1;

    assign led = {hb[25], locked, 1'b0, dp_pu, idle, err, act, configured};
endmodule
