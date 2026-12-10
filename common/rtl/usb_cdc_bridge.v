// SPDX-License-Identifier: BSD-3-Clause
// usb_cdc_bridge.v -- the player's PC link over USB full speed (soft PHY), with the same main-domain interface as
// uart_cdc_bridge.v, so m5_core does not change.
//
//   D+ / D- <--> usb_cdc (ulixxe, 48 MHz, CDC-ACM) --out--> [FIFO A, 48 -> main] --> rx_data / rx_valid   (main clk)
//                                                  <--in--- [FIFO B, main -> 48] <-- tx_data / tx_send    (main clk)
//
// The USB core and its handshakes are the board-tested ones of ulx3s/us2_test and tang/usb_test (USE_APP_CLK = 0: the byte
// ports run at 48 MHz), and the clock crossing is the async_fifo the UART bridge uses.
//   rx: FIFO A applies back-pressure (out_ready = !full), so no byte from the PC is ever dropped: USB NAKs the next packet
//       until there is room. The main side delivers one byte per clock, as stream_frame_rx takes.
//   tx: as the UART bridge: tx_send for one clock with tx_data; tx_busy = FIFO B full.
// Status: st_rx_ovf / st_ferr cannot happen here (kept at 0 for the same port list); st_tx_ovf / st_txfull as the UART bridge.
// configured: the PC has configured the device (48 MHz domain; for status only).
//
// RESETS: rst_n_usb (48 MHz domain, release synchronised to clk_usb) and rst_n (main) asserted together.
module usb_cdc_bridge #(
    parameter [15:0] VENDORID   = 16'h1209,    // pid.codes
    parameter [15:0] PRODUCTID  = 16'h0001,    // pid.codes test PID (for testing only)
    parameter        FIFO_ADDR_W = 7
) (
    input  wire       clk_usb,                 // 48 MHz
    input  wire       rst_n_usb,
    input  wire       clk,
    input  wire       rst_n,

    output wire       dp_pu,                   // D+ pull-up on (the device is attached)
    output wire       tx_en,                   // the soft PHY drives D+ / D-
    output wire       dp_tx,
    output wire       dn_tx,
    input  wire       dp_rx,
    input  wire       dn_rx,
    output wire       configured,

    output wire [7:0] rx_data,
    output wire       rx_valid,
    input  wire [7:0] tx_data,
    input  wire       tx_send,
    output wire       tx_busy,

    output wire       st_rx_ovf,
    output wire       st_tx_ovf,
    output wire       st_ferr,
    output wire       st_txfull
);
    wire [7:0] out_data, in_data;
    wire       out_valid, out_ready, in_valid, in_ready;

    usb_cdc #(
        .VENDORID(VENDORID), .PRODUCTID(PRODUCTID), .CHANNELS(1),
        .IN_BULK_MAXPACKETSIZE(64), .OUT_BULK_MAXPACKETSIZE(64),
        .BIT_SAMPLES(4), .USE_APP_CLK(0), .APP_CLK_FREQ(48)
    ) u_usb_cdc (
        .clk_i(clk_usb), .rstn_i(rst_n_usb), .app_clk_i(1'b0),
        .out_data_o(out_data), .out_valid_o(out_valid), .out_ready_i(out_ready),
        .in_data_i(in_data), .in_valid_i(in_valid), .in_ready_o(in_ready),
        .frame_o(), .configured_o(configured),
        .dp_pu_o(dp_pu), .tx_en_o(tx_en), .dp_tx_o(dp_tx), .dn_tx_o(dn_tx), .dp_rx_i(dp_rx), .dn_rx_i(dn_rx)
    );

    // ---------------- FIFO A: 48 MHz -> main ----------------
    wire       a_wfull, a_rempty;
    wire [7:0] a_rdata;
    assign out_ready = ~a_wfull;
    async_fifo #(.DATA_W(8), .ADDR_W(FIFO_ADDR_W)) u_fifo_a (
        .wclk(clk_usb), .wrst_n(rst_n_usb), .winc(out_valid & ~a_wfull), .wdata(out_data), .wfull(a_wfull),
        .rclk(clk),     .rrst_n(rst_n),     .rinc(~a_rempty),             .rdata(a_rdata),  .rempty(a_rempty)
    );
    assign rx_valid = ~a_rempty;
    assign rx_data  = a_rdata;

    // ---------------- FIFO B: main -> 48 MHz ----------------
    wire       b_wfull, b_rempty;
    wire [7:0] b_rdata;
    async_fifo #(.DATA_W(8), .ADDR_W(FIFO_ADDR_W)) u_fifo_b (
        .wclk(clk),     .wrst_n(rst_n),     .winc(tx_send),             .wdata(tx_data), .wfull(b_wfull),
        .rclk(clk_usb), .rrst_n(rst_n_usb), .rinc(in_valid & in_ready), .rdata(b_rdata), .rempty(b_rempty)
    );
    assign tx_busy  = b_wfull;
    assign in_valid = ~b_rempty;
    assign in_data  = b_rdata;

    // ---------------- sticky status (main domain) ----------------
    reg tx_ovf_m, txfull_m;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_ovf_m <= 1'b0; txfull_m <= 1'b0;
        end else begin
            if (tx_send && b_wfull) tx_ovf_m <= 1'b1;
            if (b_wfull)            txfull_m <= 1'b1;
        end
    end
    assign st_rx_ovf = 1'b0;
    assign st_ferr   = 1'b0;
    assign st_tx_ovf = tx_ovf_m;
    assign st_txfull = txfull_m;
endmodule
