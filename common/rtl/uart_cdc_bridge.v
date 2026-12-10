// SPDX-License-Identifier: BSD-3-Clause
// uart_cdc_bridge.v
//
// Puts the UART in its own 24MHz clock domain and hands bytes to/from the
// main-clock design through two dual-clock FIFOs. This is the integration
// form of the uart_loopback_cdc_test_top.v that was proven on real hardware
// (10.1M random bytes, 0 errors at 3,000,000 baud).
//
//   rxd --> uart_rx --> [FIFO A, 24->main] --> rx_data / rx_valid   (main clk)
//   txd <-- uart_tx <-- [FIFO B, main->24] <-- tx_data / tx_send    (main clk)
//
// MAIN-DOMAIN INTERFACE (made to look like what gw_fusion_wrapper already
// expects from uart_rx / uart_tx, so the wrapper's FSM does not change):
//   rx_valid / rx_data  : a one-cycle-per-byte pulse, exactly like uart_rx's
//                         data_valid/data, except that bytes that piled up in
//                         FIFO A are delivered back-to-back (one per clock)
//                         rather than one per ~80 clocks. The wrapper's own
//                         8192-byte RX elastic FIFO captures every pulse, so
//                         it already copes with that.
//   tx_send / tx_data   : pulse tx_send for ONE cycle with tx_data to queue a
//                         byte (same as uart_tx). tx_busy goes high only when
//                         FIFO B is full, so the wrapper's existing
//                         "if (!tx_busy && !tx_send)" gate simply stalls until
//                         there is room. The wrapper may run up to 64 bytes
//                         ahead of the wire; nothing in it waits for the last
//                         byte to physically leave.
//
// STATUS (sticky; cleared by reset):
//   st_rx_ovf : a byte arrived from the PC while FIFO A had no room (lost)
//   st_tx_ovf : tx_send was pulsed while FIFO B was full (lost) -- should be
//               impossible with the wrapper's busy gating
//   st_ferr   : a UART framing error (stop bit read 0) was seen
//   st_txfull : FIFO B has been full at least once (informational)
//
// RESETS: rst_n_uart (24MHz domain, release already synchronized to
// clk_uart) and rst_n (main domain) must be asserted together, as they are
// when both derive from the board's reset button.

module uart_cdc_bridge #(
    parameter UART_CLK_FREQ = 24_000_000,
    parameter BAUD_RATE     = 3_000_000,
    parameter SAMPLE_ADJ    = 1,
    parameter FIFO_ADDR_W   = 6
) (
    input  wire       clk_uart,
    input  wire       rst_n_uart,
    input  wire       clk,
    input  wire       rst_n,

    input  wire       rxd,
    output wire       txd,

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

    // ---------------- UART RX (24MHz) ----------------
    wire [7:0] u_rx_data;
    wire       u_rx_valid, u_rx_ferr;
    uart_rx #(.CLK_FREQ(UART_CLK_FREQ), .BAUD_RATE(BAUD_RATE), .SAMPLE_ADJ(SAMPLE_ADJ)) u_rx (
        .clk(clk_uart), .rst_n(rst_n_uart), .rxd(rxd),
        .data(u_rx_data), .data_valid(u_rx_valid), .frame_err(u_rx_ferr)
    );

    // ---------------- FIFO A: 24MHz -> main ----------------
    wire       a_wfull, a_rempty;
    wire [7:0] a_rdata;
    async_fifo #(.DATA_W(8), .ADDR_W(FIFO_ADDR_W)) u_fifo_a (
        .wclk(clk_uart), .wrst_n(rst_n_uart), .winc(u_rx_valid), .wdata(u_rx_data), .wfull(a_wfull),
        .rclk(clk),      .rrst_n(rst_n),      .rinc(~a_rempty),  .rdata(a_rdata),   .rempty(a_rempty)
    );
    assign rx_valid = ~a_rempty;
    assign rx_data  = a_rdata;

    // ---------------- FIFO B: main -> 24MHz ----------------
    wire       b_wfull, b_rempty;
    wire [7:0] b_rdata;
    wire       b_rinc;
    async_fifo #(.DATA_W(8), .ADDR_W(FIFO_ADDR_W)) u_fifo_b (
        .wclk(clk),      .wrst_n(rst_n),      .winc(tx_send), .wdata(tx_data), .wfull(b_wfull),
        .rclk(clk_uart), .rrst_n(rst_n_uart), .rinc(b_rinc),  .rdata(b_rdata), .rempty(b_rempty)
    );
    assign tx_busy = b_wfull;

    // ---------------- UART TX (24MHz), fed from FIFO B ----------------
    localparam T_IDLE = 2'd0, T_WAITBUSY = 2'd1, T_WAITDONE = 2'd2;
    reg [1:0] tstate;
    reg [7:0] u_tx_data;
    reg       u_tx_send;
    wire      u_tx_busy;

    assign b_rinc = (tstate == T_IDLE) && !b_rempty;

    always @(posedge clk_uart or negedge rst_n_uart) begin
        if (!rst_n_uart) begin
            tstate <= T_IDLE; u_tx_data <= 8'd0; u_tx_send <= 1'b0;
        end else begin
            u_tx_send <= 1'b0;
            case (tstate)
                T_IDLE: if (!b_rempty) begin
                    u_tx_data <= b_rdata;
                    u_tx_send <= 1'b1;
                    tstate    <= T_WAITBUSY;
                end
                T_WAITBUSY: if (u_tx_busy)  tstate <= T_WAITDONE;
                T_WAITDONE: if (!u_tx_busy) tstate <= T_IDLE;
                default: tstate <= T_IDLE;
            endcase
        end
    end

    uart_tx #(.CLK_FREQ(UART_CLK_FREQ), .BAUD_RATE(BAUD_RATE)) u_tx (
        .clk(clk_uart), .rst_n(rst_n_uart),
        .data(u_tx_data), .send(u_tx_send), .busy(u_tx_busy), .txd(txd)
    );

    // ---------------- sticky status ----------------
    reg rx_ovf_u, ferr_u;
    always @(posedge clk_uart or negedge rst_n_uart) begin
        if (!rst_n_uart) begin
            rx_ovf_u <= 1'b0; ferr_u <= 1'b0;
        end else if (u_rx_valid) begin
            if (a_wfull)   rx_ovf_u <= 1'b1;
            if (u_rx_ferr) ferr_u   <= 1'b1;
        end
    end

    reg tx_ovf_m, txfull_m;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_ovf_m <= 1'b0; txfull_m <= 1'b0;
        end else begin
            if (tx_send && b_wfull) tx_ovf_m <= 1'b1;
            if (b_wfull)            txfull_m <= 1'b1;
        end
    end

    (* ASYNC_REG = "TRUE" *) reg [1:0] rx_ovf_sync, ferr_sync;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_ovf_sync <= 2'b00; ferr_sync <= 2'b00;
        end else begin
            rx_ovf_sync <= {rx_ovf_sync[0], rx_ovf_u};
            ferr_sync   <= {ferr_sync[0],   ferr_u};
        end
    end

    assign st_rx_ovf = rx_ovf_sync[1];
    assign st_ferr   = ferr_sync[1];
    assign st_tx_ovf = tx_ovf_m;
    assign st_txfull = txfull_m;

endmodule
