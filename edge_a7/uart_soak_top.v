// SPDX-License-Identifier: BSD-3-Clause
// uart_soak_top.v   Edge Artix-7: PC-link soak test (echo) at 12 / 8 / 6 / 3 Mbaud, chosen with a button at run time
//
// Every byte the PC sends comes straight back. The path is the player's own: clocks_a7.v (120 MHz UART clock, 37.5 MHz main
// clock), uart_cdc_bridge.v (UART in the 120 MHz domain, dual-clock FIFOs), then a 32 KB echo FIFO in the main domain. The PC
// tool (edge_a7/uart_soak.c) sends a pseudo-random stream with at most 16 KB in flight and checks what comes back, so both
// directions run at full rate at once (harder than the player, whose uplink is light).
//
// Buttons: btn[0] centre   reset (clears the sticky error LEDs and the echo FIFO)
//          btn[2] right    next rate   12 -> 8 -> 6 -> 3 -> 12 Mbaud   (also resets)
//          btn[1] left     previous rate
// LEDs:    led[3:0]  selected rate, one-hot: 0 = 12 Mbaud, 1 = 8, 2 = 6, 3 = 3 (12 Mbaud after power-up)
//          led[4]    a received byte was lost: FIFO A of the bridge was full (should never light)
//          led[5]    UART framing error seen (a stop bit read 0: bad bit timing or a glitch)
//          led[6]    echo FIFO overflow (the PC had more than 32 KB in flight; the PC tool never does)
//          led[7]    bridge TX FIFO overflow (impossible by design)
//          led[8]    toggles every 65,536 bytes echoed (activity)
//          led[14]   main-clock heartbeat (about 1.1 Hz)
//          led[15]   held in reset
// Build: python edge_a7/build_oss_a7.py soak   (or Vivado: build_edge_a7.bat top=uart_soak_top)
module uart_soak_top #(
    parameter BTN_POLARITY   = 2,
    parameter BTN_LEARN_LOG2 = 16,
    parameter SEG_AN_OFF     = 1,
    parameter ECHO_AW        = 15,       // echo FIFO 2^15 = 32 KB
    parameter DB_LOG2        = 20,       // button lock-out after a press, 2^N clocks of 24 MHz (44 ms)
    parameter HOLD_LOG2      = 16        // reset held 2^N clocks of 24 MHz after a rate change (2.7 ms)
) (
    input  wire        clk_50mhz,
    input  wire [4:0]  btn,
    output wire [15:0] led,
    output wire [3:0]  seg_an,
    input  wire        uart_rx,
    output wire        uart_tx
);
    assign seg_an = {4{SEG_AN_OFF[0]}};

    wire clk, clk_24, clk_uart, clk_sd, clk_aud, locked;
    clocks_a7 #(.FAMILY(192), .MAIN37(1), .SD_PHASE(157.5)) u_clocks (
        .clk_50(clk_50mhz), .clk_main(clk), .clk_24(clk_24), .clk_uart(clk_uart), .clk_sd(clk_sd), .clk_aud(clk_aud), .locked(locked)
    );

    wire [4:0] bp;
    wire       btn_ready;
    btn_polarity #(.N(5), .POLARITY(BTN_POLARITY), .LEARN_LOG2(BTN_LEARN_LOG2)) u_btn (.clk(clk_24), .btn(btn), .pressed(bp), .ready(btn_ready));

    // ---------------- rate select (24 MHz domain, debounced edges) ----------------
    reg [1:0]  sel = 2'd0;
    reg [DB_LOG2-1:0] db_cnt = 0;        // lock-out after a press
    reg [2:0]  bp_prev = 3'b000;
    reg        sw_rst = 1'b0;            // reset pulse while switching
    always @(posedge clk_24) begin
        bp_prev <= bp[2:0];
        sw_rst  <= 1'b0;
        if (db_cnt != 0) db_cnt <= db_cnt - 1'b1;
        else if (btn_ready && bp[2] && !bp_prev[2]) begin sel <= sel + 2'd1; db_cnt <= {DB_LOG2{1'b1}}; sw_rst <= 1'b1; end
        else if (btn_ready && bp[1] && !bp_prev[1]) begin sel <= sel - 2'd1; db_cnt <= {DB_LOG2{1'b1}}; sw_rst <= 1'b1; end
    end

    // ---------------- resets ----------------
    reg [HOLD_LOG2-1:0] sw_hold = 0;     // keep the reset asserted after a rate change
    always @(posedge clk_24) if (sw_rst) sw_hold <= {HOLD_LOG2{1'b1}}; else if (sw_hold != 0) sw_hold <= sw_hold - 1'b1;
    wire rst_async_n = locked & btn_ready & ~bp[0] & (sw_hold == 0);
    reg [2:0] rst_m = 3'b000, rst_u = 3'b000;
    always @(posedge clk or negedge rst_async_n)      if (!rst_async_n) rst_m <= 3'b000; else rst_m <= {rst_m[1:0], 1'b1};
    always @(posedge clk_uart or negedge rst_async_n) if (!rst_async_n) rst_u <= 3'b000; else rst_u <= {rst_u[1:0], 1'b1};
    wire rst_n = rst_m[2], rst_n_uart = rst_u[2];
    // sel crosses into the main domain only while everything is held in reset (it changes before sw_hold releases)
    reg [1:0] sel_m1 = 2'd0, sel_m = 2'd0;
    always @(posedge clk) begin sel_m1 <= sel; sel_m <= sel_m1; end

    // ---------------- four bridges, one per rate; the selected one is used ----------------
    wire [7:0] rx_data [0:3];
    wire [3:0] rx_valid, tx_busy, s_rxovf, s_txovf, s_ferr, s_txfull, txd;
    wire [7:0] tx_data;
    wire       tx_go;
    genvar g;
    generate
        for (g = 0; g < 4; g = g + 1) begin : g_br
            localparam integer BAUD = (g == 0) ? 12_000_000 : (g == 1) ? 8_000_000 : (g == 2) ? 6_000_000 : 3_000_000;
            uart_cdc_bridge #(.UART_CLK_FREQ(120_000_000), .BAUD_RATE(BAUD), .SAMPLE_ADJ(1)) u_br (
                .clk_uart(clk_uart), .rst_n_uart(rst_n_uart), .clk(clk), .rst_n(rst_n),
                .rxd(uart_rx), .txd(txd[g]),
                .rx_data(rx_data[g]), .rx_valid(rx_valid[g]),
                .tx_data(tx_data), .tx_send(tx_go && sel_m == g), .tx_busy(tx_busy[g]),
                .st_rx_ovf(s_rxovf[g]), .st_tx_ovf(s_txovf[g]), .st_ferr(s_ferr[g]), .st_txfull(s_txfull[g])
            );
        end
    endgenerate
    // output mux in the UART domain (sel is stable outside reset)
    reg [1:0] sel_u1 = 2'd0, sel_u = 2'd0;
    reg       txd_r = 1'b1;
    always @(posedge clk_uart) begin sel_u1 <= sel; sel_u <= sel_u1; txd_r <= txd[sel_u]; end
    assign uart_tx = txd_r;

    // ---------------- echo FIFO (main domain, block RAM) ----------------
    reg [7:0] mem [0:(1 << ECHO_AW) - 1];
    reg [ECHO_AW:0] wp = 0, rp = 0;
    wire [ECHO_AW:0] fill = wp - rp;
    reg  [7:0] rd_q;
    reg        rd_v = 1'b0;              // rd_q holds the byte at rp - 1 (already popped)
    reg        echo_ovf = 1'b0;
    wire       in_v = rx_valid[sel_m];
    wire [7:0] in_d = rx_data[sel_m];
    assign tx_data = rd_q;
    assign tx_go   = rd_v && !tx_busy[sel_m];
    wire       pop   = (fill != 0) && (!rd_v || tx_go);
    always @(posedge clk) begin
        if (!rst_n) begin
            wp <= 0; rp <= 0; rd_v <= 1'b0; echo_ovf <= 1'b0;
        end else begin
            if (in_v) begin
                if (fill[ECHO_AW]) echo_ovf <= 1'b1;
                else begin mem[wp[ECHO_AW-1:0]] <= in_d; wp <= wp + 1'b1; end
            end
            if (pop) begin rd_q <= mem[rp[ECHO_AW-1:0]]; rp <= rp + 1'b1; rd_v <= 1'b1; end
            else if (tx_go) rd_v <= 1'b0;
        end
    end

    // ---------------- LEDs ----------------
    reg [15:0] nbytes = 0;
    reg        act = 1'b0;
    always @(posedge clk) if (!rst_n) nbytes <= 0; else if (tx_go) begin nbytes <= nbytes + 1'b1; if (nbytes == 16'hFFFF) act <= ~act; end
    reg [24:0] hb = 0;
    always @(posedge clk) hb <= hb + 1'b1;
    assign led[3:0]  = 4'b0001 << sel;
    assign led[4]    = s_rxovf[sel_m];
    assign led[5]    = s_ferr[sel_m];
    assign led[6]    = echo_ovf;
    assign led[7]    = s_txovf[sel_m];
    assign led[8]    = act;
    assign led[13:9] = 5'd0;
    assign led[14]   = hb[24];
    assign led[15]   = ~rst_n;
endmodule
