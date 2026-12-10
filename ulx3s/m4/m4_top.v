// SPDX-License-Identifier: BSD-3-Clause
// m4_top.v -- ULX3S bitstream for milestone M4 (hardware VERIFY): the full streaming decoder.
//
// PC -> FPGA: RESET/CONFIG/CONTROL/BLOCK/DATA frames (the player's link protocol).
// FPGA -> PC: STATUS (0x81), BLOCK_DONE (0x82) and SAMPLES (0x83: the decoded output words) frames.
// Run m4_host.exe on the PC; see README_M4.md.
//
//   LEDs: 0 PLL locked            4 UART error seen (rx overflow / framing)
//         1 running (START)       5 a block finished with flags != 0 (CRC / mute / error)
//         2 decoder busy          6 sample FIFO / BD queue / UART tx overflow seen
//         3 a frame was dropped   7 end of stream seen and all blocks done
//   btn[0] = reset (active low, as on the board)
module m4_top #(
    parameter FIFO_AW        = 16,
    parameter NS_LOG2        = 2,
    parameter SF_AW          = 12,
    parameter RX_TIMEOUT     = 250000,
    parameter STATUS_PERIOD  = 250000
) (
    input  wire       clk_25mhz,
    input  wire [6:0] btn,
    output wire [7:0] led,
    input  wire       ftdi_txd,
    output wire       ftdi_rxd
);
    wire clk = clk_25mhz;
    localparam UART_CLK_FREQ = 24_000_000;
    localparam UART_BAUD     = 3_000_000;

    wire pll_clk_25_unused, clk_24, pll_clk_37p5_unused, pll_locked;
    pll_25_24_37p5 u_pll (
        .clki(clk_25mhz), .clk_25(pll_clk_25_unused), .clk_24(clk_24),
        .clk_37p5(pll_clk_37p5_unused), .locked(pll_locked)
    );
    wire rst_async_n = btn[0] & pll_locked;
    reg [2:0] rst_m = 3'b000;
    always @(posedge clk or negedge rst_async_n) begin
        if (!rst_async_n) rst_m <= 3'b000; else rst_m <= {rst_m[1:0], 1'b1};
    end
    wire rst_n = rst_m[2];
    reg [2:0] rst_24 = 3'b000;
    always @(posedge clk_24 or negedge rst_async_n) begin
        if (!rst_async_n) rst_24 <= 3'b000; else rst_24 <= {rst_24[1:0], 1'b1};
    end
    wire rst_n_24 = rst_24[2];

    wire [7:0] br_rx_data, br_tx_data;
    wire       br_rx_valid, br_tx_send, br_tx_busy;
    wire       st_rx_ovf, st_tx_ovf, st_ferr, st_txfull;
    uart_cdc_bridge #(.UART_CLK_FREQ(UART_CLK_FREQ), .BAUD_RATE(UART_BAUD), .SAMPLE_ADJ(1)) u_bridge (
        .clk_uart(clk_24), .rst_n_uart(rst_n_24), .clk(clk), .rst_n(rst_n),
        .rxd(ftdi_txd), .txd(ftdi_rxd),
        .rx_data(br_rx_data), .rx_valid(br_rx_valid),
        .tx_data(br_tx_data), .tx_send(br_tx_send), .tx_busy(br_tx_busy),
        .st_rx_ovf(st_rx_ovf), .st_tx_ovf(st_tx_ovf), .st_ferr(st_ferr), .st_txfull(st_txfull)
    );

    wire [31:0] consumed_bytes, descs_consumed, data_crc, desc_crc, frames_ok, frames_bad, drop_seq, drop_ovf;
    wire [1:0]  state;
    wire [FIFO_AW:0] fifo_fill, fifo_free;
    wire [15:0] expected_seq;
    wire        drop_ev, bd_valid, out_valid, dec_busy, bd_ovf, sf_ovf;
    wire [7:0]  bd_flags;
    wire [31:0] bd_index, bd_crc, bd_frames, max_chunk_clks;
    wire        chunk_ev, dq_space;
    wire [12:0] chunk_bytes;
    wire [SF_AW:0] sf_count;

    m4_core #(.FIFO_AW(FIFO_AW), .NS_LOG2(NS_LOG2), .RX_TIMEOUT(RX_TIMEOUT), .STATUS_PERIOD(STATUS_PERIOD), .SF_AW(SF_AW)) u_core (
        .clk(clk), .rst_n(rst_n),
        .rx_valid(br_rx_valid), .rx_data(br_rx_data),
        .tx_data(br_tx_data), .tx_send(br_tx_send), .tx_busy(br_tx_busy),
        .flags_ext5({st_txfull, pll_locked, st_ferr, st_tx_ovf, st_rx_ovf}),
        .consumed_bytes(consumed_bytes), .descs_consumed(descs_consumed),
        .data_crc(data_crc), .desc_crc(desc_crc), .state(state), .fifo_fill(fifo_fill),
        .expected_seq(expected_seq), .frames_ok(frames_ok), .frames_bad(frames_bad),
        .drop_seq(drop_seq), .drop_ovf(drop_ovf), .drop_ev_o(drop_ev),
        .bd_valid(bd_valid), .out_valid(out_valid), .bd_index(bd_index), .bd_flags(bd_flags), .bd_crc(bd_crc), .bd_frames(bd_frames),
        .chunk_ev(chunk_ev), .chunk_bytes(chunk_bytes), .max_chunk_clks(max_chunk_clks),
        .dec_busy(dec_busy), .fifo_free_o(fifo_free), .dq_has_space_o(dq_space),
        .sf_count(sf_count), .bd_ovf(bd_ovf), .sf_ovf(sf_ovf)
    );

    reg dropped_seen, bd_bad_seen, ovf_seen;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin dropped_seen <= 1'b0; bd_bad_seen <= 1'b0; ovf_seen <= 1'b0; end
        else begin
            if (drop_ev) dropped_seen <= 1'b1;
            if (bd_valid && bd_flags != 8'd0) bd_bad_seen <= 1'b1;
            if (bd_ovf | sf_ovf | st_tx_ovf) ovf_seen <= 1'b1;
        end
    end
    assign led[0] = pll_locked;
    assign led[1] = (state == 2'd1) || (state == 2'd3);
    assign led[2] = dec_busy;
    assign led[3] = dropped_seen;
    assign led[4] = st_rx_ovf | st_ferr;
    assign led[5] = bd_bad_seen;
    assign led[6] = ovf_seen;
    assign led[7] = (state == 2'd3) && !dec_busy && (fifo_fill == 0);
endmodule
