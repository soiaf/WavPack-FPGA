// SPDX-License-Identifier: BSD-3-Clause
// uart.v
//
// Simple 8N1 UART transmitter and receiver, parameterized by clock
// frequency and baud rate. Targeting the ULX3S's onboard 25MHz oscillator
// and the FTDI FT231XS's USB-serial link (pins ftdi_rxd/ftdi_txd per the
// board's own constraint file).
//
// Default baud rate is 1,000,000 (25MHz / 25 = exact, no rounding error)
// for straightforward first bring-up; 2,500,000 (25MHz/10, also exact)
// is a reasonable next step once the link is confirmed working. The
// FTDI chip supports up to 3Mbit, but that doesn't divide evenly from
// 25MHz and needs non-standard termios handling on the host side, so
// it's not the starting point here.

module uart_rx #(
    parameter CLK_FREQ  = 25_000_000,
    parameter BAUD_RATE = 1_000_000,
    // SAMPLE_ADJ = 0 : original behaviour (default, unchanged for existing users).
    // SAMPLE_ADJ = 1 : confirm the start bit one clock earlier, which moves every
    //                  data-bit sample point ~1 clock toward the bit centre. At 8
    //                  clocks/bit (24MHz, 3Mbaud) that matters: sample points go
    //                  from 63-75% into the bit to 50-62%.
    parameter SAMPLE_ADJ = 0
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       rxd,

    output reg  [7:0] data,
    output reg        data_valid,
    output reg        frame_err
);

    localparam CLKS_PER_BIT = CLK_FREQ / BAUD_RATE;
    localparam HALF_BIT     = CLKS_PER_BIT / 2 - SAMPLE_ADJ;

    localparam IDLE = 0, START_BIT = 1, DATA_BITS = 2, STOP_BIT = 3;
    reg [1:0] state;
    reg [15:0] clk_count;
    reg [2:0] bit_index;
    reg [7:0] shift_reg;

    // Two-stage synchronizer on rxd to avoid metastability, since it's
    // coming from an external asynchronous source (the FTDI chip)
    (* ASYNC_REG = "TRUE" *) reg rxd_sync_0, rxd_sync_1;   // 2-flop synchroniser (Vivado CDC-2 / TIMING-10 without the attribute)
    always @(posedge clk) begin
        rxd_sync_0 <= rxd;
        rxd_sync_1 <= rxd_sync_0;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= IDLE;
            data_valid <= 1'b0;
            frame_err  <= 1'b0;
            clk_count  <= 0;
            bit_index  <= 0;
        end else begin
            data_valid <= 1'b0;
            frame_err  <= 1'b0;

            case (state)
                IDLE: begin
                    clk_count <= 0;
                    bit_index <= 0;
                    if (rxd_sync_1 == 1'b0)
                        state <= START_BIT;
                end

                START_BIT: begin
                    // Sample at the middle of the start bit to confirm
                    // it's real (not a glitch) and align to bit centers
                    // for the rest of the byte.
                    if (clk_count == HALF_BIT) begin
                        if (rxd_sync_1 == 1'b0) begin
                            clk_count <= 0;
                            state <= DATA_BITS;
                        end else begin
                            state <= IDLE; // false start, glitch
                        end
                    end else begin
                        clk_count <= clk_count + 1;
                    end
                end

                DATA_BITS: begin
                    if (clk_count == CLKS_PER_BIT - 1) begin
                        clk_count <= 0;
                        shift_reg[bit_index] <= rxd_sync_1;
                        if (bit_index == 7) begin
                            bit_index <= 0;
                            state <= STOP_BIT;
                        end else begin
                            bit_index <= bit_index + 1;
                        end
                    end else begin
                        clk_count <= clk_count + 1;
                    end
                end

                STOP_BIT: begin
                    if (clk_count == CLKS_PER_BIT - 1) begin
                        data       <= shift_reg;
                        data_valid <= 1'b1;
                        frame_err  <= ~rxd_sync_1;   // stop bit must be 1
                        clk_count  <= 0;
                        state      <= IDLE;
                    end else begin
                        clk_count <= clk_count + 1;
                    end
                end

                default: state <= IDLE;
            endcase
        end
    end

endmodule


module uart_tx #(
    parameter CLK_FREQ  = 25_000_000,
    parameter BAUD_RATE = 1_000_000
) (
    input  wire       clk,
    input  wire       rst_n,

    input  wire [7:0] data,
    input  wire       send,
    output reg        busy,
    output reg        txd
);

    localparam CLKS_PER_BIT = CLK_FREQ / BAUD_RATE;

    localparam IDLE = 0, START_BIT = 1, DATA_BITS = 2, STOP_BIT = 3;
    reg [1:0] state;
    reg [15:0] clk_count;
    reg [2:0] bit_index;
    reg [7:0] shift_reg;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state     <= IDLE;
            txd       <= 1'b1;
            busy      <= 1'b0;
            clk_count <= 0;
            bit_index <= 0;
        end else begin
            case (state)
                IDLE: begin
                    txd <= 1'b1;
                    if (send) begin
                        shift_reg <= data;
                        busy      <= 1'b1;
                        clk_count <= 0;
                        state     <= START_BIT;
                    end else begin
                        busy <= 1'b0;
                    end
                end

                START_BIT: begin
                    txd <= 1'b0;
                    if (clk_count == CLKS_PER_BIT - 1) begin
                        clk_count <= 0;
                        state     <= DATA_BITS;
                    end else begin
                        clk_count <= clk_count + 1;
                    end
                end

                DATA_BITS: begin
                    txd <= shift_reg[bit_index];
                    if (clk_count == CLKS_PER_BIT - 1) begin
                        clk_count <= 0;
                        if (bit_index == 7) begin
                            bit_index <= 0;
                            state     <= STOP_BIT;
                        end else begin
                            bit_index <= bit_index + 1;
                        end
                    end else begin
                        clk_count <= clk_count + 1;
                    end
                end

                STOP_BIT: begin
                    txd <= 1'b1;
                    if (clk_count == CLKS_PER_BIT - 1) begin
                        clk_count <= 0;
                        busy      <= 1'b0;
                        state     <= IDLE;
                    end else begin
                        clk_count <= clk_count + 1;
                    end
                end

                default: state <= IDLE;
            endcase
        end
    end

endmodule
