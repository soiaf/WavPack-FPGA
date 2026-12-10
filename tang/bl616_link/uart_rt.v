// SPDX-License-Identifier: BSD-3-Clause
// uart_rt.v -- 8N1 UART receiver and transmitter whose bit time (DIV clocks) can change at run time (BL616 link test).
// BSD, like common/. At 120 MHz: DIV 60 = 2 Mbit/s, 30 = 4, 24 = 5, 15 = 8, 12 = 10.
module uart_rx_rt (
    input  wire       clk,
    input  wire       rst,
    input  wire [7:0] div,           // clocks per bit (>= 8)
    input  wire       rxd,
    output reg  [7:0] data,
    output reg        valid,         // one clock with data
    output reg        ferr           // with valid: the stop bit was 0
);
    (* ASYNC_REG = "TRUE" *) reg [1:0] s = 2'b11;
    always @(posedge clk) s <= {s[0], rxd};
    wire r = s[1];
    reg [7:0] cnt = 8'd0;
    reg [3:0] bitn = 4'd0;
    reg       busy = 1'b0;
    reg [7:0] sh = 8'd0;
    always @(posedge clk) begin
        valid <= 1'b0;
        if (rst) begin busy <= 1'b0; ferr <= 1'b0; end
        else if (!busy) begin
            if (!r) begin busy <= 1'b1; cnt <= {1'b0, div[7:1]} - 8'd1; bitn <= 4'd0; end   // start edge: to its middle
        end else if (cnt != 8'd0) cnt <= cnt - 8'd1;
        else begin
            cnt <= div - 8'd1;
            if (bitn == 4'd0) begin
                if (r) busy <= 1'b0;                                   // a glitch, not a start bit
                bitn <= 4'd1;
            end else if (bitn <= 4'd8) begin
                sh <= {r, sh[7:1]}; bitn <= bitn + 4'd1;
            end else begin                                             // the stop bit's middle
                data <= sh; valid <= 1'b1; ferr <= !r; busy <= 1'b0;
            end
        end
    end
endmodule

module uart_tx_rt (
    input  wire       clk,
    input  wire       rst,
    input  wire [7:0] div,
    input  wire [7:0] data,
    input  wire       send,          // one clock, when !busy
    output wire       busy,
    output wire       txd
);
    reg tx_q = 1'b1;                 // (GowinSynthesis ignores initial values on output ports)
    assign txd = tx_q;
    reg [7:0] cnt = 8'd0;
    reg [3:0] bitn = 4'd0;           // 0: idle; 1..10: start, 8 data, stop
    reg [8:0] sh = 9'h1FF;
    assign busy = (bitn != 4'd0) || send;
    always @(posedge clk) begin
        if (rst) begin bitn <= 4'd0; tx_q <= 1'b1; end
        else if (bitn == 4'd0) begin
            if (send) begin tx_q <= 1'b0; sh <= {1'b1, data}; cnt <= div - 8'd1; bitn <= 4'd1; end
        end else if (cnt != 8'd0) cnt <= cnt - 8'd1;
        else begin
            cnt <= div - 8'd1;
            if (bitn == 4'd10) begin bitn <= 4'd0; end
            else begin tx_q <= sh[0]; sh <= {1'b1, sh[8:1]}; bitn <= bitn + 4'd1; end
        end
    end
endmodule
