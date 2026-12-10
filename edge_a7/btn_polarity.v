// SPDX-License-Identifier: BSD-3-Clause
// btn_polarity.v   Edge Artix-7 push buttons -> "pressed = 1", whatever the board's polarity.
//
// The vendor's sources disagree (the user manual says the buttons are active low; the Vivado board file marks the BTNC reset as
// active high), so by default (POLARITY = 2) the idle level of every button is learned at power-up: ~2.7 ms after the clock starts
// each button's synchronised level is taken as "released", and from then on pressed = (level != idle level). Do not hold a button
// while the bitstream loads. POLARITY = 0 forces active high, 1 forces active low.
// `ready` is low until the idle levels are known; the top level keeps the design in reset until then.
module btn_polarity #(
    parameter integer N        = 5,
    parameter integer POLARITY = 2,       // 0 active high, 1 active low, 2 learn at power-up
    parameter integer LEARN_LOG2 = 16     // 2^16 clocks of clk = 2.7 ms at 24 MHz
) (
    input  wire         clk,              // any free-running clock (no reset needed)
    input  wire [N-1:0] btn,              // raw pins
    output wire [N-1:0] pressed,          // synchronised, 1 = pressed (not debounced); registered (a flip-flop output)
    output wire         ready
);
    (* ASYNC_REG = "TRUE" *) reg [N-1:0] s1 = {N{1'b0}}, s2 = {N{1'b0}};
    reg [LEARN_LOG2:0] cnt  = {(LEARN_LOG2+1){1'b0}};
    reg [N-1:0]        idle = {N{1'b0}};
    reg                rdy  = 1'b0;
    always @(posedge clk) begin
        s1 <= btn; s2 <= s1;
        if (!rdy) begin
            cnt <= cnt + 1'b1;
            if (cnt[LEARN_LOG2]) begin
                idle <= (POLARITY == 0) ? {N{1'b0}} : (POLARITY == 1) ? {N{1'b1}} : s2;
                rdy  <= 1'b1;
            end
        end
    end
    // registered, so that what crosses into the other clock domains (the debouncers' synchronisers, the reset) starts at a
    // flip-flop, not at a LUT that could glitch (Vivado report_cdc CDC-10)
    reg [N-1:0] pr = {N{1'b0}};
    always @(posedge clk) pr <= rdy ? (s2 ^ idle) : {N{1'b0}};
    assign pressed = pr;
    assign ready   = rdy;
endmodule
