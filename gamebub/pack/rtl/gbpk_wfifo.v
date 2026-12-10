// SPDX-License-Identifier: BSD-3-Clause
// gbpk_wfifo.v   Game Bub pack core: single-clock FIFO in block RAM (system clock), any width; gbwv_fifo.v's rules (a registered
// read: `rd` shows the oldest entry, `re` pops it, and the next pop needs one idle clock; `avail` counts only entries written at
// least two clocks ago), plus a synchronous clear. BSD.
module gbpk_wfifo #(
    parameter integer W  = 32,
    parameter integer AW = 12
) (
    input  wire          clk,
    input  wire          rst_n,
    input  wire          clear,
    input  wire          we,
    input  wire [W-1:0]  wd,
    output wire          full,
    input  wire          re,
    output reg  [W-1:0]  rd,
    output wire [AW:0]   count,
    output wire [AW:0]   avail
);
    reg [W-1:0] mem [0:(1 << AW) - 1];
    reg [AW:0]  wp, rp, wp_d1, wp_d2;
    assign count = wp - rp;
    assign avail = wp_d2 - rp;
    assign full  = (count == (1 << AW));
    always @(posedge clk) if (we && !full) mem[wp[AW-1:0]] <= wd;
    always @(posedge clk) rd <= mem[rp[AW-1:0]];
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wp <= 0; rp <= 0; wp_d1 <= 0; wp_d2 <= 0;
        end else if (clear) begin
            wp <= 0; rp <= 0; wp_d1 <= 0; wp_d2 <= 0;
        end else begin
            if (we && !full) wp <= wp + 1'b1;
            if (re && avail != 0) rp <= rp + 1'b1;
            wp_d1 <= wp; wp_d2 <= wp_d1;
        end
    end
endmodule
