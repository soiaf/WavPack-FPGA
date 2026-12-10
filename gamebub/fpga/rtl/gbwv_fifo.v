// SPDX-License-Identifier: CERN-OHL-S-2.0
// gbwv_fifo.v   Game Bub WavPack player: single-clock byte FIFO in block RAM, for the host bridge (system clock domain).
//
// Write: `we` stores `wd` unless full. Read: `rd` shows the oldest byte from a registered block-RAM read; `re` pops it.
// Because the read is registered, a pop needs one idle clock before the next pop (`rd` shows the new oldest byte two clocks after
// a pop); the host bus (two clocks per access) and the bridge pumps respect that. `avail` counts only bytes written at least two
// clocks ago, so `rd` is never older than the byte it claims to show (read-first or write-first collisions cannot matter).
// `count` (writer's view) = bytes stored, including the last two clocks' writes.
module gbwv_fifo #(
    parameter integer AW = 12
) (
    input  wire          clk,
    input  wire          rst_n,
    input  wire          we,
    input  wire [7:0]    wd,
    output wire          full,
    input  wire          re,
    output reg  [7:0]    rd,
    output wire [AW:0]   count,
    output wire [AW:0]   avail
);
    reg [7:0]  mem [0:(1 << AW) - 1];
    reg [AW:0] wp, rp, wp_d1, wp_d2;
    assign count = wp - rp;
    assign avail = wp_d2 - rp;
    assign full  = (count == (1 << AW));
    always @(posedge clk) if (we && !full) mem[wp[AW-1:0]] <= wd;
    always @(posedge clk) rd <= mem[rp[AW-1:0]];
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wp <= 0; rp <= 0; wp_d1 <= 0; wp_d2 <= 0;
        end else begin
            if (we && !full) wp <= wp + 1'b1;
            if (re && avail != 0) rp <= rp + 1'b1;
            wp_d1 <= wp; wp_d2 <= wp_d1;
        end
    end
endmodule
