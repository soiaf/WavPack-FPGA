// SPDX-License-Identifier: BSD-3-Clause
// async_fifo.v
//
// Dual-clock FIFO, Gray-code pointers (the classic Cummings design).
// Write side lives entirely in wclk, read side entirely in rclk. The ONLY
// signals that cross between the domains are the two Gray-coded pointers,
// each through a 2-flop synchronizer. A Gray pointer changes one bit per
// increment, so a synchronizer that catches it mid-change resolves to either
// the old or the new pointer value -- never to a garbage one. The price is
// that the flags are conservative: wfull can stay high a couple of clocks
// after space appears, rempty a couple after data appears. Neither ever
// lies the other way (never "not full" when full, never "not empty" when
// empty), which is the property that makes this safe.
//
// Interface (all registered flags; data read is COMBINATIONAL):
//   write:  if (winc && !wfull) wdata is stored this wclk edge. winc while
//           wfull is ignored (the data is dropped), so the caller must
//           check wfull itself if it cares.
//   read:   rdata always shows the oldest word (valid when !rempty).
//           Pulse rinc for one rclk edge, while !rempty, to pop it.
//           rinc while rempty is ignored.
//
// DEPTH = 2**ADDR_W words (ADDR_W >= 2). The storage is a small
// async-read array, which Yosys maps to ECP5 distributed RAM (no block RAM).
//
// Reset: each side has its own active-low async reset. Assert BOTH resets
// together (in this project they derive from the same button + PLL lock),
// and release each synchronously in its own domain. Do not reset only one
// side while the other keeps running.
//
// A throw-away testbench for this module is async_fifo_tb.v.

module async_fifo #(
    parameter DATA_W = 8,
    parameter ADDR_W = 6
) (
    input  wire              wclk,
    input  wire              wrst_n,
    input  wire              winc,
    input  wire [DATA_W-1:0] wdata,
    output reg               wfull,

    input  wire              rclk,
    input  wire              rrst_n,
    input  wire              rinc,
    output wire [DATA_W-1:0] rdata,
    output reg               rempty
);

    localparam DEPTH = 1 << ADDR_W;

    reg [DATA_W-1:0] mem [0:DEPTH-1];

    reg [ADDR_W:0] wbin,  wgray;
    reg [ADDR_W:0] rbin,  rgray;

    (* ASYNC_REG = "TRUE" *) reg [ADDR_W:0] rq1_wgray, rq2_wgray;
    (* ASYNC_REG = "TRUE" *) reg [ADDR_W:0] wq1_rgray, wq2_rgray;

    // ---------------- write side ----------------
    wire             wen        = winc & ~wfull;
    wire [ADDR_W:0]  wbin_next  = wbin + {{ADDR_W{1'b0}}, wen};
    wire [ADDR_W:0]  wgray_next = (wbin_next >> 1) ^ wbin_next;
    wire             wfull_next = (wgray_next ==
                         {~wq2_rgray[ADDR_W:ADDR_W-1], wq2_rgray[ADDR_W-2:0]});

    always @(posedge wclk) begin
        if (wen) mem[wbin[ADDR_W-1:0]] <= wdata;
    end

    always @(posedge wclk or negedge wrst_n) begin
        if (!wrst_n) begin
            wbin <= 0; wgray <= 0; wfull <= 1'b0;
            wq1_rgray <= 0; wq2_rgray <= 0;
        end else begin
            wbin  <= wbin_next;
            wgray <= wgray_next;
            wfull <= wfull_next;
            wq1_rgray <= rgray;
            wq2_rgray <= wq1_rgray;
        end
    end

    // ---------------- read side ----------------
    wire             ren        = rinc & ~rempty;
    wire [ADDR_W:0]  rbin_next  = rbin + {{ADDR_W{1'b0}}, ren};
    wire [ADDR_W:0]  rgray_next = (rbin_next >> 1) ^ rbin_next;
    wire             rempty_next = (rgray_next == rq2_wgray);

    assign rdata = mem[rbin[ADDR_W-1:0]];

    always @(posedge rclk or negedge rrst_n) begin
        if (!rrst_n) begin
            rbin <= 0; rgray <= 0; rempty <= 1'b1;
            rq1_wgray <= 0; rq2_wgray <= 0;
        end else begin
            rbin  <= rbin_next;
            rgray <= rgray_next;
            rempty <= rempty_next;
            rq1_wgray <= wgray;
            rq2_wgray <= rq1_wgray;
        end
    end

endmodule
