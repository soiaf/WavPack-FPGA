// SPDX-License-Identifier: BSD-3-Clause
// ddr_arb.v -- two Avalon-MM masters on MiSTer's one DDRAM port. BSD.
// Master 0: the link (ddr_link.v: reads and single-word writes). Master 1: the cover reader (cover_ddr.v: read bursts only).
// One master owns the port at a time. The owner keeps it while it is asking (rd / we) or while read data it asked for is still
// to come (the port returns read data in order, so it all belongs to the owner); then the other one gets it if it is asking.
// The master without the port sees busy (Avalon waitrequest) and holds its request, as it would for the port itself.
module ddr_arb (
    input  wire        clk,
    input  wire        rst_n,
    // master 0 (the link)
    output wire        m0_busy,
    input  wire [7:0]  m0_burstcnt,
    input  wire [28:0] m0_addr,
    output wire [63:0] m0_dout,
    output wire        m0_dout_ready,
    input  wire        m0_rd,
    input  wire [63:0] m0_din,
    input  wire [7:0]  m0_be,
    input  wire        m0_we,
    // master 1 (the cover; reads only)
    output wire        m1_busy,
    input  wire [7:0]  m1_burstcnt,
    input  wire [28:0] m1_addr,
    output wire [63:0] m1_dout,
    output wire        m1_dout_ready,
    input  wire        m1_rd,
    // the port
    input  wire        s_busy,
    output wire [7:0]  s_burstcnt,
    output wire [28:0] s_addr,
    input  wire [63:0] s_dout,
    input  wire        s_dout_ready,
    output wire        s_rd,
    output wire [63:0] s_din,
    output wire [7:0]  s_be,
    output wire        s_we
);
    reg       g = 1'b0;                  // the owner
    reg [9:0] outs = 10'd0;              // read words asked for and not yet returned
    assign s_rd       = g ? m1_rd : m0_rd;
    assign s_we       = g ? 1'b0  : m0_we;
    assign s_addr     = g ? m1_addr : m0_addr;
    assign s_burstcnt = g ? m1_burstcnt : m0_burstcnt;
    assign s_din      = m0_din;
    assign s_be       = m0_be;
    assign m0_busy    = g ? 1'b1 : s_busy;
    assign m1_busy    = g ? s_busy : 1'b1;
    assign m0_dout    = s_dout;
    assign m1_dout    = s_dout;
    assign m0_dout_ready = s_dout_ready && !g;
    assign m1_dout_ready = s_dout_ready && g;
    wire cur_req   = g ? m1_rd : (m0_rd | m0_we);
    wire other_req = g ? (m0_rd | m0_we) : m1_rd;
    wire [9:0] add = (s_rd && !s_busy) ? {2'd0, s_burstcnt} : 10'd0;
    // Not reset: the port is not reset with the core, so read data asked for before a reset (OSD Reset in the
    // middle of a cover burst) still arrives after it. Counting through the reset keeps that data with the master that asked for
    // it, and the port is not handed over until it is all back; a reset count would wrap below zero and never hand over again.
    always @(posedge clk) begin
        outs <= outs + add - (s_dout_ready ? 10'd1 : 10'd0);
        if (!cur_req && outs == 10'd0 && other_req) g <= !g;
    end
    wire unused_rst = rst_n;
endmodule
