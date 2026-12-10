// SPDX-License-Identifier: BSD-3-Clause
// tb_ddr_link.v -- ddr_link against a DDR model (random wait states and read latency) and a Linux model that writes random
// chunks into the down ring and reads the up ring; an echo device sends every received byte back (with random back-pressure).
// Small rings (1 KB down, 512 B up) so both wrap many times. Then a second session, started while bytes are still in flight.
// iverilog -g2012 -o t sim/tb_ddr_link.v rtl/ddr_link.v && vvp -n t
`timescale 1ns/1ps
module tb;
    reg clk = 0; always #5 clk = ~clk;
    reg rst_n = 0;
    localparam [31:0] BASE = 32'h3800_0000, DOFF = 32'h1000, UOFF = 32'h2000;
    localparam integer DL = 10, UL = 9;
    localparam integer MW = 2048;                     // model words (16 KB from BASE)
    reg [63:0] mem [0:MW-1];
    integer i;
    initial for (i = 0; i < MW; i = i + 1) mem[i] = 64'd0;

    wire        busy;
    wire [7:0]  bc;
    wire [28:0] addr;
    reg  [63:0] dout = 0;
    reg         drdy = 0;
    wire        rd, we;
    wire [63:0] din;
    wire [7:0]  be;
    wire        rx_v; wire [7:0] rx_d;
    reg  [7:0]  tx_d = 0; reg tx_s = 0; wire tx_b;
    wire        active; wire [31:0] session;
    ddr_link #(.BASE(BASE), .DOWN_OFF(DOFF), .DOWN_LOG2(DL), .UP_OFF(UOFF), .UP_LOG2(UL), .POLL(200), .BURST(16)) dut (
        .clk(clk), .rst_n(rst_n), .ddr_busy(busy), .ddr_burstcnt(bc), .ddr_addr(addr), .ddr_dout(dout), .ddr_dout_ready(drdy),
        .ddr_rd(rd), .ddr_din(din), .ddr_be(be), .ddr_we(we), .rx_valid(rx_v), .rx_data(rx_d), .tx_data(tx_d), .tx_send(tx_s),
        .tx_busy(tx_b), .active(active), .session(session));

    // ---------------- DDR model ----------------
    reg r_busy = 0; assign busy = r_busy;
    reg [28:0] rq_a = 0; reg [7:0] rq_n = 0; integer rq_left = 0, rq_wait = 0;
    function integer idx(input [28:0] a); idx = a - BASE[31:3]; endfunction
    always @(posedge clk) begin
        r_busy <= ($random & 3) == 0;
        drdy <= 1'b0;
        if (we && !busy) begin
            for (i = 0; i < 8; i = i + 1) if (be[i]) mem[idx(addr)][8*i +: 8] = din[8*i +: 8];
        end
        if (rd && !busy && rq_left == 0) begin rq_a <= addr; rq_left = bc; rq_wait = 2 + ($random & 7); end
        else if (rq_left > 0) begin
            if (rq_wait > 0) rq_wait = rq_wait - 1;
            else if (($random & 3) != 0) begin dout <= mem[idx(rq_a)]; drdy <= 1'b1; rq_a <= rq_a + 1; rq_left = rq_left - 1; end
        end
    end
    function [63:0] w(input [31:0] off); w = mem[(off) >> 3]; endfunction

    // ---------------- echo device ----------------
    reg [7:0] eq [0:65535]; integer eq_w = 0, eq_r = 0;
    always @(posedge clk) begin
        if (rx_v) begin eq[eq_w & 65535] = rx_d; eq_w = eq_w + 1; end
        tx_s <= 1'b0;
        if (tx_s && tx_b) begin $display("FAIL: tx_send while busy"); $finish; end
        if (!tx_s && eq_r < eq_w && !tx_b && ($random & 1)) begin tx_d <= eq[eq_r & 65535]; tx_s <= 1'b1; eq_r = eq_r + 1; end
    end

    // ---------------- Linux model ----------------
    reg [7:0] sent [0:1048575]; reg [7:0] got [0:1048575];
    integer ns = 0, ng = 0, dw = 0, ur = 0, errs = 0, k, n, fl, total;
    reg [31:0] sess;
    task put_w(input [31:0] off, input [63:0] v); begin mem[off >> 3] = v; end endtask
    task host_step; integer room, cnt, up_w; begin
        // write a random chunk if there is room
        room = (1 << DL) - (dw - w(32'h10)); n = $random & 255; if (n > room) n = room;
        if (n > 0 && ns + n <= total) begin
            for (k = 0; k < n; k = k + 1) begin
                sent[ns] = $random; mem[(DOFF + ((dw + k) & ((1 << DL) - 1))) >> 3][8*((dw + k) & 7) +: 8] = sent[ns]; ns = ns + 1;
            end
            dw = dw + n; put_w(32'h08, {32'd0, dw[31:0]});
        end
        // read what the core has written
        up_w = w(32'h18);
        cnt = up_w - ur;
        for (k = 0; k < cnt; k = k + 1) begin
            got[ng] = mem[(UOFF + ((ur + k) & ((1 << UL) - 1))) >> 3][8*((ur + k) & 7) +: 8]; ng = ng + 1;
        end
        ur = ur + cnt; put_w(32'h20, {32'd0, ur[31:0]});
    end endtask
    task start_session(input [31:0 ] s); integer t; begin
        put_w(32'h00, {s, 32'h314D5657});
        t = 0; while (w(32'h28) != {s, 32'h314D5657} && t < 20000) begin @(posedge clk); t = t + 1; end
        if (t >= 20000) begin $display("FAIL: no acknowledgement of session %0d", s); $finish; end
        dw = w(32'h10); ur = w(32'h18);                                  // where the core put the pointers
        $display("session %0d accepted after %0d clocks (down %0d, up %0d)", s, t, dw, ur);
    end endtask
    task check(input [255:0] what); begin
        for (k = 0; k < ns; k = k + 1) if (got[k] !== sent[k]) begin if (errs < 5) $display("  byte %0d: sent %02x got %02x", k, sent[k], got[k]); errs = errs + 1; end
        $display("%0s: %0d bytes sent, %0d echoed back, %0d wrong", what, ns, ng, errs);
        if (ng != ns) errs = errs + 1;
    end endtask

    integer t;
    initial begin
        repeat (5) @(posedge clk); rst_n = 1;
        // no magic: the core must stay idle and drop its uplink
        repeat (2000) @(posedge clk);
        if (active) begin $display("FAIL: active without the magic"); $finish; end
        // session 1: 40000 bytes through both rings
        total = 40000; start_session(32'd7);
        t = 0; while (ng < total && t < 3000000) begin @(posedge clk); if (($random & 15) == 0) host_step; t = t + 1; end
        check("session 1");
        // session 2: leave bytes in flight, then restart; the new session must carry only the new bytes
        ns = 0; ng = 0; total = 200;
        for (k = 0; k < 50; k = k + 1) begin mem[(DOFF + ((dw + k) & ((1 << DL) - 1))) >> 3][8*((dw + k) & 7) +: 8] = 8'hEE; end
        dw = dw + 50; put_w(32'h08, {32'd0, dw[31:0]});
        repeat (300) @(posedge clk);
        repeat (3000) @(posedge clk);                                       // let the stale bytes echo (Linux does not read them)
        eq_r = eq_w;                                                        // the echo device forgets them too
        start_session(32'd8); ns = 0; ng = 0; total = 20000;
        t = 0; while (ng < total && t < 2000000) begin @(posedge clk); if (($random & 15) == 0) host_step; t = t + 1; end
        check("session 2");
        if (errs == 0) $display("ALL PASS"); else $display("FAIL");
        $finish;
    end
endmodule
