// SPDX-License-Identifier: BSD-3-Clause
// tb_tang_m5_usb.v -- the Tang player (tang_m5_top, LINK_USB = 1) with the upstream USB host model (ulx3s/us2_test/sim:
// usb_tasks.v, ulixxe/usb_cdc, MIT): the PC side of the player's USB link at the pins.
//   1. wait for the board's D+ pull-up (PLLs locked, keys learned, reset released), USB reset, SET_ADDRESS, SET_CONFIGURATION;
//   2. read the STATUS frames the player sends on its own: CRC-16 good, capability bit 9 (USB link) set;
//   3. send a PING frame over the bulk OUT endpoint; a later STATUS must count it (frames_ok >= 1).
// Run: python tang/m5/sim/run_usb_sim.py   (iverilog; prints ALL PASS)
`timescale 1 ns/10 ps
`define BIT_TIME (1000/12)

module tb_tang_m5_usb ( );
`define USB_CDC_INST tb_tang_m5_usb.dut.g_usb.u_bridge.u_usb_cdc

   localparam MAX_BITS = 128;
   localparam MAX_BYTES = 128;
   localparam MAX_STRING = 128;

   reg  dp_force;
   reg  dn_force;
   reg  power_on;
   reg [8*MAX_STRING-1:0] test;
   wire dp_sense;
   wire dn_sense;
   integer errors;
   integer warnings;

   localparam IN_BULK_MAXPACKETSIZE = 'd64;
   localparam OUT_BULK_MAXPACKETSIZE = 'd64;
   localparam VENDORID = 16'h1209;
   localparam PRODUCTID = 16'h0001;

`include "usb_test_1ch.v"

   reg sys_clk = 1'b0;
   always #10 sys_clk = ~sys_clk;                 // 50 MHz board clock (the PLLs are the stand-ins in sim/pll_sim.v)

   wire usb_p, usb_n, usb_pu, uart_tx;
   wire [15:0] dq;
   tang_m5_top #(.KEY_LEARN(1000)) dut (
      .sys_clk(sys_clk), .key0(1'b1), .key1(1'b1), .uart_rx(1'b1), .uart_tx(uart_tx),
      .usb_dp(usb_p), .usb_dn(usb_n), .usb_pu(usb_pu),
      .usb_rxdp_p(1'b0), .usb_rxdp_n(1'b0), .usb_rxdn_p(1'b0), .usb_rxdn_n(1'b0), .usb_term_p(1'b0), .usb_term_n(1'b0),
      .i2s_mclk(), .i2s_lrck(), .i2s_bck(), .i2s_din(), .i2s1_mclk(), .i2s1_lrck(), .i2s1_bck(), .i2s1_din(),
      .sdram_dq(dq), .sdram_addr(), .sdram_ba(), .sdram_dqm(), .sdram_clk(), .sdram_cs_n(), .sdram_we_n(), .sdram_ras_n(),
      .sdram_cas_n());

   assign usb_p = dp_force;
   assign usb_n = dn_force;
   assign (pull1, highz0) usb_p = usb_pu;           // the board's 1.5 kOhm pull-up (driven from M17)
   assign (highz1, weak0) usb_p = 1'b0;             // 15 kOhm host pull-downs
   assign (highz1, weak0) usb_n = 1'b0;
   assign dp_sense = usb_p;
   assign dn_sense = usb_n;

   reg [6:0]  address;
   integer    verbose = 0;
   reg [15:0] datain_toggle;
   reg [15:0] dataout_toggle;

   // ---------------- bytes in and out ----------------
   reg [7:0] tx_buf [0:255];
   task automatic send_bytes(input integer n);
      reg [8*MAX_BYTES-1:0] v;
      integer i, j, k;
      begin
         i = 0;
         while (i < n) begin
            k = (n - i > MAX_BYTES) ? MAX_BYTES : n - i;
            v = 0;
            for (j = 0; j < k; j = j + 1) v = (v << 8) | tx_buf[i + j];
            test_data_out(address, ENDP_BULK, v, k, PID_ACK, 64, 400000/83*`BIT_TIME, 0, dataout_toggle);
            i = i + k;
         end
      end
   endtask

   reg [7:0] rx_buf [0:8191];
   integer   rx_n;
   // one IN transaction: append its bytes to rx_buf (0 on NAK)
   task automatic read_packet(output integer got);
      reg [3:0]  pid;
      reg [6:0]  pa;
      reg [3:0]  pe;
      reg [10:0] pf;
      reg [8*MAX_BYTES-1:0] pd, pk;
      integer pb, j;
      begin
         got = 0;
         token_tx(PID_IN, address, ENDP_BULK, 8, `BIT_TIME);
         packet_rx(pid, pa, pe, pf, pd, pb, `BIT_TIME, 6);
         #(1*`BIT_TIME);
         if (pid == PID_DATA0 || pid == PID_DATA1) begin
            `assert_error("read_packet(): DATA toggle", pid, datain_toggle[ENDP_BULK] ? PID_DATA1 : PID_DATA0)
            handshake_tx(PID_ACK, 8, `BIT_TIME);
            datain_toggle[ENDP_BULK] = ~datain_toggle[ENDP_BULK];
            pk = pd >> 8*(MAX_BYTES - pb);
            for (j = 0; j < pb; j = j + 1) begin
               if (rx_n < 8192) rx_buf[rx_n] = pk[8*(pb-1-j) +: 8];
               rx_n = rx_n + 1;
            end
            got = pb;
         end else if (pid == PID_NAK) begin
            #(20*`BIT_TIME);
         end else begin
            `report_error("read_packet(): unexpected PID")
         end
      end
   endtask

   function [15:0] crc16_byte(input [15:0] c, input [7:0] b);
      integer k;
      reg [15:0] x;
      begin
         x = c ^ {b, 8'h00};
         for (k = 0; k < 8; k = k + 1) x = x[15] ? ((x << 1) ^ 16'h1021) : (x << 1);
         crc16_byte = x;
      end
   endfunction

   // find the first complete STATUS frame (A5 81) at or after rx_buf[from]; returns its start or -1
   integer st_at, st_len, st_ok, st_caps, st_frames_ok;
   task automatic find_status(input integer from);
      integer i, k, len;
      reg [15:0] c;
      begin
         st_at = -1;
         for (i = from; i + 6 <= rx_n && st_at < 0; i = i + 1) begin
            if (rx_buf[i] == 8'hA5 && rx_buf[i+1] == 8'h81) begin
               len = rx_buf[i+4] | (rx_buf[i+5] << 8);
               if (i + 6 + len + 2 <= rx_n) begin
                  c = 16'hFFFF;
                  for (k = 1; k < 6 + len; k = k + 1) c = crc16_byte(c, rx_buf[i+k]);
                  st_ok = (c == {rx_buf[i+6+len+1], rx_buf[i+6+len]});
                  st_len = len; st_at = i;
                  st_frames_ok = {rx_buf[i+6+27], rx_buf[i+6+26], rx_buf[i+6+25], rx_buf[i+6+24]};
                  st_caps = {rx_buf[i+6+75], rx_buf[i+6+74], rx_buf[i+6+73], rx_buf[i+6+72]};
               end
            end
         end
      end
   endtask

   // read until a whole STATUS frame starting at or after rx_buf[from] is in; gives up after max_packets IN tokens
   task automatic read_status(input integer from, input integer max_packets);
      integer n, got;
      begin
         n = 0; st_at = -1;
         while (st_at < 0 && n < max_packets) begin
            read_packet(got);
            find_status(from);
            n = n + 1;
         end
         if (st_at < 0) begin
           $display("  %0d IN transactions, %0d bytes received; first bytes %02x %02x %02x %02x %02x %02x %02x %02x", n, rx_n,
                    rx_buf[0], rx_buf[1], rx_buf[2], rx_buf[3], rx_buf[4], rx_buf[5], rx_buf[6], rx_buf[7]);
           `report_error("no STATUS frame from the player")
        end
      end
   endtask

   integer i, first_end;
   initial begin : u_host
      $timeformat(-6, 3, "us", 3);
      power_on = 1'b1;
      dp_force = 1'bZ;
      dn_force = 1'bZ;
      errors = 0;
      warnings = 0;
      address = 'd0;
      dataout_toggle = 'd0;
      datain_toggle = 'd0;
      rx_n = 0;

      test = "attach";
      wait (usb_pu === 1'b1);
      $display("%t the board attached (D+ pull-up on)", $time);
      #(100000/83*`BIT_TIME);
      test = "USB reset";
      test_usb_reset(address);
      test = "SET_ADDRESS";
      test_set_address('d3, address);
      test = "SET_CONFIGURATION";
      test_set_configuration(address);
      `assert_error("configured", dut.usb_configured, 1'b1)
      $display("%t enumeration: address %0d, configured", $time, address);

      test = "STATUS";
      read_status(0, 20000);
      if (st_at >= 0) begin
         $display("%t STATUS frame: %0d payload bytes, CRC %s, capabilities %08x, frames_ok %0d", $time, st_len,
                  st_ok ? "good" : "BAD", st_caps, st_frames_ok);
         `assert_error("STATUS CRC", st_ok, 1)
         `assert_error("capability bit 9 (USB link)", (st_caps >> 9) & 1, 1)
         `assert_error("frames_ok before the PING", st_frames_ok, 0)
      end
      first_end = rx_n;

      test = "PING";
      tx_buf[0] = 8'hA5; tx_buf[1] = 8'h05; tx_buf[2] = 8'h00; tx_buf[3] = 8'h00; tx_buf[4] = 8'h00; tx_buf[5] = 8'h00;
      tx_buf[6] = 8'h5B; tx_buf[7] = 8'h32;          // CRC-16/CCITT-FALSE over 05 00 00 00 00
      send_bytes(8);
      $display("%t PING sent", $time);
      read_status(first_end, 20000);
      while (st_at >= 0 && st_frames_ok == 0) read_status(st_at + 6 + st_len + 2, 20000);
      if (st_at >= 0) begin
         $display("%t STATUS after the PING: CRC %s, frames_ok %0d", $time, st_ok ? "good" : "BAD", st_frames_ok);
         `assert_error("STATUS CRC after the PING", st_ok, 1)
         `assert_error("frames_ok after the PING", st_frames_ok, 1)
      end

      if (errors == 0) $display("ALL PASS");
      else $display("FAILED: %0d errors", errors);
      $finish;
   end

   initial begin #400_000_000; $display("TIMEOUT"); $display("FAILED"); $finish; end
endmodule
