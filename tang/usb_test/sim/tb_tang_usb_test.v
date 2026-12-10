// SPDX-License-Identifier: BSD-3-Clause
// tb_tang_usb_test.v -- tang_usb_test_top (copied from ulx3s/us2_test/sim/tb_us2_test.v, board top swapped; the module keeps
// the name tb_us2_test because the host model usb_tasks.v refers to tb_us2_test.dut) with the upstream USB host model (usb_tasks.v, ulixxe/usb_cdc, MIT):
// the full enumeration test (usb_test_1ch.v test_usb: descriptors, addresses, configuration, CDC requests), then the soak
// commands: identify, downlink (clean and with one wrong byte), uplink, echo.
// Run: python ulx3s/us2_test/sim/run_sim.py   (iverilog -DSIM)
`timescale 1 ns/10 ps
`define BIT_TIME (1000/12)
`define CLK_PER (1000/48)

module tb_us2_test ( );
`define USB_CDC_INST tb_us2_test.dut.u_usb_cdc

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

   reg clk;
   initial clk = 0;
   // The host model's bit time is the integer `BIT_TIME = 83 ns (1000/12 truncated), so the device clock runs at 4 bits per 83 ns
   // (48.19 MHz) to keep both sides at the same bit rate. Upstream's `CLK_PER (1000/48 = 20 ns, 50 MHz) is 3.6 % off: its 8-byte
   // packets survive that, 64-byte packets of random data do not (the receiver loses bit sync).
   always @(clk or power_on) if (power_on | clk) #(10.375) clk <= ~clk;
   always @(negedge power_on) dut.rst_sq <= 2'b00;

   wire usb_p, usb_n, usb_pu;
   wire [7:0] led;
   wire uart_tx;
   tang_usb_test_top dut (.sys_clk(clk), .usb_dp(usb_p), .usb_dn(usb_n), .usb_pu(usb_pu),
                          .usb_rxdp_p(1'b0), .usb_rxdp_n(1'b0), .usb_rxdn_p(1'b0), .usb_rxdn_n(1'b0), .usb_term_p(1'b0), .usb_term_n(1'b0),
                          .uart_tx(uart_tx));
   assign led = {5'd0, dut.err, dut.act, dut.configured};   // the ULX3S test's LED bits 0..2

   assign usb_p = dp_force;
   assign usb_n = dn_force;
   assign (pull1, highz0) usb_p = usb_pu;           // 1.5 kOhm device pull-up
   assign (highz1, weak0) usb_p = 1'b0;             // 15 kOhm host pull-downs
   assign (highz1, weak0) usb_n = 1'b0;
   assign dp_sense = usb_p;
   assign dn_sense = usb_n;

   reg [6:0]  address;
   integer   verbose = 0;
   integer dbg_bytes = 0;
   always @(posedge clk) if (dut.out_valid & dut.out_ready) begin dbg_bytes = dbg_bytes + 1;
      if ($time > 36700000 && verbose) $display("    %t app byte %0d = %02x st=%0d", $time, dbg_bytes, dut.out_data, dut.u_app.st); end
   always @(posedge dut.tx_en) if ($time > 36700000 && verbose) $display("    %t device tx", $time);
   reg [15:0] datain_toggle;
   reg [15:0] dataout_toggle;

   // ---------------- the soak test sequence (as us2_soak_app.v / us2_soak.c) ----------------
   reg [31:0] px;
   function [31:0] xs(input [31:0] v);
      reg [31:0] t;
      begin t = v ^ (v << 13); t = t ^ (t >> 17); xs = t ^ (t << 5); end
   endfunction
   function [7:0] prbs_next(input dummy);
      begin px = xs(px); prbs_next = px[7:0]; end
   endfunction

   reg [7:0] rx_buf [0:4095];
   integer   rx_n;
   integer   PKT = 64;

   // send n bytes from tx_buf[0..n-1] on the bulk OUT endpoint (up to 128 per call of the upstream task)
   reg [7:0] tx_buf [0:4095];
   task automatic send_bytes(input integer n);
      reg [8*MAX_BYTES-1:0] v;
      integer i, j, k;
      begin
         i = 0;
         if (verbose) $display("  %t send %0d (%0s)", $time, n, test);
         while (i < n) begin
            k = (n - i > MAX_BYTES) ? MAX_BYTES : n - i;
            v = 0;
            for (j = 0; j < k; j = j + 1) v = (v << 8) | tx_buf[i + j];
            test_data_out(address, ENDP_BULK, v, k, PID_ACK, PKT, 400000/83*`BIT_TIME, 0, dataout_toggle);
            i = i + k;
         end
      end
   endtask

   // read exactly n bytes from the bulk IN endpoint into rx_buf (NAKs retried; more data than n is an error)
   task automatic read_bytes(input integer n);
      reg [3:0]  pid;
      reg [6:0]  pa;
      reg [3:0]  pe;
      reg [10:0] pf;
      reg [8*MAX_BYTES-1:0] pd, pk;
      integer pb, j;
      time t0;
      begin : u_read
         rx_n = 0; t0 = $time;
         if (verbose) $display("  %t read %0d (%0s)", $time, n, test);
         while (rx_n < n) begin
            token_tx(PID_IN, address, ENDP_BULK, 8, `BIT_TIME);
            packet_rx(pid, pa, pe, pf, pd, pb, `BIT_TIME, 6);
            #(1*`BIT_TIME);
            if (pid == PID_DATA0 || pid == PID_DATA1) begin
               `assert_error("read_bytes(): DATA toggle", pid, datain_toggle[ENDP_BULK] ? PID_DATA1 : PID_DATA0)
               handshake_tx(PID_ACK, 8, `BIT_TIME);
               datain_toggle[ENDP_BULK] = ~datain_toggle[ENDP_BULK];
               pk = pd >> 8*(MAX_BYTES - pb);
               for (j = 0; j < pb; j = j + 1) begin
                  if (rx_n < n) rx_buf[rx_n] = pk[8*(pb-1-j) +: 8];
                  else begin `report_error("read_bytes(): more bytes than expected") end
                  rx_n = rx_n + 1;
               end
               t0 = $time;
            end else if (pid == PID_NAK) begin
               if ($time - t0 > 2000000/83*`BIT_TIME) begin `report_error("read_bytes(): timeout (NAK)") disable u_read; end
               #(20*`BIT_TIME);
            end else begin
               `report_error("read_bytes(): unexpected PID")
               disable u_read;
            end
         end
      end
   endtask

   task automatic send_cmd(input [7:0] op, input [31:0] len);
      begin
         tx_buf[0] = "U"; tx_buf[1] = "2"; tx_buf[2] = op; tx_buf[3] = 8'd0;
         tx_buf[4] = len[7:0]; tx_buf[5] = len[15:8]; tx_buf[6] = len[23:16]; tx_buf[7] = len[31:24];
         send_bytes(8);
      end
   endtask

   function [31:0] le32(input integer at);
      le32 = {rx_buf[at+3], rx_buf[at+2], rx_buf[at+1], rx_buf[at]};
   endfunction

   integer i, n, bad_at;

   // downlink: n bytes of the sequence, one of them wrong if bad_at >= 0; check the report
   task automatic down_test(input integer len, input integer wrong_at);
      integer k, c;
      begin
         send_cmd("D", len);
         px = 32'h2545F491;
         k = 0;
         while (k < len) begin
            c = (len - k > 512) ? 512 : len - k;
            for (i = 0; i < c; i = i + 1) begin tx_buf[i] = prbs_next(0); if (k + i == wrong_at) tx_buf[i] = tx_buf[i] ^ 8'h40; end
            send_bytes(c);
            k = k + c;
         end
         read_bytes(16);
         `assert_error("D report magic", le32(0), "DR2U")
         `assert_error("D report byte count", le32(4), len)
         `assert_error("D report wrong bytes", le32(8), (wrong_at >= 0) ? 1 : 0)
         $display("  D %0d bytes: report %0d bytes, %0d wrong, %0d clocks (%0.2f MB/s at the board over the simulated host)",
                  len, le32(4), le32(8), le32(12), le32(4) * 48.0 / le32(12));
      end
   endtask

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
      wait_idle(20000000/83*`BIT_TIME);
      #(100000/83*`BIT_TIME);

      test_usb(address, datain_toggle, dataout_toggle);
      `assert_error("configured LED", led[0], 1'b1)
      $display("enumeration: PASS (address %0d, configured)", address);

      test = "identify";
      send_cmd("I", 0);
      read_bytes(16);
      `assert_error("I reply", {le32(4), le32(0)}, "1KAOS2SU")
      `assert_error("I version", le32(8), 1)
      $display("identify: US2SOAK1 version %0d", le32(8));

      test = "downlink";
      down_test(1000, -1);
      `assert_error("error LED clear", led[2], 1'b0)
      down_test(300, 123);
      `assert_error("error LED set", led[2], 1'b1)

      test = "junk before a command";
      tx_buf[0] = 8'hAA; tx_buf[1] = "U"; tx_buf[2] = "U"; tx_buf[3] = 8'h00;
      send_bytes(4);
      send_cmd("I", 0);
      read_bytes(16);
      `assert_error("I reply after junk", {le32(4), le32(0)}, "1KAOS2SU")

      test = "uplink";
      send_cmd("U", 700);
      read_bytes(700);
      px = 32'h2545F491; bad_at = -1;
      for (i = 0; i < 700; i = i + 1) if (rx_buf[i] != prbs_next(0) && bad_at < 0) bad_at = i;
      `assert_error("uplink sequence (first wrong byte)", bad_at, -1)
      $display("uplink: 700 bytes, sequence %s", (bad_at < 0) ? "OK" : "WRONG");

      test = "echo";
      send_cmd("E", 150);
      for (n = 0; n < 3; n = n + 1) begin
         for (i = 0; i < 50; i = i + 1) tx_buf[i] = n * 50 + i * 7;
         send_bytes(50);
         read_bytes(50);
         for (i = 0; i < 50; i = i + 1) `assert_error("echo byte", rx_buf[i], (n * 50 + i * 7) & 8'hFF)
      end
      $display("echo: 150 bytes OK");

      test = "back to commands";
      send_cmd("I", 0);
      read_bytes(16);
      `assert_error("I reply after echo", {le32(4), le32(0)}, "1KAOS2SU")

      if (errors == 0) $display("ALL PASS");
      else $display("FAILED: %0d errors", errors);
      $finish;
   end
endmodule
