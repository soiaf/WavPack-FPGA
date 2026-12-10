// SPDX-License-Identifier: BSD-3-Clause
`timescale 1ns/1ps
// m4_top_tb.v -- pin-level test of the whole M4 top level.
// Plays a stream written by wv_stream_gen (PREFIX.stream.hex: RESET, CONFIG, START, BLOCK/DATA..., END)
// into ftdi_txd at 3,000,000 baud, receives everything on ftdi_rxd (STATUS 0x81, BLOCK_DONE 0x82,
// SAMPLES 0x83), and checks: frame CRCs and sequence numbers, SAMPLES word_index continuity, every
// output word against PREFIX.out.hex, every BLOCK_DONE against PREFIX.blk.hex, and the final STATUS
// (data_crc = CRC-32 of the expected words, blocks_done = nblk, no drops, flags clean).
// The received bytes are also written to PREFIX.uplink.hex so the PC tool can parse the real RTL output.
// plusargs: +pre=PREFIX +len=N +nout=N +nblk=N [+maxclk=N]
module m4_top_tb;
    reg clk = 1'b0;
    always #20 clk = ~clk;                // 25 MHz
    reg [6:0] btn = 7'b0000000;
    reg ftdi_txd = 1'b1;
    wire ftdi_rxd;
    wire [7:0] led;

    m4_top #(.FIFO_AW(16), .RX_TIMEOUT(250000), .STATUS_PERIOD(250000), .SF_AW(12)) dut (
        .clk_25mhz(clk), .btn(btn), .led(led), .ftdi_txd(ftdi_txd), .ftdi_rxd(ftdi_rxd)
    );

    function [15:0] crc16_byte; input [15:0] c; input [7:0] d; reg [15:0] x; integer i;
        begin x = c ^ {d, 8'h00}; for (i = 0; i < 8; i = i + 1) x = x[15] ? ((x << 1) ^ 16'h1021) : (x << 1); crc16_byte = x; end
    endfunction
    function [31:0] crc32_word; input [31:0] c; input [31:0] d; reg [31:0] x; integer i;
        begin x = c ^ d; for (i = 0; i < 32; i = i + 1) x = x[0] ? ((x >> 1) ^ 32'hEDB88320) : (x >> 1); crc32_word = x; end
    endfunction

    localparam real BIT = 333.3333;
    reg [7:0]  stream [0:131071];
    reg [31:0] expout [0:65535];
    reg [31:0] expblk [0:4095];
    reg [8*256-1:0] pre, fname, sname;
    integer len, nout, nblk, maxclk, errors = 0;
    integer f_up;

    // ---------- serial transmit (PC -> FPGA) ----------
    task uart_byte; input [7:0] b; integer i;
        begin
            ftdi_txd = 1'b0; #(BIT);
            for (i = 0; i < 8; i = i + 1) begin ftdi_txd = b[i]; #(BIT); end
            ftdi_txd = 1'b1; #(BIT);
        end
    endtask

    // ---------- serial receive (FPGA -> PC) + frame parser ----------
    reg [7:0] rcur;
    integer ri;
    integer fst = 0, fn = 0, flen = 0;
    reg [7:0] fb [0:700];
    reg [15:0] frc;
    integer n_words = 0, n_bd = 0, n_st = 0, n_sm = 0, bad_frames = 0;
    integer exp_sm_seq = 0, exp_bd_seq = 0;
    reg [31:0] s_dcrc, s_desc, s_cons; reg [15:0] s_seq; reg [7:0] s_flags;
    reg [31:0] s_ok, s_bad, s_dseq, s_dovf;
    integer j, w;
    reg [31:0] v, wi;

    task on_frame; integer k;
        begin
            frc = 16'hFFFF;
            for (k = 1; k < 6 + flen; k = k + 1) frc = crc16_byte(frc, fb[k]);
            if (frc !== {fb[7 + flen], fb[6 + flen]}) begin
                bad_frames = bad_frames + 1; errors = errors + 1; $display("ERROR: uplink frame CRC (type %02x)", fb[1]);
            end else if (fb[1] == 8'h83) begin
                wi = {fb[9], fb[8], fb[7], fb[6]};
                // header bytes: A5 83 seq(2) len(2) then payload; payload[0..3] = word_index
                wi = {fb[9], fb[8], fb[7], fb[6]};
                if ({fb[3], fb[2]} !== exp_sm_seq[15:0]) begin errors = errors + 1; $display("ERROR: SAMPLES seq %0d expected %0d", {fb[3], fb[2]}, exp_sm_seq); end
                exp_sm_seq = exp_sm_seq + 1; n_sm = n_sm + 1;
                if (wi !== n_words) begin errors = errors + 1; $display("ERROR: SAMPLES word_index %0d expected %0d", wi, n_words); end
                for (k = 0; k < (flen - 4) / 4; k = k + 1) begin
                    v = {fb[6 + 4 + 4*k + 3], fb[6 + 4 + 4*k + 2], fb[6 + 4 + 4*k + 1], fb[6 + 4 + 4*k]};
                    if (n_words < nout) begin
                        if (v !== expout[n_words]) begin errors = errors + 1; if (errors <= 20) $display("ERROR: word %0d = %08x expected %08x", n_words, v, expout[n_words]); end
                    end else begin errors = errors + 1; if (errors <= 20) $display("ERROR: extra word %0d = %08x", n_words, v); end
                    n_words = n_words + 1;
                end
            end else if (fb[1] == 8'h82) begin
                if ({fb[3], fb[2]} !== exp_bd_seq[15:0]) begin errors = errors + 1; $display("ERROR: BD seq mismatch"); end
                exp_bd_seq = exp_bd_seq + 1;
                if (n_bd < nblk) begin
                    if ({fb[9], fb[8], fb[7], fb[6]} !== expblk[4*n_bd] || {fb[13], fb[12], fb[11], fb[10]} !== expblk[4*n_bd+1] ||
                        {fb[17], fb[16], fb[15], fb[14]} !== expblk[4*n_bd+2] || {fb[21], fb[20], fb[19], fb[18]} !== expblk[4*n_bd+3]) begin
                        errors = errors + 1;
                        $display("ERROR: BD %0d got idx %0d flags %08x crc %08x frames %0d; expected idx %0d flags %08x crc %08x frames %0d", n_bd,
                            {fb[9], fb[8], fb[7], fb[6]}, {fb[13], fb[12], fb[11], fb[10]}, {fb[17], fb[16], fb[15], fb[14]}, {fb[21], fb[20], fb[19], fb[18]},
                            expblk[4*n_bd], expblk[4*n_bd+1], expblk[4*n_bd+2], expblk[4*n_bd+3]);
                    end
                end else begin errors = errors + 1; $display("ERROR: extra BLOCK_DONE"); end
                n_bd = n_bd + 1;
            end else if (fb[1] == 8'h81) begin
                s_seq = {fb[3], fb[2]}; s_flags = fb[8];
                s_cons = {fb[12], fb[11], fb[10], fb[9]}; s_desc = {fb[16], fb[15], fb[14], fb[13]};
                s_dcrc = {fb[25], fb[24], fb[23], fb[22]};   // data_crc (payload 16..19)
                s_dseq = {fb[29], fb[28], fb[27], fb[26]};   // desc_crc (payload 20..23) = {bad, done}
                s_ok   = {fb[33], fb[32], fb[31], fb[30]};
                s_bad  = {fb[37], fb[36], fb[35], fb[34]};
                n_st = n_st + 1;
            end
        end
    endtask

    task rx_byte; input [7:0] b;
        begin
            if (f_up != 0) $fwrite(f_up, "%02x\n", b);
            case (fst)
                0: if (b == 8'hA5) begin fb[0] = b; fn = 1; fst = 1; end
                1: begin fb[fn] = b; fn = fn + 1; if (fn == 6) begin flen = {fb[5], fb[4]}; fst = 2; end end
                default: begin
                    fb[fn] = b; fn = fn + 1;
                    if (fn == 6 + flen + 2) begin on_frame; fst = 0; end
                end
            endcase
        end
    endtask

    always @(negedge ftdi_rxd) begin : rxproc
        #(BIT * 1.5);
        for (ri = 0; ri < 8; ri = ri + 1) begin rcur[ri] = ftdi_rxd; #(BIT); end
        rx_byte(rcur);
    end

    // ---------- main ----------
    reg [31:0] ecrc;
    integer clkcount = 0, reps, pass;
    always @(posedge clk) clkcount <= clkcount + 1;
    task one_pass;
        begin
            n_words = 0; n_bd = 0; n_sm = 0; exp_sm_seq = 0; exp_bd_seq = 0; bad_frames = 0;
            for (j = 0; j < len; j = j + 1) uart_byte(stream[j]);
            // wait for all words and all BLOCK_DONE records
            while ((n_words < nout || n_bd < nblk) && clkcount < maxclk) begin #1000; end
            // let STATUS frames arrive that reflect the end state (periodic, 10 ms)
            w = n_st;
            while (n_st < w + 2 && clkcount < maxclk + 600000) begin #1000; end
            $display("pass %0d received: %0d words in %0d SAMPLES frames, %0d BLOCK_DONE, %0d STATUS, %0d bad frames, %0d clocks",
                     pass, n_words, n_sm, n_bd, n_st, bad_frames, clkcount);
            if (n_words !== nout) begin errors = errors + 1; $display("ERROR: %0d words received, expected %0d", n_words, nout); end
            if (n_bd !== nblk) begin errors = errors + 1; $display("ERROR: %0d BLOCK_DONE received, expected %0d", n_bd, nblk); end
            ecrc = 32'hFFFFFFFF; for (j = 0; j < nout; j = j + 1) ecrc = crc32_word(ecrc, expout[j]);
            if (s_dcrc !== ecrc) begin errors = errors + 1; $display("ERROR: STATUS data_crc %08x expected %08x", s_dcrc, ecrc); end
            if (s_dseq[15:0] !== nblk) begin errors = errors + 1; $display("ERROR: STATUS blocks_done %0d expected %0d", s_dseq[15:0], nblk); end
            if (s_bad !== 0) begin errors = errors + 1; $display("ERROR: STATUS frames_bad %0d", s_bad); end
            if (s_flags[7] || s_flags[6]) begin errors = errors + 1; $display("ERROR: STATUS flags %02x (BD or sample FIFO overflow)", s_flags); end
        end
    endtask
    initial begin
        if (!$value$plusargs("pre=%s", pre)) begin $display("need +pre="); $finish; end
        if (!$value$plusargs("len=%d", len)) len = 0;
        if (!$value$plusargs("nout=%d", nout)) nout = 0;
        if (!$value$plusargs("nblk=%d", nblk)) nblk = 0;
        if (!$value$plusargs("maxclk=%d", maxclk)) maxclk = 30000000;
        if (!$value$plusargs("reps=%d", reps)) reps = 1;
        if (!$value$plusargs("strm=%s", sname)) $sformat(sname, "%0s.stream.hex", pre);
        $readmemh(sname, stream);
        $sformat(fname, "%0s.out.hex", pre);    $readmemh(fname, expout);
        $sformat(fname, "%0s.blk.hex", pre);    $readmemh(fname, expblk);
        $sformat(fname, "%0s.uplink.hex", pre); f_up = $fopen(fname, "w");
        #5000; btn[0] = 1'b1;
        #20000;
        for (pass = 1; pass <= reps; pass = pass + 1) begin
            one_pass;
            maxclk = maxclk + clkcount;             // each repetition gets its own clock budget
        end
        $fclose(f_up);
        $display("M4 TOP: led=%b  status flags=%02x consumed=%0d expected_seq=%04x", led, s_flags, s_cons, s_seq);
        if (errors == 0) $display("ALL M4 CHECKS PASSED"); else $display("SOME M4 CHECKS FAILED (%0d errors)", errors);
        $finish;
    end
endmodule
