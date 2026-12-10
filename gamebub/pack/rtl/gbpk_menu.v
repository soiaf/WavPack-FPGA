// SPDX-License-Identifier: BSD-3-Clause
// gbpk_menu.v   Game Bub pack core: the menu processor (system clock). BSD (as common/rtl).
// A PicoRV32 (RV32I, picorv32.v) running gamebub/pack/menu/menu.c from its own 12 KB of block RAM (gbpk_menu_ram.v, generated
// with the program in it). It draws the screen (text cells in gbpk_video.v, the cover shown or not), reads the buttons, reads
// the pack's tables and covers through the pack reader's spare FileRead (aux: the bytes land anywhere in the core's address
// space: in this RAM through its second port, or in the cover's memory) and tells the reader what to play.
//
// Its address space:
//   0x0000_0000  RAM (12 KB; the host bus writes it too, at 0x0005_0000 + offset: FileRead's target for tables)
//   0x1000_0000  I/O:
//     +00 R  buttons: [0] A [1] B [2] X [3] Y [4] up [5] down [6] left [7] right [8] L [9] R [10] start [11] select (1 = down)
//     +04 R  milliseconds since reset
//     +08 RW [0] the cover shown
//     +0C W  play track [15:0] (a jump)
//     +10 RW [0] paused
//     +14 R  the reader: [4:0] state, [11:8] error, [12] header read, [31:16] tracks
//     +18 R  [15:0] the track the current run started at, [31:16] runs started (counts)
//     +1C R  frames played in the current run (the player's consumer count)
//     +20 R  [0] run played out, [1] format refused, [2] playing (output running)
//     +24 W  aux FileRead: the target address (host-bus address)
//     +28 W  aux FileRead: the file offset (32 bits: packs are under 4 GB)
//     +2C W  aux FileRead: the length; writing it starts the read
//     +30 R  aux: [0] busy, [1] the last one failed
//     +34 R  aux: bytes the last one brought
//   0x2000_0000  text cells (W): cell i at + 4 i, [9:0] = {attr, Latin-1 code} (gbpk_video.v)
module gbpk_menu #(
    parameter integer SYS_HZ = 16_778_274
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [11:0] buttons,             // (synchronised by the caller)
    // the host bus's writes into the RAM
    input  wire        hb_we,
    input  wire [11:0] hb_wa,
    input  wire [31:0] hb_wd,
    // the screen
    output reg         cover_show,
    output reg         txt_we,
    output reg  [9:0]  txt_wa,
    output reg  [9:0]  txt_wd,
    // the reader
    output reg         play,
    output reg  [15:0] play_trk,
    output reg         paused,
    input  wire [31:0] rd_status,
    input  wire [31:0] rd_run,
    input  wire [31:0] played,
    input  wire [2:0]  pl_flags,
    output reg         aux_req,
    output reg  [31:0] aux_addr,
    output reg  [31:0] aux_off,
    output reg  [31:0] aux_len,
    input  wire        aux_busy,
    input  wire        aux_err,
    input  wire [31:0] aux_got
);
    // ---------------- the processor ----------------
    wire        mem_valid, mem_instr;
    reg         mem_ready;
    wire [31:0] mem_addr, mem_wdata;
    wire [3:0]  mem_wstrb;
    reg  [31:0] mem_rdata;
    picorv32 #(
        .ENABLE_COUNTERS(0), .ENABLE_COUNTERS64(0), .ENABLE_REGS_16_31(1), .ENABLE_REGS_DUALPORT(1), .LATCHED_MEM_RDATA(0),
        .TWO_STAGE_SHIFT(1), .BARREL_SHIFTER(0), .TWO_CYCLE_COMPARE(0), .TWO_CYCLE_ALU(0), .COMPRESSED_ISA(0),
        .CATCH_MISALIGN(0), .CATCH_ILLINSN(0), .ENABLE_PCPI(0), .ENABLE_MUL(0), .ENABLE_FAST_MUL(0), .ENABLE_DIV(0),
        .ENABLE_IRQ(0), .ENABLE_TRACE(0), .REGS_INIT_ZERO(1), .PROGADDR_RESET(32'h0000_0000), .STACKADDR(32'h0000_2400)
    ) u_cpu (
        .clk(clk), .resetn(rst_n), .trap(),
        .mem_valid(mem_valid), .mem_instr(mem_instr), .mem_ready(mem_ready), .mem_addr(mem_addr), .mem_wdata(mem_wdata),
        .mem_wstrb(mem_wstrb), .mem_rdata(mem_rdata),
        .mem_la_read(), .mem_la_write(), .mem_la_addr(), .mem_la_wdata(), .mem_la_wstrb(),
        .pcpi_valid(), .pcpi_insn(), .pcpi_rs1(), .pcpi_rs2(), .pcpi_wr(1'b0), .pcpi_rd(32'd0), .pcpi_wait(1'b0), .pcpi_ready(1'b0),
        .irq(32'd0), .eoi(), .trace_valid(), .trace_data()
    );

    // ---------------- the RAM (the program in it from the start) ----------------
    wire        is_ram = (mem_addr[31:28] == 4'h0);
    wire        is_io  = (mem_addr[31:28] == 4'h1);
    wire        is_txt = (mem_addr[31:28] == 4'h2);
    wire        go     = mem_valid && !mem_ready;
    wire [31:0] ram_q;
    gbpk_menu_ram u_ram (
        .clk(clk), .a_addr(mem_addr[13:2]), .a_we((go && is_ram) ? mem_wstrb : 4'd0), .a_wd(mem_wdata), .a_q(ram_q),
        .b_we(hb_we), .b_addr(hb_wa), .b_wd(hb_wd)
    );

    // ---------------- the I/O ----------------
    localparam integer MS_DIV = SYS_HZ / 1000;
    reg  [31:0] ms;
    reg  [15:0] msc;
    reg         rd_ram;
    reg  [31:0] io_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mem_ready <= 1'b0; rd_ram <= 1'b0; io_q <= 32'd0; ms <= 32'd0; msc <= 16'd0;
            cover_show <= 1'b0; txt_we <= 1'b0; txt_wa <= 10'd0; txt_wd <= 10'd0; play <= 1'b0; play_trk <= 16'd0; paused <= 1'b0;
            aux_req <= 1'b0; aux_addr <= 32'd0; aux_off <= 32'd0; aux_len <= 32'd0;
        end else begin
            mem_ready <= 1'b0; txt_we <= 1'b0; play <= 1'b0; aux_req <= 1'b0;
            if (msc == MS_DIV - 1) begin msc <= 16'd0; ms <= ms + 32'd1; end else msc <= msc + 16'd1;
            if (go) begin
                mem_ready <= 1'b1; rd_ram <= is_ram;
                if (is_txt && mem_wstrb != 4'd0) begin txt_we <= 1'b1; txt_wa <= mem_addr[11:2]; txt_wd <= mem_wdata[9:0]; end
                if (is_io) begin
                    if (mem_wstrb != 4'd0) case (mem_addr[7:2])
                        6'h02: cover_show <= mem_wdata[0];
                        6'h03: begin play <= 1'b1; play_trk <= mem_wdata[15:0]; end
                        6'h04: paused <= mem_wdata[0];
                        6'h09: aux_addr <= mem_wdata;
                        6'h0A: aux_off <= mem_wdata;
                        6'h0B: begin aux_len <= mem_wdata; aux_req <= 1'b1; end
                        default: ;
                    endcase
                    case (mem_addr[7:2])
                        6'h00: io_q <= {20'd0, buttons};
                        6'h01: io_q <= ms;
                        6'h02: io_q <= {31'd0, cover_show};
                        6'h04: io_q <= {31'd0, paused};
                        6'h05: io_q <= rd_status;
                        6'h06: io_q <= rd_run;
                        6'h07: io_q <= played;
                        6'h08: io_q <= {29'd0, pl_flags};
                        // busy from the request on: the reader sees aux_req a clock later
                        6'h0C: io_q <= {30'd0, aux_err, aux_busy | aux_req};
                        6'h0D: io_q <= aux_got;
                        default: io_q <= 32'd0;
                    endcase
                end else io_q <= 32'd0;
            end
        end
    end
    always @(*) mem_rdata = rd_ram ? ram_q : io_q;
endmodule
