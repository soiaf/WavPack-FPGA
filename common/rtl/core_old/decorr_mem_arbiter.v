// SPDX-License-Identifier: BSD-3-Clause
// decorr_mem_arbiter.v   routes the active decorrelation core to the shared sample-buffer port
//
// Purely combinational and stateless: the nine cores never run at the same time, so there is nothing to arbitrate, only to route.
// `core_sel` picks whose mem_req / mem_wr_en / mem_addr / mem_wr_data reach the port (a mux, not an OR, so a stray request from an
// unselected core cannot get through); the port's mem_ready / mem_rd_valid go back only to the selected core; mem_rd_data is broadcast
// (a core samples it only in the cycle its own mem_rd_valid is high).
// Invariant (kept by the fusion module, not enforced here): core_sel changes only while the previously selected core is idle on the port.
// `core_sel` comes from the fusion module's dispatch logic, not from the cores' busy flags, because a core issues host loads while not busy.
// Encoding CORE_*: 0 t17, 1 t18, 2 neg1, 3 neg2, 4 neg3, 5 generic, 6 mono t17, 7 mono t18, 8 mono generic; 9..15 reserved (safe no-op).
// The nine port groups are written out in full (no generate) so a copy-paste slip shows in a diff.

module decorr_mem_arbiter #(
    parameter LOGICAL_ADDR_WIDTH = 22,  // must match the connected
                                         // port width: must equal the sample port and every core's LOGICAL_ADDR_WIDTH
    parameter SAMPLE_WIDTH       = 32
) (
    input wire [3:0] core_sel,

    // ---- decorr_term17 ----
    input  wire                              t17_mem_req,
    input  wire                              t17_mem_wr_en,
    input  wire [LOGICAL_ADDR_WIDTH-1:0]     t17_mem_addr,
    input  wire signed [SAMPLE_WIDTH-1:0]    t17_mem_wr_data,
    output wire                              t17_mem_ready,
    output wire                              t17_mem_rd_valid,
    output wire signed [SAMPLE_WIDTH-1:0]    t17_mem_rd_data,

    // ---- decorr_term18 ----
    input  wire                              t18_mem_req,
    input  wire                              t18_mem_wr_en,
    input  wire [LOGICAL_ADDR_WIDTH-1:0]     t18_mem_addr,
    input  wire signed [SAMPLE_WIDTH-1:0]    t18_mem_wr_data,
    output wire                              t18_mem_ready,
    output wire                              t18_mem_rd_valid,
    output wire signed [SAMPLE_WIDTH-1:0]    t18_mem_rd_data,

    // ---- decorr_term_neg1 ----
    input  wire                              n1_mem_req,
    input  wire                              n1_mem_wr_en,
    input  wire [LOGICAL_ADDR_WIDTH-1:0]     n1_mem_addr,
    input  wire signed [SAMPLE_WIDTH-1:0]    n1_mem_wr_data,
    output wire                              n1_mem_ready,
    output wire                              n1_mem_rd_valid,
    output wire signed [SAMPLE_WIDTH-1:0]    n1_mem_rd_data,

    // ---- decorr_term_neg2 ----
    input  wire                              n2_mem_req,
    input  wire                              n2_mem_wr_en,
    input  wire [LOGICAL_ADDR_WIDTH-1:0]     n2_mem_addr,
    input  wire signed [SAMPLE_WIDTH-1:0]    n2_mem_wr_data,
    output wire                              n2_mem_ready,
    output wire                              n2_mem_rd_valid,
    output wire signed [SAMPLE_WIDTH-1:0]    n2_mem_rd_data,

    // ---- decorr_term_neg3 ----
    input  wire                              n3_mem_req,
    input  wire                              n3_mem_wr_en,
    input  wire [LOGICAL_ADDR_WIDTH-1:0]     n3_mem_addr,
    input  wire signed [SAMPLE_WIDTH-1:0]    n3_mem_wr_data,
    output wire                              n3_mem_ready,
    output wire                              n3_mem_rd_valid,
    output wire signed [SAMPLE_WIDTH-1:0]    n3_mem_rd_data,

    // ---- decorr_generic (stereo) ----
    input  wire                              gen_mem_req,
    input  wire                              gen_mem_wr_en,
    input  wire [LOGICAL_ADDR_WIDTH-1:0]     gen_mem_addr,
    input  wire signed [SAMPLE_WIDTH-1:0]    gen_mem_wr_data,
    output wire                              gen_mem_ready,
    output wire                              gen_mem_rd_valid,
    output wire signed [SAMPLE_WIDTH-1:0]    gen_mem_rd_data,

    // ---- decorr_mono_term17 ----
    input  wire                              t17m_mem_req,
    input  wire                              t17m_mem_wr_en,
    input  wire [LOGICAL_ADDR_WIDTH-1:0]     t17m_mem_addr,
    input  wire signed [SAMPLE_WIDTH-1:0]    t17m_mem_wr_data,
    output wire                              t17m_mem_ready,
    output wire                              t17m_mem_rd_valid,
    output wire signed [SAMPLE_WIDTH-1:0]    t17m_mem_rd_data,

    // ---- decorr_mono_term18 ----
    input  wire                              t18m_mem_req,
    input  wire                              t18m_mem_wr_en,
    input  wire [LOGICAL_ADDR_WIDTH-1:0]     t18m_mem_addr,
    input  wire signed [SAMPLE_WIDTH-1:0]    t18m_mem_wr_data,
    output wire                              t18m_mem_ready,
    output wire                              t18m_mem_rd_valid,
    output wire signed [SAMPLE_WIDTH-1:0]    t18m_mem_rd_data,

    // ---- decorr_mono_generic ----
    input  wire                              genm_mem_req,
    input  wire                              genm_mem_wr_en,
    input  wire [LOGICAL_ADDR_WIDTH-1:0]     genm_mem_addr,
    input  wire signed [SAMPLE_WIDTH-1:0]    genm_mem_wr_data,
    output wire                              genm_mem_ready,
    output wire                              genm_mem_rd_valid,
    output wire signed [SAMPLE_WIDTH-1:0]    genm_mem_rd_data,

    // ---- shared physical-side logical port -- connect directly to ONE
    //      sdram_sample_port.v instance's logical req/valid side ----
    output reg                               port_req,
    output reg                               port_wr_en,
    output reg  [LOGICAL_ADDR_WIDTH-1:0]     port_addr,
    output reg  signed [SAMPLE_WIDTH-1:0]    port_wr_data,
    input  wire                              port_ready,
    input  wire                              port_rd_valid,
    input  wire signed [SAMPLE_WIDTH-1:0]    port_rd_data
);

    localparam CORE_T17         = 4'd0,
               CORE_T18         = 4'd1,
               CORE_NEG1        = 4'd2,
               CORE_NEG2        = 4'd3,
               CORE_NEG3        = 4'd4,
               CORE_GENERIC     = 4'd5,
               CORE_MONO_T17    = 4'd6,
               CORE_MONO_T18    = 4'd7,
               CORE_MONO_GENERIC = 4'd8;

    always @* begin
        port_req     = 1'b0;
        port_wr_en   = 1'b0;
        port_addr    = {LOGICAL_ADDR_WIDTH{1'b0}};
        port_wr_data = {SAMPLE_WIDTH{1'b0}};
        case (core_sel)
            CORE_T17: begin
                port_req     = t17_mem_req;
                port_wr_en   = t17_mem_wr_en;
                port_addr    = t17_mem_addr;
                port_wr_data = t17_mem_wr_data;
            end
            CORE_T18: begin
                port_req     = t18_mem_req;
                port_wr_en   = t18_mem_wr_en;
                port_addr    = t18_mem_addr;
                port_wr_data = t18_mem_wr_data;
            end
            CORE_NEG1: begin
                port_req     = n1_mem_req;
                port_wr_en   = n1_mem_wr_en;
                port_addr    = n1_mem_addr;
                port_wr_data = n1_mem_wr_data;
            end
            CORE_NEG2: begin
                port_req     = n2_mem_req;
                port_wr_en   = n2_mem_wr_en;
                port_addr    = n2_mem_addr;
                port_wr_data = n2_mem_wr_data;
            end
            CORE_NEG3: begin
                port_req     = n3_mem_req;
                port_wr_en   = n3_mem_wr_en;
                port_addr    = n3_mem_addr;
                port_wr_data = n3_mem_wr_data;
            end
            CORE_GENERIC: begin
                port_req     = gen_mem_req;
                port_wr_en   = gen_mem_wr_en;
                port_addr    = gen_mem_addr;
                port_wr_data = gen_mem_wr_data;
            end
            CORE_MONO_T17: begin
                port_req     = t17m_mem_req;
                port_wr_en   = t17m_mem_wr_en;
                port_addr    = t17m_mem_addr;
                port_wr_data = t17m_mem_wr_data;
            end
            CORE_MONO_T18: begin
                port_req     = t18m_mem_req;
                port_wr_en   = t18m_mem_wr_en;
                port_addr    = t18m_mem_addr;
                port_wr_data = t18m_mem_wr_data;
            end
            CORE_MONO_GENERIC: begin
                port_req     = genm_mem_req;
                port_wr_en   = genm_mem_wr_en;
                port_addr    = genm_mem_addr;
                port_wr_data = genm_mem_wr_data;
            end
            default: begin
            end
        endcase
    end

    assign t17_mem_ready     = (core_sel == CORE_T17)          ? port_ready    : 1'b0;
    assign t17_mem_rd_valid  = (core_sel == CORE_T17)          ? port_rd_valid : 1'b0;
    assign t17_mem_rd_data   = port_rd_data;

    assign t18_mem_ready     = (core_sel == CORE_T18)          ? port_ready    : 1'b0;
    assign t18_mem_rd_valid  = (core_sel == CORE_T18)          ? port_rd_valid : 1'b0;
    assign t18_mem_rd_data   = port_rd_data;

    assign n1_mem_ready      = (core_sel == CORE_NEG1)         ? port_ready    : 1'b0;
    assign n1_mem_rd_valid   = (core_sel == CORE_NEG1)         ? port_rd_valid : 1'b0;
    assign n1_mem_rd_data    = port_rd_data;

    assign n2_mem_ready      = (core_sel == CORE_NEG2)         ? port_ready    : 1'b0;
    assign n2_mem_rd_valid   = (core_sel == CORE_NEG2)         ? port_rd_valid : 1'b0;
    assign n2_mem_rd_data    = port_rd_data;

    assign n3_mem_ready      = (core_sel == CORE_NEG3)         ? port_ready    : 1'b0;
    assign n3_mem_rd_valid   = (core_sel == CORE_NEG3)         ? port_rd_valid : 1'b0;
    assign n3_mem_rd_data    = port_rd_data;

    assign gen_mem_ready     = (core_sel == CORE_GENERIC)      ? port_ready    : 1'b0;
    assign gen_mem_rd_valid  = (core_sel == CORE_GENERIC)      ? port_rd_valid : 1'b0;
    assign gen_mem_rd_data   = port_rd_data;

    assign t17m_mem_ready    = (core_sel == CORE_MONO_T17)     ? port_ready    : 1'b0;
    assign t17m_mem_rd_valid = (core_sel == CORE_MONO_T17)     ? port_rd_valid : 1'b0;
    assign t17m_mem_rd_data  = port_rd_data;

    assign t18m_mem_ready    = (core_sel == CORE_MONO_T18)     ? port_ready    : 1'b0;
    assign t18m_mem_rd_valid = (core_sel == CORE_MONO_T18)     ? port_rd_valid : 1'b0;
    assign t18m_mem_rd_data  = port_rd_data;

    assign genm_mem_ready    = (core_sel == CORE_MONO_GENERIC) ? port_ready    : 1'b0;
    assign genm_mem_rd_valid = (core_sel == CORE_MONO_GENERIC) ? port_rd_valid : 1'b0;
    assign genm_mem_rd_data  = port_rd_data;

endmodule
