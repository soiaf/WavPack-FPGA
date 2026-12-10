// SPDX-License-Identifier: BSD-3-Clause
// crc32_frame.v
//
// Combinational CRC-32 (IEEE 802.3 polynomial, reflected, 0xEDB88320) update
// over ONE stereo frame = 8 bytes, in this byte order:
//   left[7:0], left[15:8], left[23:16], left[31:24],
//   right[7:0], right[15:8], right[23:16], right[31:24]
// (i.e. each 32-bit word little-endian, left word first).
//
// The register is NOT inverted at the end: after processing data D starting
// from crc_in = 32'hFFFFFFFF the raw register equals
//   zlib.crc32(D) ^ 32'hFFFFFFFF
// (Python reference: m1_reference.py).

module crc32_frame (
    input  wire [31:0] crc_in,
    input  wire [31:0] left,
    input  wire [31:0] right,
    output wire [31:0] crc_out
);
    reg [31:0] c;
    reg [63:0] d;
    integer i;
    always @* begin
        d = {right, left};
        c = crc_in;
        for (i = 0; i < 64; i = i + 1)
            c = (c >> 1) ^ ((c[0] ^ d[i]) ? 32'hEDB88320 : 32'h00000000);
    end
    assign crc_out = c;
endmodule
