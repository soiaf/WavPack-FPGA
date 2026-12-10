// SPDX-License-Identifier: BSD-3-Clause
// wv_defines.v -- first file of the MiSTer build: Quartus does not define SYNTHESIS by itself; common/rtl keeps its
// simulation-only code (fault injection with $value$plusargs, checks with $display) under `ifndef SYNTHESIS. BSD.
`ifndef SYNTHESIS
`define SYNTHESIS
`endif
