// SPDX-License-Identifier: BSD-3-Clause
// gowin_defines.v -- first file of the Gowin build: Vivado and Yosys define SYNTHESIS by themselves, GowinSynthesis does not.
// common/rtl keeps its simulation-only code (fault injection with $value$plusargs, checks with $display) under `ifndef SYNTHESIS.
`define SYNTHESIS
// GOWIN: Gowin-only attributes in common/rtl (distributed RAM for combinationally read arrays; Yosys rejects that value).
`define GOWIN
