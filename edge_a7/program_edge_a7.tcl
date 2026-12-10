# SPDX-License-Identifier: BSD-3-Clause
# program_edge_a7.tcl   load a bitstream into the Edge Artix-7 over its on-board USB-JTAG (volatile; lost at power-off)
#   vivado -mode batch -source edge_a7/program_edge_a7.tcl -tclargs build_a7/m5_a7_192.bit
# For a permanent image, program build_a7/<name>.mcs into the board's SPI flash with Vivado's Hardware Manager
# ("Add Configuration Memory Device", choose the flash part fitted to the board).
set bit [lindex $argv 0]
if {$bit eq "" || ![file exists $bit]} { error "usage: -tclargs <file.bit>  ('$bit' not found)" }
open_hw_manager
connect_hw_server
open_hw_target
set dev [lindex [get_hw_devices xc7a*] 0]
if {$dev eq ""} { error "no Artix-7 found on the JTAG chain (USB cable / driver / board power?)" }
current_hw_device $dev
set_property PROGRAM.FILE $bit $dev
program_hw_devices $dev
puts "programmed $dev with $bit"
close_hw_manager
