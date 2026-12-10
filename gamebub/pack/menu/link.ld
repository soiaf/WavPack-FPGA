/* SPDX-License-Identifier: BSD-3-Clause */
/* link.ld -- the menu program in gbpk_menu.v's 12 KB RAM: program, data and stack in the first 9 KB, the FileRead buffer
   (tables) in the last 3 KB (0x2400, the host bus's 0x0005_2400). BSD. */
ENTRY(_start)
MEMORY { RAM (rwx) : ORIGIN = 0x00000000, LENGTH = 0x2400 }
SECTIONS {
    .text : { KEEP(*(.text.start)) *(.text*) *(.rodata*) *(.srodata*) } > RAM
    .data : { *(.data*) *(.sdata*) } > RAM
    .bss : { __bss_start = .; *(.bss*) *(.sbss*) *(COMMON) . = ALIGN(4); __bss_end = .; } > RAM
    __stack_top = ORIGIN(RAM) + LENGTH(RAM);
    /DISCARD/ : { *(.comment) *(.riscv.attributes) *(.eh_frame*) }
}
