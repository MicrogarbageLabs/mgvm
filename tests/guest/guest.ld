/* tests/guest/guest.ld -- code and read-only data from 0x10000 (the tests
 * map it read and execute), data and bss from 0x20000 (read and write). */
ENTRY(_start)
MEMORY {
    code (rx) : ORIGIN = 0x10000, LENGTH = 64K
    data (rw) : ORIGIN = 0x20000, LENGTH = 64K
}
SECTIONS {
    .text : { *(.text.start) *(.text .text.*) } > code
    .rodata : { *(.rodata .rodata.* .srodata .srodata.*) } > code
    .data : { *(.data .data.* .sdata .sdata.*) } > data
    .bss : { *(.bss .bss.* .sbss .sbss.* COMMON) } > data
    /DISCARD/ : { *(.comment) *(.riscv.attributes) *(.note*) *(.eh_frame*) }
}
