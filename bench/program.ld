/* CODE_ORIGIN is 0x20000000 for the SPI flash and 0x80000000 for the VPI RAM. */
ENTRY(_start)
SECTIONS {
    . = CODE_ORIGIN;
    .text : { *(.init) *(.text*) *(.rodata*) *(.srodata*) *(.data*) *(.sdata*) }
    . = 0x80010000;
    .bss : { *(.sbss*) *(.bss*) *(COMMON) }
}
