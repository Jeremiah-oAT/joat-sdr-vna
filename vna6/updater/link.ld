ENTRY(Reset_Handler)
MEMORY {
    FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 128K
    AXI (rwx) : ORIGIN = 0x24070000, LENGTH = 64K
}
SECTIONS {
    .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
    .text : { *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
    .ARM.exidx : { *(.ARM.exidx*) } > FLASH
    .bss (NOLOAD) : { _zero_start = .; *(.bss*) *(COMMON) . = ALIGN(4); _zero_end = .; } > AXI
    .data : { *(.data*) } > AXI
    ASSERT(SIZEOF(.data) == 0, "No initialized writable data allowed")
    ASSERT(_zero_end < 0x2407C000, "Stack overlap")
    /DISCARD/ : { *(.comment) *(.note*) *(.eh_frame*) }
}
