ENTRY(Reset_Handler)
MEMORY {
    FLASH (rx) : ORIGIN = 0x08020000, LENGTH = 896K
    DTCM (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}
SECTIONS {
    .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
    .text : { *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
    .ARM.exidx : { *(.ARM.exidx*) } > FLASH
    .diag (NOLOAD) : { _zero_start = .; KEEP(*(.diag)) . = ALIGN(4); } > DTCM
    .bss (NOLOAD) : { *(.bss*) *(COMMON) . = ALIGN(4); _zero_end = .; } > DTCM
    .data : { *(.data*) } > DTCM
    ASSERT(SIZEOF(.data) == 0, "No initialized writable data allowed")
    ASSERT(_zero_end < 0x2001E000, "Stack overlap")
    /DISCARD/ : { *(.comment) *(.note*) *(.eh_frame*) }
}
