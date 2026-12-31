.syntax unified
.cpu cortex-m7
.thumb
.section .isr_vector,"a",%progbits
.balign 1024
.word 0x20020000
.word Reset_Handler
.word Default_Handler          /* NMI (2) */
.word HardFault_Handler        /* HardFault (3) */
.word Fault_Handler            /* MemManage (4) */
.word Fault_Handler            /* BusFault (5) */
.word Fault_Handler            /* UsageFault (6) */
.rept 4
.word 0
.endr
.word Default_Handler,Default_Handler,0,Default_Handler,Default_Handler
.rept 232
.word Default_Handler
.endr
/* 0x3E0: what the updater looks at, see updater/image.h. pack.py fills in the
 * version, length and check value. The STM32H743 has no interrupts up here. */
.word 0x4136564A, 1, 0, 0x08020000, 0, 0, 0, 0xBEC9A9B5
.section .text.Reset_Handler,"ax",%progbits
.global Reset_Handler
.thumb_func
Reset_Handler:
    cpsid i
    /* The updater at 0x08000000 has already dealt with the update requests. */
    ldr r0, =0xE000ED08
    ldr r1, =0x08020000
    str r1,[r0]
    dsb
    isb
    /* Check if fault data is present from a previous crash.
     * DTCM survives a software reset (NVIC_SystemReset) but NOT
     * a power-on-reset.  If diag.error (offset 0x14) is non-zero,
     * skip zeroing the Diag struct (first 0x11C bytes) so
     * LCD:FAULT? can read the captured registers.              */
    ldr r0, =_zero_start
    ldr r3, [r0]               /* power-on RAM is random: trust it only */
    ldr r2, =0x36414E56        /* if our magic number is there */
    cmp r3, r2
    bne .Lclear
    ldr r3, [r0, #0x14]        /* diag.error */
    cbnz r3, .Lskip_diag
.Lclear:
    /* Normal boot — zero everything (.diag + .bss) */
    ldr r1, =_zero_end
    movs r2,#0
1:  cmp r0,r1
    bhs 2f
    str r2,[r0],#4
    b 1b
2:  bl main
    b .
.Lskip_diag:
    /* Crash recovery — skip first 0x11C bytes (Diag struct),
     * zero only .bss so the rest of the firmware starts clean. */
    add r0, r0, #0x11C
    ldr r1, =_zero_end
    movs r2,#0
3:  cmp r0,r1
    bhs 4f
    str r2,[r0],#4
    b 3b
4:  bl main
    b .

.global Default_Handler
.thumb_func
Default_Handler:
    b .

/* HardFault / BusFault / MemManage / UsageFault handler.
 * Captures fault info into the diag struct, then triggers
 * NVIC_SystemReset.  DTCM survives a software reset, so the
 * Reset_Handler above preserves the data and USB comes back up
 * — the user can query LCD:FAULT? without power-cycling.
 *
 * diag struct offsets:
 *   +0x14   error       — exception number (3=HardFault, 5=BusFault, etc.)
 *   +0x100  fault_pc    — stacked PC (the faulting instruction)
 *   +0x104  fault_lr    — stacked LR
 *   +0x108  fault_cfsr  — Configurable Fault Status Register
 *   +0x10C  fault_hfsr  — HardFault Status Register
 *   +0x110  fault_bfar  — BusFault Address Register
 *   +0x114  fault_mmfar — MemManage Fault Address Register
 *   +0x118  fault_psr   — stacked xPSR
 */

.global HardFault_Handler
.thumb_func
HardFault_Handler:
    tst   lr, #4
    ite   eq
    mrseq r0, msp
    mrsne r0, psp
    ldr   r1, =diag
    movs  r2, #3
    str   r2, [r1, #0x14]           /* error = 3 (HardFault) */
    ldr   r2, [r0, #0x18]           /* stacked PC */
    mov   r3, r1
    add   r3, r3, #0x100
    str   r2, [r3, #0x00]           /* fault_pc @ +0x100 */
    ldr   r2, [r0, #0x14]           /* stacked LR */
    str   r2, [r3, #0x04]           /* fault_lr @ +0x104 */
    ldr   r2, =0xE000ED28
    ldr   r2, [r2]
    str   r2, [r3, #0x08]           /* fault_cfsr @ +0x108 */
    ldr   r2, =0xE000ED2C
    ldr   r2, [r2]
    str   r2, [r3, #0x0C]           /* fault_hfsr @ +0x10C */
    ldr   r2, =0xE000ED38
    ldr   r2, [r2]
    str   r2, [r3, #0x10]           /* fault_bfar @ +0x110 */
    ldr   r2, =0xE000ED34
    ldr   r2, [r2]
    str   r2, [r3, #0x14]           /* fault_mmfar @ +0x114 */
    ldr   r2, [r0, #0x1C]           /* stacked xPSR */
    str   r2, [r3, #0x18]           /* fault_psr @ +0x118 */
    /* Trigger NVIC_SystemReset — DTCM content survives */
    ldr   r2, =0xE000ED0C           /* AIRCR */
    ldr   r3, =0x05FA0004           /* VECTKEY | SYSRESETREQ */
    str   r3, [r2]
    dsb
    b     .                         /* wait for reset to take effect */

.global Fault_Handler
.thumb_func
Fault_Handler:
    tst   lr, #4
    ite   eq
    mrseq r0, msp
    mrsne r0, psp
    ldr   r1, =diag
    mrs   r2, ipsr
    str   r2, [r1, #0x14]           /* error = exception number */
    mov   r3, r1
    add   r3, r3, #0x100
    ldr   r2, [r0, #0x18]
    str   r2, [r3, #0x00]
    ldr   r2, [r0, #0x14]
    str   r2, [r3, #0x04]
    ldr   r2, =0xE000ED28
    ldr   r2, [r2]
    str   r2, [r3, #0x08]
    ldr   r2, =0xE000ED2C
    ldr   r2, [r2]
    str   r2, [r3, #0x0C]
    ldr   r2, =0xE000ED38
    ldr   r2, [r2]
    str   r2, [r3, #0x10]
    ldr   r2, =0xE000ED34
    ldr   r2, [r2]
    str   r2, [r3, #0x14]
    ldr   r2, [r0, #0x1C]
    str   r2, [r3, #0x18]
    ldr   r2, =0xE000ED0C
    ldr   r3, =0x05FA0004
    str   r3, [r2]
    dsb
    b     .
