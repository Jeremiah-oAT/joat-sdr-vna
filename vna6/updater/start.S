/* VNA6 updater start. Its own stack and variables live in AXI RAM, so that the
 * main firmware's crash record in DTCM survives a restart. GPL-3.0-or-later. */
.syntax unified
.cpu cortex-m7
.thumb
.section .isr_vector,"a",%progbits
.balign 1024
.word 0x24080000
.word Reset_Handler
.rept 254
.word Stop
.endr
.section .text.Reset_Handler,"ax",%progbits
.global Reset_Handler
.thumb_func
Reset_Handler:
    ldr r0, =0x2001FFF0
    ldr r1, [r0]
    ldr r2, [r0, #4]
    movs r3, #0
    str r3, [r0]
    str r3, [r0, #4]
    dsb
    mvns r3, r1
    movs r4, #0
    cmp r2, r3
    bne 1f
    ldr r3, =0x4A4F4154        /* KEY_ROM */
    cmp r1, r3
    beq .Lrom
    ldr r3, =0x4A4F5550        /* KEY_DRIVE */
    cmp r1, r3
    bne 1f
    movs r4, #1
1:  ldr r0, =0xE000ED08
    ldr r1, =0x08000000
    str r1, [r0]
    dsb
    isb
    mov r0, r4
    bl boot                    /* usually does not come back */
    ldr r0, =_zero_start
    ldr r1, =_zero_end
    movs r2, #0
2:  cmp r0, r1
    bhs 3f
    str r2, [r0], #4
    b 2b
3:  bl main
    b .
.Lrom:
    ldr r0, =0x1FF09800        /* the STM32's own loader, chip as after a reset */
    ldr r1, =0xE000ED08
    str r0, [r1]
    dsb
    isb
    ldr r1, [r0]
    ldr r2, [r0, #4]
    msr msp, r1
    bx r2
.section .text.Stop,"ax",%progbits
.thumb_func
Stop:                          /* a crash in here: start again */
    ldr r0, =0xE000ED0C
    ldr r1, =0x05FA0004
    str r1, [r0]
    dsb
    b .
