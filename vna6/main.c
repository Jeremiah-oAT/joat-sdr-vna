/* JoAT VNA6 development firmware, GPL-3.0-or-later. */
#include "usb.h"
#include "lcd.h"
#include "fmc.h"
#include "screen.h"
#include "dfu.h"
#include "synth.h"
#include "vna.h"
#define R32(a) (*(volatile uint32_t *)(a))
__attribute__((section(".diag"))) Diag diag;
volatile uint32_t systick_cnt;
void tick(void) {
    if(R32(0xE000E010u)&(1u<<16)) {
        ++diag.heartbeat;
        diag.inverse=~diag.heartbeat;
        ++systick_cnt;
    }
}
uint32_t systick_now(void) { return diag.heartbeat; }
void delay_ms(unsigned n) {
    uint32_t start=diag.heartbeat;
    while((uint32_t)(diag.heartbeat-start)<n) tick();
}
int main(void) {
    /* On crash recovery (NVIC_SystemReset), diag.error is preserved
     * by startup.S.  Don't overwrite the fault fields — only set
     * version/magic/stage and leave error alone if already set.    */
    R32(0xE000ED88u)|=0xFu<<20;          /* FPU on; only vna.c uses it */
    __asm__ volatile ("dsb sy\n isb sy" ::: "memory");
    R32(0xE000EF50u)=0;                  /* instruction cache: clear, then on. Data stays uncached */
    __asm__ volatile ("dsb sy\n isb sy" ::: "memory");
    R32(0xE000ED14u)|=1u<<17;
    __asm__ volatile ("dsb sy\n isb sy" ::: "memory");
    uint32_t saved_error = diag.error;
    diag.version=0x00000401; diag.heartbeat=0; diag.inverse=~0u;
    diag.magic=0x36414E56; diag.stage=1;
    diag.error = saved_error;   /* restore (startup may have preserved it) */
    /* Normal boot HSI at 64 MHz. No system clock tree changes. */
    R32(0xE000E014u)=64000u-1u;
    R32(0xE000E018u)=0;
    R32(0xE000E010u)=5;
    /* The synthesizers can wake with an output on. Put both to sleep first,
     * on every start, including the restart after a crash. */
    delay_ms(20);
    synth_quiet();
    usb_init();
    /* Always run usb_poll() so USB stays alive after a crash recovery.
     * Only skip lcd/fmc work when error is set. */
    for(;;){ tick(); usb_poll(); dfu_poll(); if(!diag.error) { lcd_poll(); fmc_poll(); lcd_init_poll(); cap_poll(); screen_poll(); synth_poll(); vna_poll(); } }
}
