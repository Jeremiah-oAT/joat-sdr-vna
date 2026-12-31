/* VNA6 updater, GPL-3.0-or-later.
 * Runs at every start. Normally it checks the main firmware and jumps to it.
 * With the top button held, after UPDATE, or if the firmware is missing or
 * damaged, it shows a USB drive and installs the .bin that is dropped on it. */
#include "usb.h"
#include "gfx.h"
#include "disk.h"
#include "flash.h"
#include "msc.h"
#define R32(a) (*(volatile uint32_t *)(uintptr_t)(a))
#define GD 0x58020C00u
Diag diag;
volatile uint32_t systick_cnt;
void tick(void) { if (R32(0xE000E010u) & (1u << 16)) { ++diag.heartbeat; ++systick_cnt; } }
void delay_ms(unsigned n) { const uint32_t t = diag.heartbeat; while (diag.heartbeat - t < n) tick(); }

/* Called before RAM is cleared: no globals. Returns only to show the drive. */
static unsigned held(unsigned pin) {
    for (volatile unsigned i = 0; i < 200000u; i++) if (R32(GD + 16u) & (1u << pin)) return 0;
    return 1;
}
void boot(unsigned wanted);
void boot(unsigned wanted) {
    Head h;
    R32(0x580244E0u) |= 1u << 3;
    (void)R32(0x580244E0u);
    R32(GD + 12u) = (R32(GD + 12u) & ~0x03000030u) | 0x01000010u;       /* pull up PD12 and PD2 */
    R32(GD) &= ~0x03000030u;
    for (volatile unsigned i = 0; i < 20000u; i++) (void)0;
    const unsigned top = held(12), bottom = !top && held(2);
    R32(GD) |= 0x03000030u;                                             /* as after a reset */
    R32(GD + 12u) &= ~0x03000030u;
    if (bottom) image_restart(KEY_ROM);
    if (wanted || top || flash_check(&h) != IMG_OK) return;
    R32(0x580244E0u) &= ~(1u << 3);
    R32(0xE000ED08u) = APP_BASE;
    __asm__ volatile ("dsb sy\n isb sy\n msr msp, %0\n bx %1" :: "r"(R32(APP_BASE)), "r"(R32(APP_BASE + 4u)));
    __builtin_unreachable();
}

/* The two synthesizers can wake with an output on: put them to sleep.
 * Pins and values as in synth.c. */
#define GE 0x58021000u
static void us(void) { for (volatile unsigned i = 0; i < 12u; i++) (void)0; }
static void pe(unsigned pin, unsigned v) { R32(GE + 24u) = 1u << (v ? pin : pin + 16u); us(); }
static void rf_sleep(void) {
    static const uint32_t reg[6] = {0x00000005u, 0x6180B204u, 0x0000000Bu, 0x00004062u, 0x2000FFF9u, 0x007D0000u};
    static const uint8_t clk[2] = {4, 5}, le[2] = {2, 6};
    R32(0x580244E0u) |= 1u << 4;
    (void)R32(0x580244E0u);
    for (unsigned p = 2; p <= 6u; p++) pe(p, 0);
    R32(GE + 4u) &= ~0x7Cu;
    R32(GE) = (R32(GE) & ~(0x3FFu << 4)) | (0x155u << 4);
    for (unsigned k = 0; k < 4u; k++) for (unsigned r = 0; r < 6u; r++) {
        for (int i = 31; i >= 0; i--) { pe(3, (reg[r] >> i) & 1u); pe(clk[k & 1u], 1); pe(clk[k & 1u], 0); }
        pe(le[k & 1u], 1); pe(le[k & 1u], 0);
    }
}

static unsigned lcd;                    /* 1 = the picture is up */
static void status(const char *t, uint16_t c) {
    if (!lcd) return;
    fill(60, 330, 610, 24, BLACK);
    text(60, 330, t, 3, c);
}
static void bar(unsigned pc) {
    if (!lcd) return;
    fill(62, 372, (int)(596u * pc / 100u), 20, GREEN);
}
static void picture(unsigned ok, uint32_t version) {
    char v[16] = "V0.3.";
    fill(0, 0, LCD_W, LCD_H, BLACK);
    text(60, 24, "JOAT SDR VNA6", 6, WHITE);
    text(60, 100, "USB UPDATE", 4, AMBER);
    text(60, 160, "1  CONNECT USB. A DRIVE CALLED VNA6 APPEARS.", 2, WHITE);
    text(60, 190, "2  DROP THE FIRMWARE .BIN FILE ON IT.", 2, WHITE);
    text(60, 220, "3  IT INSTALLS AND RESTARTS BY ITSELF.", 2, WHITE);
    if (ok) {
        const unsigned n = version & 255u;
        unsigned k = 5;
        if (n > 99u) v[k++] = (char)('0' + n / 100u);
        v[k++] = (char)('0' + n / 10u % 10u); v[k++] = (char)('0' + n % 10u); v[k] = 0;
        text(60, 270, "INSTALLED NOW:", 2, GREY); text(240, 270, v, 2, GREY);
        fill(680, 409, 116, 64, 0x33B3u); fill(682, 411, 112, 60, BLACK);
        text(702, 434, "CANCEL", 2, CYAN);
    } else text(60, 270, "NO WORKING FIRMWARE INSTALLED", 2, RED);
}
int main(void) {
    static const char *const why[5] = {"READY", "", "THAT IS NOT VNA6 FIRMWARE", "FILE DAMAGED OR NOT COMPLETE", "TOO OLD FOR THIS UPDATER"};
    Head now, h;
    R32(0xE000E014u) = 63999u; R32(0xE000E018u) = 0; R32(0xE000E010u) = 5;
    delay_ms(20);
    rf_sleep();
    const unsigned ok = flash_check(&now) == IMG_OK;
    disk_format(ok ? now.version : 0u);
    usb_init();
    uint32_t seen = 0, last = 0, press = 0;
    unsigned asked = 0, looked = 1;
    for (;;) {
        tick(); usb_poll();
        fmc_poll(); lcd_init_poll();
        if (!asked && diag.heartbeat >= 200u) asked = (unsigned)lcd_start_page();
        if (asked && !lcd && lcd_page_ready()) {
            lcd_reg(0x36); lcd_val(0x60);
            lcd = 1;
            picture(ok, now.version);
            status(diag.error ? "USB FAULT, USE CUBEPROGRAMMER" : why[0], diag.error ? RED : GREEN);
            lcd_reg(0x29);
            R32(GD + 12u) = (R32(GD + 12u) & ~0x30u) | 0x10u;           /* bottom button */
            R32(GD) &= ~0x30u;
        }
        if (lcd && ok) {                        /* cancel, once the button has been up */
            if (R32(GD + 16u) & 4u) press = diag.heartbeat | 0x80000000u;
            else if (press && ((diag.heartbeat - press) & 0x7FFFFFFFu) > 50u) { usb_detach(); delay_ms(50); image_restart(0); }
        }
        if (msc_written != seen) { seen = msc_written; last = diag.heartbeat; looked = 0; }
        if (looked || diag.heartbeat - last < (msc_ejected ? 100u : 1200u)) continue;
        looked = 1;
        const int r = disk_find(&h);
        if (r != 1) { if (r) status(why[r], r == 3 ? AMBER : RED); else status(why[0], GREEN); continue; }
        usb_detach();
        status("INSTALLING, KEEP IT PLUGGED IN", AMBER);
        if (lcd) { fill(680, 409, 116, 64, BLACK); fill(60, 370, 600, 24, GREY); fill(62, 372, 596, 20, BLACK); }
        const int bad = flash_write(disk_block, h.length, bar);
        if (bad) {
            char t[24] = "FAILED AT STEP 0";
            t[15] = (char)('0' + bad);
            status(t, RED);
            delay_ms(4000);
            image_restart(KEY_DRIVE);
        }
        status("DONE, RESTARTING", GREEN);
        delay_ms(1200);
        image_restart(0);
    }
}
