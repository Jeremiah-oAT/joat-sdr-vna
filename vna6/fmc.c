/* fmc.c -- FMC-based LCD driver for VNA6 STM32H743VIT6
 *
 * v0.3.54: Pin finder ignores PC0; muted pins stay muted.
 * v0.3.35: Find the synthesizer references and try to lock.
 * v0.3.34: MAX2871 link test (synth.c).
 * v0.3.33: Clearer pin finder.
 * v0.3.32: Terminal echo and backspace.
 * v0.3.31: USB loader (dfu.c); clock test on either chip.
 * v0.3.30: Read U7 on PB0/PB1 (U11 is PB8/PB9).
 * v0.3.29: MS5351M clock test: one 10 MHz output, on command only.
 * v0.3.28: Stored touch calibration, faster touch, more pins watched.
 * v0.3.27: Button boxes and touch trial (screen.c).
 * v0.3.26: Starts by itself; page mode hands the panel to screen.c.
 * v0.3.25: Panel answers D3h with 00 98 06: ILI9806 family with GRAM.
 *          ILI9806 init, colour bars, proof that PD3 is /RESET.
 *          F V3 NT35510 table removed (wrong controller).
 * v0.3.24: Trial of swapped roles: PD13 = /CS (held low), PD3 = /RESET
 *          (pulsed with weak pulls). Never tested by any earlier build.
 * v0.3.23: lcd.c scan/test commands now bias PD3 instead of PD7.
 * v0.3.22: LCD:CAP runs from I-cache with a short dither. The v0.3.21 loop
 *          had a floor of over 1 us and could not resolve LCD-size loads.
 * v0.3.21: LCD:CAP — RC rise time of each MCU pin using only the internal
 *          weak pulls, to see which pins carry a trace + ribbon + panel load.
 * v0.3.20: Reset back on PD13 (J4 L29, measured continuity). PD3 is never
 *          driven: input with a weak pull only. GPIO scan and CLKEN removed.
 * v0.3.19: I2C DUMP FIX — flush per line (was 400B overflow crash).
 *          SI5351 CLK outputs were already enabled — not the LCD gate.
 * v0.3.18: I2C IDENTIFY — read SI5351 registers at 0x60, enable CLK outputs.
 * v0.3.17: I2C BUS SCAN — found device at 0x60 on PB8/PB9.
 * v0.3.16: RESET PIN FIX — PD3 (pin 84) traced to LCD ribbon.
 * v0.3.15: GPIO SCAN — exhausted all 56 unused pins, no buffer found.
 * v0.3.14: Table-driven NT35510 init using PROVEN lcd_nt_default[].
 * v0.3.9:  FMCEN (BCR1 bit 31) — H7 master enable, the fix.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "fmc.h"
#include "usb.h"           /* usb_send_text(), diag, delay_ms() */

/* ---- register helpers ------------------------------------------------- */

#define R32(a)  (*(volatile uint32_t  *)(uintptr_t)(a))
#define R16(a)  (*(volatile uint16_t  *)(uintptr_t)(a))
#define B(n)    (1u << (n))

static void barrier(void) { __asm__ volatile ("dsb sy" ::: "memory"); }

static void settle(void) {
    barrier();
    for (volatile unsigned i = 0; i < 480u; i++) (void)0;    /* x3: the instruction cache is on now */
    barrier();
}

/* ---- GPIO / RCC addresses --------------------------------------------- */

#define GA          0x58020000u   /* GPIOA base */
#define GB          0x58020400u   /* GPIOB base */
#define GC          0x58020800u   /* GPIOC base */
#define GD          0x58020C00u   /* GPIOD base */
#define GE          0x58021000u   /* GPIOE base */

#define MODER       0x00u
#define OTYPER      0x04u
#define OSPEEDR     0x08u
#define PUPDR       0x0Cu
#define IDR         0x10u
#define ODR         0x14u
#define BSRR        0x18u
#define AFRL        0x20u
#define AFRH        0x24u

#define RCC_AHB3ENR  R32(0x580244D4u)
#define RCC_AHB4ENR  R32(0x580244E0u)

/* ---- FMC registers ---------------------------------------------------- */

#define FMC_BCR1    R32(0x52004000u)
#define FMC_BTR1    R32(0x52004004u)

#define LCD_CMD     0x60000000u
#define LCD_DAT     0x60020000u

#define CS_PIN      B(13)    /* PD13 (pin 60) — J4 L29, trial role /CS    */
#define PD3_PIN     B(3)     /* PD3 (pin 84) — J4 L25, trial role /RESET  */

/* ---- LCD write helpers ------------------------------------------------ */

static void lcd_wr_cmd(uint16_t reg) {
    R16(LCD_CMD) = reg;
    barrier();
}

static void lcd_wr_dat(uint16_t val) {
    R16(LCD_DAT) = val;
    barrier();
}

/* ---- string helpers --------------------------------------------------- */

static char *fs(char *p, const char *s) { while (*s) *p++ = *s++; return p; }

static char *fhex2(char *p, unsigned v) {
    static const char d[] = "0123456789ABCDEF";
    *p++ = d[(v >> 4) & 0xFu];
    *p++ = d[(v     ) & 0xFu];
    return p;
}

static char *fhex4(char *p, unsigned v) {
    p = fhex2(p, (v >> 8) & 0xFFu);
    return fhex2(p, v & 0xFFu);
}

static char *fhex8(char *p, uint32_t v) {
    p = fhex4(p, (unsigned)(v >> 16));
    return fhex4(p, (unsigned)(v & 0xFFFFu));
}

/* ---- state machine ---------------------------------------------------- */

static volatile unsigned fmc_state;
static volatile unsigned lcd_init_state;
static unsigned lcd_page, lcd_ok, lcd_bad;
static unsigned fmc_ready;
static uint32_t fmc_timer;

extern volatile uint32_t systick_cnt;   /* from main.c */

/* ---- ILI9806 480x800 init ---------------------------------------------- */
/*
 * Register values as used by ALIENTEK's STM32 example for ILI9806 480x800
 * 8080 panels (lcd_ex_ili9806_reginit). The gate timing (BC-BE), VCOM (C7)
 * and gamma (E0/E1) are panel specific, so they may need tuning here.
 * Registers are volatile: a reset or power cycle clears them.
 * Format: command, count, data...; command 0 ends the table.
 */
static const uint8_t ili9806_tab[] = {
  0xFF, 3, 0xFF,0x98,0x06,
  0xBC,21, 0x01,0x0F,0x61,0xFF,0x01,0x01,0x0B,0x10,0x37,0x63,0xFF,
           0xFF,0x01,0x01,0x00,0x00,0xFF,0x52,0x01,0x00,0x40,
  0xBD, 8, 0x01,0x23,0x45,0x67,0x01,0x23,0x45,0x67,
  0xBE, 9, 0x00,0x01,0xAB,0x60,0x22,0x22,0x22,0x22,0x22,
  0xC7, 1, 0x36,
  0xED, 2, 0x7F,0x0F,
  0xC0, 3, 0x0F,0x0B,0x0A,
  0xFC, 1, 0x08,
  0xDF, 6, 0x00,0x00,0x00,0x00,0x00,0x20,
  0xF3, 1, 0x74,
  0xB4, 3, 0x00,0x00,0x00,
  0xF7, 1, 0x82,
  0xB1, 3, 0x00,0x13,0x13,
  0xF2, 4, 0x80,0x04,0x40,0x28,
  0xC1, 4, 0x17,0x88,0x88,0x20,
  0xE0,16, 0x00,0x0A,0x12,0x10,0x0E,0x20,0xCC,0x07,
           0x06,0x0B,0x0E,0x0F,0x0D,0x15,0x10,0x00,
  0xE1,16, 0x00,0x0B,0x13,0x0D,0x0E,0x1B,0x71,0x06,
           0x06,0x0A,0x0F,0x0E,0x0F,0x15,0x0C,0x00,
  0x00
};

/* ---- GPIO configuration ----------------------------------------------- */

static void fmc_gpio_af12(void) {
    RCC_AHB4ENR |= B(3) | B(4);
    (void)RCC_AHB4ENR;
    barrier();

    /* Port D AFRL: AF12 on pins 0,1,4,5,7; pin 3 stays GPIO (reset) */
    {
        uint32_t v = R32(GD + AFRL);
        v &= ~0xF0FF00FFu;      /* clear AF for 0,1,4,5,7 */
        v |=  0xC0CC00CCu;      /* AF12 for 0,1,4,5,7     */
        v &= ~(0xFu << 12u);    /* clear AF for pin 3 (GPIO, not AF) */
        R32(GD + AFRL) = v;
    }
    /* Port D AFRH: AF12 on pins 8,9,10,11,14,15 (skip 13) */
    {
        uint32_t v = R32(GD + AFRH);
        v &= ~0xFF00FFFFu;
        v |=  0xCC00CCCCu;
        R32(GD + AFRH) = v;
    }
    /* Port E AFRL: AF12 on pin 7 */
    {
        uint32_t v = R32(GE + AFRL);
        v &= ~0xF0000000u;
        v |=  0xC0000000u;
        R32(GE + AFRL) = v;
    }
    R32(GE + AFRH) = 0xCCCCCCCCu;

    /* MODER: AF (10) for FMC pins, output (01) for PD13 reset, PD3 input */
    {
        uint32_t m = R32(GD + MODER);
        static const unsigned dpins[] = {0,1,4,5,7,8,9,10,11,14,15};
        for (unsigned i = 0; i < 11u; i++) {
            unsigned p = dpins[i];
            m &= ~(3u << (2u * p));
            m |=  (2u << (2u * p));
        }
        /* PD3 — input only, never driven */
        m &= ~(3u << 6u);
        /* PD13 — open-drain chip select, released before enabling */
        R32(GD + BSRR) = CS_PIN;
        R32(GD + OTYPER) |= CS_PIN;
        m &= ~(3u << 26u);
        m |=  (1u << 26u);
        R32(GD + MODER) = m;
    }
    {
        uint32_t m = R32(GE + MODER);
        for (unsigned p = 7; p <= 15; p++) {
            m &= ~(3u << (2u * p));
            m |=  (2u << (2u * p));
        }
        R32(GE + MODER) = m;
    }

    /* OTYPER: push-pull on FMC pins; PD13 stays open-drain */
    {
        uint32_t ot = R32(GD + OTYPER);
        ot &= ~(B(0)|B(1)|B(4)|B(5)|B(7)|B(8)|B(9)|B(10)|B(11)|B(14)|B(15));
        ot |= CS_PIN;
        R32(GD + OTYPER) = ot;
    }
    {
        uint32_t ot = R32(GE + OTYPER);
        ot &= ~(B(7)|B(8)|B(9)|B(10)|B(11)|B(12)|B(13)|B(14)|B(15));
        R32(GE + OTYPER) = ot;
    }

    /* OSPEEDR: high (10) for FMC pins */
    {
        uint32_t s = R32(GD + OSPEEDR);
        static const unsigned dpins[] = {0,1,4,5,7,8,9,10,11,14,15};
        for (unsigned i = 0; i < 11u; i++) {
            unsigned p = dpins[i];
            s &= ~(3u << (2u * p));
            s |=  (2u << (2u * p));
        }
        R32(GD + OSPEEDR) = s;
    }
    {
        uint32_t s = R32(GE + OSPEEDR);
        for (unsigned p = 7; p <= 15; p++) {
            s &= ~(3u << (2u * p));
            s |=  (2u << (2u * p));
        }
        R32(GE + OSPEEDR) = s;
    }

    /* PUPDR: none on FMC, pull-up on PD13 reset, weak pull on PD3 */
    {
        uint32_t pu = R32(GD + PUPDR);
        static const unsigned dpins[] = {0,1,4,5,7,8,9,10,11,14,15};
        for (unsigned i = 0; i < 11u; i++) {
            unsigned p = dpins[i];
            pu &= ~(3u << (2u * p));
        }
        pu &= ~(3u << 6u);
        pu |=  (1u << 6u);
        pu &= ~(3u << 26u);
        pu |=  (1u << 26u);
        R32(GD + PUPDR) = pu;
    }
    {
        uint32_t pu = R32(GE + PUPDR);
        for (unsigned p = 7; p <= 15; p++)
            pu &= ~(3u << (2u * p));
        R32(GE + PUPDR) = pu;
    }

    barrier();
}

/* ---- FMC peripheral setup --------------------------------------------- */

static void fmc_peripheral_init(void) {
    RCC_AHB3ENR |= B(12);
    (void)RCC_AHB3ENR;
    barrier();

    FMC_BCR1 = (1u << 31)    /* FMCEN — H7 master enable (not on F4!) */
             | (1u << 21)    /* WFDIS — disable FMC write FIFO      */
             | (1u << 12)    /* WREN                                */
             | (1u <<  4)    /* MWID = 01 (16-bit)                  */
             | (1u <<  0);   /* MBKEN                               */

    FMC_BTR1 = (15u <<  0)   /* ADDSET  */
             | (30u <<  8)   /* DATAST  */
             | ( 4u << 16);  /* BUSTURN */

    barrier();
}

/* ---- MPU setup for FMC region ----------------------------------------- */

#define MPU_TYPE    R32(0xE000ED90u)
#define MPU_CTRL    R32(0xE000ED94u)
#define MPU_RNR     R32(0xE000ED98u)
#define MPU_RBAR    R32(0xE000ED9Cu)
#define MPU_RASR    R32(0xE000EDA0u)

static void mpu_configure_fmc(void) {
    __asm__ volatile ("dmb" ::: "memory");

    MPU_CTRL = 0;
    __asm__ volatile ("dsb sy" ::: "memory");
    __asm__ volatile ("isb" ::: "memory");

    MPU_RNR  = 0;
    MPU_RBAR = 0x60000000u;
    MPU_RASR = (1u  << 28)   /* XN = 1                            */
             | (3u  << 24)   /* AP = 011 (full access)            */
             | (0u  << 19)   /* TEX = 000                         */
             | (0u  << 18)   /* S = 0                             */
             | (0u  << 17)   /* C = 0                             */
             | (0u  << 16)   /* B = 0  → Strongly Ordered         */
             | (27u <<  1)   /* SIZE = 27 (256 MB)                */
             | (1u  <<  0);  /* ENABLE                            */

    MPU_CTRL = (1u << 2) | (1u << 0);
    __asm__ volatile ("dsb sy" ::: "memory");
    __asm__ volatile ("isb" ::: "memory");
}

/* ---- public API ------------------------------------------------------- */

void fmc_init_and_probe(void) {
    lcd_ok = 0;
    if (fmc_state || lcd_init_state) {
        usb_send_text("FMC: busy\r\n");
        return;
    }
    fmc_ready = 0;
    fmc_state = 1;
}

/* ---- LCD init state machine ------------------------------------------- */

static unsigned lcd_fill_row, lcd_vendor, rst_pix, rst_mad;
static uint32_t lcd_timer;

/* mode 1 = ILI9806 table, 0 = the chip's own power-on defaults */
void lcd_bars(int mode) {
    if (fmc_state || lcd_init_state) {
        usb_send_text("LCD: busy\r\n");
        return;
    }
    lcd_vendor = (unsigned)mode;
    lcd_page = lcd_ok = lcd_bad = 0;
    fmc_state = 1;
    fmc_ready = 0;
    lcd_init_state = 40;
}

void lcd_reg(uint8_t r) { lcd_wr_cmd(r); }
void lcd_val(uint16_t v) { lcd_wr_dat(v); }
int lcd_page_ready(void) { return (int)lcd_ok; }
int lcd_failed(void) { return (int)lcd_bad; }
int lcd_start_page(void) {
    if (fmc_state || lcd_init_state) return 0;
    lcd_bars(1);
    lcd_page = 1;
    return 1;
}

/* DCS read: first word is a dummy, then n parameters (low byte) */
static void lcd_rd(uint8_t reg, uint8_t *v, unsigned n) {
    lcd_wr_cmd(reg);
    (void)R16(LCD_DAT);
    barrier();
    for (unsigned i = 0; i < n; i++) {
        v[i] = (uint8_t)R16(LCD_DAT);
        barrier();
    }
}

static unsigned lcd_rd1(uint8_t reg) { uint8_t v; lcd_rd(reg, &v, 1); return v; }

static int lcd_waited(uint32_t ms) {
    return (uint32_t)(systick_cnt - lcd_timer) >= ms;
}

static void pd3_pull(unsigned p) {
    R32(GD + PUPDR) = (R32(GD + PUPDR) & ~(3u << 6u)) | (p << 6u);
    barrier();
}

void lcd_init_poll(void) {
    static const uint16_t bar[8] = {
        0xF800u, 0x07E0u, 0x001Fu, 0xFFFFu, 0xFFE0u, 0x07FFu, 0xF81Fu, 0x0000u
    };
    char buf[160];
    char *p = buf;

    switch (lcd_init_state) {

    case 40:                               /* wait for the FMC bring-up */
        if (fmc_state) return;
        if (!fmc_ready) { lcd_bad = 1; lcd_init_state = 0; return; }
        lcd_timer = systick_cnt;
        lcd_init_state = 41;
        break;

    case 41: {                             /* identify, then mark registers */
        if (!lcd_waited(50u)) return;      /* let USB drain */
        uint8_t id[3];
        lcd_rd(0xD3u, id, 3);
        p = fs(p, "LCD ID D3:");
        for (unsigned i = 0; i < 3u; i++) { *p++ = ' '; p = fhex2(p, id[i]); }
        if (id[1] != 0x98u || id[2] != 0x06u) {
            p = fs(p, "\r\nERR: not an ILI9806, nothing sent\r\n");
            *p = 0;
            usb_send_text(buf);
            lcd_bad = 1;
            lcd_init_state = 0;
            return;
        }
        lcd_wr_cmd(0x3Au); lcd_wr_dat(0x55u);
        lcd_wr_cmd(0x36u); lcd_wr_dat(0x60u);
        rst_pix = lcd_rd1(0x0Cu);
        rst_mad = lcd_rd1(0x0Bu);
        p = fs(p, " = ILI9806\r\n  marked 0C="); p = fhex2(p, rst_pix);
        p = fs(p, " 0B=");                       p = fhex2(p, rst_mad);
        p = fs(p, "\r\n");
        *p = 0;
        usb_send_text(buf);
        pd3_pull(2u);                      /* weak low */
        lcd_timer = systick_cnt;
        lcd_init_state = 42;
        break;
    }

    case 42:
        if (!lcd_waited(20u)) return;
        pd3_pull(1u);                      /* weak high */
        lcd_timer = systick_cnt;
        lcd_init_state = 43;
        break;

    case 43: {                             /* did PD3 really reset the chip? */
        if (!lcd_waited(150u)) return;
        unsigned pix = lcd_rd1(0x0Cu), mad = lcd_rd1(0x0Bu);
        p = fs(p, "  after PD3 pulse 0C="); p = fhex2(p, pix);
        p = fs(p, " 0B=");                  p = fhex2(p, mad);
        if (pix != rst_pix || mad != rst_mad) {
            /* Proven input on the panel: hold it firmly high */
            R32(GD + BSRR) = PD3_PIN;
            R32(GD + OTYPER) &= ~PD3_PIN;
            R32(GD + MODER) = (R32(GD + MODER) & ~(3u << 6u)) | (1u << 6u);
            p = fs(p, "\r\n  PD3 = RESET confirmed, now held high\r\n");
        } else {
            p = fs(p, "\r\n  PD3 = RESET NOT confirmed, weak pull kept\r\n");
        }
        *p = 0;
        usb_send_text(buf);
        lcd_init_state = 44;
        break;
    }

    case 44:                               /* registers, sleep out */
        if (lcd_vendor) {
            const uint8_t *t = ili9806_tab;
            while (t[0]) {
                unsigned n = t[1];
                lcd_wr_cmd(t[0]);
                for (unsigned i = 0; i < n; i++) lcd_wr_dat(t[2u + i]);
                t += 2u + n;
            }
        }
        lcd_wr_cmd(0x3Au); lcd_wr_dat(0x55u);      /* RGB565 */
        lcd_wr_cmd(0x36u); lcd_wr_dat(0x00u);      /* portrait */
        lcd_wr_cmd(0x11u);
        usb_send_text(lcd_vendor ? "  ILI9806 table sent, sleep out\r\n"
                                 : "  chip defaults, sleep out\r\n");
        lcd_timer = systick_cnt;
        lcd_init_state = 45;
        break;

    case 45:
        if (!lcd_waited(150u)) return;
        if (lcd_page) {                    /* screen.c draws, then turns it on */
            usb_send_text("LCD READY\r\n");
            lcd_ok = 1;
            lcd_init_state = 0;
            return;
        }
        lcd_wr_cmd(0x2Au);
        lcd_wr_dat(0u); lcd_wr_dat(0u); lcd_wr_dat(0x01u); lcd_wr_dat(0xDFu);
        lcd_wr_cmd(0x2Bu);
        lcd_wr_dat(0u); lcd_wr_dat(0u); lcd_wr_dat(0x03u); lcd_wr_dat(0x1Fu);
        lcd_wr_cmd(0x2Cu);
        lcd_fill_row = 0;
        lcd_init_state = 46;
        break;

    case 46: {                             /* 8 bars, 100 rows each */
        uint16_t c = bar[lcd_fill_row / 100u];
        for (unsigned x = 0; x < 480u; x++) lcd_wr_dat(c);
        if (++lcd_fill_row < 800u) return;
        lcd_wr_cmd(0x29u);
        lcd_timer = systick_cnt;
        lcd_init_state = 47;
        break;
    }

    case 47: {                             /* status after display on */
        if (!lcd_waited(100u)) return;
        static const uint8_t regs[] = {0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F};
        p = fs(p, "  STATUS 0A-0F:");
        for (unsigned i = 0; i < sizeof regs; i++) {
            *p++ = ' ';
            p = fhex2(p, lcd_rd1(regs[i]));
        }
        p = fs(p, "\r\n  SCANLINE:");
        for (unsigned i = 0; i < 4u; i++) {
            uint8_t v[2];
            lcd_rd(0x45u, v, 2);
            *p++ = ' '; p = fhex2(p, v[0]); p = fhex2(p, v[1]);
            for (volatile unsigned k = 0; k < 9000u; k++) (void)0;
        }
        p = fs(p, "\r\nLCD BARS DONE - look at the screen\r\n");
        *p = 0;
        usb_send_text(buf);
        lcd_init_state = 0;
        break;
    }

    default:
        lcd_init_state = 0;
        break;
    }
}

void fmc_dump_regs(void) {
    char buf[400];
    char *p = buf;

    p = fs(p, "FMC REG DUMP\r\n");
    p = fs(p, "  RCC AHB3ENR="); p = fhex8(p, R32(0x580244D4u));
    p = fs(p, " AHB4ENR=");      p = fhex8(p, R32(0x580244E0u));
    p = fs(p, "\r\n  FMC BCR1="); p = fhex8(p, R32(0x52004000u));
    p = fs(p, " BTR1=");          p = fhex8(p, R32(0x52004004u));
    p = fs(p, "\r\n  PD MODER="); p = fhex8(p, R32(GD + MODER));
    p = fs(p, " OTYPER=");        p = fhex4(p, (unsigned)(R32(GD + OTYPER) & 0xFFFFu));
    p = fs(p, " OSPEEDR=");       p = fhex8(p, R32(GD + OSPEEDR));
    p = fs(p, "\r\n  PD PUPDR="); p = fhex8(p, R32(GD + PUPDR));
    p = fs(p, " IDR=");           p = fhex4(p, (unsigned)(R32(GD + IDR) & 0xFFFFu));
    p = fs(p, " ODR=");           p = fhex4(p, (unsigned)(R32(GD + ODR) & 0xFFFFu));
    p = fs(p, "\r\n  PD AFRL=");  p = fhex8(p, R32(GD + AFRL));
    p = fs(p, " AFRH=");          p = fhex8(p, R32(GD + AFRH));
    p = fs(p, "\r\n  PE MODER="); p = fhex8(p, R32(GE + MODER));
    p = fs(p, " AFRL=");          p = fhex8(p, R32(GE + AFRL));
    p = fs(p, " AFRH=");          p = fhex8(p, R32(GE + AFRH));
    p = fs(p, "\r\n  PE IDR=");   p = fhex4(p, (unsigned)(R32(GE + IDR) & 0xFFFFu));
    p = fs(p, "\r\n");
    *p = 0;
    usb_send_text(buf);
}

void fmc_fault_dump(void) {
    char buf[320];
    char *p = buf;

    p = fs(p, "FAULT DUMP\r\n");
    p = fs(p, "  error=");   p = fhex8(p, diag.error);
    p = fs(p, "  PC=");      p = fhex8(p, diag.fault_pc);
    p = fs(p, "  LR=");      p = fhex8(p, diag.fault_lr);
    p = fs(p, "\r\n  CFSR="); p = fhex8(p, diag.fault_cfsr);
    p = fs(p, "  HFSR=");    p = fhex8(p, diag.fault_hfsr);
    p = fs(p, "\r\n  BFAR="); p = fhex8(p, diag.fault_bfar);
    p = fs(p, "  MMFAR=");   p = fhex8(p, diag.fault_mmfar);
    p = fs(p, "  xPSR=");    p = fhex8(p, diag.fault_psr);
    p = fs(p, "\r\n");

    uint32_t cfsr = diag.fault_cfsr;
    if (cfsr & (1u << 15)) p = fs(p, "  BFSR.BFARVALID\r\n");
    if (cfsr & (1u << 13)) p = fs(p, "  BFSR.LSPERR\r\n");
    if (cfsr & (1u << 12)) p = fs(p, "  BFSR.STKERR\r\n");
    if (cfsr & (1u << 11)) p = fs(p, "  BFSR.UNSTKERR\r\n");
    if (cfsr & (1u << 10)) p = fs(p, "  BFSR.IMPRECISERR\r\n");
    if (cfsr & (1u <<  9)) p = fs(p, "  BFSR.PRECISERR\r\n");
    if (cfsr & (1u <<  8)) p = fs(p, "  BFSR.IBUSERR\r\n");
    if (cfsr & (1u << 25)) p = fs(p, "  UFSR.DIVBYZERO\r\n");
    if (cfsr & (1u << 24)) p = fs(p, "  UFSR.UNALIGNED\r\n");
    if (cfsr & (1u << 18)) p = fs(p, "  UFSR.INVPC\r\n");
    if (cfsr & (1u << 17)) p = fs(p, "  UFSR.INVSTATE\r\n");
    if (cfsr & (1u << 16)) p = fs(p, "  UFSR.UNDEFINSTR\r\n");

    uint32_t hfsr = diag.fault_hfsr;
    if (hfsr & (1u << 30)) p = fs(p, "  HFSR.FORCED\r\n");
    if (hfsr & (1u <<  1)) p = fs(p, "  HFSR.VECTTBL\r\n");

    if (!diag.error) p = fs(p, "  (no fault recorded)\r\n");
    else p = fs(p, "  (error cleared — LCD:FMC? ready)\r\n");
    *p = 0;
    usb_send_text(buf);
    diag.error = 0;
}

/* ---- I2C bit-bang scanner ---------------------------------------------- */
/*
 * Scan for I2C devices on common STM32H743 LQFP100 I2C pin pairs.
 * Bit-bangs I2C start + address byte + check ACK on each pair.
 * Reports which 7-bit addresses respond (ACK).
 *
 * Pin pairs scanned:
 *   PB6/PB7   — I2C1 default or I2C4 (AF4/AF6)
 *   PB8/PB9   — I2C1 alternate (AF4)
 *   PB10/PB11 — I2C2 (AF4)
 *   PA8/PC9   — I2C3 (AF4)
 */

/* Bit-bang delay ~5us at 64 MHz HSI (100 kHz I2C clock) */
static void i2c_delay(void) {
    for (volatile unsigned i = 0; i < 240u; i++) (void)0;
}

/* Configure a pin as open-drain output, HIGH (released) */
static void i2c_pin_init(uint32_t port, unsigned pin) {
    uint32_t m = R32(port + MODER);
    m &= ~(3u << (2u * pin));
    m |=  (1u << (2u * pin));      /* output */
    R32(port + MODER) = m;
    R32(port + OTYPER) |= B(pin);  /* open-drain */
    R32(port + BSRR) = B(pin);     /* HIGH (released) */
    uint32_t pu = R32(port + PUPDR);
    pu &= ~(3u << (2u * pin));
    pu |=  (1u << (2u * pin));     /* pull-up */
    R32(port + PUPDR) = pu;
}

static void sda_hi(uint32_t port, unsigned pin) { R32(port + BSRR) = B(pin); }
static void sda_lo(uint32_t port, unsigned pin) { R32(port + BSRR) = B(pin) << 16u; }
static void scl_hi(uint32_t port, unsigned pin) { R32(port + BSRR) = B(pin); }
static void scl_lo(uint32_t port, unsigned pin) { R32(port + BSRR) = B(pin) << 16u; }
static int  sda_rd(uint32_t port, unsigned pin) { return (R32(port + IDR) >> pin) & 1u; }

/* I2C start: SDA HIGH→LOW while SCL HIGH */
static void i2c_start(uint32_t scl_port, unsigned scl_pin,
                       uint32_t sda_port, unsigned sda_pin) {
    sda_hi(sda_port, sda_pin); i2c_delay();
    scl_hi(scl_port, scl_pin); i2c_delay();
    sda_lo(sda_port, sda_pin); i2c_delay();
    scl_lo(scl_port, scl_pin); i2c_delay();
}

/* I2C stop: SDA LOW→HIGH while SCL HIGH */
static void i2c_stop(uint32_t scl_port, unsigned scl_pin,
                      uint32_t sda_port, unsigned sda_pin) {
    sda_lo(sda_port, sda_pin); i2c_delay();
    scl_hi(scl_port, scl_pin); i2c_delay();
    sda_hi(sda_port, sda_pin); i2c_delay();
}

/* Send one byte, return ACK (0=ACK, 1=NACK) */
static int i2c_send_byte(uint32_t scl_port, unsigned scl_pin,
                          uint32_t sda_port, unsigned sda_pin,
                          uint8_t byte) {
    for (int i = 7; i >= 0; i--) {
        if (byte & (1u << i)) sda_hi(sda_port, sda_pin);
        else                   sda_lo(sda_port, sda_pin);
        i2c_delay();
        scl_hi(scl_port, scl_pin); i2c_delay();
        scl_lo(scl_port, scl_pin); i2c_delay();
    }
    /* Read ACK: release SDA, clock SCL, read SDA */
    sda_hi(sda_port, sda_pin); i2c_delay();
    scl_hi(scl_port, scl_pin); i2c_delay();
    int ack = sda_rd(sda_port, sda_pin);
    scl_lo(scl_port, scl_pin); i2c_delay();
    return ack;  /* 0 = ACK */
}

/* Probe one 7-bit address: start + addr<<1|0 (write) + check ACK + stop */
static int i2c_probe(uint32_t scl_port, unsigned scl_pin,
                      uint32_t sda_port, unsigned sda_pin,
                      uint8_t addr7) {
    i2c_start(scl_port, scl_pin, sda_port, sda_pin);
    int nack = i2c_send_byte(scl_port, scl_pin, sda_port, sda_pin,
                              (uint8_t)(addr7 << 1u));
    i2c_stop(scl_port, scl_pin, sda_port, sda_pin);
    return !nack;  /* 1 = device found */
}

/* Scan one pin pair for all 7-bit addresses 0x03..0x77 */
static void i2c_scan_pair(const char *label,
                           uint32_t scl_port, unsigned scl_pin,
                           uint32_t sda_port, unsigned sda_pin) {
    char buf[200];
    char *p = buf;

    /* Init pins */
    i2c_pin_init(scl_port, scl_pin);
    i2c_pin_init(sda_port, sda_pin);
    i2c_delay(); i2c_delay(); i2c_delay(); i2c_delay();

    /* Check bus: both lines should be HIGH (pulled up) */
    int scl_idle = (R32(scl_port + IDR) >> scl_pin) & 1u;
    int sda_idle = (R32(sda_port + IDR) >> sda_pin) & 1u;

    p = fs(p, "  ");
    p = fs(p, label);
    p = fs(p, ": SCL=");
    *p++ = scl_idle ? '1' : '0';
    p = fs(p, " SDA=");
    *p++ = sda_idle ? '1' : '0';

    if (!scl_idle || !sda_idle) {
        p = fs(p, " (no pull-ups — skip)\r\n");
        *p = 0;
        usb_send_text(buf);
        return;
    }

    /* Scan addresses 0x03..0x77 */
    int found = 0;
    p = fs(p, " ACK:");
    for (uint8_t a = 0x03u; a <= 0x77u; a++) {
        if (i2c_probe(scl_port, scl_pin, sda_port, sda_pin, a)) {
            *p++ = ' ';
            p = fhex2(p, a);
            found++;
            if (found >= 10) break;  /* safety limit */
        }
    }
    if (!found) p = fs(p, " (none)");
    p = fs(p, "\r\n");
    *p = 0;
    usb_send_text(buf);
}

void i2c_scan_all(void) {
    /* Enable clocks for all ports we'll scan */
    RCC_AHB4ENR |= B(0) | B(1) | B(2);  /* A, B, C */
    (void)RCC_AHB4ENR;
    barrier();

    usb_send_text("I2C SCAN (bit-bang, 4 pin pairs)\r\n");
    i2c_scan_pair("PB6/PB7  ", GB, 6, GB, 7);
    i2c_scan_pair("PB8/PB9  ", GB, 8, GB, 9);
    i2c_scan_pair("PB0/PB1  ", GB, 0, GB, 1);
    i2c_scan_pair("PB10/PB11", GB, 10, GB, 11);
    i2c_scan_pair("PA8/PC9  ", GA, 8, GC, 9);
    usb_send_text("I2C SCAN DONE\r\n");
}

/* ---- I2C read byte(s) from a device ------------------------------------ */

/* Read one byte from register `reg` of device `addr7`.
 * Returns the byte, or -1 on NACK. */
static int i2c_read_reg(uint32_t scl_port, unsigned scl_pin,
                         uint32_t sda_port, unsigned sda_pin,
                         uint8_t addr7, uint8_t reg) {
    /* START + write address */
    i2c_start(scl_port, scl_pin, sda_port, sda_pin);
    if (i2c_send_byte(scl_port, scl_pin, sda_port, sda_pin,
                       (uint8_t)(addr7 << 1u))) {
        i2c_stop(scl_port, scl_pin, sda_port, sda_pin);
        return -1;
    }
    /* Send register address */
    if (i2c_send_byte(scl_port, scl_pin, sda_port, sda_pin, reg)) {
        i2c_stop(scl_port, scl_pin, sda_port, sda_pin);
        return -1;
    }
    /* Repeated START + read address */
    i2c_start(scl_port, scl_pin, sda_port, sda_pin);
    if (i2c_send_byte(scl_port, scl_pin, sda_port, sda_pin,
                       (uint8_t)((addr7 << 1u) | 1u))) {
        i2c_stop(scl_port, scl_pin, sda_port, sda_pin);
        return -1;
    }
    /* Read one byte with NACK (last byte) */
    uint8_t val = 0;
    for (int i = 7; i >= 0; i--) {
        sda_hi(sda_port, sda_pin); i2c_delay();
        scl_hi(scl_port, scl_pin); i2c_delay();
        if (sda_rd(sda_port, sda_pin)) val |= (uint8_t)(1u << i);
        scl_lo(scl_port, scl_pin); i2c_delay();
    }
    /* Send NACK (SDA HIGH during ACK clock) */
    sda_hi(sda_port, sda_pin); i2c_delay();
    scl_hi(scl_port, scl_pin); i2c_delay();
    scl_lo(scl_port, scl_pin); i2c_delay();
    i2c_stop(scl_port, scl_pin, sda_port, sda_pin);
    return val;
}

/* Dump key SI5351 registers from device at 0x60 on PB8/PB9 */
/* read only: which = 11 (PB8/PB9) or 7 (PB0/PB1), both traced by JoAT */
void i2c_dump_60(int which) {
    const unsigned scl = which == 7 ? 0u : 8u, sda = scl + 1u;
    RCC_AHB4ENR |= B(1);  /* GPIOB */
    (void)RCC_AHB4ENR;
    barrier();

    i2c_pin_init(GB, scl);
    i2c_pin_init(GB, sda);
    i2c_delay(); i2c_delay(); i2c_delay(); i2c_delay();

    char buf[80];  /* flush per line — no overflow */
    char *p;

    usb_send_text(which == 7 ? "U7 DUMP 0x60 (PB0/PB1), read only\r\n" : "U11 DUMP 0x60 (PB8/PB9), read only\r\n");
    if (!(R32(GB + IDR) & B(scl)) || !(R32(GB + IDR) & B(sda))) {
        usb_send_text("ERR: bus held low, nothing sent\r\n");
        return;
    }
    if (!i2c_probe(GB, scl, GB, sda, 0x60)) {
        usb_send_text("ERR: no answer at 0x60\r\n");
        i2c_scan_pair(which == 7 ? "PB0/PB1  " : "PB8/PB9  ", GB, scl, GB, sda);
        return;
    }
    {
        int st = i2c_read_reg(GB, scl, GB, sda, 0x60, 0);
        usb_send_text(st < 0 ? "  reference: unknown\r\n" :
                      (st & 0x08) ? "  reference: MISSING now\r\n" : "  reference: no loss reported\r\n");
    }

    static const uint8_t regs[] = {
        0, 1, 2, 3, 9, 15, 16, 17, 18, 24, 177, 183
    };
    static const char *names[] = {
        "DevStat ", "IntStk  ", "IntMask ", "OutEn   ",
        "OEBpin  ", "PLLsrc  ", "CLK0ctl ", "CLK1ctl ",
        "CLK2ctl ", "DisState", "PLLreset", "XtalCap "
    };

    for (unsigned i = 0; i < sizeof(regs)/sizeof(regs[0]); i++) {
        p = buf;
        int v = i2c_read_reg(GB, scl, GB, sda, 0x60, regs[i]);
        p = fs(p, "  R");
        if (regs[i] < 100) *p++ = ' ';
        if (regs[i] < 10)  *p++ = ' ';
        if (regs[i] >= 100) *p++ = (char)('0' + regs[i] / 100);
        if (regs[i] >= 10)  *p++ = (char)('0' + (regs[i] / 10) % 10);
        *p++ = (char)('0' + regs[i] % 10);
        p = fs(p, " ");
        p = fs(p, names[i]);
        p = fs(p, "= ");
        if (v < 0) {
            p = fs(p, "NACK");
        } else {
            p = fhex2(p, (unsigned)v);
            if (regs[i] == 3) {
                p = fs(p, (v & 0x01) ? " CLK0=OFF" : " CLK0=ON");
                p = fs(p, (v & 0x02) ? " CLK1=OFF" : " CLK1=ON");
                p = fs(p, (v & 0x04) ? " CLK2=OFF" : " CLK2=ON");
            }
            if (regs[i] >= 16 && regs[i] <= 18) {
                p = fs(p, (v & 0x80) ? " PDN" : " RUN");
                p = fs(p, (v & 0x10) ? " INV" : "");
                unsigned drv = v & 0x03;
                p = fs(p, " ");
                p = fs(p, drv == 0 ? "2mA" :
                          drv == 1 ? "4mA" :
                          drv == 2 ? "6mA" : "8mA");
            }
        }
        p = fs(p, "\r\n");
        *p = 0;
        usb_send_text(buf);
    }

    /* PLL_A MSNA registers */
    p = buf;
    p = fs(p, "  PLL_A MSNA (R26-33): ");
    for (int r = 26; r <= 33; r++) {
        int v = i2c_read_reg(GB, scl, GB, sda, 0x60, (uint8_t)r);
        if (v < 0) { p = fs(p, "NACK "); break; }
        p = fhex2(p, (unsigned)v);
        *p++ = ' ';
    }
    p = fs(p, "\r\n");
    *p = 0;
    usb_send_text(buf);

    /* MS0 registers */
    p = buf;
    p = fs(p, "  MS0 (R42-49): ");
    for (int r = 42; r <= 49; r++) {
        int v = i2c_read_reg(GB, scl, GB, sda, 0x60, (uint8_t)r);
        if (v < 0) { p = fs(p, "NACK "); break; }
        p = fhex2(p, (unsigned)v);
        *p++ = ' ';
    }
    p = fs(p, "\r\n");
    *p = 0;
    usb_send_text(buf);

    usb_send_text("I2C DUMP DONE\r\n");
}

/* ---- LCD:CAP — pin load measurement ----------------------------------- */
/*
 * Each pin in turn becomes an input: weak pull-down (~40k) to discharge, then
 * weak pull-up, timing the rise with the CPU cycle counter. Longer = more
 * capacitance. No pin is ever a strong output. Registers are restored.
 *   HI  = stays high against the pull-down (external pull-up or driven)
 *   LO  = never rises against the pull-up  (external pull-down, driven, or cap)
 * Skipped (--): USB PA11/12, SWD PA13/14, I2C PB8/9, PC14/15.
 */
#define SCB_CCR     R32(0xE000ED14u)
#define SCB_ICIALLU R32(0xE000EF50u)
#define DEMCR       R32(0xE000EDFCu)
#define DWT_CTRL    R32(0xE0001000u)
#define DWT_CYCCNT  R32(0xE0001004u)
#define DWT_LAR     R32(0xE0001FB0u)

static unsigned cap_state;      /* 0 idle, else step+1 */
static uint32_t cap_timer;
static uint32_t cap_mode, cap_pull;

void cap_start(void) {
    if (fmc_state || lcd_init_state || cap_state) {
        usb_send_text("CAP: busy\r\n");
        return;
    }
    RCC_AHB4ENR |= 0x1Fu;
    (void)RCC_AHB4ENR;
    DEMCR |= B(24);
    DWT_LAR = 0xC5ACCE55u;
    DWT_CYCCNT = 0;
    DWT_CTRL |= 1u;
    barrier();
    usb_send_text("CAP v0.3.54: rise time, cycles x10 (weak pulls only)\r\n");
    cap_timer = systick_cnt;
    cap_state = 1;
}

static void icache(int on) {
    __asm__ volatile ("dsb sy\n isb" ::: "memory");
    if (on) { SCB_ICIALLU = 0; __asm__ volatile ("dsb sy\n isb" ::: "memory"); SCB_CCR |= B(17); }
    else    { SCB_CCR &= ~B(17); SCB_ICIALLU = 0; }
    __asm__ volatile ("dsb sy\n isb" ::: "memory");
}

/* returns average cycles x10, or -1 = HI, -2 = LO */
static int cap_pin(uint32_t port, unsigned pin) {
    const uint32_t two = 3u << (2u * pin);
    const uint32_t mode0 = R32(port + MODER), pull0 = R32(port + PUPDR);
    const uint32_t dn = (pull0 & ~two) | (2u << (2u * pin));
    const uint32_t up = (pull0 & ~two) | (1u << (2u * pin));
    uint32_t sum = 0;
    int result = 0;

    icache(1);
    R32(port + PUPDR) = dn;
    R32(port + MODER) = mode0 & ~two;
    /* passes 0-7 only warm the cache */
    for (unsigned i = 0; i < 72u; i++) {
        R32(port + PUPDR) = dn;
        barrier();
        uint32_t t = DWT_CYCCNT;
        while (DWT_CYCCNT - t < 1280u) (void)0;      /* 20 us */
        if (R32(port + IDR) & B(pin)) { result = -1; break; }
        t = DWT_CYCCNT;
        R32(port + PUPDR) = up;
        barrier();
        /* dither the polling phase so averaging beats loop granularity */
        for (unsigned k = i & 3u; k; k--) __asm__ volatile ("nop");
        uint32_t e;
        do {
            uint32_t v = R32(port + IDR);
            e = DWT_CYCCNT - t;
            if (v & B(pin)) break;
        } while (e < 6400u);                         /* 100 us */
        if (e >= 6400u) { result = -2; break; }
        if (i >= 8u) sum += e;
    }
    R32(port + PUPDR) = pull0;
    R32(port + MODER) = mode0;
    barrier();
    icache(0);
    return result ? result : (int)(sum * 10u / 64u);
}

void cap_poll(void) {
    static const uint32_t ports[] = {GA, GB, GC, GD, GE};
    static const uint16_t skip[]  = {0x7800u, 0x0300u, 0xC000u, 0u, 0u};
    /* idle the LCD strobes high (weak) while neighbours are measured */
    const uint32_t strobes = (3u << 8) | (3u << 10) | (3u << 14);
    char buf[100];

    if (!cap_state || (uint32_t)(systick_cnt - cap_timer) < 30u) return;
    unsigned s = cap_state - 1u;
    if (s == 0) {
        cap_mode = R32(GD + MODER); cap_pull = R32(GD + PUPDR);
        R32(GD + PUPDR) = (cap_pull & ~strobes) | (strobes & 0x55555555u);
        R32(GD + MODER) = cap_mode & ~strobes;
    }
    if (s < 10u) {
        unsigned n = s / 2u, first = (s & 1u) * 8u;
        char *p = fs(buf, " P");
        *p++ = (char)('A' + n);
        p = fs(p, first ? "8-15:" : "0-7: ");
        for (unsigned pin = first; pin < first + 8u; pin++) {
            *p++ = ' ';
            if (skip[n] & B(pin)) { p = fs(p, "   --"); continue; }
            int v = cap_pin(ports[n], pin);
            if (v == -1) p = fs(p, "   HI");
            else if (v == -2) p = fs(p, "   LO");
            else {
                char dig[5];
                unsigned u = (unsigned)v;
                for (int i = 4; i >= 0; i--) { dig[i] = (char)('0' + u % 10u); u /= 10u; }
                for (unsigned i = 0; i < 5u; i++) *p++ = dig[i];
            }
        }
        p = fs(p, "\r\n");
        *p = 0;
        usb_send_text(buf);
        cap_timer = systick_cnt;
        cap_state++;
        return;
    }
    R32(GD + PUPDR) = cap_pull;
    R32(GD + MODER) = cap_mode;
    usb_send_text("CAP DONE\r\n");
    cap_state = 0;
}

/* ---- MS5351M clock test ------------------------------------------------ */
/*
 * One output only: CLK0 = 10 MHz, 2 mA, from PLLA = 24 MHz x 35 = 840 MHz
 * divided by 84. Every other output is powered down. Written on JoAT's
 * go-ahead. The MAX2871 synthesizers are not touched.
 * Register meanings follow the Si5351 register map (AN619).
 */
static unsigned clk_scl;       /* U7: PB0/PB1, U11: PB8/PB9 */
static int clk_wr(uint8_t reg, uint8_t val) {
    i2c_start(GB, clk_scl, GB, clk_scl + 1u);
    int bad = i2c_send_byte(GB, clk_scl, GB, clk_scl + 1u, 0x60u << 1);
    if (!bad) bad = i2c_send_byte(GB, clk_scl, GB, clk_scl + 1u, reg);
    if (!bad) bad = i2c_send_byte(GB, clk_scl, GB, clk_scl + 1u, val);
    i2c_stop(GB, clk_scl, GB, clk_scl + 1u);
    return bad;
}
static int clk_rd(uint8_t reg) { return i2c_read_reg(GB, clk_scl, GB, clk_scl + 1u, 0x60, reg); }

static void clk_open(void) {
    RCC_AHB4ENR |= B(1);
    (void)RCC_AHB4ENR;
    barrier();
    i2c_pin_init(GB, clk_scl);
    i2c_pin_init(GB, clk_scl + 1u);
    i2c_delay(); i2c_delay(); i2c_delay(); i2c_delay();
}

static char *clk_status(char *p) {
    int s = clk_rd(0), k = clk_rd(1);
    p = fs(p, "status="); p = fhex2(p, (unsigned)s & 0xFFu);
    p = fs(p, " sticky="); p = fhex2(p, (unsigned)k & 0xFFu);
    p = fs(p, "\r\n");
    *p = 0;
    return p;
}

/* all outputs off; returns 0 on success */
int clk_off(int which) {
    int bad = 0;
    clk_scl = which == 7 ? 0u : 8u;
    usb_send_text(which == 7 ? "U7 " : "U11 ");
    clk_open();
    bad |= clk_wr(3, 0xFF);
    for (uint8_t r = 16; r < 24; r++) bad |= clk_wr(r, 0x80);
    int ok = !bad && clk_rd(3) == 0xFF && clk_rd(16) == 0x80;
    usb_send_text(ok ? "CLK all outputs off\r\n" : "CLK ERR: off not confirmed, power off to be sure\r\n");
    return !ok;
}

/* returns 1 = locked, 0 = not locked, -1 = bus or readback error */
int clk_test(int which) {
    static const uint8_t set[][2] = {
        {15, 0x00},                                     /* PLLs from XA input */
        {26, 0x00}, {27, 0x01}, {28, 0x00}, {29, 0x0F}, /* PLLA x 35 */
        {30, 0x80}, {31, 0x00}, {32, 0x00}, {33, 0x00},
        {42, 0x00}, {43, 0x01}, {44, 0x00}, {45, 0x28}, /* CLK0 / 84 */
        {46, 0x00}, {47, 0x00}, {48, 0x00}, {49, 0x00},
        {149, 0x00},                                    /* no spread spectrum */
        {16, 0x4C},                                     /* on, integer, PLLA, 2 mA */
    };
    char buf[160], *p = buf;
    if (clk_off(which)) return -1;
    p = fs(p, "CLK before: "); clk_status(p);
    usb_send_text(buf);
    int bad = 0;
    for (unsigned i = 0; i < sizeof set / sizeof set[0]; i++) bad |= clk_wr(set[i][0], set[i][1]);
    unsigned wrong = 0;
    for (unsigned i = 0; i < sizeof set / sizeof set[0]; i++) {
        int v = clk_rd(set[i][0]);
        if (v == set[i][1]) continue;
        if (wrong++ < 4u) {
            p = fs(buf, "CLK R"); p = fhex2(p, set[i][0]);
            p = fs(p, "h wrote "); p = fhex2(p, set[i][1]);
            p = fs(p, " read ");   p = fhex2(p, (unsigned)v & 0xFFu);
            p = fs(p, "\r\n"); *p = 0;
            usb_send_text(buf);
        }
    }
    if (bad || wrong) {
        usb_send_text("CLK ERR: settings did not read back, turning off\r\n");
        (void)clk_off(which);
        return -1;
    }
    bad |= clk_wr(177, 0xAC);                           /* restart the PLLs */
    bad |= clk_wr(3, 0xFE);                             /* CLK0 only */
    delay_ms(20);
    bad |= clk_wr(1, 0x00);                             /* clear old flags */
    delay_ms(20);
    p = fs(buf, "CLK after:  "); clk_status(p);
    usb_send_text(buf);
    int s = clk_rd(0), k = clk_rd(1);
    if (bad || s < 0 || k < 0) {
        usb_send_text("CLK ERR: bus error, turning off\r\n");
        (void)clk_off(which);
        return -1;
    }
    int lock = !((unsigned)(s | k) & 0x20u);            /* PLLA loss of lock */
    usb_send_text(lock ? "CLK LOCKED: CLK0 = 10 MHz with a 24 MHz reference. CLK:OFF to stop\r\n"
                       : "CLK NOT LOCKED. Output left on for probing, CLK:OFF to stop\r\n");
    return lock;
}

/* One output of one clock chip at 10 MHz, 2 mA, everything else on that chip
 * off. Quiet version of clk_test. out = 0-2, or -1 for all off.
 * Returns 1 locked, 0 not locked, -1 bus or readback error. */
int clk_only(int which, int out) {
    static const uint8_t div[8] = {0x00, 0x01, 0x00, 0x28, 0x00, 0x00, 0x00, 0x00};
    static const uint8_t pll[8] = {0x00, 0x01, 0x00, 0x0F, 0x80, 0x00, 0x00, 0x00};
    int bad = 0;
    clk_scl = which == 7 ? 0u : 8u;
    clk_open();
    bad |= clk_wr(3, 0xFF);
    for (uint8_t r = 16; r < 24; r++) bad |= clk_wr(r, 0x80);
    if (out < 0) return bad || clk_rd(3) != 0xFF ? -1 : 0;
    bad |= clk_wr(15, 0x00);
    bad |= clk_wr(149, 0x00);
    for (uint8_t i = 0; i < 8; i++) {
        uint8_t r = (uint8_t)(42 + 8 * out + i);
        bad |= clk_wr((uint8_t)(26 + i), pll[i]);
        bad |= clk_wr(r, div[i]);
        bad |= clk_rd(r) != div[i] || clk_rd((uint8_t)(26 + i)) != pll[i];
    }
    bad |= clk_wr((uint8_t)(16 + out), 0x4C);
    bad |= clk_wr(177, 0xAC);
    if (bad) { (void)clk_wr(3, 0xFF); return -1; }
    bad |= clk_wr(3, (uint8_t)~(1u << out));
    delay_ms(10);
    int s = clk_rd(0);
    return bad || s < 0 ? -1 : !(s & 0x20);
}

/* Second mixer clock for the receiver search. 45.005 MHz is 5 kHz above the
 * 45 MHz filter, so a received signal ends up as a 5 kHz tone.
 * x1, x2: PLLA 24 x (37 + 121/240) = 900.1 MHz, divided by 20 or 10.
 * x4: PLLA 24 x (30 + 1/300) = 720.08 MHz, divided by 4 (special setting). */
int clk_if(int which, unsigned mult) {
    static const uint8_t pll_a[8] = {0x00, 0xF0, 0x00, 0x10, 0xC0, 0x00, 0x00, 0x80};
    static const uint8_t pll_b[8] = {0x01, 0x2C, 0x00, 0x0D, 0x00, 0x00, 0x00, 0x80};
    uint8_t div[8] = {0x00, 0x01, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00};
    int bad = 0;
    if (!mult) return clk_only(which, -1);
    if (mult == 2u) div[3] = 0x03;
    if (mult == 4u) { div[2] = 0x0C; div[3] = 0x00; }
    const uint8_t *pll = mult == 4u ? pll_b : pll_a;
    if (clk_only(which, -1) < 0) return -1;
    bad |= clk_wr(15, 0x00);
    bad |= clk_wr(149, 0x00);
    for (uint8_t i = 0; i < 8; i++) {
        bad |= clk_wr((uint8_t)(26 + i), pll[i]);
        bad |= clk_rd((uint8_t)(26 + i)) != pll[i];
        for (unsigned out = 0; out < 3u; out++) bad |= clk_wr((uint8_t)(42 + 8 * out + i), div[i]);
    }
    for (unsigned out = 0; out < 3u; out++) bad |= clk_wr((uint8_t)(16 + out), 0x4D);   /* 4 mA */
    bad |= clk_wr(177, 0xAC);
    if (bad) { (void)clk_only(which, -1); return -1; }
    bad |= clk_wr(3, 0xF8);
    delay_ms(10);
    int s = clk_rd(0);
    return bad || s < 0 ? -1 : !(s & 0x20);
}

/* ---- FMC state machine (called from main loop) ------------------------ */

void fmc_poll(void) {
    char buf[320];
    char *p;

    switch (fmc_state) {

    case 1:
        p = buf;
        p = fs(p, "FMC INIT (v0.3.54 CS=PD13 RST=PD3)\r\n");
        p = fs(p, "  STEP1 pre-GPIO\r\n");
        p = fs(p, "  PD MODER="); p = fhex8(p, R32(GD + MODER));
        p = fs(p, " AFRL=");      p = fhex8(p, R32(GD + AFRL));
        p = fs(p, " AFRH=");      p = fhex8(p, R32(GD + AFRH));
        p = fs(p, "\r\n  PD IDR="); p = fhex4(p, (unsigned)(R32(GD + IDR) & 0xFFFFu));
        p = fs(p, " PE IDR=");      p = fhex4(p, (unsigned)(R32(GE + IDR) & 0xFFFFu));
        p = fs(p, "\r\n");
        *p = 0;
        usb_send_text(buf);
        fmc_state = 2;
        break;

    case 2:
        fmc_gpio_af12();
        p = buf;
        p = fs(p, "  STEP2 GPIO AF12 done\r\n");
        p = fs(p, "  PD MODER="); p = fhex8(p, R32(GD + MODER));
        p = fs(p, " AFRL=");      p = fhex8(p, R32(GD + AFRL));
        p = fs(p, " AFRH=");      p = fhex8(p, R32(GD + AFRH));
        p = fs(p, "\r\n");
        *p = 0;
        usb_send_text(buf);
        fmc_state = 3;
        break;

    case 3:
        fmc_peripheral_init();
        p = buf;
        p = fs(p, "  STEP3 FMC periph done\r\n");
        p = fs(p, "  FMC BCR1="); p = fhex8(p, R32(0x52004000u));
        p = fs(p, " BTR1=");      p = fhex8(p, R32(0x52004004u));
        p = fs(p, "\r\n  RCC AHB3ENR="); p = fhex8(p, R32(0x580244D4u));
        p = fs(p, "\r\n");
        *p = 0;
        usb_send_text(buf);
        fmc_state = 4;
        break;

    case 4:
        mpu_configure_fmc();
        p = buf;
        p = fs(p, "  STEP4 MPU region0 configured\r\n");
        p = fs(p, "  MPU_CTRL="); p = fhex8(p, R32(0xE000ED94u));
        p = fs(p, " RBAR=");      p = fhex8(p, R32(0xE000ED9Cu));
        p = fs(p, " RASR=");      p = fhex8(p, R32(0xE000EDA0u));
        p = fs(p, "\r\n");
        *p = 0;
        usb_send_text(buf);
        fmc_state = 5;
        break;

    case 5:
        /* Does anything outside the MCU hold PD3?  Weak pulls only. */
        p = fs(buf, "  STEP5 PD3 pull-up=");
        for (unsigned up = 1; ; up = 0) {
            uint32_t pu = R32(GD + PUPDR) & ~(3u << 6u);
            R32(GD + PUPDR) = pu | ((up ? 1u : 2u) << 6u);
            settle(); settle(); settle();
            *p++ = (R32(GD + IDR) & PD3_PIN) ? '1' : '0';
            if (!up) break;
            p = fs(p, " pull-down=");
        }
        R32(GD + BSRR) = CS_PIN << 16u;        /* PD13 LOW — select panel */
        /* PD3 is already on its weak pull-down here: reset asserted */
        settle();
        p = fs(p, "\r\n  CS=PD13 pad=");
        *p++ = (R32(GD + IDR) & CS_PIN) ? '1' : '0';
        p = fs(p, "  RESET=PD3 low, pad=");
        *p++ = (R32(GD + IDR) & PD3_PIN) ? '1' : '0';
        p = fs(p, "\r\n");
        *p = 0;
        usb_send_text(buf);
        fmc_timer = systick_cnt;
        fmc_state = 6;
        break;

    case 6:
        if ((uint32_t)(systick_cnt - fmc_timer) >= 20u)
            fmc_state = 7;
        break;

    case 7:
        R32(GD + PUPDR) = (R32(GD + PUPDR) & ~(3u << 6u)) | (1u << 6u);
        settle();
        usb_send_text("  STEP7 PD3 reset released\r\n");
        fmc_timer = systick_cnt;
        fmc_state = 8;
        break;

    case 8:
        if ((uint32_t)(systick_cnt - fmc_timer) >= 150u)
            fmc_state = 9;
        break;

    case 9:
        usb_send_text("  STEP9 about to touch 0x60000000...\r\n");
        fmc_state = 10;
        break;

    case 10:
        R16(LCD_CMD) = 0x0000u;
        barrier();
        usb_send_text("  STEP10 FMC write OK!\r\n");
        fmc_state = 11;
        break;

    case 11: {
        uint16_t v = R16(LCD_DAT);
        barrier();
        p = buf;
        p = fs(p, "  STEP11 FMC read OK! val=");
        p = fhex4(p, v);
        p = fs(p, "\r\n");
        *p = 0;
        usb_send_text(buf);
        fmc_state = 12;
        break;
    }

    case 12: /* read LCD ID registers (informational) */
        p = buf;
        p = fs(p, "  ID 0400:");
        for (int i = 0; i < 3; i++) {
            R16(LCD_CMD) = (uint16_t)(0x0400u + (unsigned)i);
            barrier();
            uint16_t rd = R16(LCD_DAT);
            barrier();
            *p++ = ' '; p = fhex4(p, rd);
        }
        {
            uint32_t idr = R32(GD + IDR);
            p = fs(p, "\r\n  PD13(CS)=");
            *p++ = (idr & CS_PIN) ? '1' : '0';
            p = fs(p, " PD3(RST)=");
            *p++ = (idr & PD3_PIN) ? '1' : '0';
        }
        p = fs(p, "\r\nFMC DONE\r\n");
        *p = 0;
        usb_send_text(buf);

        fmc_ready = 1;
        fmc_state = 0;
        break;

    default:
        fmc_state = 0;
        break;
    }
}
