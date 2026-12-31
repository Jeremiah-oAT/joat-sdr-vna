/* fmc.h -- FMC-based LCD driver for VNA6 STM32H743VIT6
 *
 * Uses the hardware Flexible Memory Controller to drive the LCD bus.
 * PD7 becomes NE1 (chip select), driven automatically by the FMC
 * peripheral on every memory-mapped access — matching the F V3's
 * XMC approach.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef FMC_H
#define FMC_H

#include <stdint.h>

/* Call from protocol.c when LCD:FMC? is received.
 * Sets up FMC peripheral, resets LCD, reads ID registers,
 * and reports results via USB CDC. */
void fmc_init_and_probe(void);

/* ILI9806 init plus colour bars. mode 1 = vendor table, 0 = chip defaults. */
void lcd_bars(int mode);

/* Used by screen.c */
int  lcd_start_page(void);   /* 1 = started, 0 = busy */
int  lcd_page_ready(void);
int  lcd_failed(void);
void lcd_reg(uint8_t r);
void lcd_val(uint16_t v);

/* Call from protocol.c when LCD:FMCDUMP is received.
 * Dumps FMC and GPIO register state for diagnostics. */
void fmc_dump_regs(void);

/* Non-blocking poll, called from main loop.
 * Drives the FMC init state machine. */
void fmc_poll(void);

/* Non-blocking poll for LCD init + fill state machine.
 * Called from main loop after fmc_poll() completes. */
void lcd_init_poll(void);

/* Dump captured fault registers (from HardFault handler). */
void fmc_fault_dump(void);

/* I2C bit-bang bus scan — find GPIO expanders, power controllers, etc. */
void i2c_scan_all(void);

/* Dump registers from I2C device at 0x60 (SI5351 expected) on PB8/PB9 */
void i2c_dump_60(int which);   /* 7 or 11 */

/* Measure pin loading with weak pulls only (LCD:CAP). */
void cap_start(void);
void cap_poll(void);

/* MS5351M: 1 locked, 0 not locked, -1 error */
int clk_test(int which);     /* 7 or 11 */
int clk_off(int which);
/* all three outputs at 45.005 MHz x mult (1, 2 or 4); mult 0 = off.
 * 1 locked, 0 not locked or off, -1 error. Prints nothing. */
int clk_if(int which, unsigned mult);
int clk_only(int which, int out);   /* quiet; out -1 = all off */

#endif /* FMC_H */
