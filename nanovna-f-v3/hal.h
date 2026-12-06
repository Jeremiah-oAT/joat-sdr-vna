#pragma once
#include <stdint.h>
void lcd_cmd(uint16_t reg);
void lcd_dat(uint16_t v);
void delay_ms(uint32_t ms);
uint32_t board_ms(void);
uint32_t buttons(void);          /* bit0=PC7 bit1=PC8 bit2=PC9 */
void board_init(void);
extern int board_xtal;
void board_backlight(int level);    /* 1..5, 5 = stock maximum */
unsigned board_batt_mv(void);       /* battery voltage in mV (0 = no reading) */
