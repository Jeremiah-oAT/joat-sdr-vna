/* JoAT VNA6 LCD diagnostic, GPL-3.0-or-later. */
#pragma once
#include <stdint.h>
const char *lcd_bus(void);
const char *lcd_request(void);
const char *lcd_status(void);
const char *lcd_scan(void);
const char *lcd_test(unsigned encoding);
void lcd_poll(void);
#define LCD_TEST_SIDE 96u
static inline uint16_t lcd_test_color(unsigned pixel) {
    const uint16_t colors[4]={0xf800u,0x07e0u,0x001fu,0xffffu};
    return colors[(pixel%LCD_TEST_SIDE)/(LCD_TEST_SIDE/4u)];
}
/* Data bus mapping, testable on host. Physical positions are counted left-to-right. */
#define LCD_DM 0xc703u
#define LCD_EM 0xff80u
static inline unsigned lcd_d_encode(unsigned v) {
    return ((v&3u)<<14)|((v&12u)>>2)|((v&0xe000u)>>5);
}
static inline unsigned lcd_e_encode(unsigned v) { return (v&0x1ff0u)<<3; }
static inline unsigned lcd_decode(unsigned d,unsigned e) {
    return ((d>>14)&3u)|((d&3u)<<2)|((e&LCD_EM)>>3)|((d&0x700u)<<5);
}
