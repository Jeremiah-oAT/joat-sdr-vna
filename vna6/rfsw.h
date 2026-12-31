/* RF switch control lines traced by JoAT. GPL-3.0-or-later. */
#pragma once
#include <stdint.h>
int  rfsw_command(const char *s);        /* text after "SW"; 0 = not understood */
void rfsw_default(void);                 /* drive any idle line low */
void rfsw_combo(unsigned n);             /* 1-32, see rfsw.c */
void rfsw_save(void);
void rfsw_restore(void);
void rfsw_pull(unsigned pc6, unsigned pc8);  /* weak pulls only: 0 down, 1 up */
void rfsw_unpull(void);
uint16_t rfsw_held(unsigned port);       /* pins being driven, by port A=0 */
