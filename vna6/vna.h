/* The measuring engine. GPL-3.0-or-later. */
#pragma once
#include <stdint.h>
typedef struct { float re, im; } Cx;
int  vna_open(int receive);         /* 1 = ready. receive: U4 stays asleep, for SIGINT. Closes the other kind first */
void vna_close(const char *why);    /* outputs off */
int  vna_is_open(void);             /* 0 closed, 1 sweep, 2 receive only */
/* Reflection, and what arrives at RX if rx is set, against the reference.
 * 0 = good, 1 = no lock or not open, 2 = no reference. Takes 5 to 12 ms. */
int  vna_point(uint32_t khz, int rx, int fine, Cx *back, Cx *thru);
unsigned vna_worst_lock(unsigned *missed);
void vna_poll(void);
void vna_home(void);                /* screen.c: the panel is ready */
void vna_closed(const char *why);   /* synth.c: the outputs were just switched off */
int  vna_command(const char *s);    /* ui.c: what follows "VNA". 0 = not understood */
int  vna_sigint_command(const char *s);   /* ui.c: SIG, SIG:DIAG, SIG:TEST, SIG:OFF, FOX:146.565 */
