/* USB drive protocol (bulk only, SCSI). GPL-3.0-or-later. */
#pragma once
#include <stdint.h>
void msc_reset(void);
void msc_out(const uint8_t *p, unsigned n);   /* a packet from the computer */
int  msc_in(uint8_t *p);                      /* next packet for it: length, or -1 = nothing */
extern volatile uint32_t msc_written;         /* counts sectors, so changes can be seen */
extern volatile unsigned msc_ejected;
