#pragma once
#include <stdint.h>
void rx_init(void);
int  rx_ratio(float*re,float*im);   /* one raw reflection reading (10 ms). 0 ok, 1 timeout, 2 no reference, 3 clipped */
int  rx_ack(void);                  /* bit0 clock generator A answered, bit1 clock generator B */
void rx_lowsrc(unsigned khz);        /* low-band signal source on clock generator B (0 = off) */
