/* Settings and calibrations in the STM32's own flash. GPL-3.0-or-later. */
#pragma once
#include <stdint.h>
#define STORE_IDS 40u
#define STORE_LEN 5120u                 /* bytes in one record at most, a multiple of 4 */
int store_write(unsigned id, const void *from, unsigned len);   /* 0 = written and checked. Up to a few seconds if it has to tidy up */
int store_read(unsigned id, void *to, unsigned len);            /* 1 = found, with exactly this length */
int store_has(unsigned id);
/* The calibration of v0.3.51 to v0.3.56. a and b: its range in MHz. */
int store_old(uint32_t *to, unsigned words, uint32_t *a, uint32_t *b);
