/* Calibration in the STM32's own flash. GPL-3.0-or-later. */
#pragma once
#include <stdint.h>
#define STORE_MAX 1216u                 /* 32-bit words, a multiple of 8 */
/* 1 = read and checked. a and b are two numbers kept with the data. */
int store_load(uint32_t *to, unsigned words, uint32_t *a, uint32_t *b);
/* 1 = started. The data must stay unchanged until store_poll says it is over. */
int store_save(const uint32_t *from, unsigned words, uint32_t a, uint32_t b);
int store_poll(void);                   /* 0 idle, 1 busy, 2 saved just now, 3 failed just now */
int store_busy(void);
