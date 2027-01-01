/* Small hardware helpers shared by vna.c and ui.c. GPL-3.0-or-later. */
#pragma once
#include <stdint.h>
#include "usb.h"
#ifdef HOST
void hw_us(unsigned n);
static inline uint32_t hw_cycles(void) { return diag.heartbeat * 64000u; }
#else
static inline uint32_t hw_cycles(void) { return *(volatile uint32_t *)0xE0001004u; }
static inline void hw_us(unsigned n) { const uint32_t t = hw_cycles(); while (hw_cycles() - t < 64u * n) (void)0; }
#endif
