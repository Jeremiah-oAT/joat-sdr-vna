/* Analog input reader for the receiver search. GPL-3.0-or-later. */
#pragma once
#include <stdint.h>
#define ADC_PINS 8u
int  adc_begin(int linear);  /* 0 = ready, otherwise the step that failed */
/* lowest and highest sample of the last read, and the control register */
void adc_span(unsigned *lo, unsigned *hi, unsigned *cr);
/* 400 samples from now on: the 5 kHz level in 20 windows of 0.2 ms, tenths of a count */
void adc_trace(unsigned k, unsigned *out);
/* n values, each the sum of two samples 10 us apart, which removes the switching
 * noise at 50 kHz. ramp = 1: U9 moves one step per
 * value, 31 us; otherwise a value takes 20 us. */
void adc_pairs(unsigned k, uint32_t *out, unsigned n, int ramp);
unsigned adc_late(void);                /* samples that came too late */
unsigned adc_longest(unsigned part);    /* cycles used after the first or second sample; reading clears it */
unsigned adc_fast(unsigned k, uint32_t *out, unsigned n);
void adc_length(unsigned n); /* samples per read, a multiple of 20 up to 500 */
void adc_end(void);          /* converter off, pins back as they were */
/* 5 ms on one pin. tone: 5 kHz amplitude, rms: everything but DC (mean
 * deviation), both in tenths of a count; dc in counts of 65536 = 3.3 V. */
void adc_read(unsigned k, unsigned *tone, unsigned *rms, unsigned *dc);
const char *adc_name(unsigned k);
/* Phase of the last reading, 65536 = one turn, and the cycle count at its first
 * sample. The tone advances one turn in about 12800 cycles. */
unsigned adc_phase(uint32_t *when);
