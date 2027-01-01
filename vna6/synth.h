/* MAX2871 synthesizers U4 and U9: link test and timed RF test. GPL-3.0-or-later. */
#pragma once
void synth_check(void);      /* start the test on both chips */
void synth_ref(void);        /* find which clock feeds each chip, then lock */
void synth_off(void);        /* outputs off, both chips in low power */
void synth_poll(void);
int  synth_busy(void);
int  synth_state(int which); /* 0 not run, 1 no reply seen, 2 answering, 3 testing, 4 locks, 5 on air */
void synth_quiet(void);      /* sleep both chips now, no messages */
void synth_rf(int which, unsigned outs); /* 10 s of 915 MHz; outs: 1 = A, 2 = B, 3 = both */
void synth_rf_stop(const char *why);     /* does nothing if no RF test runs */
int  synth_rf_on(void);
void synth_sweep(int which, unsigned outs); /* the same signal, 32 switch combinations, 1 s each */
int  synth_sweeping(void);
/* for vna.c: open = both chips set up, outputs muted; synth_rf_stop() ends it */
int  synth_vna_open(void);
void synth_tune(unsigned khz);   /* U4 to khz, U9 45 MHz above it, both on output A */
int  synth_vna_locked(void);
void synth_lo_open(void);
void synth_lo_set(unsigned div, unsigned vco, unsigned band);   /* vco in 3 kHz, 1000000 to 2000000 */
int  synth_lo_locked(void);
void synth_ramp_by(unsigned u);        /* 3 kHz units per step */
void synth_ramp_first(unsigned n);
void synth_ramp_a(void);
void synth_ramp_b(void);
void synth_rx(int map);  /* map: every switch setting on PA6 only */ /* receiver search: both chips on, TX cabled to RX */
