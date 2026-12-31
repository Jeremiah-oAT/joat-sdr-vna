/* Live sweep on the screen. GPL-3.0-or-later. */
#pragma once
/* Handles a command that starts with VNA. 0 = not understood. The commands
 * that only read or store results do not disturb a running sweep. */
int  vna_command(const char *s);
int  vna_sigint_command(const char *s);   /* SIG, SIG:DIAG, SIG:OFF, FOX:146.565 */
void vna_poll(void);
void vna_home(void);                /* draw the home screen */
void vna_closed(const char *why);   /* synth.c: the outputs were just switched off */
