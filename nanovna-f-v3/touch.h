#pragma once
#include <stdint.h>
void touch_init(void);
int  touch_pen(void);                         /* 1 while the panel is pressed */
int  touch_raw(int *rx,int *ry);              /* averaged raw 12-bit reading; 0 if the pen lifted meanwhile */
void touch_raw_any(int *rx,int *ry);        /* same reading whether or not the pen line reports a press (diagnostics) */
