/* Restart for an update. GPL-3.0-or-later. */
#pragma once
/* 0 = our updater with its USB drive, 1 = the STM32's built-in USB loader */
void dfu_request(int rom);
void dfu_poll(void);
