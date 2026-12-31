/* Writes the main firmware. GPL-3.0-or-later. */
#pragma once
#include "check.h"
int flash_check(Head *h);               /* the installed one: IMG_OK and so on */
int flash_write(Block at, uint32_t length, void (*progress)(unsigned percent));   /* 0 = done */
