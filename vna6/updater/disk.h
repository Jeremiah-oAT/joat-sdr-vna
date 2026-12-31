/* The USB drive: a small FAT12 disk in RAM. GPL-3.0-or-later. */
#pragma once
#include "check.h"
#define SECTORS 896u                    /* 448 KB */
extern uint8_t *const disk;
void disk_format(uint32_t version);     /* of the installed firmware, 0 = none */
/* Look for a firmware file. 0 = none yet, 1 = good, 2 = a .bin, but not ours,
 * 3 = ours but damaged or not complete, 4 = firmware from before the updater */
int  disk_find(Head *h);
const uint8_t *disk_block(uint32_t offset);   /* of the main firmware in that file */
