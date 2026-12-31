/* Is this a complete main firmware? GPL-3.0-or-later. */
#pragma once
#include "image.h"
/* 512 bytes starting at a multiple of 512, or 0 past the end */
typedef const uint8_t *(*Block)(uint32_t offset);
enum { IMG_OK, IMG_NONE, IMG_BAD };     /* fine, no such header, damaged or cut off */
int image_check(Block at, uint32_t room, Head *h);
