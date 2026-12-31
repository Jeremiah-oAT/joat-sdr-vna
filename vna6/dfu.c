/* Restart for an update. GPL-3.0-or-later.
 *
 * Two words are left at the top of DTCM and the chip is reset. The updater at
 * 0x08000000 runs first, sees them, clears them, and either shows its USB drive
 * or jumps to the ROM loader at 0x1FF09800. It also checks the buttons at
 * power-on: top = USB drive, bottom = ROM loader.
 */
#include "usb.h"
#include "fmc.h"
#include "screen.h"
#include "dfu.h"
#include "updater/image.h"
static uint32_t asked;       /* heartbeat of the request, 0 = none */
static uint32_t key;

void dfu_request(int rom) {
    if (asked) return;
    asked = diag.heartbeat | 1u;
    key = rom ? KEY_ROM : KEY_DRIVE;
    screen_dfu(rom);
}
void dfu_poll(void) {
    if (asked && (uint32_t)(diag.heartbeat - asked) >= 400u && diag.heartbeat > asked) image_restart(key);
}
