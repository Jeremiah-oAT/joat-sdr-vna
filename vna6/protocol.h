/* JoAT VNA6 development firmware, GPL-3.0-or-later. */
#pragma once
#include <stdint.h>
typedef struct { uint8_t type, request; uint16_t value, index, length; } Setup;
enum Action { STALL, SEND, ACK, ADDRESS, CONFIG, LINE_OUT, CONTROL, CLEAR_HALT, SET_HALT };
typedef struct { enum Action action; const uint8_t *data; unsigned len; unsigned value; } Plan;
Plan usb_request(Setup s, unsigned configured, const uint8_t line[7]);
typedef struct { char buf[32]; unsigned used, overflow; } Command;
const char *command_byte(Command *c, uint8_t b);
