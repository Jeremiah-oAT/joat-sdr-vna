/* USB descriptors of the update drive. GPL-3.0-or-later.
 * 1209:0002 is a pid.codes test identifier, for bench use only. */
#include "protocol.h"
static const uint8_t device[18] = {18,1,0x00,0x02,0,0,0,64,0x09,0x12,0x02,0x00,0x01,0x00,1,2,3,1};
static const uint8_t config[32] = {
    9,2,32,0,1,1,0,0xC0,50,
    9,4,0,0,2,0x08,0x06,0x50,0,
    7,5,0x01,0x02,64,0,0,
    7,5,0x81,0x02,64,0,0
};
static const uint8_t lang[] = {4,3,9,4};
static const uint8_t vendor[] = {10,3,'J',0,'o',0,'A',0,'T',0};
static const uint8_t product[] = {26,3,'V',0,'N',0,'A',0,'6',0,' ',0,'U',0,'p',0,'d',0,'a',0,'t',0,'e',0,'r',0};
static const uint8_t serial[] = {26,3,'0',0,'0',0,'0',0,'0',0,'5',0,'6',0,'4',0,'E',0,'4',0,'1',0,'3',0,'6',0};
static const uint8_t zero[] = {0,0}, one[] = {1,0};
static Plan send(const uint8_t *p, unsigned n, unsigned wanted) { return (Plan){SEND, p, n < wanted ? n : wanted, 0}; }
static Plan act(enum Action a, unsigned v) { return (Plan){a, 0, 0, v}; }
static int ep_ok(uint16_t i) { return i == 0 || i == 0x80 || i == 1 || i == 0x81; }
Plan usb_request(Setup s, unsigned configured, const uint8_t line[7]) {
    (void)line;
    if (s.type == 0x80 && s.request == 6) switch (s.value) {
        case 0x100: return send(device, sizeof device, s.length);
        case 0x200: return send(config, sizeof config, s.length);
        case 0x300: return send(lang, sizeof lang, s.length);
        case 0x301: return send(vendor, sizeof vendor, s.length);
        case 0x302: return send(product, sizeof product, s.length);
        case 0x303: return send(serial, sizeof serial, s.length);
        default: return act(STALL, 0);
    }
    if (s.type == 0 && s.request == 5 && s.value < 128 && !s.length) return act(ADDRESS, s.value);
    if (s.type == 0 && s.request == 9 && s.value <= 1 && !s.length) return act(CONFIG, s.value);
    if (s.type == 0x80 && s.request == 8 && s.length == 1) return send(configured ? one : zero, 1, 1);
    if (s.request == 0 && s.length == 2) {
        if (s.type == 0x80) return send(one, 2, 2);
        if (s.type == 0x81 || (s.type == 0x82 && ep_ok(s.index))) return send(zero, 2, 2);
    }
    if (s.type == 0x81 && s.request == 10 && s.length == 1) return send(zero, 1, 1);
    if (s.type == 1 && s.request == 11 && !s.value && !s.length) return act(ACK, 0);
    if (s.type == 2 && (s.request == 1 || s.request == 3) && !s.value && !s.length && (s.index == 1 || s.index == 0x81))
        return act(s.request == 1 ? CLEAR_HALT : SET_HALT, s.index);
    if (configured && s.type == 0xA1 && s.request == 0xFE && s.length == 1) return send(zero, 1, 1);   /* one drive */
    if (configured && s.type == 0x21 && s.request == 0xFF && !s.length) return act(ACK, 0);   /* usb.c resets the drive */
    return act(STALL, 0);
}
