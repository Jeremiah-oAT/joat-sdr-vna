/* Is this a complete main firmware? GPL-3.0-or-later. */
#include "check.h"
static uint32_t crc_more(uint32_t c, const uint8_t *p, unsigned n, unsigned hole) {
    static const uint32_t t[16] = {
        0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu, 0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
        0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu, 0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu};
    for (unsigned i = 0; i < n; i++) {
        c ^= i - hole < 4u ? 0u : p[i];             /* the check value itself counts as 0 */
        c = (c >> 4) ^ t[c & 15u];
        c = (c >> 4) ^ t[c & 15u];
    }
    return c;
}
static uint32_t le32(const uint8_t *p) { return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
int image_check(Block at, uint32_t room, Head *h) {
    if (room < 0x400u) return IMG_NONE;
    const uint8_t *v = at(0), *q = at(HEAD_AT & ~511u);
    if (!v || !q) return IMG_NONE;
    const uint32_t sp = le32(v), start = le32(v + 4);
    q += HEAD_AT & 511u;
    h->magic = le32(q); h->format = le32(q + 4); h->version = le32(q + 8); h->base = le32(q + 12);
    h->length = le32(q + 16); h->crc = le32(q + 20); h->spare = 0; h->inverse = le32(q + 28);
    if (h->magic != HEAD_MAGIC || h->inverse != ~HEAD_MAGIC || h->format != 1u || h->base != APP_BASE) return IMG_NONE;
    if (h->length < 0x400u || h->length > APP_MAX || (h->length & 31u)) return IMG_BAD;
    if (h->length > room) return IMG_BAD;
    if (sp != 0x20020000u || !(start & 1u) || start < APP_BASE + 0x400u || start >= APP_BASE + h->length) return IMG_BAD;
    uint32_t c = 0xFFFFFFFFu;
    for (uint32_t o = 0; o < h->length; o += 512u) {
        const uint8_t *p = at(o);
        if (!p) return IMG_BAD;
        c = crc_more(c, p, h->length - o < 512u ? h->length - o : 512u, HEAD_AT + 20u - o);
    }
    return ~c == h->crc ? IMG_OK : IMG_BAD;
}
