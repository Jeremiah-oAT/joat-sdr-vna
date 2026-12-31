/* The USB drive: a small FAT12 disk in RAM. GPL-3.0-or-later.
 * Everything the computer writes is kept, in any order, as on a real drive.
 * Only the finished result is looked at. */
#include "disk.h"
#define FATS   2u
#define FAT_S  3u                       /* sectors per FAT */
#define ROOT_N 256u
#define FAT0   1u
#define ROOT   (FAT0 + FATS * FAT_S)
#define DATA   (ROOT + ROOT_N / 16u)
#define CLUSTERS (SECTORS - DATA)       /* one sector each */
#ifdef HOST
static uint8_t ram[SECTORS * 512u];
uint8_t *const disk = ram;
#else
uint8_t *const disk = (uint8_t *)0x24000000u;
#endif
static uint16_t chain[CLUSTERS];
static unsigned links;

static void copy(uint8_t *d, const char *s, unsigned n) { while (n--) *d++ = (uint8_t)*s++; }
static void w16(uint8_t *p, unsigned v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static uint32_t r32(const uint8_t *p) { return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static unsigned fat(unsigned c) {
    const uint8_t *p = disk + FAT0 * 512u + c * 3u / 2u;
    const unsigned v = p[0] | (unsigned)p[1] << 8;
    return c & 1u ? v >> 4 : v & 0xFFFu;
}
static void fat_set(unsigned c, unsigned v) {
    for (unsigned k = 0; k < FATS; k++) {
        uint8_t *p = disk + (FAT0 + k * FAT_S) * 512u + c * 3u / 2u;
        const unsigned o = p[0] | (unsigned)p[1] << 8;
        w16(p, c & 1u ? (o & 0xFu) | v << 4 : (o & 0xF000u) | v);
    }
}
static uint8_t *entry(uint8_t *e, const char *name, unsigned attr, unsigned first, unsigned size) {
    copy(e, name, 11);
    e[11] = (uint8_t)attr;
    w16(e + 14, 0x6000); w16(e + 16, 0x5D9D); w16(e + 18, 0x5D9D); w16(e + 22, 0x6000); w16(e + 24, 0x5D9D);
    w16(e + 26, first); w16(e + 28, size); w16(e + 30, 0);
    return e + 32;
}
/* a long name of up to 26 letters in front of its short entry */
static uint8_t *longname(uint8_t *e, const char *name, const char *shrt) {
    static const uint8_t pos[13] = {1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30};
    unsigned n = 0, sum = 0;
    while (name[n]) n++;
    for (unsigned i = 0; i < 11u; i++) sum = (((sum & 1u) << 7) + (sum >> 1) + (uint8_t)shrt[i]) & 255u;
    const unsigned parts = (n + 12u) / 13u;
    for (unsigned k = parts; k; k--, e += 32) {
        e[0] = (uint8_t)(k | (k == parts ? 0x40u : 0u));
        e[11] = 0x0F; e[13] = (uint8_t)sum;
        for (unsigned i = 0; i < 13u; i++) {
            const unsigned at = (k - 1u) * 13u + i;
            w16(e + pos[i], at < n ? (uint8_t)name[at] : at == n ? 0u : 0xFFFFu);
        }
    }
    return e;
}
void disk_format(uint32_t version) {
    static const char readme[] =
        "JoAT SDR for the HTOOL VNA6: firmware update\r\n\r\n"
        "Drop the firmware .bin file on this drive. The VNA6 checks it,\r\n"
        "installs it and restarts. Your computer may say that the drive was\r\n"
        "not ejected properly. That is expected.\r\n\r\n"
        "To leave without updating, press the bottom button.\r\n\r\n"
        "Installed now: v0.3.";
    for (unsigned i = 0; i < SECTORS * 128u; i++) ((volatile uint32_t *)(void *)disk)[i] = 0;
    uint8_t *b = disk;
    b[0] = 0xEB; b[1] = 0x3C; b[2] = 0x90;
    copy(b + 3, "MSDOS5.0", 8);
    w16(b + 11, 512); b[13] = 1; w16(b + 14, FAT0); b[16] = FATS; w16(b + 17, ROOT_N); w16(b + 19, SECTORS);
    b[21] = 0xF8; w16(b + 22, FAT_S); w16(b + 24, 32); w16(b + 26, 64);
    b[36] = 0x80; b[38] = 0x29; w16(b + 39, 0x4A56); w16(b + 41, 0x3656);
    copy(b + 43, "VNA6       FAT12   ", 19);
    b[510] = 0x55; b[511] = 0xAA;
    fat_set(0, 0xFF8); fat_set(1, 0xFFF); fat_set(2, 0xFFF);
    uint8_t *t = disk + DATA * 512u;
    unsigned n = sizeof readme - 1u;
    copy(t, readme, n);
    if (version) {
        const unsigned v = version & 255u;
        if (v > 99u) t[n++] = (uint8_t)('0' + v / 100u);
        t[n++] = (uint8_t)('0' + v / 10u % 10u); t[n++] = (uint8_t)('0' + v % 10u);
    } else { n -= 5u; copy(t + n, "none", 4); n += 4u; }
    t[n++] = '\r'; t[n++] = '\n';
    uint8_t *e = disk + ROOT * 512u;
    e = entry(e, "VNA6       ", 0x08, 0, 0);
    e = entry(e, "README  TXT", 0x21, 2, n);
    /* asks macOS not to index the drive */
    e = longname(e, ".metadata_never_index", "METADA~1   ");
    (void)entry(e, "METADA~1   ", 0x22, 0, 0);
}
static const uint8_t *file_block(uint32_t o) { return o / 512u < links ? disk + (DATA + chain[o / 512u] - 2u) * 512u : 0; }
const uint8_t *disk_block(uint32_t o) { return file_block(o + APP_SKIP); }
int disk_find(Head *h) {
    int worst = 0;
    for (unsigned i = 0; i < ROOT_N; i++) {
        const uint8_t *e = disk + ROOT * 512u + i * 32u;
        if (!e[0]) break;
        if (e[0] == 0xE5 || (e[11] & 0x18u)) continue;               /* gone, a folder or part of a long name */
        if ((e[8] | 32) != 'b' || (e[9] | 32) != 'i' || (e[10] | 32) != 'n') continue;
        const uint32_t size = r32(e + 28);
        unsigned c = e[26] | (unsigned)e[27] << 8;
        if (size <= 4096u) continue;                                 /* empty so far, or a Mac side file */
        links = 0;
        while (c >= 2u && c < CLUSTERS + 2u && links < CLUSTERS) { chain[links++] = (uint16_t)c; c = fat(c); }
        int got = 2;
        const uint8_t *p = file_block(0);
        if (links * 512u < size) got = 3;
        else if (size > APP_SKIP + 0x400u) {
            const int r = image_check(disk_block, size - APP_SKIP, h);
            if (r == IMG_OK) return 1;
            got = r == IMG_BAD ? 3 : 2;
        } else if (p && r32(p) == 0x20020000u && (r32(p + 4) >> 12) == 0x08000u) got = 4;
        if (got > worst) worst = got;
    }
    return worst;
}
