/* USB drive protocol (bulk only, SCSI). GPL-3.0-or-later. */
#include "msc.h"
#include "disk.h"
volatile uint32_t msc_written;
volatile unsigned msc_ejected;
static enum { WAIT, OUT, IN, END } st;
static uint8_t tag[4], small[64];
static uint32_t want, moved, have, wat, wmax;
static const uint8_t *from;
static unsigned bad, key_, asc;

static uint32_t be32(const uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }
static void to_be(uint8_t *p, uint32_t v) { p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v; }
void msc_reset(void) { st = WAIT; }
static void fail(unsigned k, unsigned a) { bad = 1; key_ = k; asc = a; have = 0; }

static void command(const uint8_t *c, unsigned in) {
    const uint32_t lba = be32(c + 2), count = (uint32_t)c[7] << 8 | c[8];
    const int inside = lba < SECTORS && count <= SECTORS - lba;
    bad = 0; have = 0; moved = 0; wmax = 0; from = small;
    for (unsigned i = 0; i < sizeof small; i++) small[i] = 0;
    switch (c[0]) {
    case 0x00:                                  /* ready? */
        if (msc_ejected) fail(2, 0x3A);
        break;
    case 0x03:                                  /* what went wrong */
        small[0] = 0x70; small[2] = (uint8_t)key_; small[7] = 10; small[12] = (uint8_t)asc;
        have = c[4] < 18u ? c[4] : 18u; key_ = asc = 0;
        break;
    case 0x12: {                                /* who are you */
        static const char id[] = "JoAT    VNA6 Updater    1.0 ";
        if (c[1] & 1u) { if (c[2]) { fail(5, 0x24); break; } small[3] = 1; have = 5; }
        else {
            small[1] = 0x80; small[2] = 4; small[3] = 2; small[4] = 31;
            for (unsigned i = 0; i < 28u; i++) small[8 + i] = (uint8_t)id[i];
            have = 36;
        }
        const unsigned room = (unsigned)c[3] << 8 | c[4];
        if (have > room) have = room;
        break;
    }
    case 0x1A: small[0] = 3; have = c[4] < 4u ? c[4] : 4u; break;          /* mode sense */
    case 0x5A: small[1] = 6; have = count < 8u ? count : 8u; break;
    case 0x23: small[3] = 8; to_be(small + 4, SECTORS); small[8] = 2; small[10] = 2; have = count < 12u ? count : 12u; break;
    case 0x25:                                  /* size */
        if (msc_ejected) { fail(2, 0x3A); break; }
        to_be(small, SECTORS - 1u); to_be(small + 4, 512); have = 8;
        break;
    case 0x28:                                  /* read */
        if (msc_ejected) fail(2, 0x3A);
        else if (!inside) fail(5, 0x21);
        else { from = disk + lba * 512u; have = count * 512u; }
        break;
    case 0x2A:                                  /* write */
        if (msc_ejected) fail(2, 0x3A);
        else if (!inside || in) fail(5, 0x21);
        else { wat = lba * 512u; wmax = count * 512u; }
        break;
    case 0x1B: if ((c[4] & 3u) == 2u) msc_ejected = 1; break;              /* eject */
    case 0x1E: case 0x2F: case 0x35: break;     /* lock, verify, flush */
    default: fail(5, 0x20); break;
    }
    if (have > want) have = want;
    if (!in) have = 0;
    st = !want ? END : in ? IN : OUT;
}
void msc_out(const uint8_t *p, unsigned n) {
    if (st == OUT) {
        for (unsigned i = 0; i < n && moved < want; i++, moved++) if (moved < wmax) disk[wat + moved] = p[i];
        if (moved >= want || n < 64u) {
            if (wmax) msc_written += (wmax + 511u) / 512u;
            if (wmax > want) fail(5, 0x24);
            st = END;
        }
        return;
    }
    /* a new command always wins, so a lost step cannot jam the drive */
    if (n != 31u || p[0] != 'U' || p[1] != 'S' || p[2] != 'B' || p[3] != 'C' || p[14] < 1u || p[14] > 16u) return;
    for (unsigned i = 0; i < 4u; i++) tag[i] = p[4 + i];
    want = p[8] | (uint32_t)p[9] << 8 | (uint32_t)p[10] << 16 | (uint32_t)p[11] << 24;
    command(p + 15, p[12] >> 7);
}
int msc_in(uint8_t *p) {
    if (st == IN) {
        unsigned n = have - moved;
        if (n > 64u) n = 64u;
        for (unsigned i = 0; i < n; i++) p[i] = from[moved + i];
        moved += n;
        /* a short packet, empty if need be, tells the computer that this is all */
        if (n < 64u || moved >= want) st = END;
        return (int)n;
    }
    if (st != END) return -1;
    const uint32_t rest = want - moved;
    p[0] = 'U'; p[1] = 'S'; p[2] = 'B'; p[3] = 'S';
    for (unsigned i = 0; i < 4u; i++) { p[4 + i] = tag[i]; p[8 + i] = (uint8_t)(rest >> (8u * i)); }
    p[12] = (uint8_t)bad;
    st = WAIT;
    return 13;
}
