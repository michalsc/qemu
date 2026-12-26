/*
 * DF0 for the minimal Amiga: 880 KiB disk images behind Paula's disk DMA
 *
 * Tracks are encoded to MFM when they are read and decoded when they are
 * written, so only the standard AmigaDOS format works. A transfer is much
 * faster than on a real drive.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "system/block-backend.h"
#include "hw/misc/pistorm_amiga.h"

#define DSKPT           0x020
#define DSKLEN          0x024
#define DSKSYNC         0x07e

#define DSKLEN_DMAEN    (1 << 15)
#define DSKLEN_WRITE    (1 << 14)
#define ADKCON_WORDSYNC (1 << 10)
#define DMA_DSKEN       (1 << 4)
#define DMA_DMAEN       (1 << 9)
#define INT_DSKBLK      (1 << 1)
#define INT_DSKSYN      (1 << 12)

#define CIAA_CHNG       (1 << 2)
#define CIAA_WPRO       (1 << 3)
#define CIAA_TK0        (1 << 4)
#define CIAA_RDY        (1 << 5)
#define CIAB_STEP       (1 << 0)
#define CIAB_DIR        (1 << 1)
#define CIAB_SIDE       (1 << 2)
#define CIAB_SEL0       (1 << 3)
#define CIAB_MTR        (1 << 7)

#define CYLINDERS       80
#define SECTORS         11
#define SECTOR_SIZE     512
#define TRACK_SIZE      (SECTORS * SECTOR_SIZE)
#define DISK_SIZE       (CYLINDERS * 2 * TRACK_SIZE)

#define MFM_SYNC        0x4489
#define MFM_MASK        0x55555555
#define SECTOR_WORDS    544
#define TRACK_WORDS     6334            /* the rest is the gap */
#define REVOLUTION_NS   (200 * SCALE_MS)
#define TRANSFER_NS     (4 * SCALE_MS)

static int64_t now_ns(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static uint8_t *track_data(AmigaBus *a)
{
    return a->disk + (a->cylinder * 2 + a->head) * TRACK_SIZE;
}

/* Store the odd bits of a block and then its even bits; return the checksum */
static uint32_t put_split(uint16_t *w, const uint8_t *src, int longs)
{
    uint32_t sum = 0;

    for (int i = 0; i < longs; i++) {
        uint32_t v = ldl_be_p(src + i * 4);
        uint32_t odd = v >> 1 & MFM_MASK, even = v & MFM_MASK;

        w[i * 2] = odd >> 16;
        w[i * 2 + 1] = odd;
        w[(longs + i) * 2] = even >> 16;
        w[(longs + i) * 2 + 1] = even;
        sum ^= odd ^ even;
    }
    return sum;
}

static void put_long(uint16_t *w, uint32_t v)
{
    uint8_t b[4];

    stl_be_p(b, v);
    put_split(w, b, 1);
}

static void encode_track(AmigaBus *a, uint16_t *mfm)
{
    static const uint8_t label[16];
    int track = a->cylinder * 2 + a->head;
    uint16_t prev = 0;

    memset(mfm, 0, TRACK_WORDS * 2);
    for (int s = 0; s < SECTORS; s++) {
        uint16_t *w = mfm + s * SECTOR_WORDS;
        uint8_t info[4] = { 0xff, track, s, SECTORS - s };
        uint32_t sum;

        w[2] = w[3] = MFM_SYNC;
        sum = put_split(w + 4, info, 1);
        sum ^= put_split(w + 8, label, 4);
        put_long(w + 24, sum);
        put_long(w + 28, put_split(w + 32, track_data(a) + s * SECTOR_SIZE,
                                   SECTOR_SIZE / 4));
    }

    /* A clock bit is set between two data bits which are both clear */
    for (int i = 0; i < TRACK_WORDS; i++) {
        uint16_t v = mfm[i];

        if (v != MFM_SYNC) {
            mfm[i] |= ~(v << 1 | v >> 1 | prev << 15) & 0xaaaa;
        }
        prev = v;
    }
}

static uint32_t chip_long(AmigaBus *a, uint32_t addr)
{
    uint32_t mask = a->chip_size - 1;

    return (uint32_t)lduw_be_p(a->chip + (addr & mask)) << 16 |
           lduw_be_p(a->chip + ((addr + 2) & mask));
}

/* Undo put_split() for one long; stride is the size of the block */
static uint32_t get_split(AmigaBus *a, uint32_t addr, int stride,
                          uint32_t *sum)
{
    uint32_t odd = chip_long(a, addr) & MFM_MASK;
    uint32_t even = chip_long(a, addr + stride) & MFM_MASK;

    *sum ^= odd ^ even;
    return odd << 1 | even;
}

static void write_track(AmigaBus *a, uint32_t pt, int words)
{
    uint32_t end = pt + words * 2;

    if (!a->disk || !blk_is_writable(a->floppy)) {
        return;
    }
    while (pt + SECTOR_WORDS * 2 - 8 <= end) {
        uint8_t data[SECTOR_SIZE];
        uint32_t sum = 0, unused = 0, info, header_sum, data_sum;
        int64_t offset;

        if (chip_long(a, pt) >> 16 != MFM_SYNC ||
            (chip_long(a, pt) & 0xffff) == MFM_SYNC) {
            pt += 2;
            continue;
        }
        pt += 2;

        info = get_split(a, pt, 4, &sum);
        for (int i = 0; i < 4; i++) {
            get_split(a, pt + 8 + i * 4, 16, &sum);
        }
        header_sum = get_split(a, pt + 40, 4, &unused);
        data_sum = get_split(a, pt + 48, 4, &unused);
        if (sum != header_sum || extract32(info, 8, 8) >= SECTORS) {
            continue;
        }
        sum = 0;
        for (int i = 0; i < SECTOR_SIZE; i += 4) {
            stl_be_p(data + i, get_split(a, pt + 56 + i, SECTOR_SIZE, &sum));
        }
        if (sum != data_sum) {
            continue;
        }

        offset = track_data(a) - a->disk + extract32(info, 8, 8) * SECTOR_SIZE;
        memcpy(a->disk + offset, data, SECTOR_SIZE);
        if (blk_pwrite(a->floppy, offset, SECTOR_SIZE, data, 0) < 0) {
            error_report("pistorm16: cannot write to the floppy image");
        }
        pt += 56 + 2 * SECTOR_SIZE;
    }
}

static void read_track(AmigaBus *a, uint32_t pt, int words)
{
    g_autofree uint16_t *mfm = g_new0(uint16_t, TRACK_WORDS);
    int pos = now_ns() % REVOLUTION_NS * TRACK_WORDS / REVOLUTION_NS;

    if (a->disk && a->motor) {
        encode_track(a, mfm);
    }
    if (a->adkcon & ADKCON_WORDSYNC) {
        int left = TRACK_WORDS;

        while (mfm[pos] != a->regs[DSKSYNC / 2] && left--) {
            pos = (pos + 1) % TRACK_WORDS;
        }
        pos++;
    }
    for (int i = 0; i < words; i++) {
        stw_be_p(a->chip + ((pt + i * 2) & (a->chip_size - 1)),
                 mfm[(pos + i) % TRACK_WORDS]);
    }
}

static void transfer(void *opaque)
{
    AmigaBus *a = opaque;
    uint16_t len = a->regs[DSKLEN / 2];
    uint32_t pt = ((uint32_t)a->regs[DSKPT / 2] << 16 |
                   a->regs[DSKPT / 2 + 1]) & ~1;
    int words = len & 0x3fff;

    if (!(a->dmacon & DMA_DMAEN) || !(a->dmacon & DMA_DSKEN)) {
        timer_mod(&a->disk_timer, now_ns() + TRANSFER_NS);
        return;
    }
    /* Without a track there is no sync word to start at */
    if (!(len & DSKLEN_WRITE) && (a->adkcon & ADKCON_WORDSYNC) &&
        !(a->disk && a->motor)) {
        return;
    }

    if (len & DSKLEN_WRITE) {
        write_track(a, pt, words);
    } else {
        read_track(a, pt, words);
        a->intreq |= INT_DSKSYN;
    }
    pt += words * 2;
    a->regs[DSKPT / 2] = pt >> 16;
    a->regs[DSKPT / 2 + 1] = pt;
    a->intreq |= INT_DSKBLK;
}

/* DMA starts when DSKLEN is written twice in a row with DMAEN set */
void amiga_floppy_dsklen(AmigaBus *a, uint16_t old, uint16_t len)
{
    if (!(len & DSKLEN_DMAEN)) {
        timer_del(&a->disk_timer);
    } else if (old & DSKLEN_DMAEN) {
        timer_mod(&a->disk_timer, now_ns() + TRANSFER_NS);
    }
}

/* The Amiga changed CIA B port B; returns the drive's lines on CIA A */
uint8_t amiga_floppy_control(AmigaBus *a, uint8_t prb)
{
    uint8_t old = a->drive_prb, lines = 0xff;

    a->drive_prb = prb;
    if (prb & CIAB_SEL0) {
        return lines;
    }
    if (old & CIAB_SEL0) {
        a->motor = !(prb & CIAB_MTR);
    }
    a->head = !(prb & CIAB_SIDE);
    if (prb & ~old & CIAB_STEP) {
        a->cylinder += prb & CIAB_DIR ? -1 : 1;
        a->cylinder = MIN(MAX(a->cylinder, 0), CYLINDERS - 1);
        a->disk_changed = !a->disk;
    }

    if (a->disk_changed) {
        lines &= ~CIAA_CHNG;
    }
    if (a->disk && !blk_is_writable(a->floppy)) {
        lines &= ~CIAA_WPRO;
    }
    if (a->cylinder == 0) {
        lines &= ~CIAA_TK0;
    }
    if (a->disk && a->motor) {
        lines &= ~CIAA_RDY;
    }
    return lines;
}

static void media_change(void *opaque, bool load, Error **errp)
{
    AmigaBus *a = opaque;

    timer_del(&a->disk_timer);
    g_clear_pointer(&a->disk, g_free);
    a->disk_changed = true;

    if (!load) {
        blk_set_perm(a->floppy, 0, BLK_PERM_ALL, &error_abort);
    } else if (blk_is_inserted(a->floppy)) {
        if (blk_getlength(a->floppy) != DISK_SIZE) {
            error_setg(errp, "floppy image must have %d bytes", DISK_SIZE);
            return;
        }
        if (blk_set_perm(a->floppy, BLK_PERM_CONSISTENT_READ |
                         (blk_supports_write_perm(a->floppy) ?
                          BLK_PERM_WRITE : 0), BLK_PERM_ALL, errp) < 0) {
            return;
        }
        a->disk = g_malloc(DISK_SIZE);
        if (blk_pread(a->floppy, 0, DISK_SIZE, a->disk, 0) < 0) {
            error_setg(errp, "cannot read the floppy image");
            g_clear_pointer(&a->disk, g_free);
            return;
        }
    }
    amiga_update_ports(a);
}

static const BlockDevOps floppy_ops = {
    .change_media_cb = media_change,
};

void amiga_floppy_reset(AmigaBus *a)
{
    timer_del(&a->disk_timer);
    a->drive_prb = 0xff;
    a->motor = false;
    a->disk_changed = true;
}

bool amiga_floppy_init(AmigaBus *a, Error **errp)
{
    ERRP_GUARD();

    timer_init_ns(&a->disk_timer, QEMU_CLOCK_VIRTUAL, transfer, a);
    if (a->floppy) {
        blk_set_dev_ops(a->floppy, &floppy_ops, a);
        media_change(a, true, errp);
    }
    return !*errp;
}
