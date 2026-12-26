/*
 * Copper, bitplanes and sprites for the minimal Amiga
 *
 * A whole field is drawn at its end, so the 68k has had the field to set up
 * registers, as with a real beam. Copper timing is resolved to two points
 * per line: before the visible part and after it. Dual playfield, attached
 * sprites and register changes in the middle of a line are not modelled.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "ui/console.h"
#include "ui/surface.h"
#include "hw/misc/pistorm_amiga.h"

#define COP1LC          0x080
#define COP2LC          0x084
#define COPJMP1         0x088
#define COPJMP2         0x08a
#define DIWSTRT         0x08e
#define DIWSTOP         0x090
#define DDFSTRT         0x092
#define DDFSTOP         0x094
#define BPL1PT          0x0e0
#define BPLCON0         0x100
#define BPLCON1         0x102
#define BPL1MOD         0x108
#define SPR0PT          0x120
#define COLOR00         0x180
#define DIWHIGH         0x1e4

#define CON0_LACE       (1 << 2)
#define CON0_SHRES      (1 << 6)
#define CON0_HAM        (1 << 11)
#define CON0_HIRES      (1 << 15)

#define DMA_SPREN       (1 << 5)
#define DMA_COPEN       (1 << 7)
#define DMA_BPLEN       (1 << 8)
#define DMA_DMAEN       (1 << 9)

#define FIELD_LINES     312
#define COPPER_LIMIT    256             /* instructions between two waits */
#define BEAM_START      0x40            /* copper position before the line */
#define BEAM_END        0xe2            /* and after it */

/* The picture is in hires pixels; X is relative to this lowres position */
#define PIC_WIDTH       720
#define PIC_HEIGHT      572
#define PIC_LEFT        0x71
#define PIC_TOP         26

#define SPRITE_DMA_LINE 25

typedef struct Sprite {
    uint32_t pt;
    int x, start, stop;
    bool running;
} Sprite;

typedef struct Field {
    AmigaBus *a;
    uint32_t *pic;              /* NULL if nobody looks at the picture */
    uint32_t cop_pc;
    bool cop_stopped;
    Sprite sprite[8];
    uint32_t line[PIC_WIDTH];
} Field;

static uint16_t chip_word(AmigaBus *a, uint32_t addr)
{
    return lduw_be_p(a->chip + (addr & (a->chip_size - 1) & ~1));
}

static uint32_t reg_ptr(AmigaBus *a, int reg)
{
    return (uint32_t)a->regs[reg / 2] << 16 | a->regs[reg / 2 + 1];
}

static bool dma_on(AmigaBus *a, uint16_t bit)
{
    return (a->dmacon & DMA_DMAEN) && (a->dmacon & bit);
}

static uint32_t rgb12(uint16_t c)
{
    return ((c >> 8 & 15) << 16 | (c >> 4 & 15) << 8 | (c & 15)) * 17;
}

static void run_copper(Field *f, int line, int hpos)
{
    AmigaBus *a = f->a;
    uint16_t beam = (line & 0xff) << 8 | hpos;

    if (!dma_on(a, DMA_COPEN)) {
        return;
    }
    for (int i = 0; i < COPPER_LIMIT && !f->cop_stopped; i++) {
        uint16_t ir1 = chip_word(a, f->cop_pc);
        uint16_t ir2 = chip_word(a, f->cop_pc + 2);

        if (ir1 & 1) {
            uint16_t mask = ir2 | 0x8001;
            bool reached = (beam & mask & ~1) >= (ir1 & mask & ~1);

            if (!(ir2 & 1) && !reached) {
                return;                             /* WAIT */
            }
            f->cop_pc += (ir2 & 1) && reached ? 8 : 4;
            continue;
        }

        ir1 &= 0x1fe;
        f->cop_pc += 4;
        if (ir1 < 0x40) {
            f->cop_stopped = true;
        } else if (ir1 == COPJMP1) {
            f->cop_pc = reg_ptr(a, COP1LC);
        } else if (ir1 == COPJMP2) {
            f->cop_pc = reg_ptr(a, COP2LC);
        } else {
            amiga_custom_write(a, ir1, ir2);
        }
    }
}

/* Display window; DIWHIGH counts only if written after DIWSTRT and DIWSTOP */
static void get_window(AmigaBus *a, int *x0, int *x1, int *y0, int *y1)
{
    uint16_t strt = a->regs[DIWSTRT / 2], stop = a->regs[DIWSTOP / 2];
    uint16_t high = a->regs[DIWHIGH / 2];

    *x0 = strt & 0xff;
    *y0 = strt >> 8;
    *x1 = stop & 0xff;
    *y1 = stop >> 8;
    if (a->diwhigh_valid) {
        *x0 |= (high & 0x0020) << 3;
        *y0 |= (high & 0x0007) << 8;
        *x1 |= (high & 0x2000) >> 5;
        *y1 |= high & 0x0700;
    } else {
        *x1 |= 0x100;
        *y1 |= ~*y1 << 1 & 0x100;
    }
}

static void draw_planes(Field *f, int x0, int x1)
{
    AmigaBus *a = f->a;
    uint16_t con0 = a->regs[BPLCON0 / 2], con1 = a->regs[BPLCON1 / 2];
    int planes = MIN(extract32(con0, 12, 3), 6);
    int res = con0 & CON0_HIRES ? 1 : con0 & CON0_SHRES ? 2 : 0;
    int ddf = a->regs[DDFSTRT / 2] & 0xfc;
    int words = (((a->regs[DDFSTOP / 2] & 0xfc) - ddf + 4) / 8 + 1) << res;
    int left = (ddf * 2 + (res == 0 ? 17 : res == 1 ? 9 : 5) - PIC_LEFT) * 2;
    uint32_t pt[6];
    uint16_t held = a->regs[COLOR00 / 2];

    if (words <= 0) {
        return;
    }
    for (int p = 0; p < planes; p++) {
        pt[p] = reg_ptr(a, BPL1PT + p * 4);
    }

    x0 = MAX((x0 - PIC_LEFT) * 2, 0);
    x1 = MIN((x1 - PIC_LEFT) * 2, PIC_WIDTH);
    for (int x = f->pic ? x0 : x1; x < x1; x++) {
        int idx = 0;
        uint16_t c;

        for (int p = 0; p < planes; p++) {
            int delay = (p & 1 ? con1 >> 4 : con1) & 15;
            int px = x - left - delay * 2;

            px = res == 2 ? px * 2 : res == 1 ? px : px >> 1;
            if (px >= 0 && px < words * 16) {
                idx |= (chip_word(a, pt[p] + px / 16 * 2)
                        >> (15 - px % 16) & 1) << p;
            }
        }

        if ((con0 & CON0_HAM) && planes >= 5) {
            /* Hold and modify works on lowres pixels */
            if (!(x & 1)) {
                static const uint8_t shift[4] = { 0, 0, 8, 4 };
                int op = idx >> 4;

                held = op ? deposit32(held, shift[op], 4, idx)
                          : a->regs[COLOR00 / 2 + (idx & 15)];
            }
            c = held;
        } else {
            c = a->regs[COLOR00 / 2 + (idx & 31)];
            if (idx & 32) {
                c = c >> 1 & 0x777;             /* extra halfbrite */
            }
        }
        f->line[x] = rgb12(c);
    }

    for (int p = 0; p < planes; p++) {
        pt[p] += words * 2 + (int16_t)a->regs[BPL1MOD / 2 + (p & 1)];
        a->regs[(BPL1PT + p * 4) / 2] = pt[p] >> 16;
        a->regs[(BPL1PT + p * 4) / 2 + 1] = pt[p];
    }
}

static void sprite_control(AmigaBus *a, Sprite *s)
{
    uint16_t pos = chip_word(a, s->pt), ctl = chip_word(a, s->pt + 2);

    s->pt += 4;
    s->start = pos >> 8 | (ctl & 4) << 6;
    s->stop = ctl >> 8 | (ctl & 2) << 7;
    s->x = (pos & 0xff) << 1 | (ctl & 1);
    s->running = false;
}

static void draw_sprites(Field *f, int line)
{
    AmigaBus *a = f->a;

    if (!dma_on(a, DMA_SPREN) || line < SPRITE_DMA_LINE) {
        return;
    }
    for (int n = 7; n >= 0; n--) {
        Sprite *s = &f->sprite[n];
        uint16_t da, db;

        if (line == SPRITE_DMA_LINE) {
            s->pt = reg_ptr(a, SPR0PT + n * 4);
            sprite_control(a, s);
            continue;
        }
        if (line == s->stop) {
            sprite_control(a, s);
            continue;
        }
        if (line == s->start) {
            s->running = true;
        }
        if (!s->running) {
            continue;
        }

        da = chip_word(a, s->pt);
        db = chip_word(a, s->pt + 2);
        s->pt += 4;
        for (int i = 0; i < 32; i++) {
            int idx = (da >> (15 - i / 2) & 1) | (db >> (15 - i / 2) & 1) << 1;
            int x = (s->x - PIC_LEFT) * 2 + i;

            if (idx && x >= 0 && x < PIC_WIDTH) {
                f->line[x] = rgb12(a->regs[COLOR00 / 2 + 16 +
                                           n / 2 * 4 + idx]);
            }
        }
    }
}

void amiga_display_field(AmigaBus *a)
{
    g_autofree Field *f = g_new0(Field, 1);
    bool lace = false;

    f->a = a;
    if (a->pic_wanted) {
        f->pic = a->pic;
    }
    f->cop_pc = reg_ptr(a, COP1LC);

    for (int line = 0; line < FIELD_LINES; line++) {
        int x0, x1, y0, y1, row = (line - PIC_TOP) * 2;

        run_copper(f, line, BEAM_START);

        for (int x = 0; x < PIC_WIDTH; x++) {
            f->line[x] = rgb12(a->regs[COLOR00 / 2]);
        }
        get_window(a, &x0, &x1, &y0, &y1);
        if (dma_on(a, DMA_BPLEN) && line >= y0 && line < y1) {
            draw_planes(f, x0, x1);
        }
        draw_sprites(f, line);

        lace = a->regs[BPLCON0 / 2] & CON0_LACE;
        if (f->pic && row >= 0 && row < PIC_HEIGHT) {
            for (int i = 0; i < 2; i++) {
                if (!lace || i == !a->long_field) {
                    memcpy(f->pic + (row + i) * PIC_WIDTH, f->line,
                           sizeof(f->line));
                }
            }
        }
        run_copper(f, line, BEAM_END);
    }

    a->long_field = !lace || !a->long_field;
}

static bool display_update(void *opaque)
{
    AmigaBus *a = opaque;
    DisplaySurface *surface = qemu_console_surface(a->con);

    if (surface_width(surface) != PIC_WIDTH ||
        surface_height(surface) != PIC_HEIGHT) {
        qemu_console_resize(a->con, PIC_WIDTH, PIC_HEIGHT);
        surface = qemu_console_surface(a->con);
    }
    for (int y = 0; y < PIC_HEIGHT; y++) {
        memcpy(surface_data(surface) + y * surface_stride(surface),
               a->pic + y * PIC_WIDTH, PIC_WIDTH * 4);
    }
    qemu_console_update_full(a->con);
    a->pic_wanted = true;
    return true;
}

static const GraphicHwOps display_ops = {
    .gfx_update = display_update,
};

void amiga_display_init(AmigaBus *a, DeviceState *dev)
{
    a->pic = g_new0(uint32_t, PIC_WIDTH * PIC_HEIGHT);
    a->pic_wanted = true;
    a->con = qemu_graphic_console_create(dev, 0, &display_ops, a);
    qemu_console_resize(a->con, PIC_WIDTH, PIC_HEIGHT);
}
