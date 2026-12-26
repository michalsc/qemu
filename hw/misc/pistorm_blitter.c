/*
 * Blitter for the minimal Amiga: a blit completes the moment it starts
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "hw/misc/pistorm_amiga.h"

#define USE_A           (1 << 11)
#define USE_B           (1 << 10)
#define USE_C           (1 << 9)
#define USE_D           (1 << 8)

#define CON1_LINE       (1 << 0)
#define CON1_DESC       (1 << 1)        /* area mode */
#define CON1_FCI        (1 << 2)
#define CON1_IFE        (1 << 3)
#define CON1_EFE        (1 << 4)
#define CON1_ONEDOT     (1 << 1)        /* line mode */
#define CON1_AUL        (1 << 2)
#define CON1_SUL        (1 << 3)
#define CON1_SUD        (1 << 4)
#define CON1_SIGN       (1 << 6)

static uint8_t *chip_ptr(AmigaBus *a, uint32_t addr)
{
    return a->chip + (addr & (a->chip_size - 1) & ~1);
}

static uint32_t get_ptr(AmigaBus *a, int reg)
{
    return (uint32_t)a->regs[reg / 2] << 16 | a->regs[reg / 2 + 1];
}

static void set_ptr(AmigaBus *a, int reg, uint32_t v)
{
    a->regs[reg / 2] = v >> 16;
    a->regs[reg / 2 + 1] = v;
}

static uint16_t minterm(uint8_t lf, uint16_t a, uint16_t b, uint16_t c)
{
    uint16_t d = 0;

    for (int i = 0; i < 8; i++) {
        if (lf & (1 << i)) {
            d |= (i & 4 ? a : ~a) & (i & 2 ? b : ~b) & (i & 1 ? c : ~c);
        }
    }
    return d;
}

static uint16_t shift(uint16_t prev, uint16_t cur, int n, bool desc)
{
    if (desc) {
        return ((uint32_t)cur << 16 | prev) >> (16 - n);
    }
    return ((uint32_t)prev << 16 | cur) >> n;
}

static uint16_t fill(uint16_t d, bool *carry, bool exclusive)
{
    uint16_t out = 0;

    for (int i = 0; i < 16; i++) {
        bool bit = d & (1 << i);

        if (exclusive ? *carry ^ bit : *carry | bit) {
            out |= 1 << i;
        }
        *carry ^= bit;
    }
    return out;
}

/* The B shifter works when BLTBDAT is loaded, not when it is used */
void amiga_blitter_load_b(AmigaBus *a, uint16_t v)
{
    uint16_t con1 = a->regs[BLTCON1 / 2];

    a->blt_b_hold = shift(a->blt_b_old, v, con1 >> 12, con1 & CON1_DESC);
    a->blt_b_old = v;
}

static bool blit_area(AmigaBus *a, int width, int height)
{
    uint16_t con0 = a->regs[BLTCON0 / 2], con1 = a->regs[BLTCON1 / 2];
    bool desc = con1 & CON1_DESC;
    int step = desc ? -2 : 2, sign = desc ? -1 : 1;
    uint32_t apt = get_ptr(a, BLTAPT), bpt = get_ptr(a, BLTBPT);
    uint32_t cpt = get_ptr(a, BLTCPT), dpt = get_ptr(a, BLTDPT);
    uint16_t adat = a->regs[BLTADAT / 2], cdat = a->regs[BLTCDAT / 2];
    uint16_t a_old = 0;
    bool zero = true;

    a->blt_b_old = 0;
    for (int y = 0; y < height; y++) {
        bool carry = con1 & CON1_FCI;

        for (int x = 0; x < width; x++) {
            uint16_t av, d;

            if (con0 & USE_A) {
                adat = lduw_be_p(chip_ptr(a, apt));
                apt += step;
            }
            if (con0 & USE_B) {
                amiga_blitter_load_b(a, lduw_be_p(chip_ptr(a, bpt)));
                bpt += step;
            }
            if (con0 & USE_C) {
                cdat = lduw_be_p(chip_ptr(a, cpt));
                cpt += step;
            }

            av = adat;
            if (x == 0) {
                av &= a->regs[BLTAFWM / 2];
            }
            if (x == width - 1) {
                av &= a->regs[BLTALWM / 2];
            }
            d = minterm(con0, shift(a_old, av, con0 >> 12, desc),
                        a->blt_b_hold, cdat);
            a_old = av;

            if (con1 & (CON1_IFE | CON1_EFE)) {
                d = fill(d, &carry, con1 & CON1_EFE);
            }
            zero &= !d;
            if (con0 & USE_D) {
                stw_be_p(chip_ptr(a, dpt), d);
                dpt += step;
            }
        }
        apt += con0 & USE_A ? sign * (int16_t)a->regs[BLTAMOD / 2] : 0;
        bpt += con0 & USE_B ? sign * (int16_t)a->regs[BLTBMOD / 2] : 0;
        cpt += con0 & USE_C ? sign * (int16_t)a->regs[BLTCMOD / 2] : 0;
        dpt += con0 & USE_D ? sign * (int16_t)a->regs[BLTDMOD / 2] : 0;
    }

    a->regs[BLTADAT / 2] = adat;
    a->regs[BLTCDAT / 2] = cdat;
    set_ptr(a, BLTAPT, apt);
    set_ptr(a, BLTBPT, bpt);
    set_ptr(a, BLTCPT, cpt);
    set_ptr(a, BLTDPT, dpt);
    return zero;
}

static bool blit_line(AmigaBus *a, int length)
{
    uint16_t con0 = a->regs[BLTCON0 / 2], con1 = a->regs[BLTCON1 / 2];
    uint32_t cpt = get_ptr(a, BLTCPT), dpt = get_ptr(a, BLTDPT);
    int16_t err = a->regs[BLTAPT / 2 + 1];
    uint16_t pen = a->regs[BLTADAT / 2] & a->regs[BLTAFWM / 2];
    uint16_t texture = ror16(a->blt_b_old, con1 >> 12);
    int bit = con0 >> 12;
    bool neg = con1 & CON1_SIGN, dot = false, zero = true;

    while (length--) {
        bool x_step = con1 & CON1_SUD, y_step = !x_step;
        bool x_dec = con1 & CON1_AUL, y_dec = x_dec;
        uint16_t c = a->regs[BLTCDAT / 2], d;

        if (con0 & USE_C) {
            c = lduw_be_p(chip_ptr(a, cpt));
        }
        d = minterm(con0, pen >> bit, texture & 1 ? 0xffff : 0, c);
        texture = rol16(texture, 1);
        zero &= !d;
        if ((con0 & USE_D) && !((con1 & CON1_ONEDOT) && dot)) {
            stw_be_p(chip_ptr(a, dpt), d);
        }
        dot = true;

        if (!neg) {
            if (con1 & CON1_SUD) {
                y_step = true;
                y_dec = con1 & CON1_SUL;
            } else {
                x_step = true;
                x_dec = con1 & CON1_SUL;
            }
        }
        if (x_step) {
            bit += x_dec ? -1 : 1;
            if (bit & ~15) {
                cpt += x_dec ? -2 : 2;
                bit &= 15;
            }
        }
        if (y_step) {
            int16_t mod = a->regs[BLTCMOD / 2];

            cpt += y_dec ? -mod : mod;
            dot = false;
        }
        err += a->regs[(neg ? BLTBMOD : BLTAMOD) / 2];
        neg = err < 0;
        dpt = cpt;
    }

    a->regs[BLTCON0 / 2] = deposit32(con0, 12, 4, bit);
    a->regs[BLTCON1 / 2] = deposit32(con1, 6, 1, neg);
    a->regs[BLTAPT / 2 + 1] = err;
    set_ptr(a, BLTCPT, cpt);
    set_ptr(a, BLTDPT, dpt);
    return zero;
}

void amiga_blitter_run(AmigaBus *a)
{
    if (a->regs[BLTCON1 / 2] & CON1_LINE) {
        a->blt_zero = blit_line(a, a->blt_height);
    } else {
        a->blt_zero = blit_area(a, a->blt_width, a->blt_height);
    }
}
