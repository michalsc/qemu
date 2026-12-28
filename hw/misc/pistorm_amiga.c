/*
 * Minimal Amiga bus behind a PiStorm: ROM, chip RAM, registers, interrupts
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qapi/error.h"
#include "hw/misc/pistorm_amiga.h"

#define VBLANK_NS       (NANOSECONDS_PER_SECOND / 50)

/* Custom chip registers, offsets from 0xdff000 */
#define DMACONR         0x002
#define VPOSR           0x004
#define VHPOSR          0x006
#define JOY0DAT         0x00a
#define JOY1DAT         0x00c
#define ADKCONR         0x010
#define POTGOR          0x016
#define SERDATR         0x018
#define INTENAR         0x01c
#define INTREQR         0x01e
#define DSKLEN          0x024
#define SERDAT          0x030
#define BLTSIZE         0x058
#define BLTCON0L        0x05a
#define BLTSIZV         0x05c
#define BLTSIZH         0x05e
#define DENISEID        0x07c
#define DIWSTRT         0x08e
#define DIWSTOP         0x090
#define INTENA          0x09a
#define INTREQ          0x09c
#define ADKCON          0x09e
#define DIWHIGH         0x1e4

#define INT_TBE         (1 << 0)
#define INT_PORTS       (1 << 3)
#define INT_VERTB       (1 << 5)
#define INT_BLIT        (1 << 6)
#define INT_RBF         (1 << 11)
#define INT_EXTER       (1 << 13)
#define INT_INTEN       (1 << 14)

#define DMA_BLTEN       (1 << 6)
#define DMA_DMAEN       (1 << 9)
#define DMACONR_BZERO   (1 << 13)
#define DMACONR_BBUSY   (1 << 14)

/* PAL ECS Agnus and Denise */
#define AGNUS_ID        0x2000
#define DENISE_ID       0xfffc
#define LINE_NS         64000
#define LINE_CLOCKS     227
#define FIELD_LINES     312

#define SERDATR_RBF     (1 << 14)
#define SERDATR_TBE     (1 << 13)
#define SERDATR_TSRE    (1 << 12)
#define SERDATR_RXD     (1 << 11)

#define CIAA_OVL        (1 << 0)
#define CIAA_FIR0       (1 << 6)

/* Interrupt level of every INTREQ bit */
static const uint8_t int_level[14] = {
    1, 1, 1, 2, 3, 3, 3, 4, 4, 4, 4, 5, 5, 6
};

int amiga_bus_ipl(const AmigaBus *a)
{
    uint32_t pending = a->intreq & a->intena & 0x3fff;

    if (!(a->intena & INT_INTEN) || !pending) {
        return 0;
    }
    return int_level[31 - clz32(pending)];
}

static void setclr(uint16_t *reg, uint16_t value)
{
    if (value & 0x8000) {
        *reg |= value & 0x7fff;
    } else {
        *reg &= ~value;
    }
}

static int serial_can_receive(void *opaque)
{
    AmigaBus *a = opaque;

    return !(a->intreq & INT_RBF);
}

static void serial_receive(void *opaque, const uint8_t *buf, int size)
{
    AmigaBus *a = opaque;

    a->serial_in = buf[0];
    a->intreq |= INT_RBF;
}

/* Paula latches INTREQ again for as long as a CIA holds its line */
static void cia_irq(void *opaque)
{
    AmigaBus *a = opaque;

    if (amiga_cia_irq(&a->cia[0])) {
        a->intreq |= INT_PORTS;
    }
    if (amiga_cia_irq(&a->cia[1])) {
        a->intreq |= INT_EXTER;
    }
}

static void try_blit(AmigaBus *a)
{
    if (a->blt_pending && (a->dmacon & DMA_DMAEN) &&
        (a->dmacon & DMA_BLTEN)) {
        a->blt_pending = false;
        amiga_blitter_run(a);
        a->intreq |= INT_BLIT;
    }
}

static void start_blit(AmigaBus *a, int width, int height)
{
    a->blt_width = width;
    a->blt_height = height;
    a->blt_pending = true;
    try_blit(a);
}

/*
 * Drawing the picture takes time at the start of a field, and the 68k has to
 * wait for it. So that it can still see line 0, the beam starts afterwards
 * and passes all lines in the rest of the field.
 */
static uint16_t read_beam(AmigaBus *a, uint32_t reg)
{
    int64_t t = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - a->beam_start;
    int64_t field = MAX(a->vblank_next - a->beam_start, FIELD_LINES);
    int line = MIN(t * FIELD_LINES / field, FIELD_LINES - 1);

    if (reg == VPOSR) {
        return a->long_field << 15 | AGNUS_ID | line >> 8;
    }
    return (line & 0xff) << 8 | (t % LINE_NS) * LINE_CLOCKS / LINE_NS;
}

static uint16_t custom_read(AmigaBus *a, uint32_t reg)
{
    switch (reg) {
    case DMACONR:
        return a->dmacon | (a->blt_pending ? DMACONR_BBUSY : 0) |
               (a->blt_zero ? DMACONR_BZERO : 0);
    case VPOSR:
    case VHPOSR:
        return read_beam(a, reg);
    case JOY0DAT:
        return a->mouse_y << 8 | a->mouse_x;
    case JOY1DAT:
        return 0;
    case ADKCONR:
        return a->adkcon;
    case POTGOR:
        return 0xff00 &
               ~(a->mouse_buttons & (1 << INPUT_BUTTON_RIGHT) ? 1 << 10 : 0) &
               ~(a->mouse_buttons & (1 << INPUT_BUTTON_MIDDLE) ? 1 << 8 : 0);
    case DENISEID:
        return DENISE_ID;
    case SERDATR:
        return SERDATR_TBE | SERDATR_TSRE | SERDATR_RXD | 0x100 |
               a->serial_in | (a->intreq & INT_RBF ? SERDATR_RBF : 0);
    case INTENAR:
        return a->intena;
    case INTREQR:
        return a->intreq;
    default:
        qemu_log_mask(LOG_UNIMP, "amiga: read of custom register %03x\n", reg);
        return 0;
    }
}

void amiga_custom_write(AmigaBus *a, uint32_t reg, uint16_t data)
{
    uint16_t old = a->regs[reg / 2];
    bool audio = amiga_audio_affects(reg);
    uint8_t ch;

    if (audio) {
        amiga_audio_before_write(a);
    }
    a->regs[reg / 2] = data;
    switch (reg) {
    case DSKLEN:
        amiga_floppy_dsklen(a, old, data);
        break;
    case SERDAT:
        ch = data;
        qemu_chr_fe_write_all(&a->serial, &ch, 1);
        a->intreq |= INT_TBE;
        break;
    case DMACON:
        setclr(&a->dmacon, data & 0x87ff);
        try_blit(a);
        break;
    case ADKCON:
        setclr(&a->adkcon, data);
        break;
    case INTENA:
        setclr(&a->intena, data);
        break;
    case INTREQ:
        setclr(&a->intreq, data);
        cia_irq(a);
        amiga_audio_intreq_changed(a);
        qemu_chr_fe_accept_input(&a->serial);
        break;
    case DIWSTRT:
    case DIWSTOP:
        a->diwhigh_valid = false;
        break;
    case DIWHIGH:
        a->diwhigh_valid = true;
        break;
    case BLTBDAT:
        amiga_blitter_load_b(a, data);
        break;
    case BLTCON0L:
        a->regs[BLTCON0 / 2] = deposit32(a->regs[BLTCON0 / 2], 0, 8, data);
        break;
    case BLTSIZE:
        start_blit(a, data & 63 ?: 64, data >> 6 ?: 1024);
        break;
    case BLTSIZH:
        start_blit(a, data & 0x7ff ?: 2048,
                   a->regs[BLTSIZV / 2] & 0x7fff ?: 32768);
        break;
    }
    if (audio) {
        amiga_audio_after_write(a, reg);
    }
}

/* OVL is an input with a pull-up until the ROM makes it an output */
static bool overlay_active(const AmigaBus *a)
{
    return amiga_cia_port(&a->cia[0], 0) & CIAA_OVL;
}

void amiga_update_ports(AmigaBus *a)
{
    uint8_t in = amiga_floppy_control(a, amiga_cia_port(&a->cia[1], 1));

    if (a->mouse_buttons & (1 << INPUT_BUTTON_LEFT)) {
        in &= ~CIAA_FIR0;
    }
    a->cia[0].in[0] = in;
}

static bool is_cia(uint32_t addr)
{
    return (addr & 0xff0000) == 0xbf0000;
}

uint16_t amiga_bus_read(AmigaBus *a, uint32_t addr, bool byte)
{
    uint32_t even = addr & 0xfffffe;

    if (even >= 0xf80000 || (even < AMIGA_ROM_SIZE && overlay_active(a))) {
        return lduw_be_p(a->rom + (even & (AMIGA_ROM_SIZE - 1)));
    }
    if (even < 0x200000) {
        return lduw_be_p(a->chip + (even & (a->chip_size - 1)));
    }
    if (a->ext_rom && even >= 0xe00000 && even < 0xe80000) {
        return lduw_be_p(a->ext_rom + (even & (AMIGA_ROM_SIZE - 1)));
    }

    /* Everything below has side effects or shares state with timers */
    BQL_LOCK_GUARD();
    if (is_cia(even)) {
        int reg = extract32(even, 8, 4);
        uint16_t data = 0xffff;

        /* CIA A answers on D7-0 if A12 is low, CIA B on D15-8 if A13 is */
        if (!(even & (1 << 12))) {
            data = (data & 0xff00) | amiga_cia_read(&a->cia[0], reg);
        }
        if (!(even & (1 << 13))) {
            data = (data & 0x00ff) |
                   amiga_cia_read(&a->cia[1], reg) << 8;
        }
        return data;
    }
    if ((even & 0xfff000) == 0xdff000) {
        return custom_read(a, even & 0x1fe);
    }
    return 0;
}

void amiga_bus_write(AmigaBus *a, uint32_t addr, uint16_t data, bool byte)
{
    uint32_t even = addr & 0xfffffe;

    /* The overlay hides chip RAM from reads only; writes reach the RAM */
    if (even < 0x200000) {
        uint8_t *p = a->chip + (even & (a->chip_size - 1));

        if (!byte) {
            stw_be_p(p, data);
        } else {
            p[addr & 1] = addr & 1 ? data : data >> 8;
        }
        return;
    }

    BQL_LOCK_GUARD();
    if (is_cia(even)) {
        int reg = extract32(even, 8, 4);

        if (!(even & (1 << 12)) && (!byte || (addr & 1))) {
            amiga_cia_write(&a->cia[0], reg, data);
        }
        if (!(even & (1 << 13)) && (!byte || !(addr & 1))) {
            amiga_cia_write(&a->cia[1], reg, data >> 8);
            amiga_update_ports(a);
        }
    } else if ((even & 0xfff000) == 0xdff000) {
        amiga_custom_write(a, even & 0x1fe, data);
    }
}

static void vblank_tick(void *opaque)
{
    AmigaBus *a = opaque;

    amiga_display_field(a);
    amiga_input_field(a);
    a->intreq |= INT_VERTB;
    a->vblank_next += VBLANK_NS;
    timer_mod(&a->vblank, a->vblank_next);
    a->beam_start = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

void amiga_bus_reset(AmigaBus *a)
{
    amiga_cia_reset(&a->cia[0]);
    amiga_cia_reset(&a->cia[1]);
    memset(a->regs, 0, sizeof(a->regs));
    a->blt_pending = false;
    a->diwhigh_valid = false;
    a->long_field = true;
    amiga_floppy_reset(a);
    amiga_audio_reset(a);
    a->adkcon = 0;
    amiga_input_reset(a);
    a->intena = 0;
    a->intreq = 0;
    a->dmacon = 0;
    a->beam_start = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    a->vblank_next = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + VBLANK_NS;
    timer_mod(&a->vblank, a->vblank_next);
}

static bool load_rom(uint8_t *dst, const char *name, Error **errp)
{
    g_autofree char *data = NULL;
    g_autoptr(GError) err = NULL;
    gsize len;

    if (!g_file_get_contents(name, &data, &len, &err)) {
        error_setg(errp, "cannot load ROM: %s", err->message);
        return false;
    }
    if (len != 256 * KiB && len != 512 * KiB) {
        error_setg(errp, "%s: ROM must be 256 KiB or 512 KiB", name);
        return false;
    }
    for (uint32_t i = 0; i < AMIGA_ROM_SIZE; i += len) {
        memcpy(dst + i, data, len);
    }
    return true;
}

bool amiga_bus_init(AmigaBus *a, const char *rom, const char *ext_rom,
                    uint32_t chip_size, Error **errp)
{
    if (!is_power_of_2(chip_size) || chip_size > 2 * MiB) {
        error_setg(errp, "chip-size must be a power of two up to 2 MiB");
        return false;
    }
    if (!load_rom(a->rom, rom, errp)) {
        return false;
    }
    if (ext_rom) {
        a->ext_rom = g_malloc(AMIGA_ROM_SIZE);
        if (!load_rom(a->ext_rom, ext_rom, errp)) {
            return false;
        }
    }

    a->chip_size = chip_size;
    a->chip = g_malloc0(chip_size);
    timer_init_ns(&a->vblank, QEMU_CLOCK_VIRTUAL, vblank_tick, a);
    amiga_cia_init(&a->cia[0], VBLANK_NS, cia_irq, a);
    amiga_cia_init(&a->cia[1], LINE_NS, cia_irq, a);
    qemu_chr_fe_set_handlers(&a->serial, serial_can_receive, serial_receive,
                             NULL, NULL, a, NULL, true);
    return true;
}
