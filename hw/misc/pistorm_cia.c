/*
 * MOS 8520 CIA for the minimal Amiga: timers, TOD, interrupt control
 *
 * Counters are derived from the virtual clock when they are read. A QEMU
 * timer only fires for underflow and alarm. CNT is not connected, and the
 * serial port only receives.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/host-utils.h"
#include "hw/misc/pistorm_amiga.h"

#define ECLOCK_HZ       709379          /* PAL */
#define MIN_REARM_NS    20000           /* keep short periods from storming */

#define CR_START        (1 << 0)
#define CR_ONESHOT      (1 << 3)
#define CR_LOAD         (1 << 4)
#define CRA_CNT         (1 << 5)
#define CRA_SPOUT       (1 << 6)
#define CRB_MODE        (3 << 5)
#define CRB_COUNT_TA    (2 << 5)
#define CRB_ALARM       (1 << 7)

#define ICR_TOD         (1 << 2)
#define ICR_SP          (1 << 3)
#define ICR_IRQ         (1 << 7)

static int64_t now_ns(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static int64_t now_ticks(void)
{
    return muldiv64(now_ns(), ECLOCK_HZ, NANOSECONDS_PER_SECOND);
}

static void raise_icr(AmigaCia *c, uint8_t bits)
{
    c->icr |= bits;
    if (c->icr & c->mask) {
        c->irq(c->opaque);
    }
}

bool amiga_cia_irq(const AmigaCia *c)
{
    return c->icr & c->mask;
}

/* True if the counter runs from the E clock */
static bool runs_free(const AmigaCia *c, int i)
{
    uint8_t cr = c->cr[i];

    return (cr & CR_START) && !(cr & (i ? CRB_MODE : CRA_CNT));
}

static uint16_t counter(const AmigaCia *c, int i)
{
    const AmigaCiaTimer *t = &c->timer[i];
    int64_t elapsed;

    if (!runs_free(c, i)) {
        return t->count;
    }
    elapsed = now_ticks() - t->start;
    if (elapsed <= t->count) {
        return t->count - elapsed;
    }
    /* Underflow is due, but its QEMU timer has not run yet */
    if (c->cr[i] & CR_ONESHOT) {
        return t->latch;
    }
    return t->latch - (elapsed - t->count - 1) % (t->latch + 1);
}

static void schedule(AmigaCia *c, int i)
{
    AmigaCiaTimer *t = &c->timer[i];
    int64_t when;

    if (!runs_free(c, i)) {
        timer_del(&t->timer);
        return;
    }
    when = muldiv64(t->start + t->count + 1, NANOSECONDS_PER_SECOND,
                    ECLOCK_HZ) + 1;
    timer_mod(&t->timer, MAX(when, now_ns() + MIN_REARM_NS));
}

static void underflow(AmigaCia *c, int i, int64_t times)
{
    AmigaCiaTimer *tb = &c->timer[1];

    raise_icr(c, 1 << i);
    if (c->cr[i] & CR_ONESHOT) {
        c->cr[i] &= ~CR_START;
        c->timer[i].count = c->timer[i].latch;
    }

    if (i == 0 && (c->cr[1] & CR_START) &&
        (c->cr[1] & CRB_MODE) == CRB_COUNT_TA) {
        if (times <= tb->count) {
            tb->count -= times;
        } else {
            tb->count = tb->latch - (times - tb->count - 1) % (tb->latch + 1);
            underflow(c, 1, 1);
        }
    }
}

static void count_expired(AmigaCia *c, int i)
{
    AmigaCiaTimer *t = &c->timer[i];
    int64_t late = now_ticks() - (t->start + t->count + 1);
    int64_t times = 1;

    if (!(c->cr[i] & CR_ONESHOT)) {
        times += MAX(late, 0) / (t->latch + 1);
        t->start += t->count + 1 + (times - 1) * (t->latch + 1);
        t->count = t->latch;
    }
    underflow(c, i, times);
    schedule(c, i);
}

static void timer_a_expired(void *opaque)
{
    count_expired(opaque, 0);
}

static void timer_b_expired(void *opaque)
{
    count_expired(opaque, 1);
}

/* Freeze the counter value before something about the timer changes */
static void sync_timer(AmigaCia *c, int i)
{
    c->timer[i].count = counter(c, i);
    c->timer[i].start = now_ticks();
}

static void write_cr(AmigaCia *c, int i, uint8_t v)
{
    if (i == 0 && (c->cr[0] & ~v & CRA_SPOUT) && c->handshake) {
        c->handshake(c->opaque);
    }

    sync_timer(c, i);
    c->cr[i] = v & ~CR_LOAD;
    if (v & CR_LOAD) {
        c->timer[i].count = c->timer[i].latch;
    }
    schedule(c, i);
}

static void write_latch_hi(AmigaCia *c, int i, uint8_t v)
{
    AmigaCiaTimer *t = &c->timer[i];

    sync_timer(c, i);
    t->latch = v << 8 | (t->latch & 0xff);
    if (c->cr[i] & CR_ONESHOT) {
        c->cr[i] |= CR_START;
        t->count = t->latch;
    } else if (!(c->cr[i] & CR_START)) {
        t->count = t->latch;
    }
    schedule(c, i);
}

static uint32_t tod(const AmigaCia *c)
{
    if (c->tod_stopped) {
        return c->tod_base;
    }
    return (c->tod_base + (now_ns() - c->tod_start) / c->tod_period)
           & 0xffffff;
}

static void schedule_alarm(AmigaCia *c)
{
    uint32_t delta;

    if (c->tod_stopped) {
        timer_del(&c->alarm_timer);
        return;
    }
    delta = (c->alarm - c->tod_base) & 0xffffff;
    while (c->tod_start + delta * c->tod_period <= now_ns()) {
        delta += 1 << 24;
    }
    timer_mod(&c->alarm_timer, c->tod_start + delta * c->tod_period);
}

static void alarm_expired(void *opaque)
{
    AmigaCia *c = opaque;

    raise_icr(c, ICR_TOD);
    c->tod_base = c->alarm;
    c->tod_start = now_ns() - (now_ns() - c->tod_start) % c->tod_period;
    schedule_alarm(c);
}

static void write_tod(AmigaCia *c, int byte, uint8_t v)
{
    if (c->cr[1] & CRB_ALARM) {
        c->alarm = deposit32(c->alarm, byte * 8, 8, v);
    } else {
        c->tod_base = deposit32(tod(c), byte * 8, 8, v);
        c->tod_start = now_ns();
        c->tod_stopped = byte != 0;
    }
    schedule_alarm(c);
}

/* A device has shifted a byte into the serial port */
void amiga_cia_receive(AmigaCia *c, uint8_t v)
{
    c->sdr = v;
    raise_icr(c, ICR_SP);
}

uint8_t amiga_cia_port(const AmigaCia *c, int port)
{
    return (c->pr[port] & c->ddr[port]) | (c->in[port] & ~c->ddr[port]);
}

uint8_t amiga_cia_read(AmigaCia *c, int reg)
{
    uint8_t v;

    switch (reg) {
    case 0x0: case 0x1:
        return amiga_cia_port(c, reg);
    case 0x2: case 0x3:
        return c->ddr[reg - 2];
    case 0x4: case 0x6:
        return counter(c, (reg - 4) / 2);
    case 0x5: case 0x7:
        return counter(c, (reg - 5) / 2) >> 8;
    case 0x8:
        v = c->tod_latched ? c->tod_latch : tod(c);
        c->tod_latched = false;
        return v;
    case 0x9:
        return (c->tod_latched ? c->tod_latch : tod(c)) >> 8;
    case 0xa:
        if (!c->tod_latched) {
            c->tod_latch = tod(c);
            c->tod_latched = !(c->cr[1] & CRB_ALARM);
        }
        return c->tod_latch >> 16;
    case 0xc:
        return c->sdr;
    case 0xd:
        v = c->icr | (amiga_cia_irq(c) ? ICR_IRQ : 0);
        c->icr = 0;
        return v;
    case 0xe: case 0xf:
        return c->cr[reg - 0xe];
    default:
        return 0xff;
    }
}

void amiga_cia_write(AmigaCia *c, int reg, uint8_t v)
{
    switch (reg) {
    case 0x0: case 0x1:
        c->pr[reg] = v;
        break;
    case 0x2: case 0x3:
        c->ddr[reg - 2] = v;
        break;
    case 0x4: case 0x6:
        reg = (reg - 4) / 2;
        sync_timer(c, reg);
        c->timer[reg].latch = (c->timer[reg].latch & 0xff00) | v;
        schedule(c, reg);
        break;
    case 0x5: case 0x7:
        write_latch_hi(c, (reg - 5) / 2, v);
        break;
    case 0x8: case 0x9: case 0xa:
        write_tod(c, reg - 8, v);
        break;
    case 0xc:
        c->sdr = v;
        break;
    case 0xd:
        if (v & 0x80) {
            c->mask |= v & 0x1f;
        } else {
            c->mask &= ~v;
        }
        raise_icr(c, 0);
        break;
    case 0xe: case 0xf:
        write_cr(c, reg - 0xe, v);
        break;
    }
}

void amiga_cia_reset(AmigaCia *c)
{
    for (int i = 0; i < 2; i++) {
        c->pr[i] = 0;
        c->ddr[i] = 0;
        c->in[i] = 0xff;
        c->cr[i] = 0;
        c->timer[i].latch = 0xffff;
        c->timer[i].count = 0xffff;
        timer_del(&c->timer[i].timer);
    }
    c->icr = 0;
    c->mask = 0;
    c->sdr = 0;
    c->alarm = 0;
    c->tod_base = 0;
    c->tod_start = now_ns();
    c->tod_stopped = false;
    c->tod_latched = false;
    schedule_alarm(c);
}

void amiga_cia_init(AmigaCia *c, int64_t tod_period, void (*irq)(void *),
                    void *opaque)
{
    c->tod_period = tod_period;
    c->irq = irq;
    c->opaque = opaque;
    timer_init_ns(&c->timer[0].timer, QEMU_CLOCK_VIRTUAL, timer_a_expired, c);
    timer_init_ns(&c->timer[1].timer, QEMU_CLOCK_VIRTUAL, timer_b_expired, c);
    timer_init_ns(&c->alarm_timer, QEMU_CLOCK_VIRTUAL, alarm_expired, c);
}
