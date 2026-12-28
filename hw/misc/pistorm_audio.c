/*
 * The four audio channels of Paula
 *
 * The channels are computed up to the present whenever that matters: before
 * the 68k changes a register, when an interrupt is due and every few
 * milliseconds for the sound itself. Time is counted in colour clocks, as
 * Paula does. All of this runs under the BQL.
 *
 * Differences from the chip: DMA which is switched off stops at once instead
 * of after the current word, so that programs which wait too briefly before
 * they switch it on again work. Channels cannot modulate each other, and there
 * is no low-pass filter.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "hw/misc/pistorm_amiga.h"

#define PAULA_CLOCK     3546895         /* Hz, PAL */
#define SAMPLE_RATE     48000

/* Registers of one channel */
#define AUD_BASE        0x0a0
#define AUD_LCH         0x0
#define AUD_LCL         0x2
#define AUD_LEN         0x4
#define AUD_PER         0x6
#define AUD_VOL         0x8
#define AUD_DAT         0xa

#define INT_AUD0_SHIFT  7
#define DMA_DMAEN       (1 << 9)

/* DMA delivers one word per line; without DMA this only limits the load */
#define MIN_PERIOD_DMA  114
#define MIN_PERIOD_CPU  16

/* From switching DMA on to the first word */
#define DMA_START       (2 * 227)

#define STEP            (PAULA_CLOCK / 200)
/* If QEMU was late by more than this, Paula has been standing still */
#define MAX_STEP        (PAULA_CLOCK / 40)

#define FRAME_SIZE      (2 * sizeof(int16_t))
/* Output starts with this many frames, so that it does not run dry */
#define FIFO_START      (SAMPLE_RATE / 25)
/* Without sound for this long, the output is closed */
#define IDLE_FRAMES     SAMPLE_RATE

static int64_t paula_now(const AmigaAudio *s)
{
    return muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->base_ns,
                    PAULA_CLOCK, NANOSECONDS_PER_SECOND);
}

static uint16_t chan_reg(const AmigaBus *a, int n, int reg)
{
    return a->regs[(AUD_BASE + n * 0x10 + reg) / 2];
}

static uint32_t chan_period(const AmigaBus *a, int n)
{
    uint32_t period = chan_reg(a, n, AUD_PER) ?: 0x10000;

    return MAX(period, a->audio.chan[n].dma ? MIN_PERIOD_DMA : MIN_PERIOD_CPU);
}

static bool chan_irq_pending(const AmigaBus *a, int n)
{
    return a->intreq & (1 << (INT_AUD0_SHIFT + n));
}

static void chan_irq(AmigaBus *a, int n)
{
    a->intreq |= 1 << (INT_AUD0_SHIFT + n);
}

static void chan_load(AmigaBus *a, int n)
{
    AmigaAudioChan *c = &a->audio.chan[n];

    c->ptr = chan_reg(a, n, AUD_LCH) << 16 | chan_reg(a, n, AUD_LCL);
    c->words = chan_reg(a, n, AUD_LEN) ?: 0x10000;
}

/* The next word, with the high byte first */
static void chan_word(AmigaBus *a, int n)
{
    AmigaAudioChan *c = &a->audio.chan[n];

    if (c->dma) {
        c->data = lduw_be_p(a->chip + (c->ptr & (a->chip_size - 1) & ~1));
        c->ptr += 2;
        c->words--;
    } else {
        c->data = chan_reg(a, n, AUD_DAT);
    }
    c->low_byte = false;
    c->playing = true;
    c->next += chan_period(a, n);
}

/* The time in c->next has come */
static void chan_event(AmigaBus *a, int n)
{
    AmigaAudioChan *c = &a->audio.chan[n];

    if (c->playing && !c->low_byte) {
        c->low_byte = true;
        c->next += chan_period(a, n);
    } else if (c->dma) {
        if (!c->playing) {
            chan_irq(a, n);             /* the first word has arrived */
        } else if (!c->words) {
            chan_load(a, n);
            chan_irq(a, n);
        }
        chan_word(a, n);
    } else if (!chan_irq_pending(a, n)) {
        chan_word(a, n);
        chan_irq(a, n);
    } else {
        c->active = c->playing = false; /* the 68k has no more data */
    }
}

static int chan_level(const AmigaBus *a, int n)
{
    const AmigaAudioChan *c = &a->audio.chan[n];
    int volume = MIN(chan_reg(a, n, AUD_VOL) & 0x7f, 64);

    if (!c->playing) {
        return 0;
    }
    return (int8_t)(c->low_byte ? c->data : c->data >> 8) * volume;
}

static void put_frame(AmigaAudio *s, int left, int right)
{
    int16_t *frame;

    if (s->fifo_count == AMIGA_AUDIO_FIFO) {
        /* The host plays more slowly than we count: skip a part */
        s->fifo_first += s->fifo_count - FIFO_START;
        s->fifo_count = FIFO_START;
    }
    frame = s->fifo[(s->fifo_first + s->fifo_count++) % AMIGA_AUDIO_FIFO];
    frame[0] = left;
    frame[1] = right;
}

/* Compute sound and interrupts up to the present */
static void audio_run(AmigaBus *a)
{
    AmigaAudio *s = &a->audio;
    int64_t now = paula_now(s);

    if (now - s->time > MAX_STEP) {
        int64_t late = now - s->time - MAX_STEP;

        s->base_ns += muldiv64(late, NANOSECONDS_PER_SECOND, PAULA_CLOCK);
        now -= late;
    }

    while (s->time < now) {
        int64_t end = MIN(now, s->frame_end);
        int level[4];

        for (int n = 0; n < 4; n++) {
            level[n] = chan_level(a, n);
            if (s->chan[n].active) {
                end = MIN(end, s->chan[n].next);
            }
        }

        /* An output sample is the mean over its time */
        s->sum[0] += (level[0] + level[3]) * (int)(end - s->time);
        s->sum[1] += (level[1] + level[2]) * (int)(end - s->time);
        s->time = end;

        if (end == s->frame_end) {
            int len = end - s->frame_start;

            if (s->voice) {
                put_frame(s, 2 * s->sum[0] / len, 2 * s->sum[1] / len);
            }
            s->sum[0] = s->sum[1] = 0;
            s->frame_start = end;
            s->frames++;
            s->frame_end = muldiv64(s->frames + 1, PAULA_CLOCK, SAMPLE_RATE);
            s->idle_frames++;
        }
        for (int n = 0; n < 4; n++) {
            AmigaAudioChan *c = &s->chan[n];

            if (c->active) {
                s->idle_frames = 0;
                if (c->next == end) {
                    chan_event(a, n);
                }
            }
        }
    }
}

/* When the channel raises an interrupt that the 68k can notice */
static int64_t chan_irq_time(const AmigaBus *a, int n)
{
    const AmigaAudioChan *c = &a->audio.chan[n];
    int64_t bytes;

    if (!c->active || (c->dma && chan_irq_pending(a, n))) {
        return INT64_MAX;
    }
    if (!c->playing) {
        return c->next;
    }
    bytes = !c->low_byte + (c->dma ? c->words * 2 : 0);
    return c->next + bytes * chan_period(a, n);
}

static void audio_schedule(AmigaBus *a)
{
    AmigaAudio *s = &a->audio;
    int64_t next = s->time + STEP;

    if (!s->running) {
        return;
    }
    for (int n = 0; n < 4; n++) {
        next = MIN(next, chan_irq_time(a, n));
    }
    timer_mod(&s->timer, s->base_ns + 1 +
              muldiv64(next, NANOSECONDS_PER_SECOND, PAULA_CLOCK));
}

static void audio_start(AmigaBus *a)
{
    AmigaAudio *s = &a->audio;

    if (s->running) {
        return;
    }
    s->running = true;
    s->base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->time = s->frame_start = s->frames = s->idle_frames = 0;
    s->frame_end = PAULA_CLOCK / SAMPLE_RATE;
    s->sum[0] = s->sum[1] = 0;
    s->fifo_count = 0;
    s->draining = false;
    if (s->voice) {
        audio_be_set_active_out(s->be, s->voice, true);
    }
}

static void audio_stop(AmigaBus *a)
{
    AmigaAudio *s = &a->audio;

    s->running = false;
    timer_del(&s->timer);
    if (s->voice) {
        audio_be_set_active_out(s->be, s->voice, false);
    }
}

static void audio_tick(void *opaque)
{
    AmigaBus *a = opaque;

    audio_run(a);
    if (a->audio.idle_frames > IDLE_FRAMES) {
        audio_stop(a);
    }
    audio_schedule(a);
}

bool amiga_audio_affects(uint32_t reg)
{
    return reg == DMACON || (reg >= AUD_BASE && reg < AUD_BASE + 0x40);
}

void amiga_audio_before_write(AmigaBus *a)
{
    if (a->audio.running) {
        audio_run(a);
    }
}

static void chan_start(AmigaBus *a, int n, bool dma)
{
    AmigaAudioChan *c = &a->audio.chan[n];

    audio_start(a);
    c->active = true;
    c->playing = false;
    c->dma = dma;
    c->next = a->audio.time;
    if (dma) {
        chan_load(a, n);
        c->next += DMA_START;
    } else {
        chan_event(a, n);
    }
}

void amiga_audio_after_write(AmigaBus *a, uint32_t reg)
{
    for (int n = 0; n < 4; n++) {
        AmigaAudioChan *c = &a->audio.chan[n];
        bool dma = (a->dmacon & DMA_DMAEN) && (a->dmacon & (1 << n));

        if (dma != c->dma) {
            c->active = c->playing = c->dma = false;
            if (dma) {
                chan_start(a, n, true);
            }
        } else if (reg == AUD_BASE + n * 0x10 + AUD_DAT && !c->active &&
                   !chan_irq_pending(a, n)) {
            chan_start(a, n, false);
        }
    }
    audio_schedule(a);
}

void amiga_audio_intreq_changed(AmigaBus *a)
{
    audio_schedule(a);
}

/* The host wants to play up to avail bytes */
static void audio_out(void *opaque, int avail)
{
    AmigaBus *a = opaque;
    AmigaAudio *s = &a->audio;

    if (!s->running) {
        return;
    }
    audio_run(a);
    audio_schedule(a);
    if (s->fifo_count >= FIFO_START) {
        s->draining = true;
    }
    while (s->draining && avail >= FRAME_SIZE) {
        int first = s->fifo_first % AMIGA_AUDIO_FIFO;
        int count = MIN(MIN(s->fifo_count, AMIGA_AUDIO_FIFO - first),
                        avail / FRAME_SIZE);
        size_t done;

        if (!count) {
            s->draining = false;        /* ran dry, collect some first */
            break;
        }
        done = audio_be_write(s->be, s->voice, s->fifo[first],
                              count * FRAME_SIZE);
        if (!done) {
            break;
        }
        s->fifo_first = (first + done / FRAME_SIZE) % AMIGA_AUDIO_FIFO;
        s->fifo_count -= done / FRAME_SIZE;
        avail -= done;
    }
}

void amiga_audio_reset(AmigaBus *a)
{
    audio_stop(a);
    memset(a->audio.chan, 0, sizeof(a->audio.chan));
}

void amiga_audio_init(AmigaBus *a)
{
    const audsettings as = {
        .freq = SAMPLE_RATE,
        .nchannels = 2,
        .fmt = AUDIO_FORMAT_S16,
        .big_endian = HOST_BIG_ENDIAN,
    };
    AmigaAudio *s = &a->audio;
    Error *err = NULL;

    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, audio_tick, a);

    /* The interrupts work without a sound output, too */
    if (!audio_be_check(&s->be, &err)) {
        warn_reportf_err(err, "pistorm16: no sound: ");
        return;
    }
    s->voice = audio_be_open_out(s->be, NULL, "paula", a, audio_out, &as);
    if (!s->voice) {
        warn_report("pistorm16: no sound: cannot open the output");
    }
}
