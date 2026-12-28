/*
 * Minimal Amiga bus behind a PiStorm: ROM, chip RAM, CIA stubs, interrupts
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_PISTORM_AMIGA_H
#define HW_MISC_PISTORM_AMIGA_H

#include "chardev/char-fe.h"
#include "qemu/audio.h"
#include "qemu/units.h"
#include "qemu/timer.h"
#include "ui/console.h"
#include "ui/input.h"

#define AMIGA_ROM_SIZE (512 * KiB)

/* Custom chip registers used in more than one file, offsets from 0xdff000 */
#define BLTCON0         0x040
#define BLTCON1         0x042
#define BLTAFWM         0x044
#define BLTALWM         0x046
#define BLTCPT          0x048
#define BLTBPT          0x04c
#define BLTAPT          0x050
#define BLTDPT          0x054
#define BLTCMOD         0x060
#define BLTBMOD         0x062
#define BLTAMOD         0x064
#define BLTDMOD         0x066
#define BLTCDAT         0x070
#define BLTBDAT         0x072
#define BLTADAT         0x074
#define DMACON          0x096

typedef struct AmigaCiaTimer {
    QEMUTimer timer;
    int64_t start;          /* E clock tick at which count was valid */
    uint16_t count, latch;
} AmigaCiaTimer;

typedef struct AmigaCia {
    uint8_t pr[2], ddr[2];
    uint8_t in[2];          /* levels on the port pins */
    uint8_t cr[2];
    uint8_t icr, mask, sdr;
    AmigaCiaTimer timer[2];

    QEMUTimer alarm_timer;
    int64_t tod_period, tod_start;
    uint32_t tod_base, tod_latch, alarm;
    bool tod_stopped, tod_latched;

    void (*irq)(void *opaque);
    void (*handshake)(void *opaque);    /* SP was driven and released */
    void *opaque;
} AmigaCia;

#define AMIGA_AUDIO_FIFO 8192   /* frames, 170 ms */

typedef struct AmigaAudioChan {
    bool active;            /* next is valid */
    bool playing;           /* data is valid */
    bool dma;
    bool low_byte;          /* the second byte of data is being played */
    uint16_t data;
    uint32_t ptr, words;    /* rest of the block */
    int64_t next;           /* when the current byte ends */
} AmigaAudioChan;

/* Times are in colour clocks since base_ns */
typedef struct AmigaAudio {
    AudioBackend *be;
    SWVoiceOut *voice;      /* NULL without sound output */
    QEMUTimer timer;
    bool running;
    int64_t base_ns, time;
    AmigaAudioChan chan[4];

    int64_t frames, frame_start, frame_end; /* the current output sample */
    int64_t sum[2];
    int64_t idle_frames;

    int16_t fifo[AMIGA_AUDIO_FIFO][2];
    int fifo_first, fifo_count;
    bool draining;
} AmigaAudio;

typedef struct AmigaBus {
    uint8_t *chip;          /* big endian, as seen by the 68k */
    uint32_t chip_size;     /* power of two */
    uint8_t rom[AMIGA_ROM_SIZE];
    uint8_t *ext_rom;       /* at 0xe00000, or NULL */

    CharFrontend serial;    /* Paula UART */
    QEMUTimer vblank;
    int64_t vblank_next;
    int64_t beam_start;     /* when the beam was at the top */

    AmigaCia cia[2];
    uint16_t regs[256];     /* last value written */
    uint16_t intena, intreq, dmacon, adkcon;
    uint8_t serial_in;

    bool blt_pending, blt_zero;
    int blt_width, blt_height;
    uint16_t blt_b_old, blt_b_hold;

    QemuConsole *con;
    uint32_t *pic;          /* last complete picture, XRGB */
    bool pic_wanted, long_field, diwhigh_valid;

    QemuInputHandlerState *input;
    QEMUTimer key_timer;
    uint8_t keys[32];       /* bytes waiting to be sent */
    int key_first, key_count;
    DECLARE_BITMAP(keys_down, 128);
    bool caps_on;
    bool kb_reset;          /* Ctrl-Amiga-Amiga is held */
    int mouse_dx, mouse_dy; /* movement not reported yet */
    uint8_t mouse_x, mouse_y;
    uint32_t mouse_buttons; /* bit numbers are InputButton values */

    BlockBackend *floppy;   /* DF0, or NULL */
    uint8_t *disk;          /* its content, or NULL if there is no disk */
    QEMUTimer disk_timer;
    uint8_t drive_prb;
    int cylinder, head;
    bool motor, disk_changed;

    AmigaAudio audio;
} AmigaBus;

bool amiga_bus_init(AmigaBus *a, const char *rom, const char *ext_rom,
                    uint32_t chip_size, Error **errp);
void amiga_bus_reset(AmigaBus *a);

/* Byte accesses use the 68000 lanes: even address on D15-8, odd on D7-0 */
uint16_t amiga_bus_read(AmigaBus *a, uint32_t addr, bool byte);
void amiga_bus_write(AmigaBus *a, uint32_t addr, uint16_t data, bool byte);

/* Pending interrupt level, 0..7 */
int amiga_bus_ipl(const AmigaBus *a);

void amiga_cia_init(AmigaCia *c, int64_t tod_period, void (*irq)(void *),
                    void *opaque);
void amiga_cia_reset(AmigaCia *c);
uint8_t amiga_cia_read(AmigaCia *c, int reg);
void amiga_cia_write(AmigaCia *c, int reg, uint8_t v);
void amiga_cia_receive(AmigaCia *c, uint8_t v);
uint8_t amiga_cia_port(const AmigaCia *c, int port);
bool amiga_cia_irq(const AmigaCia *c);

/* Register write by the 68k or the copper */
void amiga_custom_write(AmigaBus *a, uint32_t reg, uint16_t data);

/* The bus inside a PiStorm device */
AmigaBus *amiga_bus_of(DeviceState *dev);

/* Recompute the CIA A inputs: DF0 status and left mouse button */
void amiga_update_ports(AmigaBus *a);

void amiga_input_init(AmigaBus *a, DeviceState *dev);
void amiga_input_reset(AmigaBus *a);
void amiga_input_field(AmigaBus *a);

bool amiga_floppy_init(AmigaBus *a, Error **errp);
void amiga_floppy_reset(AmigaBus *a);
uint8_t amiga_floppy_control(AmigaBus *a, uint8_t prb);
void amiga_floppy_dsklen(AmigaBus *a, uint16_t old, uint16_t len);

void amiga_audio_init(AmigaBus *a);
void amiga_audio_reset(AmigaBus *a);
bool amiga_audio_affects(uint32_t reg);
void amiga_audio_before_write(AmigaBus *a);
void amiga_audio_after_write(AmigaBus *a, uint32_t reg);
void amiga_audio_intreq_changed(AmigaBus *a);

void amiga_display_init(AmigaBus *a, DeviceState *dev);
void amiga_display_field(AmigaBus *a);

void amiga_blitter_load_b(AmigaBus *a, uint16_t v);
void amiga_blitter_run(AmigaBus *a);

#endif
