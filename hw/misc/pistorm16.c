/*
 * PiStorm16 on the GPIO header of an emulated Raspberry Pi 3 or 4
 *
 * Models the register interface the FPGA offers to the Pi. Bus cycles finish
 * at once, so the TXN line never signals a transfer in progress.
 *
 *   -device pistorm16,rom=kick.rom,log=chr0,serial=chr1
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/atomic.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/gpio/bcm2835_gpio.h"
#include "hw/gpio/bcm2838_gpio.h"
#include "hw/misc/pistorm_amiga.h"
#include "hw/misc/pistorm_hvs.h"
#include "hw/core/cpu.h"
#include "system/reset.h"
#include "qom/object.h"

#define PIN_TXN         (1u << 3)
#define PIN_KBRESET     (1u << 4)
#define PIN_SER_OUT     (1u << 5)
#define PIN_RD          (1u << 6)   /* CRESET1 while configuring the FPGA */
#define PIN_WR          (1u << 7)   /* CRESET2 while configuring the FPGA */
#define PIN_DATA_SHIFT  8
#define PIN_DATA        (0xffffu << PIN_DATA_SHIFT)
#define PIN_CCK         (1u << 22)  /* clocks the bitstream in */
#define PIN_ADDR_SHIFT  24
#define PIN_ADDR        (7u << PIN_ADDR_SHIFT)

/* Both have a pull-up on PiStorm16, which is how Emu68 recognises it */
#define PIN_MODEL       ((1u << 17) | (1u << 24))

#define WFE_MIN_NS      (100 * SCALE_US)

/* Far less than any bitstream, far more than a stray edge */
#define CONFIG_MIN_BITS 100000

enum {
    REG_DATA_LO, REG_DATA_HI, REG_ADDR_LO, REG_ADDR_HI, REG_CONTROL,
    REG_STATUS = REG_CONTROL,
};

/* REG_ADDR_HI starts a transfer: A23-16, size, direction, function code */
#define TXN_SIZE(v)     (((v) >> 8) & 3)
#define TXN_READ        (1 << 10)
#define SIZE_BYTE       0
#define SIZE_LONG       3

#define CONTROL_SET         (1 << 15)
#define CONTROL_REQ_BM      (1 << 0)
#define CONTROL_DRIVE_RESET (1 << 1)
#define STATUS_IS_BM        (1 << 0)
#define STATUS_RESET        (1 << 1)
#define STATUS_IPL_SHIFT    3

#define TYPE_PISTORM16 "pistorm16"
OBJECT_DECLARE_SIMPLE_TYPE(PiStorm16State, PISTORM16)

struct PiStorm16State {
    DeviceState parent_obj;

    char *rom, *ext_rom;
    uint32_t chip_size;
    CharFrontend log;

    AmigaBus bus;

    bool configured;        /* FPGA has left configuration mode */
    uint32_t config_bits;   /* clocked in since CRESET */
    uint32_t out;           /* the GPIO output latch */
    uint16_t data_lo, data_hi, addr_lo, control;

    int log_bit;            /* 0: idle, 1..8: data bits, 9: stop bit */
    uint8_t log_byte;
};

AmigaBus *amiga_bus_of(DeviceState *dev)
{
    return &PISTORM16(dev)->bus;
}

static void start_transfer(PiStorm16State *s, uint16_t hi)
{
    uint32_t addr = (hi & 0xff) << 16 | s->addr_lo;
    bool byte = TXN_SIZE(hi) == SIZE_BYTE;
    bool is_long = TXN_SIZE(hi) == SIZE_LONG;

    if (hi & TXN_READ) {
        if (is_long) {
            s->data_hi = amiga_bus_read(&s->bus, addr, false);
            addr += 2;
        }
        s->data_lo = amiga_bus_read(&s->bus, addr, byte);
    } else {
        if (is_long) {
            amiga_bus_write(&s->bus, addr, s->data_hi, false);
            addr += 2;
        }
        amiga_bus_write(&s->bus, addr, s->data_lo, byte);
    }
}

static void write_reg(PiStorm16State *s, int reg, uint16_t data)
{
    uint16_t old = s->control;

    switch (reg) {
    case REG_DATA_LO:
        s->data_lo = data;
        break;
    case REG_DATA_HI:
        s->data_hi = data;
        break;
    case REG_ADDR_LO:
        s->addr_lo = data;
        break;
    case REG_ADDR_HI:
        start_transfer(s, data);
        break;
    case REG_CONTROL: {
        BQL_LOCK_GUARD();

        if (data & CONTROL_SET) {
            s->control |= data & ~CONTROL_SET;
        } else {
            s->control &= ~data;
        }
        if (s->control & ~old & CONTROL_DRIVE_RESET) {
            amiga_bus_reset(&s->bus);
        }
        break;
    }
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "pistorm16: write to register %d\n",
                      reg);
        break;
    }
}

static uint16_t read_reg(PiStorm16State *s, int reg)
{
    switch (reg) {
    case REG_DATA_LO:
        return s->data_lo;
    case REG_DATA_HI:
        return s->data_hi;
    case REG_STATUS:
        return (s->control & CONTROL_REQ_BM ? STATUS_IS_BM : 0) |
               (s->control & CONTROL_DRIVE_RESET ? STATUS_RESET : 0) |
               amiga_bus_ipl(&s->bus) << STATUS_IPL_SHIFT;
    default:
        qemu_log_mask(LOG_UNIMP, "pistorm16: read of register %d\n", reg);
        return 0;
    }
}

/*
 * Emu68 bit-bangs its log. It writes the pin exactly once per bit, even if
 * the level stays the same, so counting writes is enough and does not depend
 * on timing.
 */
static void log_write(PiStorm16State *s, bool level)
{
    if (s->log_bit == 0) {
        s->log_bit = level ? 0 : 1;
    } else if (s->log_bit <= 8) {
        s->log_byte = s->log_byte >> 1 | (level ? 0x80 : 0);
        s->log_bit++;
    } else {
        if (level) {
            BQL_LOCK_GUARD();
            qemu_chr_fe_write_all(&s->log, &s->log_byte, 1);
        }
        s->log_bit = 0;
    }
}

static void pistorm16_gpio_write(void *opaque, uint32_t set, uint32_t clr,
                                 uint32_t old, uint32_t out)
{
    PiStorm16State *s = opaque;
    uint32_t fell = old & ~out;
    uint32_t rose = out & ~old;

    qatomic_set(&s->out, out);

    if ((set | clr) & PIN_SER_OUT) {
        log_write(s, set & PIN_SER_OUT);
    }

    if ((fell & (PIN_RD | PIN_WR)) == (PIN_RD | PIN_WR)) {
        s->configured = false;
        s->config_bits = 0;
    } else if (!s->configured) {
        s->config_bits += !!(rose & PIN_CCK);
    } else if (fell & PIN_WR) {
        write_reg(s, (out & PIN_ADDR) >> PIN_ADDR_SHIFT,
                  (out & PIN_DATA) >> PIN_DATA_SHIFT);
    }
}

static void pistorm16_gpio_direction(void *opaque, uint32_t dir)
{
    PiStorm16State *s = opaque;

    /*
     * The content of the bitstream is ignored. The FPGA counts as configured
     * once one was sent and the Pi drives all register address pins, and no
     * data pin.
     */
    if (s->config_bits >= CONFIG_MIN_BITS &&
        (dir & (PIN_ADDR | PIN_DATA)) == PIN_ADDR) {
        s->configured = true;
    }
}

static uint32_t pistorm16_gpio_read(void *opaque)
{
    PiStorm16State *s = opaque;
    uint32_t level = ~amiga_bus_ipl(&s->bus) & 7;

    if (!(s->control & CONTROL_DRIVE_RESET) && !s->bus.kb_reset) {
        level |= PIN_KBRESET;
    }
    if (!s->configured) {
        level |= PIN_MODEL;
    } else if (!(s->out & PIN_RD)) {
        level |= read_reg(s, (s->out & PIN_ADDR) >> PIN_ADDR_SHIFT)
                 << PIN_DATA_SHIFT;
    }
    return level;
}

static const BCM2835GpioPortOps pistorm16_port_ops = {
    .write = pistorm16_gpio_write,
    .direction = pistorm16_gpio_direction,
    .read = pistorm16_gpio_read,
};

static void pistorm16_reset(void *opaque)
{
    PiStorm16State *s = opaque;

    s->configured = false;
    s->config_bits = 0;
    s->out = 0;
    s->control = 0;
    s->log_bit = 0;
    amiga_bus_reset(&s->bus);
}

static void pistorm16_realize(DeviceState *dev, Error **errp)
{
    CPUState *cs;
    PiStorm16State *s = PISTORM16(dev);
    Object *gpio = object_resolve_path_type("", TYPE_BCM2835_GPIO, NULL);
    Object *gpio4 = object_resolve_path_type("", TYPE_BCM2838_GPIO, NULL);
    BCM2835GpioPort *port;

    if (gpio) {
        port = &BCM2835_GPIO(gpio)->port;
    } else if (gpio4) {
        port = &BCM2838_GPIO(gpio4)->port;
    } else {
        error_setg(errp, "pistorm16 needs a machine with one Raspberry Pi "
                   "GPIO controller, such as raspi3b or raspi4b");
        return;
    }
    if (port->ops) {
        error_setg(errp, "the GPIO header is already in use");
        return;
    }
    if (!s->rom) {
        error_setg(errp, "property 'rom' is required");
        return;
    }
    if (!amiga_bus_init(&s->bus, s->rom, s->ext_rom, s->chip_size, errp)) {
        return;
    }

    if (!amiga_floppy_init(&s->bus, errp)) {
        return;
    }
    amiga_audio_init(&s->bus);
    amiga_display_init(&s->bus, dev);
    amiga_input_init(&s->bus, dev);

    if (!qdev_realize_and_unref(qdev_new(TYPE_PISTORM_HVS), NULL, errp)) {
        return;
    }

    /*
     * Emu68 polls the interrupt lines from a loop around WFE, which the event
     * stream wakes more than a million times a second.
     */
    CPU_FOREACH(cs) {
        object_property_set_uint(OBJECT(cs), "event-stream-min-ns",
                                 WFE_MIN_NS, &error_abort);
    }

    if (gpio) {
        bcm2835_gpio_attach_port(BCM2835_GPIO(gpio), &pistorm16_port_ops, s);
    } else {
        bcm2838_gpio_attach_port(BCM2838_GPIO(gpio4), &pistorm16_port_ops, s);
    }
    qemu_register_reset(pistorm16_reset, s);
}

static const Property pistorm16_props[] = {
    DEFINE_PROP_STRING("rom", PiStorm16State, rom),
    DEFINE_PROP_STRING("ext-rom", PiStorm16State, ext_rom),
    DEFINE_PROP_UINT32("chip-size", PiStorm16State, chip_size, 2 * MiB),
    DEFINE_AUDIO_PROPERTIES(PiStorm16State, bus.audio.be),
    DEFINE_PROP_DRIVE("floppy", PiStorm16State, bus.floppy),
    DEFINE_PROP_CHR("log", PiStorm16State, log),
    DEFINE_PROP_CHR("serial", PiStorm16State, bus.serial),
};

static void pistorm16_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "PiStorm16 with a minimal Amiga";
    dc->realize = pistorm16_realize;
    dc->hotpluggable = false;
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
    device_class_set_props(dc, pistorm16_props);
}

static const TypeInfo pistorm16_info = {
    .name = TYPE_PISTORM16,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(PiStorm16State),
    .class_init = pistorm16_class_init,
};

static void pistorm16_register_types(void)
{
    type_register_static(&pistorm16_info);
}

type_init(pistorm16_register_types)
