/*
 * Raspberry Pi (BCM2835) GPIO Controller
 *
 * Copyright (c) 2017 Antfield SAS
 *
 * Authors:
 *  Clement Deschamps <clement.deschamps@antfield.fr>
 *  Luc Michel <luc.michel@antfield.fr>
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#ifndef BCM2835_GPIO_H
#define BCM2835_GPIO_H

#include "hw/sd/sd.h"
#include "hw/core/sysbus.h"
#include "qom/object.h"

/*
 * Optional hook for a board that sits on GPIO bank 0 and is faster to model
 * as a whole port than as 28 separate qemu_irq lines.
 */
typedef struct BCM2835GpioPortOps {
    /*
     * Guest wrote GPSET0 (set) or GPCLR0 (clr); old and out are the output
     * latch before and after. All three functions may be called without the
     * BQL, and from several CPUs at once.
     */
    void (*write)(void *opaque, uint32_t set, uint32_t clr, uint32_t old,
                  uint32_t out);
    /* Guest changed GPFSEL0..2; dir has a bit set for every output pin */
    void (*direction)(void *opaque, uint32_t dir);
    /* Levels the board drives; used for pins which are not outputs */
    uint32_t (*read)(void *opaque);
} BCM2835GpioPortOps;

/* Bank 0 of the BCM2835 or BCM2838 GPIO controller, seen by such a board */
typedef struct BCM2835GpioPort {
    const BCM2835GpioPortOps *ops;      /* NULL if there is no board */
    void *opaque;
    uint32_t dir;                       /* a bit is set for every output */
    uint32_t *lev0;                     /* the controller's output latch */
    uint8_t *fsel;                      /* and its pin functions */
} BCM2835GpioPort;

/* Returns false if the register is not part of bank 0 */
bool bcm2835_gpio_port_read(void *opaque, hwaddr offset, uint32_t *value);
bool bcm2835_gpio_port_write(void *opaque, hwaddr offset, uint32_t value);

struct BCM2835GpioState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;

    /* SDBus selector */
    SDBus sdbus;
    SDBus *sdbus_sdhci;
    SDBus *sdbus_sdhost;

    uint8_t fsel[54];
    uint32_t lev0, lev1;
    uint8_t sd_fsel;
    qemu_irq out[54];

    BCM2835GpioPort port;
};

#define TYPE_BCM2835_GPIO "bcm2835_gpio"
OBJECT_DECLARE_SIMPLE_TYPE(BCM2835GpioState, BCM2835_GPIO)

void bcm2835_gpio_attach_port(BCM2835GpioState *s,
                              const BCM2835GpioPortOps *ops, void *opaque);

#endif
