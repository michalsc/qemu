/*
 * Raspberry Pi 4B emulation
 *
 * Copyright (C) 2022 Ovchinnikov Vitalii <vitalii.ovchinnikov@auriga.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/cutils.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "hw/arm/raspi_platform.h"
#include "hw/display/bcm2835_fb.h"
#include "hw/core/registerfields.h"
#include "qemu/error-report.h"
#include "system/device_tree.h"
#include "hw/core/boards.h"
#include "hw/core/loader.h"
#include "hw/arm/boot.h"
#include "qom/object.h"
#include "hw/arm/bcm2838.h"
#include <libfdt.h>

#define TYPE_RASPI4B_MACHINE MACHINE_TYPE_NAME("raspi4b")
OBJECT_DECLARE_SIMPLE_TYPE(Raspi4bMachineState, RASPI4B_MACHINE)

struct Raspi4bMachineState {
    RaspiBaseMachineState parent_obj;
    BCM2838State soc;
};

#define MAX_MEMORY_BLOCKS   4
#define MAX_BLOCK_SIZE      (2 * GiB)

/*
 * The firmware describes all memory in one node, and Emu68 looks at only one.
 * arm_load_dtb() has created it with the part below the VideoCore memory.
 * Sizes have 32 bits in the device tree of the board, so that the part above
 * 4 GiB comes in two blocks.
 */
static void raspi4_modify_dtb(const struct arm_boot_info *info, void *fdt)
{
    uint64_t ram_size = board_ram_size(info->board_id);
    uint32_t acells = qemu_fdt_getprop_cell(fdt, "/", "#address-cells",
                                            NULL, &error_fatal);
    uint32_t scells = qemu_fdt_getprop_cell(fdt, "/", "#size-cells",
                                            NULL, &error_fatal);
    uint64_t reg[MAX_MEMORY_BLOCKS * 4];
    uint64_t base = UPPER_RAM_BASE;
    int n = 0;

    if (ram_size <= UPPER_RAM_BASE) {
        return;
    }

    reg[n++] = acells;
    reg[n++] = 0;
    reg[n++] = scells;
    reg[n++] = info->ram_size;
    while (base < ram_size) {
        uint64_t end = base < 4 * GiB ? MIN(ram_size, BCM2838_PERI_LOW_BASE)
                                      : MIN(ram_size, base + MAX_BLOCK_SIZE);

        assert(n < ARRAY_SIZE(reg));
        reg[n++] = acells;
        reg[n++] = base;
        reg[n++] = scells;
        reg[n++] = end - base;
        if (end == BCM2838_PERI_LOW_BASE) {
            end = 4 * GiB;
        }
        base = end;
    }
    qemu_fdt_setprop_sized_cells_from_array(fdt, "/memory@0", "reg", n / 2,
                                            reg);
}

/* The boards differ only in the size of the RAM, which the revision tells */
static uint32_t raspi4b_board_rev(MachineState *machine)
{
    static const uint32_t revs[] = { 0xa03115, 0xb03115, 0xc03115, 0xd03115 };

    for (int i = 0; i < ARRAY_SIZE(revs); i++) {
        if (board_ram_size(revs[i]) == machine->ram_size) {
            return revs[i];
        }
    }
    error_report("Invalid RAM size, should be 1, 2, 4 or 8 GiB");
    exit(1);
}

static void raspi4b_machine_init(MachineState *machine)
{
    Raspi4bMachineState *s = RASPI4B_MACHINE(machine);
    RaspiBaseMachineState *s_base = RASPI_BASE_MACHINE(machine);
    BCM2838State *soc = &s->soc;

    s_base->binfo.modify_dtb = raspi4_modify_dtb;
    s_base->board_rev = raspi4b_board_rev(machine);
    s_base->binfo.board_id = s_base->board_rev;

    object_initialize_child(OBJECT(machine), "soc", soc,
                            board_soc_type(s_base->board_rev));

    raspi_base_machine_init(machine, &soc->parent_obj);
}

static void raspi4b_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);
    RaspiBaseMachineClass *rmc = RASPI_BASE_MACHINE_CLASS(oc);

    rmc->board_rev = 0xb03115; /* Revision 1.5, 2 GiB RAM */
    raspi_machine_class_common_init(mc, rmc->board_rev);
    mc->auto_create_sdcard = true;
    mc->init = raspi4b_machine_init;
}

static const TypeInfo raspi4b_machine_type = {
    .name           = TYPE_RASPI4B_MACHINE,
    .parent         = TYPE_RASPI_BASE_MACHINE,
    .instance_size  = sizeof(Raspi4bMachineState),
    .class_init     = raspi4b_machine_class_init,
    .is_available   = target_aarch64,
};

static void raspi4b_machine_register_type(void)
{
    type_register_static(&raspi4b_machine_type);
}

type_init(raspi4b_machine_register_type)
