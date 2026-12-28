/*
 * Display lists of the BCM2835 and BCM2711 video scalers, as far as Emu68
 * needs them
 *
 * VideoCore.card, the graphics driver for AmigaOS, bypasses the firmware and
 * programs the hardware video scaler (HVS) and pixelvalve 2 (HDMI). This
 * models what it uses: display list 1 with RGB and palette planes, the
 * current line, and the interrupt at the end of the picture. Scaling picks
 * the nearest pixel. Until the guest installs a list, the display shows the
 * framebuffer of the firmware. The first plane is the screen, others lie on top of it.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "hw/arm/bcm2838.h"
#include "hw/core/irq.h"
#include "hw/core/qdev.h"
#include "hw/display/bcm2835_fb.h"
#include "hw/intc/bcm2835_ic.h"
#include "hw/misc/pistorm_hvs.h"
#include "system/address-spaces.h"
#include "system/reset.h"
#include "ui/console.h"
#include "ui/surface.h"
#include "qom/object.h"

/* Raspberry Pi 3: VideoCore 4 */
#define VC4_HVS_BASE        0x3f400000
#define VC4_PV2_BASE        0x3f807000
#define VC4_PV2_IRQ         42          /* GPU interrupt */
#define VC4_LIST_MEM        0x2000

/* Raspberry Pi 4: VideoCore 6 */
#define VC6_HVS_BASE        0xfe400000
#define VC6_PV2_BASE        0xfe20a000
#define VC6_PV2_IRQ         101         /* SPI of the GIC */
#define VC6_LIST_MEM        0x4000

#define PV2_SIZE            0x1000

#define HVS_DISPLIST1       0x24
#define HVS_DISPSTAT0       0x48
#define HVS_DISPSTAT1       0x58
#define HVS_DISPSTAT2       0x68
#define LIST_WORDS          0x1000

#define PV_INTEN            0x24
#define PV_INTSTAT          0x28
#define PV_INT_VFP_START    (1 << 7)

#define CTL_END             (1u << 31)
#define CTL_VALID           (1u << 30)
#define VC4_CTL_UNITY       (1u << 4)
#define VC6_CTL_UNITY       (1u << 15)

#define FORMAT_RGB555       2
#define FORMAT_RGB565       4
#define FORMAT_RGB888       5
#define FORMAT_RGBA8888     7
#define FORMAT_PALETTE      13

#define FRAME_NS            (NANOSECONDS_PER_SECOND / 60)
#define BLANK_NS            (FRAME_NS / 24)

#define MAX_PLANES          8
#define MAX_SIZE            4096

typedef struct Plane {
    int format, order;
    int x, y, w, h;             /* on the display */
    int src_w, src_h, pitch;
    uint32_t addr;
    uint32_t palette[256];      /* ARGB */
} Plane;

OBJECT_DECLARE_SIMPLE_TYPE(PiStormHvsState, PISTORM_HVS)

struct PiStormHvsState {
    DeviceState parent_obj;

    MemoryRegion hvs_mem, pv_mem;
    BCM2835FBState *fb;         /* the display, shared with the firmware */
    bool active;                /* the guest has installed its own list */
    bool vc6;
    uint32_t list_mem;          /* offset of the list memory */
    qemu_irq irq;

    uint32_t regs[VC6_LIST_MEM / 4];
    uint32_t list[LIST_WORDS];

    QEMUTimer frame_timer;
    uint32_t inten, intstat;

    /* The screen without other planes on it, and what it was made from */
    Plane shown;
    uint32_t *base;
    uint8_t *raw;
    int width, height;
    int over_top, over_bottom;  /* lines the other planes were drawn on */
};

static int64_t now_ns(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

/* The line counter stops at the height of the picture during the blank */
static uint32_t display_line(PiStormHvsState *s)
{
    uint32_t height = s->fb->config.yres;
    int64_t t = now_ns() % FRAME_NS;

    return MIN(t * height / (FRAME_NS - BLANK_NS), height);
}

static uint64_t hvs_read(void *opaque, hwaddr offset, unsigned size)
{
    PiStormHvsState *s = opaque;

    if (offset >= s->list_mem) {
        return s->list[(offset - s->list_mem) / 4];
    }
    switch (offset) {
    case HVS_DISPSTAT0:
    case HVS_DISPSTAT1:
    case HVS_DISPSTAT2:
        return (now_ns() / FRAME_NS & 0x3f) << 12 | display_line(s);
    default:
        return s->regs[offset / 4];
    }
}

static void hvs_write(void *opaque, hwaddr offset, uint64_t value,
                      unsigned size)
{
    PiStormHvsState *s = opaque;

    if (offset >= s->list_mem) {
        s->list[(offset - s->list_mem) / 4] = value;
    } else {
        s->regs[offset / 4] = value;
    }
}

static const MemoryRegionOps hvs_ops = {
    .read = hvs_read,
    .write = hvs_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 8,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void update_frame_timer(PiStormHvsState *s)
{
    if (s->inten & PV_INT_VFP_START) {
        /* The blank begins BLANK_NS before a frame ends */
        int64_t frame = (now_ns() + BLANK_NS) / FRAME_NS + 1;

        timer_mod(&s->frame_timer, frame * FRAME_NS - BLANK_NS);
    } else {
        timer_del(&s->frame_timer);
    }
}

static void frame_end(void *opaque)
{
    PiStormHvsState *s = opaque;

    s->intstat |= PV_INT_VFP_START;
    qemu_set_irq(s->irq, !!(s->intstat & s->inten));
    update_frame_timer(s);
}

static uint64_t pv_read(void *opaque, hwaddr offset, unsigned size)
{
    PiStormHvsState *s = opaque;

    switch (offset) {
    case PV_INTEN:
        return s->inten;
    case PV_INTSTAT:
        return s->intstat;
    default:
        return 0;
    }
}

static void pv_write(void *opaque, hwaddr offset, uint64_t value,
                     unsigned size)
{
    PiStormHvsState *s = opaque;

    switch (offset) {
    case PV_INTEN:
        s->inten = value;
        update_frame_timer(s);
        break;
    case PV_INTSTAT:
        s->intstat &= ~value;
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "pistorm-hvs: write to pixelvalve register "
                      "0x%" HWADDR_PRIx "\n", offset);
        return;
    }
    qemu_set_irq(s->irq, !!(s->intstat & s->inten));
}

static const MemoryRegionOps pv_ops = {
    .read = pv_read,
    .write = pv_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static int bytes_per_pixel(int format)
{
    switch (format) {
    case FORMAT_PALETTE:
        return 1;
    case FORMAT_RGB555:
    case FORMAT_RGB565:
        return 2;
    case FORMAT_RGB888:
        return 3;
    case FORMAT_RGBA8888:
        return 4;
    default:
        return 0;
    }
}

static uint32_t list_word(PiStormHvsState *s, uint32_t index)
{
    return s->list[index % LIST_WORDS];
}

/* Returns the number of planes */
static int parse_list(PiStormHvsState *s, Plane *planes)
{
    uint32_t pos = s->regs[HVS_DISPLIST1 / 4];
    int n = 0;

    for (int i = 0; i < MAX_PLANES; i++) {
        uint32_t ctl = list_word(s, pos), w = pos + 1;
        uint32_t pos0, pos1, pos2;
        bool unity = ctl & (s->vc6 ? VC6_CTL_UNITY : VC4_CTL_UNITY);
        int size_bits = s->vc6 ? 14 : 12;
        Plane *p = &planes[n];

        if ((ctl & CTL_END) || !extract32(ctl, 24, 6)) {
            break;
        }
        pos += extract32(ctl, 24, 6);
        if (!(ctl & CTL_VALID)) {
            continue;
        }

        memset(p, 0, sizeof(*p));
        p->format = extract32(ctl, 0, s->vc6 ? 5 : 4);
        p->order = extract32(ctl, 13, 2);
        if (s->vc6 && p->format == FORMAT_RGBA8888 && p->order >= 2) {
            p->order ^= 1;                      /* these two are swapped */
        }
        pos0 = list_word(s, w++);
        if (s->vc6) {
            w++;                                /* alpha */
        }
        pos1 = unity ? 0 : list_word(s, w++);
        pos2 = list_word(s, w++);
        w++;                                    /* context */
        p->addr = list_word(s, w++) & 0x3fffffff;
        w++;                                    /* context */
        p->pitch = extract32(list_word(s, w++), 0, 16);

        p->x = extract32(pos0, 0, size_bits);
        p->y = extract32(pos0, s->vc6 ? 16 : 12, 12);
        p->src_w = extract32(pos2, 0, size_bits);
        p->src_h = extract32(pos2, 16, size_bits);
        p->w = unity ? p->src_w : extract32(pos1, 0, size_bits);
        p->h = unity ? p->src_h : extract32(pos1, 16, size_bits);

        if (p->format == FORMAT_PALETTE) {
            uint32_t colors = extract32(list_word(s, w), 2, 12);

            for (int c = 0; c < 256; c++) {
                p->palette[c] = list_word(s, colors + c);
            }
        }
        if (!bytes_per_pixel(p->format)) {
            qemu_log_mask(LOG_UNIMP, "pistorm-hvs: pixel format %d\n",
                          p->format);
            continue;
        }
        if (p->w && p->h && p->src_w && p->src_h) {
            n++;
        }
    }
    return n;
}

static uint32_t rgb16(uint32_t v, int green_bits, int order)
{
    uint32_t hi = extract32(v, 5 + green_bits, 5) * 255 / 31;
    uint32_t g = extract32(v, 5, green_bits) * 255 / ((1 << green_bits) - 1);
    uint32_t lo = extract32(v, 0, 5) * 255 / 31;

    return order == 3 ? lo << 16 | g << 8 | hi : hi << 16 | g << 8 | lo;
}

/* One pixel as ARGB */
static uint32_t get_pixel(const Plane *p, const uint8_t *src)
{
    switch (p->format) {
    case FORMAT_PALETTE:
        return p->palette[*src];
    case FORMAT_RGB555:
        return 0xff000000 | rgb16(lduw_le_p(src), 5, p->order);
    case FORMAT_RGB565:
        return 0xff000000 | rgb16(lduw_le_p(src), 6, p->order);
    case FORMAT_RGB888:
        if (p->order == 3) {
            return 0xff000000 | src[0] << 16 | src[1] << 8 | src[2];
        }
        return 0xff000000 | src[2] << 16 | src[1] << 8 | src[0];
    default:
        switch (p->order) {
        case 0:     /* bytes A R G B */
            return ldl_be_p(src);
        case 1:     /* bytes A B G R */
            return ror32(bswap32(ldl_be_p(src)), 8);
        case 2:     /* bytes R G B A */
            return ror32(ldl_be_p(src), 8);
        default:    /* bytes B G R A */
            return ldl_le_p(src);
        }
    }
}

static void draw_base_line(PiStormHvsState *s, const Plane *p, int y,
                           const uint8_t *src)
{
    uint32_t *dst = s->base + y * s->width;
    int bpp = bytes_per_pixel(p->format);
    int x1 = MIN(p->x + p->w, s->width);
    uint32_t step = ((uint64_t)p->src_w << 16) / p->w, pos = 0;

    for (int x = p->x; x < x1; x++, pos += step) {
        dst[x] = get_pixel(p, src + (pos >> 16) * bpp);
    }
}

/* Bring s->base up to date; marks the lines which have changed */
static void update_base(PiStormHvsState *s, const Plane *p, bool *changed)
{
    int bytes = p->src_w * bytes_per_pixel(p->format);
    bool all = memcmp(p, &s->shown, sizeof(*p));
    hwaddr len = (hwaddr)p->pitch * (p->src_h - 1) + bytes;
    hwaddr mapped = len;
    const uint8_t *ram;
    int last_row = -1;
    bool dirty = false;

    if (all) {
        s->shown = *p;
        g_free(s->raw);
        s->raw = g_malloc0((size_t)bytes * p->src_h);
        memset(s->base, 0, (size_t)s->width * s->height * 4);
        memset(changed, true, s->height);
    }

    ram = address_space_map(&address_space_memory, p->addr, &mapped, false,
                            MEMTXATTRS_UNSPECIFIED);
    if (!ram) {
        return;
    }
    for (int i = 0; mapped == len && i < p->h && p->y + i < s->height; i++) {
        int row = (int64_t)i * p->src_h / p->h;
        const uint8_t *src = ram + (size_t)row * p->pitch;

        if (row != last_row) {
            uint8_t *old = s->raw + (size_t)row * bytes;

            dirty = all || memcmp(old, src, bytes);
            if (dirty) {
                memcpy(old, src, bytes);
            }
            last_row = row;
        }
        if (dirty) {
            /* From the copy: the guest may be writing to the original */
            draw_base_line(s, p, p->y + i, s->raw + (size_t)row * bytes);
            changed[p->y + i] = true;
        }
    }
    address_space_unmap(&address_space_memory, (void *)ram, mapped, false, 0);
}

static uint32_t blend(uint32_t under, uint32_t over)
{
    uint32_t alpha = over >> 24, out = 0;

    if (alpha == 0xff) {
        return over;
    }
    for (int i = 0; i < 24; i += 8) {
        out |= ((under >> i & 0xff) * (255 - alpha) +
                (over >> i & 0xff) * alpha) / 255 << i;
    }
    return out;
}

static void draw_overlay(PiStormHvsState *s, const Plane *p,
                         DisplaySurface *surface)
{
    int bpp = bytes_per_pixel(p->format);
    g_autofree uint8_t *src = g_malloc((size_t)p->src_w * bpp);

    for (int i = 0; i < p->h && p->y + i < s->height; i++) {
        uint32_t *dst = (uint32_t *)((uint8_t *)surface_data(surface) +
                                     (p->y + i) * surface_stride(surface));

        address_space_read(&address_space_memory, p->addr +
                           (hwaddr)((int64_t)i * p->src_h / p->h) * p->pitch,
                           MEMTXATTRS_UNSPECIFIED, src, p->src_w * bpp);
        for (int x = 0; x < p->w && p->x + x < s->width; x++) {
            uint32_t c = get_pixel(p, src + x * p->src_w / p->w * bpp);

            dst[p->x + x] = blend(dst[p->x + x], c);
        }
    }
}

static bool hvs_update(void *opaque)
{
    PiStormHvsState *s = opaque;
    QemuConsole *con = s->fb->con;
    DisplaySurface *surface = qemu_console_surface(con);
    int width = s->fb->config.xres, height = s->fb->config.yres;
    g_autofree Plane *planes = g_new(Plane, MAX_PLANES);
    g_autofree bool *changed = NULL;
    int n, top, bottom;

    if (!s->regs[HVS_DISPLIST1 / 4]) {
        if (s->active) {
            s->active = false;
            s->fb->invalidate = true;
        }
        return false;
    }
    if (!s->active || s->fb->invalidate) {
        /* Something else was drawn on the display */
        s->active = true;
        s->fb->invalidate = false;
        memset(&s->shown, 0, sizeof(s->shown));
    }

    if (!width || !height || width > MAX_SIZE || height > MAX_SIZE) {
        return true;
    }
    if (width != s->width || height != s->height ||
        surface_width(surface) != width || surface_height(surface) != height) {
        s->width = width;
        s->height = height;
        g_free(s->base);
        s->base = g_new0(uint32_t, (size_t)width * height);
        memset(&s->shown, 0, sizeof(s->shown));
        qemu_console_resize(con, width, height);
        surface = qemu_console_surface(con);
        qemu_console_update_full(con);
    }

    n = parse_list(s, planes);
    if (!n) {
        return true;
    }

    changed = g_new0(bool, height);
    update_base(s, &planes[0], changed);

    /* Lines below the other planes, where they are now and where they were */
    top = height;
    bottom = 0;
    for (int i = 1; i < n; i++) {
        top = MIN(top, planes[i].y);
        bottom = MAX(bottom, MIN(planes[i].y + planes[i].h, height));
    }
    for (int y = MIN(top, s->over_top); y < MAX(bottom, s->over_bottom) &&
                                        y < height; y++) {
        changed[y] = true;
    }
    s->over_top = top;
    s->over_bottom = bottom;

    for (int y = 0; y < height; y++) {
        if (changed[y]) {
            memcpy((uint8_t *)surface_data(surface) +
                   y * surface_stride(surface),
                   s->base + (size_t)y * width, width * 4);
        }
    }
    for (int i = 1; i < n; i++) {
        draw_overlay(s, &planes[i], surface);
    }
    for (int y = 0; y < height; y++) {
        int first = y;

        while (y < height && changed[y]) {
            y++;
        }
        if (y > first) {
            qemu_console_update(con, 0, first, width, y - first);
        }
    }
    return true;
}

/* The firmware shows its framebuffer again, with a list of its own */
static void hvs_release(void *opaque)
{
    PiStormHvsState *s = opaque;

    s->regs[HVS_DISPLIST1 / 4] = 0;
}

static void hvs_reset(void *opaque)
{
    PiStormHvsState *s = opaque;

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->list, 0, sizeof(s->list));
    s->inten = 0;
    s->intstat = 0;
    timer_del(&s->frame_timer);
    qemu_set_irq(s->irq, 0);
}

static void hvs_realize(DeviceState *dev, Error **errp)
{
    PiStormHvsState *s = PISTORM_HVS(dev);
    Object *ic = object_resolve_path_type("", TYPE_BCM2835_IC, NULL);
    Object *soc4 = object_resolve_path_type("", TYPE_BCM2838, NULL);
    Object *fb = object_resolve_path_type("", TYPE_BCM2835_FB, NULL);

    if (!fb || (!ic && !soc4)) {
        error_setg(errp, "pistorm-hvs needs the raspi3b or raspi4b machine");
        return;
    }
    s->fb = BCM2835_FB(fb);
    s->vc6 = soc4;
    if (s->vc6) {
        s->list_mem = VC6_LIST_MEM;
        /* The SoC hands the inputs of the GIC on to the peripherals */
        s->irq = qdev_get_gpio_in(DEVICE(&BCM2838(soc4)->peripherals),
                                  VC6_PV2_IRQ);
    } else {
        s->list_mem = VC4_LIST_MEM;
        s->irq = qdev_get_gpio_in_named(DEVICE(ic), BCM2835_IC_GPU_IRQ,
                                        VC4_PV2_IRQ);
    }
    timer_init_ns(&s->frame_timer, QEMU_CLOCK_VIRTUAL, frame_end, s);

    memory_region_init_io(&s->hvs_mem, OBJECT(s), &hvs_ops, s, "hvs",
                          s->list_mem + LIST_WORDS * 4);
    memory_region_init_io(&s->pv_mem, OBJECT(s), &pv_ops, s, "pixelvalve2",
                          PV2_SIZE);
    memory_region_add_subregion_overlap(get_system_memory(),
                                        s->vc6 ? VC6_HVS_BASE : VC4_HVS_BASE,
                                        &s->hvs_mem, 1);
    memory_region_add_subregion_overlap(get_system_memory(),
                                        s->vc6 ? VC6_PV2_BASE : VC4_PV2_BASE,
                                        &s->pv_mem, 1);

    s->fb->scaler_update = hvs_update;
    s->fb->scaler_release = hvs_release;
    s->fb->scaler_opaque = s;
    qemu_register_reset(hvs_reset, s);
}

static void hvs_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Display lists for VideoCore.card";
    dc->realize = hvs_realize;
    dc->hotpluggable = false;
    dc->user_creatable = false;     /* pistorm16 creates it */
    set_bit(DEVICE_CATEGORY_DISPLAY, dc->categories);
}

static const TypeInfo hvs_info = {
    .name = TYPE_PISTORM_HVS,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(PiStormHvsState),
    .class_init = hvs_class_init,
};

static void hvs_register_types(void)
{
    type_register_static(&hvs_info);
}

type_init(hvs_register_types)
