/*
 * Keyboard and mouse for the minimal Amiga
 *
 * The keyboard shifts one byte into CIA A and waits until the Amiga has
 * pulled the data line low to acknowledge it. Letters are mapped by key
 * position, so the keymap chosen on the Amiga side decides what they mean.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "standard-headers/linux/input-event-codes.h"
#include "ui/input.h"
#include "hw/misc/pistorm_amiga.h"

#define KEY_GAP_NS      (1 * SCALE_MS)
#define KEY_TIMEOUT_NS  (143 * SCALE_MS)        /* no handshake: go on */

#define KEY_UP_FLAG     0x80
#define AKEY_CAPS       0x62
#define AKEY_CTRL       0x63
#define AKEY_LAMIGA     0x66
#define AKEY_RAMIGA     0x67
#define KBD_INIT        0xfd                    /* start of power-up keys */
#define KBD_TERM        0xfe                    /* end of power-up keys */

/* Counters are 8 bits wide and read once per field, so move less than half */
#define MOUSE_MAX_STEP  100

/* Amiga raw key code + 1; 0 means there is no such key */
#define K(code)         ((code) + 1)
static const uint8_t keymap[KEY_CNT] = {
    [KEY_GRAVE] = K(0x00), [KEY_1] = K(0x01), [KEY_2] = K(0x02),
    [KEY_3] = K(0x03), [KEY_4] = K(0x04), [KEY_5] = K(0x05),
    [KEY_6] = K(0x06), [KEY_7] = K(0x07), [KEY_8] = K(0x08),
    [KEY_9] = K(0x09), [KEY_0] = K(0x0a), [KEY_MINUS] = K(0x0b),
    [KEY_EQUAL] = K(0x0c), [KEY_BACKSLASH] = K(0x0d),

    [KEY_Q] = K(0x10), [KEY_W] = K(0x11), [KEY_E] = K(0x12),
    [KEY_R] = K(0x13), [KEY_T] = K(0x14), [KEY_Y] = K(0x15),
    [KEY_U] = K(0x16), [KEY_I] = K(0x17), [KEY_O] = K(0x18),
    [KEY_P] = K(0x19), [KEY_LEFTBRACE] = K(0x1a), [KEY_RIGHTBRACE] = K(0x1b),

    [KEY_A] = K(0x20), [KEY_S] = K(0x21), [KEY_D] = K(0x22),
    [KEY_F] = K(0x23), [KEY_G] = K(0x24), [KEY_H] = K(0x25),
    [KEY_J] = K(0x26), [KEY_K] = K(0x27), [KEY_L] = K(0x28),
    [KEY_SEMICOLON] = K(0x29), [KEY_APOSTROPHE] = K(0x2a),

    [KEY_102ND] = K(0x30), [KEY_Z] = K(0x31), [KEY_X] = K(0x32),
    [KEY_C] = K(0x33), [KEY_V] = K(0x34), [KEY_B] = K(0x35),
    [KEY_N] = K(0x36), [KEY_M] = K(0x37), [KEY_COMMA] = K(0x38),
    [KEY_DOT] = K(0x39), [KEY_SLASH] = K(0x3a),

    [KEY_KP0] = K(0x0f), [KEY_KP1] = K(0x1d), [KEY_KP2] = K(0x1e),
    [KEY_KP3] = K(0x1f), [KEY_KP4] = K(0x2d), [KEY_KP5] = K(0x2e),
    [KEY_KP6] = K(0x2f), [KEY_KP7] = K(0x3d), [KEY_KP8] = K(0x3e),
    [KEY_KP9] = K(0x3f), [KEY_KPDOT] = K(0x3c), [KEY_KPENTER] = K(0x43),
    [KEY_KPMINUS] = K(0x4a), [KEY_KPSLASH] = K(0x5c),
    [KEY_KPASTERISK] = K(0x5d), [KEY_KPPLUS] = K(0x5e),

    [KEY_SPACE] = K(0x40), [KEY_BACKSPACE] = K(0x41), [KEY_TAB] = K(0x42),
    [KEY_ENTER] = K(0x44), [KEY_ESC] = K(0x45), [KEY_DELETE] = K(0x46),
    [KEY_UP] = K(0x4c), [KEY_DOWN] = K(0x4d), [KEY_RIGHT] = K(0x4e),
    [KEY_LEFT] = K(0x4f),

    [KEY_F1] = K(0x50), [KEY_F2] = K(0x51), [KEY_F3] = K(0x52),
    [KEY_F4] = K(0x53), [KEY_F5] = K(0x54), [KEY_F6] = K(0x55),
    [KEY_F7] = K(0x56), [KEY_F8] = K(0x57), [KEY_F9] = K(0x58),
    [KEY_F10] = K(0x59),
    [KEY_HELP] = K(0x5f), [KEY_INSERT] = K(0x5f), [KEY_F12] = K(0x5f),

    [KEY_LEFTSHIFT] = K(0x60), [KEY_RIGHTSHIFT] = K(0x61),
    [KEY_CAPSLOCK] = K(AKEY_CAPS),
    [KEY_LEFTCTRL] = K(AKEY_CTRL), [KEY_RIGHTCTRL] = K(AKEY_CTRL),
    [KEY_LEFTALT] = K(0x64), [KEY_RIGHTALT] = K(0x65),
    [KEY_LEFTMETA] = K(AKEY_LAMIGA), [KEY_RIGHTMETA] = K(AKEY_RAMIGA),
};

static int64_t now_ns(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static void queue_key(AmigaBus *a, uint8_t code)
{
    if (a->key_count == ARRAY_SIZE(a->keys)) {
        return;
    }
    a->keys[(a->key_first + a->key_count++) % ARRAY_SIZE(a->keys)] = code;
    if (!timer_pending(&a->key_timer)) {
        timer_mod(&a->key_timer, now_ns() + KEY_GAP_NS);
    }
}

/* Runs when the gap after a handshake, or the wait for one, is over */
static void send_key(void *opaque)
{
    AmigaBus *a = opaque;

    if (a->key_count) {
        uint8_t code = a->keys[a->key_first];

        a->key_first = (a->key_first + 1) % ARRAY_SIZE(a->keys);
        a->key_count--;
        amiga_cia_receive(&a->cia[0], ~rol8(code, 1));
        timer_mod(&a->key_timer, now_ns() + KEY_TIMEOUT_NS);
    }
}

static void key_handshake(void *opaque)
{
    AmigaBus *a = opaque;

    if (a->key_count) {
        timer_mod(&a->key_timer, now_ns() + KEY_GAP_NS);
    } else {
        timer_del(&a->key_timer);
    }
}

static void key_event(AmigaBus *a, unsigned int key, bool down)
{
    uint8_t code;

    if (key >= KEY_CNT || !keymap[key]) {
        return;
    }
    code = keymap[key] - 1;

    /* The Amiga does its own key repeat */
    if (down == !!test_bit(code, a->keys_down)) {
        return;
    }
    if (down) {
        set_bit(code, a->keys_down);
    } else {
        clear_bit(code, a->keys_down);
    }

    a->kb_reset = test_bit(AKEY_CTRL, a->keys_down) &&
                  test_bit(AKEY_LAMIGA, a->keys_down) &&
                  test_bit(AKEY_RAMIGA, a->keys_down);

    if (code == AKEY_CAPS) {
        /* The key reports the state of its LED, not of itself */
        if (!down) {
            return;
        }
        a->caps_on = !a->caps_on;
        down = a->caps_on;
    }
    queue_key(a, code | (down ? 0 : KEY_UP_FLAG));
}

static void input_event(DeviceState *dev, QemuConsole *src,
                        QemuInputEvent *evt)
{
    AmigaBus *a = amiga_bus_of(dev);

    switch (evt->type) {
    case INPUT_EVENT_KIND_KEY:
        key_event(a, evt->key.key, evt->key.down);
        break;
    case INPUT_EVENT_KIND_REL:
        if (evt->rel.axis == INPUT_AXIS_X) {
            a->mouse_dx += evt->rel.value;
        } else if (evt->rel.axis == INPUT_AXIS_Y) {
            a->mouse_dy += evt->rel.value;
        }
        break;
    case INPUT_EVENT_KIND_BTN:
        if (evt->btn.down) {
            a->mouse_buttons |= 1 << evt->btn.button;
        } else {
            a->mouse_buttons &= ~(1 << evt->btn.button);
        }
        amiga_update_ports(a);
        break;
    default:
        break;
    }
}

static const QemuInputHandler input_handler = {
    .name = "Amiga keyboard and mouse",
    .mask = INPUT_EVENT_MASK_KEY | INPUT_EVENT_MASK_BTN |
            INPUT_EVENT_MASK_REL,
    .event = input_event,
};

static uint8_t mouse_step(int *delta)
{
    int step = MIN(MAX(*delta, -MOUSE_MAX_STEP), MOUSE_MAX_STEP);

    *delta -= step;
    return step;
}

void amiga_input_field(AmigaBus *a)
{
    a->mouse_x += mouse_step(&a->mouse_dx);
    a->mouse_y += mouse_step(&a->mouse_dy);
}

void amiga_input_reset(AmigaBus *a)
{
    a->key_count = 0;
    a->kb_reset = false;
    a->caps_on = false;
    a->mouse_dx = 0;
    a->mouse_dy = 0;
    timer_del(&a->key_timer);
    queue_key(a, KBD_INIT);
    queue_key(a, KBD_TERM);
}

void amiga_input_init(AmigaBus *a, DeviceState *dev)
{
    timer_init_ns(&a->key_timer, QEMU_CLOCK_VIRTUAL, send_key, a);
    a->cia[0].handshake = key_handshake;
    a->input = qemu_input_handler_register(dev, &input_handler);
    qemu_input_handler_activate(a->input);
}
