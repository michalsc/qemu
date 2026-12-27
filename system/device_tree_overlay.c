/*
 * Device tree overlays with parameters, as in config.txt of a Raspberry Pi
 *
 *   -dtoverlay name[,parameter[=value]]...
 *
 * Parameters are looked up in the __overrides__ node of the overlay. The
 * format of that node is described at
 * https://www.raspberrypi.com/documentation/computers/configuration.html
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/ctype.h"
#include "qemu/cutils.h"
#include "qapi/error.h"
#include "system/device_tree.h"

#include <libfdt.h>

/* Space for changes, and for what the machine adds later */
#define EXTRA_SPACE     (64 * 1024)
#define MAX_PROP_SIZE   4096

static GPtrArray *overlays;     /* the arguments of -dtoverlay */

void device_tree_add_overlay(const char *arg)
{
    if (!overlays) {
        overlays = g_ptr_array_new_with_free_func(g_free);
    }
    g_ptr_array_add(overlays, g_strdup(arg));
}

/* Split at commas; a double comma stands for a comma in a value */
static GStrv split_args(const char *arg)
{
    GPtrArray *list = g_ptr_array_new();
    g_autoptr(GString) item = g_string_new(NULL);

    for (; *arg; arg++) {
        if (*arg == ',' && *++arg != ',') {
            g_ptr_array_add(list, g_strdup(item->str));
            g_string_truncate(item, 0);
            arg--;
            continue;
        }
        g_string_append_c(item, *arg);
    }
    g_ptr_array_add(list, g_strdup(item->str));
    g_ptr_array_add(list, NULL);
    return (GStrv)g_ptr_array_free(list, false);
}

/* A file, or the name of an overlay in "overlays" next to the dtb */
static char *find_overlay(const char *name, const char *dtb)
{
    g_autofree char *dir = g_path_get_dirname(dtb);
    g_autofree char *file = g_strconcat(name, ".dtbo", NULL);
    g_autofree char *path = g_build_filename(dir, "overlays", file, NULL);

    if (g_file_test(name, G_FILE_TEST_IS_REGULAR)) {
        return g_strdup(name);
    }
    if (g_file_test(file, G_FILE_TEST_IS_REGULAR)) {
        return g_steal_pointer(&file);
    }
    if (g_file_test(path, G_FILE_TEST_IS_REGULAR)) {
        return g_steal_pointer(&path);
    }
    return NULL;
}

static bool parse_bool(const char *s, bool *value)
{
    static const char *const yes[] = { "y", "yes", "on", "true", "1", NULL };
    static const char *const no[] = { "n", "no", "off", "false", "0", NULL };

    *value = g_strv_contains(yes, s);
    return *value || g_strv_contains(no, s);
}

static bool parse_int(const char *s, uint64_t *value)
{
    int64_t negative;
    bool b;

    if (s[0] == '-' && !qemu_strtoi64(s, NULL, 0, &negative)) {
        *value = negative;
        return true;
    }
    if (!qemu_strtou64(s, NULL, 0, value)) {
        return true;
    }
    if (parse_bool(s, &b)) {
        *value = b;
        return true;
    }
    return false;
}

/*
 * Translate a value with a table such as {off=0,ro=1,=2}. An entry without
 * '=' stands for itself, and one without a name is the default.
 */
static char *lookup(const char *table, const char *value)
{
    g_autofree char *inner = g_strndup(table + 1, strcspn(table + 1, "}"));
    g_autofree char *fallback = NULL;
    g_autoptr(GString) key = g_string_new(NULL);
    g_autoptr(GString) result = g_string_new(NULL);
    const char *p = inner;

    while (*p) {
        GString *part = key;
        bool has_result = false;
        char quote = 0;

        g_string_truncate(key, 0);
        g_string_truncate(result, 0);
        for (; *p && (quote || *p != ','); p++) {
            if (quote ? *p == quote : *p == '\'' || *p == '"') {
                quote = quote ? 0 : *p;
            } else if (!quote && *p == '=' && !has_result) {
                has_result = true;
                part = result;
            } else {
                g_string_append_c(part, *p);
            }
        }
        if (*p == ',') {
            p++;
        }

        if (has_result && !key->len) {
            g_free(fallback);
            fallback = g_strdup(result->str);
        } else if (g_str_equal(key->str, value)) {
            return g_strdup(has_result ? result->str : key->str);
        }
    }
    return g_steal_pointer(&fallback);
}

static bool set_prop(void *fdt, int node, const char *name, const void *data,
                     int len, Error **errp)
{
    int ret = fdt_setprop(fdt, node, name, data, len);

    if (ret < 0) {
        error_setg(errp, "cannot set '%s': %s", name, fdt_strerror(ret));
    }
    return ret >= 0;
}

/* Replace size bytes at an offset, and make the property longer if needed */
static bool set_int(void *fdt, int node, const char *name, unsigned offset,
                    int size, uint64_t value, Error **errp)
{
    g_autofree uint8_t *data = NULL;
    int len = 0;
    const void *old = fdt_getprop(fdt, node, name, &len);

    if (offset > MAX_PROP_SIZE - size) {
        error_setg(errp, "offset %u in '%s' is too large", offset, name);
        return false;
    }
    if (!old) {
        len = 0;
    }
    data = g_malloc0(MAX(len, (int)offset + size));
    if (old) {
        memcpy(data, old, len);
    }
    stn_be_p(data + offset, size, value);
    return set_prop(fdt, node, name, data, MAX(len, (int)offset + size), errp);
}

/* Apply one <&label>,"spec" pair of an override */
static bool apply_target(void *fdt, int node, const char *spec,
                         const char *value, Error **errp)
{
    size_t name_len = strcspn(spec, ":;.#?![{=");
    g_autofree char *name = g_strndup(spec, name_len);
    g_autofree char *mapped = NULL;
    const char *p = spec + name_len;
    char type = strchr(":;.#?![", *p) && *p ? *p++ : 0;
    unsigned long offset = 0;
    uint64_t number;
    bool b;

    if (type && qemu_isdigit(*p)) {
        char *end;

        offset = strtoul(p, &end, 0);
        p = end;
    }
    if (*p == '=') {
        value = p + 1;
    } else if (*p == '{') {
        mapped = lookup(p, value);
        if (!mapped) {
            error_setg(errp, "value '%s' is not one of %s", value, p);
            return false;
        }
        value = mapped;
    } else if (*p) {
        error_setg(errp, "cannot handle the override '%s'", spec);
        return false;
    }

    switch (type) {
    case 0:
        if (g_str_equal(name, "status") && parse_bool(value, &b)) {
            value = b ? "okay" : "disabled";
        }
        return set_prop(fdt, node, name, value, strlen(value) + 1, errp);
    case '?':
    case '!':
        if (!parse_bool(value, &b)) {
            error_setg(errp, "'%s' is not a boolean", value);
            return false;
        }
        if (b == (type == '?')) {
            return set_prop(fdt, node, name, NULL, 0, errp);
        }
        fdt_delprop(fdt, node, name);
        return true;
    case '[':
        error_setg(errp, "byte strings ('%s') are not supported", spec);
        return false;
    default:
        if (!parse_int(value, &number)) {
            error_setg(errp, "'%s' is not a number", value);
            return false;
        }
        return set_int(fdt, node, name, offset,
                       type == ':' ? 4 : type == ';' ? 2 : type == '.' ? 1 : 8,
                       number, errp);
    }
}

/* Turn fragments on and off: "+1-2=3!4" */
static bool apply_fragments(void *fdt, const char *spec, const char *value,
                            Error **errp)
{
    bool b = false;

    if (strpbrk(spec, "=!") && !parse_bool(value, &b)) {
        error_setg(errp, "'%s' is not a boolean", value);
        return false;
    }
    while (*spec) {
        char op = *spec++, *end;
        unsigned long n = strtoul(spec, &end, 10);
        g_autofree char *at = g_strdup_printf("/fragment@%lu", n);
        g_autofree char *dash = g_strdup_printf("/fragment-%lu", n);
        bool on = op == '+' || (op == '=' && b) || (op == '!' && !b);
        int node = fdt_path_offset(fdt, at);

        if (node < 0) {
            node = fdt_path_offset(fdt, dash);
        }
        if (!strchr("+-=!", op) || end == spec || node < 0) {
            error_setg(errp, "cannot handle the fragment list '%c%s'", op,
                       spec);
            return false;
        }
        spec = end;

        node = fdt_subnode_offset(fdt, node, on ? "__dormant__"
                                                : "__overlay__");
        if (node >= 0) {
            fdt_set_name(fdt, node, on ? "__overlay__" : "__dormant__");
        }
    }
    return true;
}

static bool apply_param(void *fdt, const char *param, Error **errp)
{
    g_autofree char *name = g_strndup(param, strcspn(param, "="));
    const char *value = strchr(param, '=');
    int overrides = fdt_path_offset(fdt, "/__overrides__");
    g_autofree char *copy = NULL;
    const char *data = NULL;
    int len = 0;

    value = value ? value + 1 : "true";
    if (overrides >= 0) {
        data = fdt_getprop(fdt, overrides, name, &len);
    }
    if (!data) {
        g_autoptr(GString) known = g_string_new(NULL);
        int prop;

        if (overrides >= 0) {
            fdt_for_each_property_offset(prop, fdt, overrides) {
                const char *s;

                fdt_getprop_by_offset(fdt, prop, &s, NULL);
                if (!g_str_equal(s, "phandle")) {
                    g_string_append_printf(known, " %s", s);
                }
            }
        }
        error_setg(errp, "unknown parameter '%s'", name);
        error_append_hint(errp, "Known parameters:%s\n",
                          known->len ? known->str : " none");
        return false;
    }

    /* The tree moves in memory while it is changed */
    copy = g_memdup2(data, len);
    for (int pos = 0; pos < len;) {
        const char *spec = copy + pos + 4;
        uint32_t phandle;
        int node;

        if (len - pos < 5 || !memchr(spec, 0, len - pos - 4)) {
            error_setg(errp, "parameter '%s' is malformed", name);
            return false;
        }
        phandle = ldl_be_p(copy + pos);
        pos += 4 + strlen(spec) + 1;

        if (!phandle) {
            if (!apply_fragments(fdt, spec, value, errp)) {
                return false;
            }
            continue;
        }
        node = fdt_node_offset_by_phandle(fdt, phandle);
        if (node < 0) {
            error_setg(errp, "parameter '%s' refers to a node outside of the "
                       "overlay", name);
            return false;
        }
        if (!apply_target(fdt, node, spec, value, errp)) {
            error_prepend(errp, "parameter '%s': ", name);
            return false;
        }
    }
    return true;
}

/* Returns the new tree; the old one is gone in any case */
static void *apply_overlay(void *fdt, const char *arg, const char *dtb,
                           Error **errp)
{
    ERRP_GUARD();
    g_auto(GStrv) args = split_args(arg);
    g_autofree char *path = find_overlay(args[0], dtb);
    g_autofree char *raw = NULL;
    g_autofree void *overlay = NULL;
    g_autoptr(GError) err = NULL;
    gsize size;
    int ret, new_size;

    if (!path) {
        error_setg(errp, "file not found");
        goto fail;
    }
    if (!g_file_get_contents(path, &raw, &size, &err)) {
        error_setg(errp, "%s", err->message);
        goto fail;
    }
    if (size < sizeof(struct fdt_header) || fdt_check_header(raw) ||
        fdt_totalsize(raw) > size) {
        error_setg(errp, "%s is not a compiled overlay", path);
        goto fail;
    }

    overlay = g_malloc0(size + EXTRA_SPACE);
    ret = fdt_open_into(raw, overlay, size + EXTRA_SPACE);
    if (ret < 0) {
        error_setg(errp, "%s", fdt_strerror(ret));
        goto fail;
    }
    for (int i = 1; args[i]; i++) {
        if (*args[i] && !apply_param(overlay, args[i], errp)) {
            goto fail;
        }
    }

    new_size = fdt_totalsize(fdt) + fdt_totalsize(overlay);
    fdt = g_realloc(fdt, new_size);
    ret = fdt_open_into(fdt, fdt, new_size);
    if (ret >= 0) {
        ret = fdt_overlay_apply(fdt, overlay);
    }
    if (ret < 0) {
        error_setg(errp, "cannot merge: %s", fdt_strerror(ret));
        goto fail;
    }
    return fdt;

fail:
    error_prepend(errp, "-dtoverlay %s: ", args[0]);
    g_free(fdt);
    return NULL;
}

void *device_tree_apply_overlays(void *fdt, const char *dtb, Error **errp)
{
    for (guint i = 0; fdt && overlays && i < overlays->len; i++) {
        fdt = apply_overlay(fdt, g_ptr_array_index(overlays, i), dtb, errp);
    }
    return fdt;
}

bool device_tree_has_overlays(void)
{
    return overlays;
}
