// Tiny CMOS setup: edit the coreboot CMOS options described by the CBFS
// file cmos_layout.bin (nvramtool -L output), grouped by etc/cmos-menu.
//
// This file may be distributed under the terms of the GNU LGPLv3 license.

#include "bregs.h" // struct bregs
#include "config.h" // CONFIG_CMOS_SETUP
#include "hw/pci.h" // pci_reboot
#include "hw/ps2port.h" // i8042_reboot
#include "hw/rtc.h" // rtc_read
#include "malloc.h" // malloc_tmp
#include "output.h" // printf
#include "romfile.h" // romfile_loadfile
#include "stacks.h" // call16_int
#include "string.h" // memset
#include "util.h" // get_keystroke
#include "x86.h" // hlt

// Option table records (coreboot_tables.h), as u32 arrays:
//  0xc9 entry:    tag size bit length config config_id name[]
//  0xca enum:     tag size config_id value text[]
//  0xcc checksum: tag size range_start range_end location type
#define TAG_ENTRY 0xc9
#define TAG_ENUM  0xca
#define TAG_CKSUM 0xcc

#define MAXLINES 64
#define ROWS 20

struct cm_line {
    u32 *e;     // option entry, or NULL for a section title
    char *t;    // section title
};

static u32 *CmFirst, *CmEnd;
static int CkStart, CkEnd, CkLoc, CkOk;

#define NEXTREC(r) ((u32*)((u8*)(r) + (r)[1]))

// Bytes SeaBIOS or the RTC own, outside the standard bank, or the checksum.
static int
cm_protected_byte(int b)
{
    return b < 0x30 || b == 0x32 || b >= 0x80 || b == CkLoc || b == CkLoc + 1;
}

static void *
cm_load_table(void)
{
    int size;
    u32 *t = romfile_loadfile("cmos_layout.bin", &size);
    if (!t)
        return NULL;
    if (size < 12 || t[0] != 0xc8 || t[2] < 12 || t[2] >= t[1] || t[1] > size)
        goto fail;
    u8 *end = (u8*)t + t[1];
    u32 *r = (u32*)((u8*)t + t[2]);
    CmFirst = r;
    CkLoc = -2;
    CkOk = 0;
    while ((u8*)r + 8 <= end) {
        u32 sz = r[1], tag = r[0];
        if (sz < 8 || sz > end - (u8*)r)
            goto fail;
        if (tag == TAG_ENTRY || tag == TAG_ENUM) {
            if (sz < (tag == TAG_ENTRY ? 28 : 20))
                goto fail;
            ((u8*)r)[sz - 1] = 0;
        }
        if (tag == TAG_CKSUM) {
            if (sz < 24)
                goto fail;
            if (r[4] < 1024) {
                CkLoc = r[4] / 8;
                CkStart = r[2] / 8;
                CkEnd = r[3] / 8;
                CkOk = (r[5] == 1 && !(r[2] % 8) && r[3] % 8 == 7
                        && !(r[4] % 8) && r[2] <= r[3] && r[3] < 1024
                        && CkStart >= 0x0e && CkLoc + 1 < 0x80
                        && CkLoc >= 0x30 && CkLoc != 0x32 && CkLoc != 0x31);
            }
        }
        r = NEXTREC(r);
    }
    CmEnd = r;
    return t;
fail:
    free(t);
    return NULL;
}

static int
cm_visible(u32 *e)
{
    if (e[0] != TAG_ENTRY || (e[4] != 'e' && e[4] != 'h')
        || !e[3] || e[3] > 32 || e[2] >= 1024 || e[2] + e[3] > 1024)
        return 0;
    int b;
    for (b = e[2] / 8; b <= (e[2] + e[3] - 1) / 8; b++)
        if (cm_protected_byte(b))
            return 0;
    return 1;
}

// Field access on a CMOS image, LSB first (coreboot's bit order).
static u32
cm_get_field(u8 *cm, u32 *e)
{
    u32 v = 0;
    int i;
    for (i = e[3] - 1; i >= 0; i--) {
        u32 bit = e[2] + i;
        v = (v << 1) | ((cm[bit / 8] >> (bit % 8)) & 1);
    }
    return v;
}

static void
cm_set_field(u8 *cm, u32 *e, u32 v)
{
    u32 i;
    for (i = 0; i < e[3]; i++, v >>= 1) {
        u32 bit = e[2] + i;
        u8 m = 1 << (bit % 8);
        if (v & 1)
            cm[bit / 8] |= m;
        else
            cm[bit / 8] &= ~m;
    }
}

static char *
cm_enum_text(u32 id, u32 v)
{
    u32 *r;
    for (r = CmFirst; r < CmEnd; r = NEXTREC(r))
        if (r[0] == TAG_ENUM && r[2] == id && r[3] == v)
            return (char*)&r[4];
    return NULL;
}

// Next (dir 1) or previous (dir -1) value, wrapping.
static u32
cm_step(u32 *e, u32 v, int dir)
{
    if (e[4] == 'h')
        return (v + dir) & ((2u << (e[3] - 1)) - 1);
    u32 *r, *first = NULL, *last = NULL, *prev = NULL, *cur = NULL, *next = NULL;
    for (r = CmFirst; r < CmEnd; r = NEXTREC(r)) {
        if (r[0] != TAG_ENUM || r[2] != e[5])
            continue;
        if (!first)
            first = r;
        if (cur && !next)
            next = r;
        if (!cur && r[3] == v) {
            cur = r;
            prev = last;
        }
        last = r;
    }
    if (!first)
        return v;
    if (dir > 0)
        r = cur ? (next ?: first) : first;
    else
        r = cur ? (prev ?: last) : last;
    return r[3];
}

static int
cm_checksum_bad(void)
{
    if (!CkOk)
        return 0;
    u16 sum = 0;
    int b;
    for (b = CkStart; b <= CkEnd; b++)
        sum += rtc_read(b);
    return sum != ((rtc_read(CkLoc) << 8) | rtc_read(CkLoc + 1));
}

static void
cm_int10(u16 ax, u16 bx, u16 dx)
{
    struct bregs br;
    memset(&br, 0, sizeof(br));
    br.flags = F_IF;
    br.ax = ax;
    br.bx = bx;
    br.dx = dx;
    call16_int(0x10, &br);
}

static void
cm_cls(void)
{
    cm_int10(0x0600, 0x0700, 0x184f);  // scroll the whole 80x25 window
    cm_int10(0x0200, 0, 0);            // cursor home
}

static void
cm_draw(u8 *cm, struct cm_line *ln, int n, int sel, int bad)
{
    cm_cls();
    if (bad)
        printf("CMOS bad\n");
    int i = sel >= ROWS ? sel - (ROWS - 1) : 0, end = i + ROWS;
    for (; i < n && i < end; i++) {
        u32 *e = ln[i].e;
        if (!e) {
            printf("%s\n", ln[i].t);
            continue;
        }
        printf("%c %s: ", i == sel ? '>' : ' ', (char*)&e[6]);
        u32 v = cm_get_field(cm, e);
        char *t = cm_enum_text(e[5], v);
        if (e[4] == 'h')
            printf("0x%x\n", v);
        else if (t)
            printf("%s\n", t);
        else
            printf("?%u\n", v);
    }
    printf("\nF9 default  F10 save  ESC exit");
}

static int
cm_listed(struct cm_line *ln, int n, u32 *e)
{
    while (n--)
        if (ln[n].e == e)
            return 1;
    return 0;
}

static void
cm_read_cmos(u8 *cm)
{
    int b;
    for (b = 0x30; b < 0x80; b++)
        cm[b] = rtc_read(b);
}

// Values of the named enum/hex options (-1 when an option is missing).
// Returns 0, with no values, when the table or its checksum is not valid.
int
cmos_option_values(const char * const *names, int *vals, int n)
{
    if (!CONFIG_CMOS_SETUP)
        return 0;
    u32 *tab = cm_load_table(), *r;
    int ok = tab && CkOk && !cm_checksum_bad(), i;
    u8 cm[0x80];
    if (ok)
        cm_read_cmos(cm);
    for (i = 0; ok && i < n; i++) {
        vals[i] = -1;
        for (r = CmFirst; r < CmEnd; r = NEXTREC(r))
            if (cm_visible(r) && !strcmp((char*)&r[6], names[i]))
                vals[i] = cm_get_field(cm, r);
    }
    free(tab);
    return ok;
}

// Value of one enum/hex option, or def without a valid option table or
// when the option is missing.
int
cmos_option(const char *name, int def)
{
    int v;
    if (!cmos_option_values(&name, &v, 1) || v < 0)
        return def;
    return v;
}

// coreboot's start counter (option reboot_counter, CMOS_OPTION_FAILSAFE):
// coreboot counts every start early in romstage and, after a few starts
// in a row that did not get here, loads the default options. Called when
// the boot menu prompt shows (or before booting without a prompt), so a
// video BIOS, keyboard or SeaBIOS failure counts as a failed start. The
// counter lies outside the option checksum, which stays unchanged.
void
cmos_boot_successful(void)
{
    if (!CONFIG_CMOS_SETUP)
        return;
    u32 *tab = cm_load_table(), *r;
    if (!tab)
        return;
    for (r = CmFirst; r < CmEnd; r = NEXTREC(r)) {
        if (!cm_visible(r) || strcmp((char*)&r[6], "reboot_counter"))
            continue;
        int first = r[2] / 8, last = (r[2] + r[3] - 1) / 8, b;
        if (CkLoc >= 0 && first <= CkEnd && last >= CkStart)
            break;
        u8 cm[0x80];
        cm_read_cmos(cm);
        if (!cm_get_field(cm, r))
            break;
        cm_set_field(cm, r, 0);
        for (b = first; b <= last; b++)
            rtc_write(b, cm[b]);
        break;
    }
    free(tab);
}

int
cmos_setup_available(void)
{
    return CONFIG_CMOS_SETUP && romfile_find("cmos_layout.bin");
}

// Returns 0 when there is no usable option table, 1 after ESC.
// F10 does not return: it saves and resets the machine.
int
cmos_setup(void)
{
    if (!CONFIG_CMOS_SETUP)
        return 0;
    u32 *tab = cm_load_table();
    struct cm_line *ln = malloc_tmp(MAXLINES * sizeof(*ln));
    char *menu = romfile_loadfile("etc/cmos-menu", NULL), *p = menu;
    int n = 0, sel = -1, ret = 0, i;
    u32 *r;
    if (!tab || !ln)
        goto out;

    // Lines from etc/cmos-menu (":Title" or an option name), then the
    // options it does not list.
    while (p && *p && n < MAXLINES) {
        char *s = p;
        while (*p && *p != '\n')
            p++;
        if (*p)
            *p++ = 0;
        ln[n].e = NULL;
        ln[n].t = s + 1;
        if (*s == ':') {
            n++;
            continue;
        }
        for (r = CmFirst; r < CmEnd; r = NEXTREC(r))
            if (cm_visible(r) && !strcmp((char*)&r[6], s) && !cm_listed(ln, n, r)) {
                ln[n++].e = r;
                break;
            }
    }
    for (r = CmFirst; r < CmEnd && n < MAXLINES; r = NEXTREC(r))
        if (cm_visible(r) && !cm_listed(ln, n, r))
            ln[n++].e = r;
    for (i = n - 1; i >= 0; i--)
        if (ln[i].e)
            sel = i;
    if (sel < 0)
        goto out;

    u8 cm[0x80];
    cm_read_cmos(cm);
    int bad = cm_checksum_bad();
    while (get_keystroke(0) >= 0)
        ;
    for (;;) {
        cm_draw(cm, ln, n, sel, bad);
        int sc;
        u32 *e = ln[sel].e;
    nokey:
        sc = get_keystroke(1000);
        switch (sc) {
        default:
            goto nokey;
        case 0x01: // ESC
            cm_cls();
            ret = 1;
            goto out;
        case 0x48: // Up
        case 0x50: // Down
            for (i = sel; i >= 0 && i < n; ) {
                i += sc == 0x48 ? -1 : 1;
                if (i >= 0 && i < n && ln[i].e) {
                    sel = i;
                    break;
                }
            }
            break;
        case 0x4d: // Right
        case 0x39: // Space
        case 0x4b: // Left
            cm_set_field(cm, e, cm_step(e, cm_get_field(cm, e), sc == 0x4b ? -1 : 1));
            break;
        case 0x43: { // F9: defaults from cmos.default into the screen copy
            int dsize;
            u8 *def = romfile_loadfile("cmos.default", &dsize);
            if (def && dsize >= 0x80)
                for (i = 0; i < n; i++)
                    if (ln[i].e)
                        cm_set_field(cm, ln[i].e, cm_get_field(def, ln[i].e));
            free(def);
            break;
        }
        case 0x44: { // F10: write changed bytes, checksum, hard reset
            if (!CkOk)
                break;
            int b, fail = 0;
            u16 sum = 0;
            for (b = 0x30; b < 0x80; b++)
                if (!cm_protected_byte(b) && cm[b] != rtc_read(b)) {
                    rtc_write(b, cm[b]);
                    fail |= cm[b] != rtc_read(b);
                }
            for (b = CkStart; b <= CkEnd; b++)
                sum += rtc_read(b);
            rtc_write(CkLoc, sum >> 8);
            rtc_write(CkLoc + 1, sum);
            if (fail || cm_checksum_bad()) {
                // Show what the CMOS really holds.
                cm_read_cmos(cm);
                bad = 1;
                break;
            }
            pci_reboot();
            i8042_reboot();
            for (;;)
                hlt();
        }
        }
    }
out:
    free(menu);
    free(ln);
    free(tab);
    return ret;
}
