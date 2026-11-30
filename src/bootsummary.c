// Compact hardware summary shown above the boot menu prompt.
//
// This file may be distributed under the terms of the GNU LGPLv3 license.
//
// Period BIOS style, one item per line, a 13 column label:
//
//   CPU          Pentium III 547 MHz         (text lines from coreboot;
//                                             MHz added here, see below)
//   Memory       256 MB SDRAM CL3-3-2
//   Keyboard     PS/2
//   Mouse        PS/2
//
//   IDE P.Master ST3160021A          160 GB
//   IDE S.Master CD-ROM DRIVE        CD-ROM
//
//   PCI 00:10.0  Network  8086:1229
//
// Every line is built in a bounded buffer and cut at 79 columns. Lines are
// capped so the banner and the prompt stay on a 25 row screen.

#include "config.h" // CONFIG_BOOT_SUMMARY
#include "hw/pci.h" // pci_bdf_to_bus
#include "hw/pci_ids.h" // PCI_CLASS_BRIDGE_ISA
#include "hw/pcidevice.h" // foreachpci
#include "hw/ps2port.h" // Ps2KbdFound
#include "hw/usb-hid.h" // usb_kbd_active
#include "malloc.h" // free
#include "output.h" // printf
#include "romfile.h" // romfile_loadfile
#include "string.h" // memcpy
#include "util.h" // boot_summary

// Rows the summary may use, blank lines included.
#define SUMMARY_ROWS    15
#define LABEL_WIDTH     13
#define LINE_MAX        79
#define MODEL_WIDTH     19

// Text lines from coreboot (CPU, memory): CBMEM entry "BSUM".
#define CBMEM_ID_BOOTSUMMARY 0x4253554d
#define CB_TEXT_MAX     256
#define CB_LINES_MAX    4

struct sumline {
    char buf[LINE_MAX + 1];
    int len;
};

// Append at most 'width' characters of 's' (to the end of 's' when width
// is 0), non-printable ones as '?', then pad with spaces to 'width'.
static void
lput(struct sumline *l, const char *s, int width)
{
    int n = 0;
    while (s && *s && (!width || n < width) && l->len < LINE_MAX) {
        char c = *s++;
        l->buf[l->len++] = (c >= 0x20 && c < 0x7f) ? c : '?';
        n++;
    }
    while (n < width && l->len < LINE_MAX) {
        l->buf[l->len++] = ' ';
        n++;
    }
    l->buf[l->len] = 0;
}

static void
lstart(struct sumline *l, const char *label)
{
    l->len = 0;
    l->buf[0] = 0;
    lput(l, label, LABEL_WIDTH);
}

static int Rows;

static void
lprint(struct sumline *l)
{
    // Drop trailing padding.
    while (l->len && l->buf[l->len - 1] == ' ')
        l->buf[--l->len] = 0;
    printf("%s\n", l->buf);
    Rows++;
}

// One blank line between sections, never two in a row.
static int NeedBlank;

static void
section(void)
{
    if (NeedBlank && Rows < SUMMARY_ROWS) {
        printf("\n");
        Rows++;
    }
    NeedBlank = 0;
}


/****************************************************************
 * IDE drives (recorded by hw/ata.c)
 ****************************************************************/

struct sumide {
    u8 present, atapi;
    u32 kib;                    // ATA: capacity in KiB
    char model[MODEL_WIDTH + 1];
};
static struct sumide SumIde[4];

void
boot_summary_ide(int chan, int slave, const char *model, u64 sectors
                 , int atapi)
{
    if (!CONFIG_BOOT_SUMMARY || chan < 0 || chan > 1)
        return;
    struct sumide *d = &SumIde[chan * 2 + !!slave];
    if (d->present)
        return;                 // a second controller: keep the first
    d->present = 1;
    d->atapi = atapi;
    u64 kib = sectors >> 1;
    d->kib = kib > 0xffffffff ? 0xffffffff : kib;
    int i;
    for (i = 0; i < MODEL_WIDTH && model[i]; i++)
        d->model[i] = model[i];
    d->model[i] = 0;
}

static void
summary_ide(void)
{
    static const char * const labels[] = {
        "IDE P.Master", "IDE P.Slave", "IDE S.Master", "IDE S.Slave"
    };
    struct sumline l;
    char size[16];
    int i;
    for (i = 0; i < ARRAY_SIZE(SumIde) && Rows < SUMMARY_ROWS; i++) {
        struct sumide *d = &SumIde[i];
        if (!d->present)
            continue;
        section();
        lstart(&l, labels[i]);
        lput(&l, d->model, MODEL_WIDTH);
        lput(&l, " ", 1);
        if (d->atapi == 1)
            lput(&l, "CD-ROM", 0);
        else if (d->atapi)
            lput(&l, "ATAPI", 0);
        else {
            // Decimal units, as on the drive label.
            u32 gb = d->kib / 976563, mb = d->kib / 977;
            if (gb >= 10)
                snprintf(size, sizeof(size), "%u GB", gb);
            else if (mb >= 1000)
                snprintf(size, sizeof(size), "%u.%u GB", mb / 1000
                         , (mb % 1000) / 100);
            else
                snprintf(size, sizeof(size), "%u MB", mb);
            lput(&l, size, 0);
        }
        lprint(&l);
    }
}


/****************************************************************
 * PCI devices
 ****************************************************************/

static const char *
pci_class_name(u16 class)
{
    switch (class) {
    case 0x0100: return "SCSI";
    case 0x0101: return "IDE";
    case 0x0104: return "RAID";
    case 0x0200: return "Network";
    case 0x0300: return "VGA";
    case 0x0400: return "Video";
    case 0x0401: return "Audio";
    case 0x0700: return "Serial";
    case 0x0701: return "Parallel";
    case 0x0703: return "Modem";
    case 0x0c00: return "FireWire";
    case 0x0c03: return "USB";
    case 0x0c05: return "SMBus";
    }
    switch (class >> 8) {
    case 0x01: return "Storage";
    case 0x02: return "Network";
    case 0x03: return "Display";
    case 0x04: return "Media";
    case 0x07: return "Comm";
    case 0x09: return "Input";
    case 0x0c: return "Serial";
    }
    return "Other";
}

// Onboard chipset functions are left out: bridges (host, AGP, ISA) and
// the other functions of the south bridge (the device of the ISA bridge).
static int
pci_listed(struct pci_device *pci)
{
    if ((pci->class >> 8) == PCI_BASE_CLASS_BRIDGE)
        return 0;
    struct pci_device *p;
    foreachpci(p) {
        if (p->class == PCI_CLASS_BRIDGE_ISA
            && pci_bdf_to_bus(p->bdf) == pci_bdf_to_bus(pci->bdf)
            && pci_bdf_to_dev(p->bdf) == pci_bdf_to_dev(pci->bdf))
            return 0;
    }
    return 1;
}

static void
summary_pci(void)
{
    struct pci_device *pci;
    struct sumline l;
    char tmp[16];
    int total = 0, shown = 0;
    foreachpci(pci) {
        if (pci_listed(pci))
            total++;
    }
    if (!total)
        return;
    section();
    foreachpci(pci) {
        if (!pci_listed(pci))
            continue;
        int left = SUMMARY_ROWS - Rows;
        if (left <= 0 || (left == 1 && total - shown > 1))
            break;
        snprintf(tmp, sizeof(tmp), "PCI %02x:%02x.%x"
                 , pci_bdf_to_bus(pci->bdf), pci_bdf_to_dev(pci->bdf)
                 , pci_bdf_to_fn(pci->bdf));
        lstart(&l, tmp);
        lput(&l, pci_class_name(pci->class), 9);
        snprintf(tmp, sizeof(tmp), "%04x:%04x", pci->vendor, pci->device);
        lput(&l, tmp, 0);
        lprint(&l);
        shown++;
    }
    if (shown < total && Rows < SUMMARY_ROWS) {
        lstart(&l, "PCI ...");
        snprintf(tmp, sizeof(tmp), "+%d more", total - shown);
        lput(&l, tmp, 0);
        lprint(&l);
    }
}


/****************************************************************
 * Summary
 ****************************************************************/

// Text from the firmware: CBMEM "BSUM" (coreboot) or, without it, the
// file etc/boot-summary. Printable lines only, each cut at 79 columns.
static void
summary_firmware_text(void)
{
    u32 size = 0;
    char *text = coreboot_cbmem_entry(CBMEM_ID_BOOTSUMMARY, &size);
    char *file = NULL;
    if (!text) {
        int fsize = 0;
        text = file = romfile_loadfile("etc/boot-summary", &fsize);
        size = fsize > 0 ? fsize : 0;
    }
    if (!text)
        return;
    if (size > CB_TEXT_MAX)
        size = CB_TEXT_MAX;
    struct sumline l;
    int lines = 0;
    u32 i = 0;
    while (i < size && text[i] && lines < CB_LINES_MAX) {
        l.len = 0;
        while (i < size && text[i] && text[i] != '\n') {
            char c = text[i++];
            if (l.len < LINE_MAX)
                l.buf[l.len++] = (c >= 0x20 && c < 0x7f) ? c : '?';
        }
        l.buf[l.len] = 0;
        if (i < size && text[i] == '\n')
            i++;
        // The CPU line gets the clock SeaBIOS measured (one measurement,
        // one rounding: the same MHz as the "CPU Mhz" debug line).
        if (!memcmp(l.buf, "CPU ", 4) && cpu_mhz()) {
            char mhz[16];
            snprintf(mhz, sizeof(mhz), " %u MHz", cpu_mhz());
            lput(&l, mhz, 0);
        }
        lprint(&l);
        lines++;
    }
    free(file);
    NeedBlank = 1;
}

void
boot_summary(void)
{
    if (!CONFIG_BOOT_SUMMARY)
        return;
    Rows = NeedBlank = 0;
    printf("\n");
    Rows++;

    summary_firmware_text();

    struct sumline l;
    int ps2kbd = CONFIG_PS2PORT && Ps2KbdFound;
    int usbkbd = CONFIG_USB_KEYBOARD && usb_kbd_active();
    lstart(&l, "Keyboard");
    lput(&l, ps2kbd ? (usbkbd ? "PS/2, USB" : "PS/2")
         : (usbkbd ? "USB" : "none"), 0);
    lprint(&l);

    // Ps2MouseFound: 1 = answered, 2 = off in the CMOS setup.
    int ps2mouse = CONFIG_PS2PORT ? Ps2MouseFound : 0;
    int usbmouse = CONFIG_USB_MOUSE && usb_mouse_active();
    lstart(&l, "Mouse");
    lput(&l, ps2mouse == 2 ? "off (setup)"
         : ps2mouse ? (usbmouse ? "PS/2, USB" : "PS/2")
         : (usbmouse ? "USB" : "none"), 0);
    lprint(&l);
    NeedBlank = 1;

    summary_ide();
    NeedBlank = 1;
    summary_pci();
}
