// PNP BIOS calls
//
// Copyright (C) 2008  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU LGPLv3 license.

#include "config.h" // BUILD_BIOS_ADDR
#include "e820map.h" // e820_list
#include "farptr.h" // SET_FARVAR
#include "malloc.h" // malloc_low
#include "output.h" // dprintf
#include "std/pnpbios.h" // PNP_SIGNATURE
#include "string.h" // checksum
#include "util.h" // pnp_init

extern struct pnpheader PNPHEADER;
extern char pnp_string[];

#if CONFIG_PNPBIOS
struct pnpheader PNPHEADER __aligned(16) VARFSEG = {
    .signature = PNP_SIGNATURE,
    .version = 0x10,
    .length = sizeof(PNPHEADER),
    .real_cs = SEG_BIOS,
    .prot_base = BUILD_BIOS_ADDR,
    .real_ds = SEG_BIOS,
    .prot_database = BUILD_BIOS_ADDR,
};
#else
// We need a copy of this string in the 0xf000 segment, but we are not
// actually a PnP BIOS, so make sure it is *not* aligned, so OSes will
// not see it if they scan.
char pnp_string[] __aligned(2) VARFSEG = " $PnP";
#endif

// BBS - Get Version and Installation Check
static u16
handle_pnp60(u16 *args)
{
    u16 version_ptr = args[1];
    u16 version_seg = args[2];
    SET_FARVAR(version_seg, *(u16*)(version_ptr+0), 0x0101);
    return 0;
}

static u16
handle_pnpXX(u16 *args)
{
    return FUNCTION_NOT_SUPPORTED;
}

/****************************************************************
 * System device nodes
 ****************************************************************/

// The device nodes live in low memory, reached through the data segment
// (real mode) or selector (16-bit protected mode) the caller passes as its
// last argument (real_ds / prot_database in the header). Layout from
// offset 0: u8 node count, u16 largest node size, then the nodes in the
// PnP BIOS 1.0a format (u16 size, u8 handle, ...), handles 0..count-1.
#define PNPDATA_COUNT   0
#define PNPDATA_MAXSIZE 1
#define PNPDATA_NODES   3

static u8
pnpdata_readb(u16 sel, u16 off)
{
    return GET_FARVAR(sel, *(u8*)(u32)off);
}

static u16
pnpdata_readw(u16 sel, u16 off)
{
    return pnpdata_readb(sel, off) | (pnpdata_readb(sel, off + 1) << 8);
}

// Function 00h: Get Number of System Device Nodes.
// Args: far u8 *NumNodes, far u16 *NodeSize, u16 BiosSelector.
static u16
handle_pnp00(u16 *args)
{
    u16 sel = args[5];
    SET_FARVAR(args[2], *(u8*)(u32)args[1]
               , pnpdata_readb(sel, PNPDATA_COUNT));
    SET_FARVAR(args[4], *(u16*)(u32)args[3]
               , pnpdata_readw(sel, PNPDATA_MAXSIZE));
    return PNP_SUCCESS;
}

// Function 01h: Get System Device Node.
// Args: far u8 *Node (in: handle, out: next handle or 0xff), far
// devNodeBuffer, u16 Control (current or next boot: the same here, the
// devices are static), u16 BiosSelector.
static u16
handle_pnp01(u16 *args)
{
    u16 sel = args[6];
    u8 handle = GET_FARVAR(args[2], *(u8*)(u32)args[1]);
    u8 count = pnpdata_readb(sel, PNPDATA_COUNT);
    if (handle >= count)
        return PNP_INVALID_HANDLE;
    u16 off = PNPDATA_NODES;
    int i;
    for (i = 0; i < handle; i++)
        off += pnpdata_readw(sel, off);
    u16 size = pnpdata_readw(sel, off);
    for (i = 0; i < size; i++)
        SET_FARVAR(args[4], *(u8*)(u32)(args[3] + i)
                   , pnpdata_readb(sel, off + i));
    SET_FARVAR(args[2], *(u8*)(u32)args[1]
               , handle + 1 < count ? handle + 1 : 0xff);
    return PNP_SUCCESS;
}

u16 VISIBLE16
handle_pnp(u16 *args)
{
    if (! CONFIG_PNPBIOS)
        return FUNCTION_NOT_SUPPORTED;

    u16 arg1 = args[0];
    dprintf(DEBUG_HDL_pnp, "pnp call arg1=%x\n", arg1);

    switch (arg1) {
    case 0x00: return handle_pnp00(args);
    case 0x01: return handle_pnp01(args);
    case 0x60: return handle_pnp60(args);
    default:   return handle_pnpXX(args);
    }
}

u16
get_pnp_offset(void)
{
    if (! CONFIG_PNPBIOS)
        return (u32)pnp_string + 1 - BUILD_BIOS_ADDR;
    return (u32)&PNPHEADER - BUILD_BIOS_ADDR;
}

// romlayout.S
extern void entry_pnp_real(void);
extern void entry_pnp_prot(void);

// System board memory node (PNP0C01) from the e820 RAM ranges below 4 GiB:
// a 32-bit fixed memory descriptor per range. Returns its size.
#define PNP_MAXRAM 8
static int
pnp_build_ram_node(u8 *p)
{
    static const u8 head[] = {
        0, 0, 0,                    // size, handle (filled in later)
        0x41, 0xd0, 0x0c, 0x01,     // PNP0C01 system board
        0x05, 0x00, 0x00,           // type: memory, RAM
        0x03, 0x00,                 // cannot be disabled or configured
    };
    int n = sizeof(head), i, ranges = 0;
    memcpy(p, head, n);
    for (i = 0; i < e820_count && ranges < PNP_MAXRAM; i++) {
        struct e820entry *e = &e820_list[i];
        if (e->type != E820_RAM || e->start >= 0x100000000ULL)
            continue;
        u64 end = e->start + e->size;
        if (end > 0x100000000ULL)
            end = 0x100000000ULL;
        u32 base = e->start, len = end - e->start;
        u8 *d = &p[n];
        d[0] = 0x86; d[1] = 0x09; d[2] = 0x00; d[3] = 0x01; // RW memory
        memcpy(&d[4], &base, 4);
        memcpy(&d[8], &len, 4);
        n += 12;
        ranges++;
    }
    // End tags: allocated resources, possible resources, compatible IDs.
    for (i = 0; i < 3; i++) {
        p[n++] = 0x79;
        p[n++] = 0x00;
    }
    p[0] = n;
    p[1] = n >> 8;
    return n;
}

// Build the device node data: the board's nodes (concatenated PnP BIOS 1.0a
// nodes), then the system memory node. The board's nodes come from the
// CBMEM entry "PNPB" that coreboot builds at boot from the devices it set
// up.
#define CBMEM_ID_PNPBIOS 0x504e5042

static void
pnp_build_nodes(void)
{
    u32 cbsize = 0;
    u8 *cbnodes = coreboot_cbmem_entry(CBMEM_ID_PNPBIOS, &cbsize);
    int fsize = 0;
    if (cbnodes && cbsize < 0x4000)
        fsize = cbsize;
    int ramsize = 12 + 12 * PNP_MAXRAM + 6;
    u8 *data = malloc_low(PNPDATA_NODES + fsize + ramsize);
    if (!data) {
        warn_noalloc();
        return;
    }
    if (fsize)
        memcpy(&data[PNPDATA_NODES], cbnodes, fsize);
    dprintf(1, "PnP BIOS: board nodes from coreboot CBMEM (%d bytes)\n"
            , fsize);
    int len = fsize;
    len += pnp_build_ram_node(&data[PNPDATA_NODES + len]);

    // Number the nodes 0..n-1 and find the largest.
    int off = 0, count = 0, maxsize = 0;
    while (off + 12 <= len) {
        u8 *node = &data[PNPDATA_NODES + off];
        int size = node[0] | (node[1] << 8);
        if (size < 12 || off + size > len) {
            dprintf(1, "pnp: bad device node at %d (size %d)\n", off, size);
            break;
        }
        node[2] = count++;
        if (size > maxsize)
            maxsize = size;
        off += size;
    }
    data[PNPDATA_COUNT] = count;
    data[PNPDATA_MAXSIZE] = maxsize;
    data[PNPDATA_MAXSIZE + 1] = maxsize >> 8;
    PNPHEADER.real_ds = (u32)data >> 4;
    PNPHEADER.prot_database = (u32)data;
    dprintf(1, "PnP BIOS: %d device nodes at %p (largest %d bytes)\n"
            , count, data, maxsize);
}

void
pnp_init(void)
{
    if (! CONFIG_PNPBIOS)
        return;

    dprintf(3, "init PNPBIOS table\n");

    pnp_build_nodes();
    PNPHEADER.real_ip = (u32)entry_pnp_real - BUILD_BIOS_ADDR;
    PNPHEADER.prot_ip = (u32)entry_pnp_prot - BUILD_BIOS_ADDR;
    PNPHEADER.checksum -= checksum(&PNPHEADER, sizeof(PNPHEADER));
}
