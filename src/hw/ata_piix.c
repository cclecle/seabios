// Intel PIIX4 (82371AB) IDE: transfer modes for the operating system.
//
// An OS that keeps the BIOS setup (Windows 9x ESDI_506 for one) uses the
// controller as left by the BIOS. The drive and the PIIX4 must therefore
// agree: both are programmed here from the drive's IDENTIFY data. Register
// layout: Intel 82371AB datasheet 5.1.10-5.1.13 and 5.2.2.
//
// This file may be distributed under the terms of the GNU LGPLv3 license.

#include "ata.h" // struct atadrive_s
#include "config.h" // CONFIG_ATA_PIIX4
#include "output.h" // dprintf
#include "pci.h" // pci_config_readw
#include "pcidevice.h" // struct pci_device
#include "pci_ids.h" // PCI_DEVICE_ID_INTEL_82371AB
#include "pci_regs.h" // PCI_BASE_ADDRESS_4
#include "util.h" // cmos_option_values
#include "x86.h" // inb

#define PIIX4_IDETIM    0x40    // +2 for the secondary channel
#define PIIX4_SIDETIM   0x44
#define PIIX4_UDMACTL   0x48
#define PIIX4_UDMATIM   0x4a
#define PIIX4_MAX_UDMA  2       // Ultra DMA/33

#define IDETIM_TIME     0x01    // Fast timing bank (drive 0; << 4 for drive 1)
#define IDETIM_IE       0x02    // IORDY sample point enable
#define IDETIM_PPE      0x04    // Prefetch and posting
#define IDETIM_DTE      0x08    // Fast timing for DMA only
#define IDETIM_SITRE    0x4000  // Separate slave timing (SIDETIM)

#define BMISX_DMA_CAP0  0x20    // Bus master status: drive 0 DMA capable
#define BMISX_DMA_CAP1  0x40
#define BMISX_W1C       0x06    // Interrupt and error bits, write 1 to clear

// IORDY sample point / recovery time field values per PIO mode 0-4.
static const u8 piix4_pio_timing[5][2] = {
    { 0, 0 }, { 0, 0 }, { 1, 0 }, { 2, 1 }, { 2, 3 }
};
// Slowest PIO timing that satisfies multiword DMA modes 0-2.
static const u8 piix4_mwdma_pio[3] = { 0, 3, 4 };

// CMOS options of the PIIX4 drives (coreboot option table), by drive
// number (channel * 2 + slave): ide_*_master/slave Disable hides a drive
// from the BIOS; ide_*_mode limits its transfer mode.
enum { IDE_MODE_AUTO, IDE_MODE_PIO, IDE_MODE_MWDMA };
static u8 PiixDriveOff[4], PiixDriveMode[4];

void
piix4_read_options(void)
{
    if (!CONFIG_ATA_PIIX4)
        return;
    static const char * const names[8] = {
        "ide_pri_master", "ide_pri_slave", "ide_sec_master", "ide_sec_slave",
        "ide_pri_master_mode", "ide_pri_slave_mode",
        "ide_sec_master_mode", "ide_sec_slave_mode",
    };
    int v[8], i;
    if (!cmos_option_values(names, v, 8))
        return;
    for (i = 0; i < 4; i++) {
        PiixDriveOff[i] = v[i] == 1;
        PiixDriveMode[i] = v[4 + i] > 0 && v[4 + i] <= IDE_MODE_MWDMA
            ? v[4 + i] : IDE_MODE_AUTO;
    }
}

static int
is_piix4_ide(struct pci_device *pci)
{
    return pci && pci->vendor == PCI_VENDOR_ID_INTEL
        && pci->device == PCI_DEVICE_ID_INTEL_82371AB;
}

static int
ata_best_pio(u16 *buffer)
{
    if ((buffer[53] & 0x02) && (buffer[64] & 0x02))
        return 4;
    if ((buffer[53] & 0x02) && (buffer[64] & 0x01))
        return 3;
    int legacy = buffer[51] >> 8;
    return legacy > 2 ? 2 : legacy;
}

static int
ata_best_mwdma(u16 *buffer)
{
    int mode;
    for (mode = 2; mode >= 0; mode--)
        if (buffer[63] & (1 << mode))
            return mode;
    return -1;
}

static int
ata_best_udma(u16 *buffer)
{
    if (!(buffer[53] & 0x04))
        return -1;
    int mode;
    for (mode = PIIX4_MAX_UDMA; mode >= 0; mode--)
        if (buffer[88] & (1 << mode))
            return mode;
    return -1;
}

void
piix4_setup_drive(struct atadrive_s *adrive, u16 *buffer, int isatapi)
{
    if (!CONFIG_ATA_PIIX4)
        return;
    struct pci_device *pci = adrive->chan_gf->pci_tmp;
    if (!is_piix4_ide(pci))
        return;
    u16 bdf = pci->bdf;
    int chan = adrive->chan_gf->chanid, slave = adrive->slave;
    int devid = chan * 2 + slave;

    // PIO mode first: the fast timing bank depends on it.
    int pio = ata_best_pio(buffer);
    if (pio >= 2 && ata_set_xfer_mode(adrive, 0x08 | pio) < 0) {
        dprintf(1, "ata%d-%d: PIO %d refused, compatible timing\n"
                , adrive->chan_gf->ataid, slave, pio);
        pio = 0;
    }

    // DMA mode: only with CONFIG_ATA_PIIX4_DMA. Linux programs the PIIX4
    // itself, but the Windows 9x IDE driver (ESDI_506) does not: with DMA
    // enabled in Windows it relies on the BIOS having set the drive's
    // DMA mode and the PIIX4 timings, as PC BIOSes do, and corrupts data
    // otherwise. The BIOS itself still transfers in PIO.
    int udma = -1, mwdma = -1;
    int mode = PiixDriveMode[devid];
    if (CONFIG_ATA_PIIX4_DMA && mode != IDE_MODE_PIO) {
        if (mode != IDE_MODE_MWDMA)
            udma = ata_best_udma(buffer);
        if (udma >= 0 && ata_set_xfer_mode(adrive, 0x40 | udma) < 0)
            udma = -1;
        if (udma < 0) {
            mwdma = ata_best_mwdma(buffer);
            if (mwdma >= 0 && ata_set_xfer_mode(adrive, 0x20 | mwdma) < 0)
                mwdma = -1;
        }
    }

    // Fast timing bank: the PIO timing, or the multiword DMA timing (for
    // DMA only) when the drive's PIO mode is slower.
    int t = pio;
    u8 control = 0;
    if (mwdma >= 0 && piix4_mwdma_pio[mwdma] > pio) {
        t = piix4_mwdma_pio[mwdma];
        control |= IDETIM_DTE;
    }
    if (t >= 2)
        control |= IDETIM_TIME;
    if (t >= 3 || (buffer[49] & 0x0800))
        control |= IDETIM_IE;
    if (!isatapi)
        control |= IDETIM_PPE;
    u8 isp = piix4_pio_timing[t][0], rtc = piix4_pio_timing[t][1];

    u16 idetim = pci_config_readw(bdf, PIIX4_IDETIM + chan * 2);
    if (slave) {
        u8 sidetim = pci_config_readb(bdf, PIIX4_SIDETIM);
        idetim |= IDETIM_SITRE;
        idetim = (idetim & 0xff0f) | (control << 4);
        sidetim &= chan ? 0x0f : 0xf0;
        sidetim |= ((isp << 2) | rtc) << (chan ? 4 : 0);
        pci_config_writeb(bdf, PIIX4_SIDETIM, sidetim);
    } else {
        idetim = (idetim & 0xccf0) | control | (isp << 12) | (rtc << 8);
    }
    pci_config_writew(bdf, PIIX4_IDETIM + chan * 2, idetim);

    u8 udmactl = pci_config_readb(bdf, PIIX4_UDMACTL);
    u16 udmatim = pci_config_readw(bdf, PIIX4_UDMATIM);
    udmatim &= ~(3 << (devid * 4));
    if (udma >= 0) {
        udmactl |= 1 << devid;
        udmatim |= udma << (devid * 4);
    } else {
        udmactl &= ~(1 << devid);
    }
    pci_config_writeb(bdf, PIIX4_UDMACTL, udmactl);
    pci_config_writew(bdf, PIIX4_UDMATIM, udmatim);

    // Tell the OS whether this drive is set up for DMA.
    u32 bar = pci_config_readl(bdf, PCI_BASE_ADDRESS_4);
    if ((bar & PCI_BASE_ADDRESS_SPACE_IO) && (bar & PCI_BASE_ADDRESS_IO_MASK)) {
        u16 bmisx = (bar & PCI_BASE_ADDRESS_IO_MASK) + chan * 8 + 2;
        u8 cap = slave ? BMISX_DMA_CAP1 : BMISX_DMA_CAP0;
        u8 val = inb(bmisx) & ~BMISX_W1C;
        if (udma >= 0 || mwdma >= 0)
            val |= cap;
        else
            val &= ~cap;
        outb(val, bmisx);
    }

    dprintf(1, "ata%d-%d: PIIX4 PIO %d, %s %d (IDETIM %04x UDMACTL %02x)\n"
            , adrive->chan_gf->ataid, slave, pio
            , udma >= 0 ? "UDMA" : (mwdma >= 0 ? "MWDMA" : "no DMA")
            , udma >= 0 ? udma : mwdma, idetim, udmactl);
}

// A drive hidden by its CMOS option (ide_*_master/slave Disable).
int
piix4_drive_off(struct ata_channel_s *chan_gf, u8 slave)
{
    if (!CONFIG_ATA_PIIX4 || !is_piix4_ide(chan_gf->pci_tmp))
        return 0;
    return PiixDriveOff[chan_gf->chanid * 2 + slave];
}

// A channel whose decoding the firmware turned off (IDETIM bit 15, as
// coreboot leaves a channel disabled in its setup).
int
piix4_channel_off(struct pci_device *pci, int chan)
{
    if (!CONFIG_ATA_PIIX4 || !is_piix4_ide(pci))
        return 0;
    return !(pci_config_readw(pci->bdf, PIIX4_IDETIM + chan * 2) & 0x8000);
}
