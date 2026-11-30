/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/mmio.h>
#include <arch/pci_io_cfg.h>
#include <arch/romstage.h>
#include <console/console.h>
#include <device/dram/common.h>
#include <northbridge/intel/haswell_ep/imc_smbus.h>

#define IIO_DEV		PCI_DEV(0, 5, 0)
#define UBOX_DEV	PCI_DEV(0x3f, 16, 7)
#define SAD_DEV		PCI_DEV(0x3f, 15, 5)
#define IMC_DEV		PCI_DEV(0x3f, 19, 0)
#define ECAM_BASE	0x80000000u
#define IIO_CONFIG	(ECAM_BASE + 0x28000)
#define UBOX_CONFIG	(ECAM_BASE + 0x3f87000)
#define IMC_CONFIG	(ECAM_BASE + 0x3f98000)

static uint32_t read_config(pci_devfn_t dev, uint16_t reg)
{
	uint32_t saved = inl(PCI_IO_CONFIG_INDEX);
	uint32_t value = pci_io_read_config32(dev, reg);

	outl(saved, PCI_IO_CONFIG_INDEX);
	return value;
}

/*
 * Qualify the single-socket configuration before extended PCI access.
 * The routing register readbacks are prerequisites, not initialization.
 * Do not change the bus map or use ECAM on an unmatched configuration.
 */
static bool imc_config_available(void)
{
	uint32_t busno, decode;

	if (read_config(IIO_DEV, 0) != 0x2f288086 ||
	    read_config(UBOX_DEV, 0) != 0x2f1f8086 ||
	    read_config(SAD_DEV, 0) != 0x2ffd8086 ||
	    read_config(IMC_DEV, 0) != 0x2fa88086)
		return false;

	busno = read_config(UBOX_DEV, 0xd0);
	decode = read_config(UBOX_DEV, 0xdc);
	if (busno != 0x80003f00 || decode == UINT32_MAX || (decode & 7) != 1 ||
	    read_config(IIO_DEV, 0x90) != 0x80000000 ||
	    read_config(IIO_DEV, 0x98) != 0x8c000000 ||
	    read_config(SAD_DEV, 0xc0) != (ECAM_BASE | 1))
		return false;

	return read32((void *)IIO_CONFIG) == 0x2f288086 &&
		read32((void *)UBOX_CONFIG) == 0x2f1f8086 &&
		read32((void *)(UBOX_CONFIG + 0xd0)) == busno &&
		(read32((void *)(IIO_CONFIG + 0x108)) & 0x01ffffff) == 0x00013f00 &&
		read32((void *)IMC_CONFIG) == 0x2fa88086;
}

static uint32_t imc_read32(void *ctx, unsigned int reg)
{
	return read32((uint8_t *)ctx + reg);
}

static void imc_write32(void *ctx, unsigned int reg, uint32_t value)
{
	write32((uint8_t *)ctx + reg, value);
}

void mainboard_romstage_entry(void)
{
	const struct hswep_smbus_io io = {
		.ctx = (void *)IMC_CONFIG,
		.read32 = imc_read32,
		.write32 = imc_write32,
	};
	unsigned int found = 0;

	printk(BIOS_INFO, "X99Z-V500 pre-memory initialization\n");
	if (!imc_config_available()) {
		printk(BIOS_ERR, "Haswell-EP ECAM routing not qualified\n");
		return;
	}

	for (unsigned int seg = 0; seg < 2; seg++) {
		for (unsigned int sa = 0; sa < 8; sa++) {
			uint8_t spd[128];
			enum hswep_smbus_result result;

			result = hswep_smbus_read_spd_byte(&io, seg, sa, 2, &spd[2]);
			if (result == HSWEP_SMBUS_ERROR)
				continue;
			if (result != HSWEP_SMBUS_OK)
				return;
			if (spd[2] != 0x0c)
				continue;

			for (unsigned int i = 0; i < sizeof(spd); i++) {
				if (i == 2)
					continue;
				result = hswep_smbus_read_spd_byte(&io, seg, sa, i, &spd[i]);
				if (result != HSWEP_SMBUS_OK)
					break;
			}
			if (result == HSWEP_SMBUS_ERROR)
				continue;
			if (result != HSWEP_SMBUS_OK)
				return;

			if ((spd[0] & 0x70) != 0x20 ||
			    ddr_crc16(spd, 126) != ((uint16_t)spd[127] << 8 | spd[126]))
				continue;
			printk(BIOS_INFO, "SPD segment %u address %02x: DDR4 type %02x, CRC valid\n",
			       seg, 0x50 + sa, spd[3] & 15);
			found++;
		}
	}
	printk(BIOS_INFO, "SPD endpoints found: %u\n", found);
}
