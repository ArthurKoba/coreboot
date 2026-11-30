/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/mmio.h>
#include <arch/romstage.h>
#include <console/console.h>
#include <device/dram/common.h>
#include <northbridge/intel/haswell_ep/early_fabric.h>
#include <northbridge/intel/haswell_ep/imc_smbus.h>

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
	unsigned int found = 0;

	printk(BIOS_INFO, "X99Z-V500 pre-memory initialization\n");
	const struct hswep_smbus_io io = {
		.ctx = hswep_imc0_config(),
		.read32 = imc_read32,
		.write32 = imc_write32,
	};
	if (!io.ctx) {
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
