/* SPDX-License-Identifier: GPL-2.0-only */

#include <acpi/acpi.h>
#include <arch/ioapic.h>
#include <device/device.h>
#include <device/pci.h>
#include <device/pci_ids.h>
#include <southbridge/intel/common/hpet.h>
#include <southbridge/intel/common/lpc_def.h>
#include <southbridge/intel/common/pmutil.h>
#include <southbridge/intel/common/rcba.h>
#include <southbridge/intel/common/rtc.h>
#include <southbridge/intel/common/spi.h>

#include "gpio.h"
#include "lpc.h"
#include "pm.h"

#define OIC		0x31fe
#define OIC_AEN		(1 << 8)

#define LPC_LEGACY_END	0x1000

static void lpc_read_resources(struct device *dev)
{
	pci_dev_read_resources(dev);
	/* Legacy LPC decode includes the console and POST ports. Only add
	   separate resources for windows placed outside this range. */
	preset_io_range(dev, 0, 0, LPC_LEGACY_END);
	if (WELLSBURG_PMBASE >= LPC_LEGACY_END)
		preset_io_range(dev, D31F0_PMBASE, WELLSBURG_PMBASE, LPC_IO_SIZE);
	if (WELLSBURG_GPIOBASE >= LPC_LEGACY_END)
		preset_io_range(dev, GPIOBASE, WELLSBURG_GPIOBASE, LPC_IO_SIZE);
}

static void lpc_init(struct device *dev)
{
	/* Enable the PCH I/O APIC at its default address before building MADT. */
	RCBA16_AND_OR(OIC, ~0xff, OIC_AEN);
	(void)RCBA16(OIC);
	ioapic_setup_gsi0(IO_APIC_ADDR);
	enable_hpet();
	sb_rtc_init();
}

static void lpc_final(struct device *dev)
{
	/* Complete the SPI setup after the RAM-stage MRC cache update. */
	spi_finalize_ops();
	pci_and_config8(dev, BIOS_CNTL, ~BIOS_CNTL_BIOSWE);
}

static struct device_operations lpc_ops = {
	.read_resources = lpc_read_resources,
	.set_resources = pci_dev_set_resources,
	.enable_resources = pci_dev_enable_resources,
	.init = lpc_init,
	.final = lpc_final,
#if CONFIG(HAVE_ACPI_TABLES)
	.write_acpi_tables = acpi_write_hpet,
#endif
	.ops_pci = &pci_dev_ops_pci,
};

static const struct pci_driver lpc_driver __pci_driver = {
	.ops = &lpc_ops,
	.vendor = PCI_VID_INTEL,
	.device = LPC_ID >> 16,
};
