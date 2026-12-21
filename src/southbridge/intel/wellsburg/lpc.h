/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef SOUTHBRIDGE_INTEL_WELLSBURG_LPC_H
#define SOUTHBRIDGE_INTEL_WELLSBURG_LPC_H

#define LPC_DEV		PCI_DEV(0, 0x1f, 0)
#define LPC_ID		0x8d448086
#define ACPI_CNTL	0x44
#define ACPI_EN		(1 << 7)

/* PMBASE and GPIOBASE both decode 128 aligned I/O ports. */
#define LPC_IO_SIZE	0x80
#define LPC_BASE_MASK	0xff80

#endif
