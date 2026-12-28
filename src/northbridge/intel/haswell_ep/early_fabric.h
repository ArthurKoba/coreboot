/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef NORTHBRIDGE_INTEL_HASWELL_EP_EARLY_FABRIC_H
#define NORTHBRIDGE_INTEL_HASWELL_EP_EARLY_FABRIC_H

/*
 * Single-socket early configuration profile. The bus allocation matches
 * the previously observed node-zero Haswell-EP configuration. This is not
 * a general multi-socket fabric or resource allocation algorithm.
 */
#define HSWEP_CPUID_306F2	0x000306f2
#define HSWEP_CPUID_306F4	0x000306f4

#define HSWEP_BOOTSTRAP_BUS	1
#define HSWEP_IIO_BUS		0
#define HSWEP_UNCORE_BUS	0x3f
#define HSWEP_UNCORE_BUS_ALT	0xff
#define HSWEP_ECAM_BASE		CONFIG_ECAM_MMCONF_BASE_ADDRESS
#define HSWEP_ECAM_END		(HSWEP_ECAM_BASE + CONFIG_ECAM_MMCONF_LENGTH)
#define HSWEP_ECAM_LIMIT	(HSWEP_ECAM_END - IIO_BLOCK_SIZE)
#define HSWEP_UBOX_BUSNO	(0x80000000 | (HSWEP_UNCORE_BUS << 8) | HSWEP_IIO_BUS)
#define HSWEP_UBOX_BUSNO_ALT	(0x80000000 | (HSWEP_UNCORE_BUS_ALT << 8) | HSWEP_IIO_BUS)
#define HSWEP_IIO_BUSNO		(IIO_CPUBUSNO_VALID | (HSWEP_UNCORE_BUS << 8) | HSWEP_IIO_BUS)

#define HSWEP_UBOX_BUS_ID	0x2f1f8086
#define HSWEP_UBOX_NODE_ID	0x2f1e8086
#define HSWEP_SAD_ID		0x2ffd8086
#define HSWEP_DMI_ID		0x2f008086
#define HSWEP_IIO_ID		0x2f288086
#define HSWEP_PCU1_ID		0x2f998086
#define HSWEP_IMC0_ID		0x2fa88086
#define HSWEP_IMC1_ID		0x2f688086

/* Xeon E5 v3 datasheet vol. 2, section 6.2.87, DMI2 mode. */
#define DMICTRL			0x1a0
#define DMICTRL_ABORT_INBOUND	(1u << 0)

/* Xeon E5 v3 datasheet vol. 2 (330784-003), sections 4.1.1, 4.2.1, 6.6.18-19,
   6.6.33. */
#define UBOX_CPUNODEID		0x40
#define UBOX_CPUBUSNO		0xd0
#define IIO_MMCFG_BASE		0x90
#define IIO_MMCFG_LIMIT		0x98
#define IIO_TSEG_BASE		0xa8
#define IIO_TSEG_LIMIT		0xac
#define IIO_TOLM		0xd0
#define IIO_TOHM		0xd4
#define IIO_TOHM_HI		0xd8
#define IIO_CPUBUSNO		0x108

#define UBOX_CPUNODEID_MASK	0x1ce7
#define IIO_CPUBUSNO_VALID	0x10000
#define IIO_CPUBUSNO_MASK	0x01ffffff
/* The limit registers contain the base of the last 64 MiB block. */
#define IIO_BLOCK_MIB		64
#define IIO_BLOCK_SIZE		(IIO_BLOCK_MIB << 20)
#define IIO_MMCFG_ADDR_MASK	0xfc000000
#define HSWEP_LOW_MEM_MIB	(HSWEP_ECAM_BASE >> 20)
#define IIO_MMCFG_RESET_BASE	0xfc000000
#define IIO_MMCFG_RESET_LIMIT	0

/*
 * Observed early routing fields. Their complete semantics are not
 * published in 330784-003; do not treat these as documented register names.
 */
#define UBOX_ECAM_CTRL_RAW	0xdc
#define SAD_ECAM_CTRL_RAW	0xc0
#define SAD_ECAM_PROFILE	(HSWEP_ECAM_BASE | 1)

#define HSWEP_ECAM_FN(bus, dev, fn) \
	(HSWEP_ECAM_BASE + ((bus) << 20) + ((dev) << 15) + ((fn) << 12))

#ifndef __ASSEMBLER__
/* Returns the qualified single-socket uncore bus, or -1. */
int hswep_uncore_bus(void);

/* Returns the qualified IMC0 configuration window, or NULL if unavailable. */
void *hswep_imc0_config(void);
#endif

#endif
