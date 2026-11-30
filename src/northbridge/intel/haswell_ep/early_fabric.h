/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef NORTHBRIDGE_INTEL_HASWELL_EP_EARLY_FABRIC_H
#define NORTHBRIDGE_INTEL_HASWELL_EP_EARLY_FABRIC_H

/*
 * Single-socket early configuration profile. The bus allocation matches
 * the previously observed node-zero Haswell-EP configuration. This is not
 * a general multi-socket fabric or resource allocation algorithm.
 */
#define HSWEP_BOOTSTRAP_BUS	1
#define HSWEP_IIO_BUS		0
#define HSWEP_UNCORE_BUS	0x3f
#define HSWEP_ECAM_BASE		0x80000000
#define HSWEP_ECAM_LIMIT	0x8c000000
#define HSWEP_UBOX_BUSNO	(0x80000000 | (HSWEP_UNCORE_BUS << 8) | HSWEP_IIO_BUS)
#define HSWEP_IIO_BUSNO		(0x10000 | (HSWEP_UNCORE_BUS << 8) | HSWEP_IIO_BUS)

#define HSWEP_UBOX_BUS_ID	0x2f1f8086
#define HSWEP_UBOX_NODE_ID	0x2f1e8086
#define HSWEP_SAD_ID		0x2ffd8086
#define HSWEP_IIO_ID		0x2f288086

/* Xeon E5 v3 datasheet vol. 2 (330784-003), sections 4.1.1, 4.2.1, 6.6.18-19,
   6.6.33. */
#define UBOX_CPUNODEID		0x40
#define UBOX_CPUBUSNO		0xd0
#define IIO_MMCFG_BASE		0x90
#define IIO_MMCFG_LIMIT		0x98
#define IIO_CPUBUSNO		0x108

#endif
