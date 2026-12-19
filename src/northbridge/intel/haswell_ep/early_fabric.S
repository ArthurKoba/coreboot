/* SPDX-License-Identifier: GPL-2.0-only */

#include <cpu/x86/post_code.h>
#include "early_fabric.h"

#define CFG(bus, dev, fn, reg)	(0x80000000 | ((bus) << 16) | ((dev) << 11) | ((fn) << 8) | (reg))
#define UBOX_NODE(bus, reg)	CFG(bus, 16, 5, reg)
#define UBOX_BUS(bus, reg)	CFG(bus, 16, 7, reg)
#define SAD(bus, reg)		CFG(bus, 15, 5, reg)
#define IIO(reg)		CFG(HSWEP_IIO_BUS, 5, 0, reg)
#define IIO_ECAM		HSWEP_ECAM_FN(HSWEP_IIO_BUS, 5, 0)

/*
 * Experimental early routing fields, recovered from the observed
 * single-socket initialization sequence. Their complete semantics and
 * reset/lock behavior are not specified in datasheet 330784-003.
 * Keep these separate from the documented bus-number registers.
 */
#define UBOX_NODE_CTRL_RAW	0x50
#define UBOX_BOOT_STATE_RAW	0x5c
#define SAD_NODE_STRAP_RAW	0xf0
#define SAD_NODE_MAP_RAW	0xf4
#define SAD_ROUTE0_RAW		0xe0
#define SAD_ROUTE1_RAW		0xe8
#define SAD_RANGE_LO_RAW	0x58
#define SAD_RANGE_HI_RAW	0x5c
#define SAD_BUS_GROUP_RAW	0xe4

/* Four 64-bus allocation groups, with the local socket in group zero. */
#define SAD_BUS_GROUP_PROFILE	0x006d2240
#define SAD_RANGE_LO_PROFILE	0xff00007f
#define SAD_RANGE_HI_PROFILE	0

.section .init, "ax", @progbits
.code32
.global hswep_early_fabric_init

.macro cfg_read selector
	movw	$0xcf8, %dx
	movl	$\selector, %eax
	outl	%eax, %dx
	movw	$0xcfc, %dx
	inl	%dx, %eax
.endm

.macro cfg_write selector, value
	movw	$0xcf8, %dx
	movl	$\selector, %eax
	outl	%eax, %dx
	movw	$0xcfc, %dx
	movl	\value, %eax
	outl	%eax, %dx
.endm

.macro cfg_expect selector, value, failure
	cfg_read \selector
	cmpl	$\value, %eax
	jne	\failure
.endm

.macro cfg_program selector, value, failure
	cfg_write \selector, $\value
	cfg_expect \selector, \value, \failure
.endm

/* EDI contains the selected, already assigned uncore bus in CF8 format. */
.macro cfg_read_mapped selector
	movw	$0xcf8, %dx
	movl	$\selector, %eax
	orl	%edi, %eax
	outl	%eax, %dx
	movw	$0xcfc, %dx
	inl	%dx, %eax
.endm

.macro cfg_expect_mapped selector, value, failure
	cfg_read_mapped \selector
	cmpl	$\value, %eax
	jne	\failure
.endm

/*
 * BSP only, Haswell-EP, flat protected mode, no stack or RAM.
 * EBP is the continuation address; preserve ESP and MM0-MM2.
 * Restore CF8 before returning or halting. The caller qualifies CPUID
 * and BSP identity. This is a restricted node-zero bring-up path.
 */
hswep_early_fabric_init:
	movw	$0xcf8, %dx
	inl	%dx, %eax
	movl	%eax, %esi

	post_code(POSTCODE_HSWEP_FABRIC_BOOTSTRAP)
	/* An already assigned map must match the supported profile. */
	cfg_read UBOX_BUS(HSWEP_BOOTSTRAP_BUS, 0)
	cmpl	$-1, %eax
	je	.Lmapped
	cmpl	$HSWEP_UBOX_BUS_ID, %eax
	jne	.Lfail_bootstrap
	cfg_read UBOX_BUS(HSWEP_BOOTSTRAP_BUS, UBOX_CPUBUSNO)
	cmpl	$HSWEP_UBOX_BUSNO, %eax
	je	.Lmapped
	cmpl	$HSWEP_UBOX_BUSNO_ALT, %eax
	je	.Lmapped
	testl	%eax, %eax
	jnz	.Lfail_bootstrap
	/* Do not enter the vendor's restore/reset cases. Only a fresh map. */
	cfg_read UBOX_BUS(HSWEP_BOOTSTRAP_BUS, UBOX_BOOT_STATE_RAW)
	cmpl	$-1, %eax
	je	.Lfail_bootstrap
	testl	$0x70, %eax
	jnz	.Lfail_bootstrap

	post_code(POSTCODE_HSWEP_FABRIC_NODE)
	/* Qualify both Uncore functions and the local node before writes. */
	cfg_expect UBOX_NODE(HSWEP_BOOTSTRAP_BUS, 0), HSWEP_UBOX_NODE_ID, .Lfail_node
	cfg_read UBOX_NODE(HSWEP_BOOTSTRAP_BUS, UBOX_CPUNODEID)
	cmpl	$-1, %eax
	je	.Lfail_node
	testl	$UBOX_CPUNODEID_MASK, %eax
	jnz	.Lfail_node
	cfg_expect SAD(HSWEP_BOOTSTRAP_BUS, 0), HSWEP_SAD_ID, .Lfail_node
	cfg_read SAD(HSWEP_BOOTSTRAP_BUS, SAD_NODE_STRAP_RAW)
	cmpl	$-1, %eax
	je	.Lfail_node
	testl	$0x38, %eax
	jnz	.Lfail_node
	cfg_read SAD(HSWEP_BOOTSTRAP_BUS, SAD_NODE_MAP_RAW)
	cmpl	$-1, %eax
	je	.Lfail_node
	testl	$0x0b, %eax
	jnz	.Lfail_node

	post_code(POSTCODE_HSWEP_FABRIC_ROUTE)
	/* Prepare local node-zero routing before assigning the bus number. */
	cfg_read UBOX_NODE(HSWEP_BOOTSTRAP_BUS, UBOX_NODE_CTRL_RAW)
	cmpl	$-1, %eax
	je	.Lfail_route
	orl	$1, %eax
	movl	%eax, %ebx
	cfg_write UBOX_NODE(HSWEP_BOOTSTRAP_BUS, UBOX_NODE_CTRL_RAW), %ebx
	cfg_read UBOX_NODE(HSWEP_BOOTSTRAP_BUS, UBOX_NODE_CTRL_RAW)
	cmpl	$-1, %eax
	je	.Lfail_route
	testl	$1, %eax
	jz	.Lfail_route
	cfg_program SAD(HSWEP_BOOTSTRAP_BUS, SAD_ROUTE0_RAW), 0, .Lfail_route
	cfg_program SAD(HSWEP_BOOTSTRAP_BUS, SAD_ROUTE1_RAW), 0, .Lfail_route
	cfg_program SAD(HSWEP_BOOTSTRAP_BUS, SAD_RANGE_HI_RAW), SAD_RANGE_HI_PROFILE, .Lfail_route
	cfg_program SAD(HSWEP_BOOTSTRAP_BUS, SAD_RANGE_LO_RAW), SAD_RANGE_LO_PROFILE, .Lfail_route

	/* CPUBUSNO: valid, IIO bus zero, non-IIO bus 3fh. */
	cfg_write UBOX_BUS(HSWEP_BOOTSTRAP_BUS, UBOX_CPUBUSNO), $HSWEP_UBOX_BUSNO
	cfg_expect UBOX_BUS(HSWEP_UNCORE_BUS, 0), HSWEP_UBOX_BUS_ID, .Lfail_route
	cfg_expect UBOX_BUS(HSWEP_UNCORE_BUS, UBOX_CPUBUSNO), HSWEP_UBOX_BUSNO, .Lfail_route
	cfg_expect SAD(HSWEP_UNCORE_BUS, 0), HSWEP_SAD_ID, .Lfail_route
	cfg_program SAD(HSWEP_UNCORE_BUS, SAD_BUS_GROUP_RAW), SAD_BUS_GROUP_PROFILE, .Lfail_route
	cfg_program SAD(HSWEP_UNCORE_BUS, SAD_ECAM_CTRL_RAW), SAD_ECAM_PROFILE, .Lfail_route
	cfg_read UBOX_BUS(HSWEP_UNCORE_BUS, UBOX_ECAM_CTRL_RAW)
	cmpl	$-1, %eax
	je	.Lfail_route
	andl	$0xfffffff8, %eax
	orl	$1, %eax
	movl	%eax, %ebx
	cfg_write UBOX_BUS(HSWEP_UNCORE_BUS, UBOX_ECAM_CTRL_RAW), %ebx

.Lmapped:
	post_code(POSTCODE_HSWEP_FABRIC_MAPPED)
	/* Accept the two observed single-socket maps. Reuse an alternate
	   assigned map without modifying its fabric or IIO registers. */
	movl	$(HSWEP_UNCORE_BUS << 16), %edi
	cfg_read_mapped UBOX_BUS(0, 0)
	cmpl	$-1, %eax
	jne	.Lcheck_mapped_id
	movl	$(HSWEP_UNCORE_BUS_ALT << 16), %edi
	cfg_read_mapped UBOX_BUS(0, 0)
.Lcheck_mapped_id:
	cmpl	$HSWEP_UBOX_BUS_ID, %eax
	jne	.Lfail_mapped
	movl	%edi, %ebx
	shrl	$8, %ebx
	orl	$0x80000000, %ebx
	cfg_read_mapped UBOX_BUS(0, UBOX_CPUBUSNO)
	cmpl	%ebx, %eax
	jne	.Lfail_mapped
	cfg_expect_mapped UBOX_NODE(0, 0), HSWEP_UBOX_NODE_ID, .Lfail_mapped
	cfg_read_mapped UBOX_NODE(0, UBOX_CPUNODEID)
	cmpl	$-1, %eax
	je	.Lfail_mapped
	testl	$UBOX_CPUNODEID_MASK, %eax
	jnz	.Lfail_mapped
	cfg_expect_mapped SAD(0, 0), HSWEP_SAD_ID, .Lfail_mapped
	cfg_expect_mapped SAD(0, SAD_ECAM_CTRL_RAW), SAD_ECAM_PROFILE, .Lfail_mapped
	cfg_read_mapped UBOX_BUS(0, UBOX_ECAM_CTRL_RAW)
	cmpl	$-1, %eax
	je	.Lfail_mapped
	andl	$7, %eax
	cmpl	$1, %eax
	jne	.Lfail_mapped
	post_code(POSTCODE_HSWEP_FABRIC_ECAM)
	cfg_expect IIO(0), HSWEP_IIO_ID, .Lfail_ecam
	movl	%edi, %ecx
	shll	$4, %ecx
	orl	$HSWEP_ECAM_FN(0, 16, 7), %ecx
	cmpl	$HSWEP_UBOX_BUS_ID, (%ecx)
	jne	.Lfail_ecam
	cmpl	%ebx, UBOX_CPUBUSNO(%ecx)
	jne	.Lfail_ecam
	cmpl	$HSWEP_IIO_ID, IIO_ECAM
	jne	.Lfail_ecam

	post_code(POSTCODE_HSWEP_FABRIC_IIO)
	/* IIO must claim bus-zero devices 16-31 to reach the PCH. */
	movl	(IIO_ECAM + IIO_CPUBUSNO), %eax
	cmpl	$-1, %eax
	je	.Lfail_iio
	movl	%ebx, %ecx
	andl	$0xffff, %ecx
	orl	$IIO_CPUBUSNO_VALID, %ecx
	movl	%eax, %ebx
	andl	$IIO_CPUBUSNO_MASK, %eax
	cmpl	%ecx, %eax
	je	.Lverify_window
	/* The alternate map is supported only if already initialized. */
	cmpl	$(HSWEP_UNCORE_BUS << 16), %edi
	jne	.Lfail_iio
	/* Only the documented reset values qualify an uninitialized IIO.
	 * Check the entire tuple before the first IIO write.
	 */
	testl	%eax, %eax
	jnz	.Lfail_iio
	movl	(IIO_ECAM + IIO_MMCFG_BASE), %eax
	cmpl	$-1, %eax
	je	.Lfail_iio
	movl	%eax, %ecx
	andl	$IIO_MMCFG_ADDR_MASK, %eax
	cmpl	$IIO_MMCFG_RESET_BASE, %eax
	jne	.Lfail_iio
	movl	(IIO_ECAM + IIO_MMCFG_LIMIT), %eax
	cmpl	$-1, %eax
	je	.Lfail_iio
	movl	%eax, %edi
	andl	$IIO_MMCFG_ADDR_MASK, %eax
	cmpl	$IIO_MMCFG_RESET_LIMIT, %eax
	jne	.Lfail_iio

	/* Assign IIO bus numbers before programming its MMCFG window.
	 * The processor's SAD decoder was qualified above.
	 */
	andl	$~IIO_CPUBUSNO_MASK, %ebx
	orl	$HSWEP_IIO_BUSNO, %ebx
	movl	%ebx, (IIO_ECAM + IIO_CPUBUSNO)
	movl	(IIO_ECAM + IIO_CPUBUSNO), %eax
	andl	$IIO_CPUBUSNO_MASK, %eax
	cmpl	$HSWEP_IIO_BUSNO, %eax
	jne	.Lfail_iio
	andl	$~IIO_MMCFG_ADDR_MASK, %ecx
	orl	$HSWEP_ECAM_BASE, %ecx
	movl	%ecx, (IIO_ECAM + IIO_MMCFG_BASE)
	movl	(IIO_ECAM + IIO_MMCFG_BASE), %eax
	andl	$IIO_MMCFG_ADDR_MASK, %eax
	cmpl	$HSWEP_ECAM_BASE, %eax
	jne	.Lfail_iio
	andl	$~IIO_MMCFG_ADDR_MASK, %edi
	orl	$HSWEP_ECAM_LIMIT, %edi
	movl	%edi, (IIO_ECAM + IIO_MMCFG_LIMIT)

.Lverify_iio:
	movl	(IIO_ECAM + IIO_CPUBUSNO), %eax
	andl	$IIO_CPUBUSNO_MASK, %eax
	cmpl	$HSWEP_IIO_BUSNO, %eax
	jne	.Lfail_iio
.Lverify_window:
	movl	(IIO_ECAM + IIO_MMCFG_BASE), %eax
	andl	$IIO_MMCFG_ADDR_MASK, %eax
	cmpl	$HSWEP_ECAM_BASE, %eax
	jne	.Lfail_iio
	movl	(IIO_ECAM + IIO_MMCFG_LIMIT), %eax
	andl	$IIO_MMCFG_ADDR_MASK, %eax
	cmpl	$HSWEP_ECAM_LIMIT, %eax
	jne	.Lfail_iio

	movw	$0xcf8, %dx
	movl	%esi, %eax
	outl	%eax, %dx
	jmp	*%ebp

.Lfail_bootstrap:
	post_code(POSTCODE_HSWEP_FABRIC_BOOTSTRAP_FAILURE)
	jmp	.Lfailed
.Lfail_node:
	post_code(POSTCODE_HSWEP_FABRIC_NODE_FAILURE)
	jmp	.Lfailed
.Lfail_route:
	post_code(POSTCODE_HSWEP_FABRIC_ROUTE_FAILURE)
	jmp	.Lfailed
.Lfail_mapped:
	post_code(POSTCODE_HSWEP_FABRIC_MAPPED_FAILURE)
	jmp	.Lfailed
.Lfail_ecam:
	post_code(POSTCODE_HSWEP_FABRIC_ECAM_FAILURE)
	jmp	.Lfailed
.Lfail_iio:
	post_code(POSTCODE_HSWEP_FABRIC_IIO_FAILURE)
	jmp	.Lfailed

.Lfailed:
	movw	$0xcf8, %dx
	movl	%esi, %eax
	outl	%eax, %dx

.Lhalt:
	cli
	hlt
	jmp	.Lhalt
