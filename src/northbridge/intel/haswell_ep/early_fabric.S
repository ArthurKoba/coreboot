/* SPDX-License-Identifier: GPL-2.0-only */

#include <cpu/x86/post_code.h>
#include "early_fabric.h"

#define CFG(bus, dev, fn, reg)	(0x80000000 | ((bus) << 16) | ((dev) << 11) | ((fn) << 8) | (reg))
#define UBOX_NODE(bus, reg)	CFG(bus, 16, 5, reg)
#define UBOX_BUS(bus, reg)	CFG(bus, 16, 7, reg)
#define SAD(bus, reg)		CFG(bus, 15, 5, reg)
#define IIO(reg)		CFG(HSWEP_IIO_BUS, 5, 0, reg)
#define IIO_ECAM		HSWEP_ECAM_FN(HSWEP_IIO_BUS, 5, 0)
#define UBOX_ECAM		HSWEP_ECAM_FN(HSWEP_UNCORE_BUS, 16, 7)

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

.macro cfg_expect selector, value
	cfg_read \selector
	cmpl	$\value, %eax
	jne	.Lfailed
.endm

.macro cfg_program selector, value
	cfg_write \selector, $\value
	cfg_expect \selector, \value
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

	/* An already assigned map must match the supported profile. */
	cfg_read UBOX_BUS(HSWEP_BOOTSTRAP_BUS, 0)
	cmpl	$-1, %eax
	je	.Lmapped
	cmpl	$HSWEP_UBOX_BUS_ID, %eax
	jne	.Lfailed
	cfg_read UBOX_BUS(HSWEP_BOOTSTRAP_BUS, UBOX_CPUBUSNO)
	cmpl	$HSWEP_UBOX_BUSNO, %eax
	je	.Lmapped
	testl	%eax, %eax
	jnz	.Lfailed
	/* Do not enter the vendor's restore/reset cases. Only a fresh map. */
	cfg_read UBOX_BUS(HSWEP_BOOTSTRAP_BUS, UBOX_BOOT_STATE_RAW)
	cmpl	$-1, %eax
	je	.Lfailed
	testl	$0x70, %eax
	jnz	.Lfailed

	/* Qualify both Uncore functions and the local node before writes. */
	cfg_expect UBOX_NODE(HSWEP_BOOTSTRAP_BUS, 0), HSWEP_UBOX_NODE_ID
	cfg_read UBOX_NODE(HSWEP_BOOTSTRAP_BUS, UBOX_CPUNODEID)
	cmpl	$-1, %eax
	je	.Lfailed
	testl	$UBOX_CPUNODEID_MASK, %eax
	jnz	.Lfailed
	cfg_expect SAD(HSWEP_BOOTSTRAP_BUS, 0), HSWEP_SAD_ID
	cfg_read SAD(HSWEP_BOOTSTRAP_BUS, SAD_NODE_STRAP_RAW)
	cmpl	$-1, %eax
	je	.Lfailed
	testl	$0x38, %eax
	jnz	.Lfailed
	cfg_read SAD(HSWEP_BOOTSTRAP_BUS, SAD_NODE_MAP_RAW)
	cmpl	$-1, %eax
	je	.Lfailed
	testl	$0x0b, %eax
	jnz	.Lfailed

	/* Prepare local node-zero routing before assigning the bus number. */
	cfg_read UBOX_NODE(HSWEP_BOOTSTRAP_BUS, UBOX_NODE_CTRL_RAW)
	cmpl	$-1, %eax
	je	.Lfailed
	orl	$1, %eax
	movl	%eax, %ebx
	cfg_write UBOX_NODE(HSWEP_BOOTSTRAP_BUS, UBOX_NODE_CTRL_RAW), %ebx
	cfg_read UBOX_NODE(HSWEP_BOOTSTRAP_BUS, UBOX_NODE_CTRL_RAW)
	cmpl	$-1, %eax
	je	.Lfailed
	testl	$1, %eax
	jz	.Lfailed
	cfg_program SAD(HSWEP_BOOTSTRAP_BUS, SAD_ROUTE0_RAW), 0
	cfg_program SAD(HSWEP_BOOTSTRAP_BUS, SAD_ROUTE1_RAW), 0
	cfg_program SAD(HSWEP_BOOTSTRAP_BUS, SAD_RANGE_HI_RAW), SAD_RANGE_HI_PROFILE
	cfg_program SAD(HSWEP_BOOTSTRAP_BUS, SAD_RANGE_LO_RAW), SAD_RANGE_LO_PROFILE

	/* CPUBUSNO: valid, IIO bus zero, non-IIO bus 3fh. */
	cfg_write UBOX_BUS(HSWEP_BOOTSTRAP_BUS, UBOX_CPUBUSNO), $HSWEP_UBOX_BUSNO
	cfg_expect UBOX_BUS(HSWEP_UNCORE_BUS, 0), HSWEP_UBOX_BUS_ID
	cfg_expect UBOX_BUS(HSWEP_UNCORE_BUS, UBOX_CPUBUSNO), HSWEP_UBOX_BUSNO
	cfg_expect SAD(HSWEP_UNCORE_BUS, 0), HSWEP_SAD_ID
	cfg_program SAD(HSWEP_UNCORE_BUS, SAD_BUS_GROUP_RAW), SAD_BUS_GROUP_PROFILE
	cfg_program SAD(HSWEP_UNCORE_BUS, SAD_ECAM_CTRL_RAW), SAD_ECAM_PROFILE
	cfg_read UBOX_BUS(HSWEP_UNCORE_BUS, UBOX_ECAM_CTRL_RAW)
	cmpl	$-1, %eax
	je	.Lfailed
	andl	$0xfffffff8, %eax
	orl	$1, %eax
	movl	%eax, %ebx
	cfg_write UBOX_BUS(HSWEP_UNCORE_BUS, UBOX_ECAM_CTRL_RAW), %ebx

.Lmapped:
	/* No ECAM access until legacy identity and routing match. */
	cfg_expect UBOX_BUS(HSWEP_UNCORE_BUS, 0), HSWEP_UBOX_BUS_ID
	cfg_expect UBOX_BUS(HSWEP_UNCORE_BUS, UBOX_CPUBUSNO), HSWEP_UBOX_BUSNO
	cfg_expect UBOX_NODE(HSWEP_UNCORE_BUS, 0), HSWEP_UBOX_NODE_ID
	cfg_read UBOX_NODE(HSWEP_UNCORE_BUS, UBOX_CPUNODEID)
	cmpl	$-1, %eax
	je	.Lfailed
	testl	$UBOX_CPUNODEID_MASK, %eax
	jnz	.Lfailed
	cfg_expect SAD(HSWEP_UNCORE_BUS, 0), HSWEP_SAD_ID
	cfg_expect SAD(HSWEP_UNCORE_BUS, SAD_ECAM_CTRL_RAW), SAD_ECAM_PROFILE
	cfg_read UBOX_BUS(HSWEP_UNCORE_BUS, UBOX_ECAM_CTRL_RAW)
	cmpl	$-1, %eax
	je	.Lfailed
	andl	$7, %eax
	cmpl	$1, %eax
	jne	.Lfailed
	cfg_expect IIO(0), HSWEP_IIO_ID
	cmpl	$HSWEP_UBOX_BUS_ID, UBOX_ECAM
	jne	.Lfailed
	cmpl	$HSWEP_UBOX_BUSNO, (UBOX_ECAM + UBOX_CPUBUSNO)
	jne	.Lfailed
	cmpl	$HSWEP_IIO_ID, IIO_ECAM
	jne	.Lfailed

	/* IIO must claim bus-zero devices 16-31 to reach the PCH. */
	movl	(IIO_ECAM + IIO_CPUBUSNO), %eax
	cmpl	$-1, %eax
	je	.Lfailed
	movl	%eax, %ebx
	andl	$IIO_CPUBUSNO_MASK, %eax
	cmpl	$HSWEP_IIO_BUSNO, %eax
	je	.Lverify_iio
	/* Only the documented reset values qualify an uninitialized IIO.
	 * Check the entire tuple before the first IIO write.
	 */
	testl	%eax, %eax
	jnz	.Lfailed
	movl	(IIO_ECAM + IIO_MMCFG_BASE), %eax
	cmpl	$-1, %eax
	je	.Lfailed
	movl	%eax, %ecx
	andl	$IIO_MMCFG_ADDR_MASK, %eax
	cmpl	$IIO_MMCFG_RESET_BASE, %eax
	jne	.Lfailed
	movl	(IIO_ECAM + IIO_MMCFG_LIMIT), %eax
	cmpl	$-1, %eax
	je	.Lfailed
	movl	%eax, %edi
	andl	$IIO_MMCFG_ADDR_MASK, %eax
	cmpl	$IIO_MMCFG_RESET_LIMIT, %eax
	jne	.Lfailed

	/* Assign IIO bus numbers before programming its MMCFG window.
	 * The processor's SAD decoder was qualified above.
	 */
	andl	$~IIO_CPUBUSNO_MASK, %ebx
	orl	$HSWEP_IIO_BUSNO, %ebx
	movl	%ebx, (IIO_ECAM + IIO_CPUBUSNO)
	movl	(IIO_ECAM + IIO_CPUBUSNO), %eax
	andl	$IIO_CPUBUSNO_MASK, %eax
	cmpl	$HSWEP_IIO_BUSNO, %eax
	jne	.Lfailed
	andl	$~IIO_MMCFG_ADDR_MASK, %ecx
	orl	$HSWEP_ECAM_BASE, %ecx
	movl	%ecx, (IIO_ECAM + IIO_MMCFG_BASE)
	movl	(IIO_ECAM + IIO_MMCFG_BASE), %eax
	andl	$IIO_MMCFG_ADDR_MASK, %eax
	cmpl	$HSWEP_ECAM_BASE, %eax
	jne	.Lfailed
	andl	$~IIO_MMCFG_ADDR_MASK, %edi
	orl	$HSWEP_ECAM_LIMIT, %edi
	movl	%edi, (IIO_ECAM + IIO_MMCFG_LIMIT)

.Lverify_iio:
	movl	(IIO_ECAM + IIO_CPUBUSNO), %eax
	andl	$IIO_CPUBUSNO_MASK, %eax
	cmpl	$HSWEP_IIO_BUSNO, %eax
	jne	.Lfailed
	movl	(IIO_ECAM + IIO_MMCFG_BASE), %eax
	andl	$IIO_MMCFG_ADDR_MASK, %eax
	cmpl	$HSWEP_ECAM_BASE, %eax
	jne	.Lfailed
	movl	(IIO_ECAM + IIO_MMCFG_LIMIT), %eax
	andl	$IIO_MMCFG_ADDR_MASK, %eax
	cmpl	$HSWEP_ECAM_LIMIT, %eax
	jne	.Lfailed

	movw	$0xcf8, %dx
	movl	%esi, %eax
	outl	%eax, %dx
	jmp	*%ebp

.Lfailed:
	movw	$0xcf8, %dx
	movl	%esi, %eax
	outl	%eax, %dx
	post_code(POSTCODE_HW_INIT_FAILURE)
.Lhalt:
	cli
	hlt
	jmp	.Lhalt
