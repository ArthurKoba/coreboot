/* SPDX-License-Identifier: GPL-2.0-only */

#include <cpu/x86/post_code.h>

#define LPC_ID_SELECTOR		0x8000f800
#define LPC_IO_SELECTOR		0x8000f880
#define LPC_RCBA_SELECTOR	0x8000f8f0
#define LPC_ID			0x8d448086
#define RCBA_ENABLE		1
#define RCBA_GCS		0x3410
#define GCS_RPR			(1 << 2)
#define LPC_COMA_MASK		7
#define LPC_IO_ENABLE		((CONFIG_WELLSBURG_LPC_IO_ENABLE << 16) | \
				 CONFIG_WELLSBURG_LPC_COMA_DECODE)

/*
 * Called by the BSP after processor PCI routing is established.
 * Execute from the memory-mapped bootblock, without CAR or a stack.
 * EBP is the continuation address; preserve ESP and MM0-MM2.
 *
 * Intel C610 series PCH datasheet 330788-003: LPC RCBA, IO_DEC,
 * IO_EN and RCBA GCS.RPR. Establish the POST route before CAR.
 */
.section .text.wellsburg_early_lpc, "ax", @progbits
.code32
.global wellsburg_early_lpc_init
wellsburg_early_lpc_init:
	post_code(POSTCODE_WELLSBURG_LPC_INIT)
	movw	$0xcf8, %dx
	inl	%dx, %eax
	movl	%eax, %esi
	movl	$LPC_ID_SELECTOR, %eax
	outl	%eax, %dx
	movw	$0xcfc, %dx
	inl	%dx, %eax
	cmpl	$LPC_ID, %eax
	jne	.Lfailed

	/* Enable the root complex register block before accessing GCS. */
	movw	$0xcf8, %dx
	movl	$LPC_RCBA_SELECTOR, %eax
	outl	%eax, %dx
	movw	$0xcfc, %dx
	inl	%dx, %eax
	cmpl	$-1, %eax
	je	.Lfailed
	cmpl	$(CONFIG_FIXED_RCBA_MMIO_BASE | RCBA_ENABLE), %eax
	je	.Lroute_post
	movl	$(CONFIG_FIXED_RCBA_MMIO_BASE | RCBA_ENABLE), %eax
	outl	%eax, %dx
	inl	%dx, %eax
	cmpl	$(CONFIG_FIXED_RCBA_MMIO_BASE | RCBA_ENABLE), %eax
	jne	.Lfailed

.Lroute_post:
	movl	(CONFIG_FIXED_RCBA_MMIO_BASE + RCBA_GCS), %eax
	cmpl	$-1, %eax
	je	.Lfailed
	testl	$GCS_RPR, %eax
	jz	.Lserial_decode
	andl	$~GCS_RPR, %eax
	movl	%eax, (CONFIG_FIXED_RCBA_MMIO_BASE + RCBA_GCS)
	movl	(CONFIG_FIXED_RCBA_MMIO_BASE + RCBA_GCS), %eax
	testl	$GCS_RPR, %eax
	jnz	.Lfailed

.Lserial_decode:
	movw	$0xcf8, %dx
	movl	$LPC_IO_SELECTOR, %eax
	outl	%eax, %dx
	movw	$0xcfc, %dx
	inl	%dx, %eax
	cmpl	$-1, %eax
	je	.Lfailed
	andl	$~LPC_COMA_MASK, %eax
	orl	$LPC_IO_ENABLE, %eax
	outl	%eax, %dx
	inl	%dx, %eax
	andl	$(LPC_IO_ENABLE | LPC_COMA_MASK), %eax
	cmpl	$LPC_IO_ENABLE, %eax
	jne	.Lfailed
	movw	$0xcf8, %dx
	movl	%esi, %eax
	outl	%eax, %dx
	jmp	*%ebp

.Lfailed:
	movw	$0xcf8, %dx
	movl	%esi, %eax
	outl	%eax, %dx
	post_code(POSTCODE_WELLSBURG_LPC_FAILURE)
.Lhalt:
	cli
	hlt
	jmp	.Lhalt
