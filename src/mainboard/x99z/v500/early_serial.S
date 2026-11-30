/* SPDX-License-Identifier: GPL-2.0-only */

#include <cpu/x86/post_code.h>
#include <northbridge/intel/haswell_ep/early_fabric.h>

.section .init, "ax", @progbits
.code32
.global bootblock_pre_c_board_init

/* No stack or writable storage until the platform enables CAR. */
.macro sio_read reg
	movw	$0x2e, %dx
	movb	$\reg, %al
	outb	%al, %dx
	incw	%dx
	inb	%dx, %al
.endm

.macro sio_write reg, val
	movw	$0x2e, %dx
	movb	$\reg, %al
	outb	%al, %dx
	incw	%dx
	movb	\val, %al
	outb	%al, %dx
.endm

.macro uart_write reg, val
	movw	$(0x3f8 + \reg), %dx
	movb	$\val, %al
	outb	%al, %dx
.endm

bootblock_pre_c_board_init:
	movl	$1, %eax
	cpuid
	/* The pre-production stepping zero uses a different IIO layout.
	 * Qualify the production CPU signatures supported by our microcode.
	 */
	andl	$0x0fff0fff, %eax
	cmpl	$HSWEP_CPUID_306F2, %eax
	je	.Lcpu_ok
	cmpl	$HSWEP_CPUID_306F4, %eax
	jne	.Lfailed
.Lcpu_ok:
	andl	$0x1220, %edx
	cmpl	$0x1220, %edx
	jne	.Lfailed

	/* Only the BSP may configure the shared LPC and Super I/O. */
	movl	$0x1b, %ecx
	rdmsr
	testl	$0x100, %eax
	jz	.Lhalt

	/* Establish the processor's PCI routing before touching the PCH. */
	movl	$.Llpc_init, %ebp
	jmp	hswep_early_fabric_init
.Llpc_init:
	/* C610 series PCH datasheet (330788-003), LPC IO_DEC/IO_EN. */
	movw	$0xcf8, %dx
	inl	%dx, %eax
	movl	%eax, %esi
	movl	$0x8000f800, %eax
	outl	%eax, %dx
	movw	$0xcfc, %dx
	inl	%dx, %eax
	cmpl	$0x8d448086, %eax
	jne	.Lpci_failed
	movw	$0xcf8, %dx
	movl	$0x8000f880, %eax
	outl	%eax, %dx
	movw	$0xcfc, %dx
	inl	%dx, %eax
	cmpl	$-1, %eax
	je	.Lpci_failed
	andl	$0xfffffff8, %eax
	orl	$0x10010000, %eax
	outl	%eax, %dx
	inl	%dx, %eax
	andl	$0x10010007, %eax
	cmpl	$0x10010000, %eax
	jne	.Lpci_failed
	movw	$0xcf8, %dx
	movl	%esi, %eax
	outl	%eax, %dx

	/* Board uses the NCT6779D config interface at 2eh. */
	movw	$0x2e, %dx
	movb	$0x87, %al
	outb	%al, %dx
	outb	%al, %dx
	sio_read 0x20
	cmpb	$0xc5, %al
	jne	.Lsio_failed
	sio_read 0x21
	cmpb	$0x62, %al
	jne	.Lsio_failed

	/* UART A pin mux (CR2A bit 7), preserve other board functions. */
	sio_read 0x2a
	andb	$0x7f, %al
	movb	%al, %bl
	sio_write 0x2a, %bl
	sio_read 0x2a
	testb	$0x80, %al
	jnz	.Lsio_failed

	sio_write 0x07, $2
	sio_read 0x07
	cmpb	$2, %al
	jne	.Lsio_failed
	sio_read 0x30
	andb	$0xfe, %al
	movb	%al, %bl
	sio_write 0x30, %bl
	sio_write 0x60, $3
	sio_write 0x61, $0xf8
	sio_read 0x60
	cmpb	$3, %al
	jne	.Lsio_failed
	sio_read 0x61
	cmpb	$0xf8, %al
	jne	.Lsio_failed
	orb	$1, %bl
	sio_write 0x30, %bl
	sio_read 0x30
	testb	$1, %al
	jz	.Lsio_failed
	movw	$0x2e, %dx
	movb	$0xaa, %al
	outb	%al, %dx

	/* 16550, 115200 baud at the standard UART input clock, 8N1. */
	uart_write 3, 0x03
	uart_write 1, 0x00
	uart_write 3, 0x83
	uart_write 0, 0x01
	uart_write 1, 0x00
	uart_write 3, 0x03
	uart_write 2, 0x07
	uart_write 4, 0x03
	uart_write 7, 0x5a
	inb	%dx, %al
	cmpb	$0x5a, %al
	jne	.Lfailed
	uart_write 7, 0xa5
	inb	%dx, %al
	cmpb	$0xa5, %al
	jne	.Lfailed
	uart_write 7, 0

	cld
	movl	$.Lbanner, %esi
.Lnext:
	lodsb
	testb	%al, %al
	jz	.Ldrain
	movb	%al, %bl
	movl	$0x10000, %ecx
	movw	$0x3fd, %dx
.Lwait:
	inb	%dx, %al
	cmpb	$0xff, %al
	je	.Lfailed
	testb	$0x20, %al
	jnz	.Lsend
	loop	.Lwait
	jmp	.Lfailed
.Lsend:
	movw	$0x3f8, %dx
	movb	%bl, %al
	outb	%al, %dx
	jmp	.Lnext
.Ldrain:
	movw	$0x3fd, %dx
	movl	$0x10000, %ecx
.Lempty:
	inb	%dx, %al
	cmpb	$0xff, %al
	je	.Lfailed
	testb	$0x40, %al
	jnz	.Lcontinue
	loop	.Lempty
	jmp	.Lfailed
.Lcontinue:
	jmp	bootblock_pre_c_entry

.Lpci_failed:
	movw	$0xcf8, %dx
	movl	%esi, %eax
	outl	%eax, %dx
	jmp	.Lfailed
.Lsio_failed:
	movw	$0x2e, %dx
	movb	$0xaa, %al
	outb	%al, %dx
.Lfailed:
	post_code(POSTCODE_HW_INIT_FAILURE)
.Lhalt:
	cli
	hlt
	jmp	.Lhalt

.Lbanner:
	.asciz "X99Z-V500 pre-CAR UART ready\r\n"
