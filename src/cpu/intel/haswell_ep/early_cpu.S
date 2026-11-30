/* SPDX-License-Identifier: GPL-2.0-only */

#include <cpu/x86/lapic_def.h>
#include <cpu/x86/post_code.h>

.section .text.hswep_early_cpu, "ax", @progbits
.code32
.global hswep_early_cpu_init

/*
 * Prepare the BSP's local APIC for the non-evict CAR code, which sends
 * an INIT IPI through the default xAPIC MMIO address.
 *
 * The caller has qualified CPUID and established the console route.
 * No stack is available. Preserve ESP and MM0-MM2; EBP is the return
 * address. Do not attempt an x2APIC-to-xAPIC transition.
 */
hswep_early_cpu_init:
	post_code(POSTCODE_HSWEP_APIC_INIT)
	movl	$LAPIC_BASE_MSR, %ecx
	rdmsr
	testl	$LAPIC_BASE_MSR_BOOTSTRAP_PROCESSOR, %eax
	jz	.Lfailed
	testl	$LAPIC_BASE_MSR_X2APIC_MODE, %eax
	jnz	.Lfailed

	/* Address bits above 4 GiB must also be cleared for the MMIO base. */
	testl	%edx, %edx
	jnz	.Lset_base
	movl	%eax, %ebx
	andl	$(LAPIC_BASE_MSR_ADDR_MASK | LAPIC_BASE_MSR_ENABLE), %ebx
	cmpl	$(LAPIC_DEFAULT_BASE | LAPIC_BASE_MSR_ENABLE), %ebx
	je	.Ldone

.Lset_base:
	andl	$~LAPIC_BASE_MSR_ADDR_MASK, %eax
	orl	$(LAPIC_DEFAULT_BASE | LAPIC_BASE_MSR_ENABLE), %eax
	xorl	%edx, %edx
	wrmsr
	rdmsr
	testl	%edx, %edx
	jnz	.Lfailed
	andl	$(LAPIC_BASE_MSR_ADDR_MASK | LAPIC_BASE_MSR_BOOTSTRAP_PROCESSOR | \
		  LAPIC_BASE_MSR_X2APIC_MODE | LAPIC_BASE_MSR_ENABLE), %eax
	cmpl	$(LAPIC_DEFAULT_BASE | LAPIC_BASE_MSR_BOOTSTRAP_PROCESSOR | \
		  LAPIC_BASE_MSR_ENABLE), %eax
	jne	.Lfailed

.Ldone:
	jmp	*%ebp

.Lfailed:
	post_code(POSTCODE_HSWEP_APIC_FAILURE)
.Lhalt:
	cli
	hlt
	jmp	.Lhalt
