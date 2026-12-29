/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/mmio.h>
#include <commonlib/helpers.h>
#include <console/console.h>
#include <cpu/x86/cr.h>
#include <cpu/x86/msr.h>
#include <cpu/x86/pae.h>
#include <cpu/x86/mtrr.h>
#include <lib.h>
#include "memory_map.h"

/* Destructive tests only while the board monitor and stack live in CAR.
 * Never use partial CPU stores on uninitialized ECC lines. */
#define WINDOW_SIZE (1u << 20)
#define TEST_BASE (16u * WINDOW_SIZE)
#define LINE_BYTES 64u
#define ROW_STEP 8192u
#define PATTERN HSWEP_DRAM_PATTERN

static void probe_store(uintptr_t line)
{
	uint32_t value = line ^ PATTERN;
	asm volatile (
		".irp off,0,4,8,12,16,20,24,28,32,36,40,44,48,52,56,60\n"
		"movnti %1, \\off(%0)\n"
		".endr\n" :: "r"(line), "r"(value) : "memory");
}

/* Vary every beat of a burst to exercise DQ transitions as well as addresses.
 * The odd multiplier maps each aligned word to a distinct 32-bit pattern. */
static uint32_t data_pattern(uintptr_t address)
{
	return (address >> 2) * 0x9e3779b9u ^ PATTERN;
}

/* The WC range is temporary. Read through the original UC mapping only
 * after all 16 dwords have reached the same cache-line transaction. */
static bool write_window(uintptr_t start, size_t step)
{
	int index = acquire_and_configure_mtrr(start, WINDOW_SIZE, MTRR_TYPE_WRCOMB);
	if (index < 0)
		return false;
	for (uintptr_t line = start; line < start + WINDOW_SIZE; line += step) {
		if (step == LINE_BYTES) {
			for (unsigned int i = 0; i < LINE_BYTES; i += 4)
				write32((void *)(line + i), data_pattern(line + i));
		} else {
			probe_store(line);
		}
		asm volatile ("mfence" ::: "memory");
	}
	clear_var_mtrr(index);
	return true;
}

static bool check_window(uintptr_t start, size_t step)
{
	unsigned int errors = 0;
	uint32_t diff[2] = { 0 };
	for (uintptr_t line = start; line < start + WINDOW_SIZE; line += step) {
		for (unsigned int i = 0; i < LINE_BYTES; i += 4) {
			uint32_t actual = read32((void *)(line + i));
			uint32_t expected = step == LINE_BYTES ? data_pattern(line + i) :
				(line ^ PATTERN);
			uint32_t delta = actual ^ expected;
			if (delta && !errors)
				printk(BIOS_ERR, "MAP mismatch %08lx expected=%08x actual=%08x\n",
				       (unsigned long)(line + i), expected, actual);
			errors += delta != 0;
			diff[(i / 4) % 2] |= delta;
		}
	}
	if (step == LINE_BYTES || errors)
		printk(BIOS_INFO, "MAP window %08lx errors=%u diff=%08x\n",
		       (unsigned long)start, errors, diff[0] | diff[1]);
	if (errors)
		printk(BIOS_INFO, "MAP xor64 %08lx mask=%08x%08x\n",
		       (unsigned long)start, diff[1], diff[0]);
	return !errors;
}

static bool check_rows(void)
{
	/* Check both sides of the first RIR boundary, then each successive
	 * address bit through TOLM. Fill every window before reading any. */
	static const uint16_t mb[] = {
		16, 63, 127, 255, 511, 512, 768, 1023, 1024, 1536, 1792, 1920,
		1984, 2016, 2032, 2040, 2044, 2046, 2047,
	};
	for (unsigned int i = 0; i < ARRAY_SIZE(mb); i++)
		if (!write_window(mb[i] * WINDOW_SIZE, ROW_STEP))
			return false;
	bool ok = true;
	for (unsigned int i = 0; i < ARRAY_SIZE(mb); i++)
		ok &= check_window(mb[i] * WINDOW_SIZE, ROW_STEP);
	printk(BIOS_INFO, "MAP rows %u %s\n",
	       (unsigned int)ARRAY_SIZE(mb) * (WINDOW_SIZE / ROW_STEP), ok ? "passed" : "failed");
	return ok;
}

static bool probe_supported(uint32_t low_mib)
{
	return low_mib >= 34 && low_mib <= 2048 && (rdmsr(MTRR_CAP_MSR).lo & MTRR_CAP_WC);
}

bool hswep_test_dram(uint32_t low_mib)
{
	return probe_supported(low_mib) && write_window(TEST_BASE, LINE_BYTES) &&
	       !ram_check_noprint_nodie(TEST_BASE);
}

bool hswep_probe_dram(char command, uint32_t low_mib)
{
	if (command == 'T')
		return hswep_test_dram(low_mib);
	if (!probe_supported(low_mib))
		return false;
	if (command == 'Z')
		return low_mib == 2048 && check_rows();
	if (command != 'V')
		return false;

	uintptr_t windows[] = { TEST_BASE, 2 * TEST_BASE, (low_mib - 1) * WINDOW_SIZE };
	for (unsigned int i = 0; i < ARRAY_SIZE(windows); i++)
		if (!write_window(windows[i], LINE_BYTES))
			return false;
	bool ok = true;
	for (unsigned int i = 0; i < ARRAY_SIZE(windows); i++)
		ok &= check_window(windows[i], LINE_BYTES);
	return ok;
}

/* The page tables, stack and monitor all remain in CAR. Only this
 * virtual window is remapped, with a matching physical WC MTRR. */
static uint8_t page_tables[PAE_PGTL_SIZE] __aligned(PAE_PGTL_ALIGN);

/* No reads or partial writes within this WC window. walk_range() drains
 * the complete lines with MFENCE before changing the PAE mapping or MTRR.
 */
static __attribute__((target("sse2"))) void fill_window(uintptr_t start, uintptr_t end,
						    uint32_t pattern)
{
	if (start >= end)
		return;
	asm volatile (
		"movd %2, %%xmm0\n"
		"pshufd $0, %%xmm0, %%xmm0\n"
		"1:\n"
		".irp off,0,16,32,48\n"
		"movntdq %%xmm0, \\off(%0)\n"
		".endr\n"
		"add $64, %0\n"
		"cmp %1, %0\n"
		"jb 1b\n"
		: "+&r"(start) : "r"(end), "r"(pattern) : "xmm0", "cc", "memory");
}

static __attribute__((target("sse4.1"))) bool walk_lines(uintptr_t start, uintptr_t end,
		uint32_t tag, enum hswep_walk mode, bool verify, uint64_t phys)
{
	unsigned int step = mode == DRAM_SAMPLE ? ROW_STEP : LINE_BYTES;
	if (mode == DRAM_CLEAR || mode == DRAM_FILL_PATTERN) {
		fill_window(start, end, mode == DRAM_CLEAR ? 0 : PATTERN);
		return true;
	}
	for (uintptr_t line = start; line < end; line += step, tag += step / LINE_BYTES) {
		uint32_t value = PATTERN ^ tag;
		if (mode == DRAM_CHECK_ZERO || mode == DRAM_CHECK_PATTERN)
			value = mode == DRAM_CHECK_ZERO ? 0 : PATTERN;
		if (!verify) {
			asm volatile (
				"movd %1, %%xmm0\n"
				"pshufd $0, %%xmm0, %%xmm0\n"
				".irp off,0,16,32,48\n"
				"movntdq %%xmm0, \\off(%0)\n"
				".endr\n" :: "r"(line), "r"(value) : "xmm0", "memory");
			asm volatile ("mfence" ::: "memory");
			continue;
		}
		unsigned int different;
		asm volatile (
			"movd %2, %%xmm0\n"
			"pshufd $0, %%xmm0, %%xmm0\n"
			"pxor %%xmm2, %%xmm2\n"
			".irp off,0,16,32,48\n"
			"movntdqa \\off(%1), %%xmm1\n"
			"pxor %%xmm0, %%xmm1\n"
			"por %%xmm1, %%xmm2\n"
			".endr\n"
			"ptest %%xmm2, %%xmm2\n"
			"setnz %b0" : "=q"(different) : "r"(line), "r"(value)
			: "xmm0", "xmm1", "xmm2", "cc", "memory");
		if ((uint8_t)different) {
			printk(BIOS_ERR, "DRAM mismatch at %llx expected=%08x\n",
			       (unsigned long long)(phys + line - start), value);
			for (unsigned int off = 0; off < LINE_BYTES; off += 4) {
				uint32_t actual = read32((void *)(line + off));
				if (actual != value)
					printk(BIOS_ERR, "DRAM +%02x read=%08x xor=%08x\n",
					       off, actual, actual ^ value);
			}
			return false;
		}
	}
	return true;
}

void *hswep_map_window(const struct hswep_dram_window *ctx, uint64_t address)
{
	const uintptr_t window = 64 * MiB;
	uint64_t page = ALIGN_DOWN(address, (uint64_t)PAE_VMEM_SIZE);

	/* Drain the last WC mapping before moving its physical base. */
	asm volatile ("mfence" ::: "memory");
	wrmsr(MTRR_PHYS_BASE(ctx->index), (msr_t){ .raw = page | MTRR_TYPE_WRCOMB });
	pae_map_2M_page(page_tables, page, (void *)window);
	return (void *)(window + (uintptr_t)(address - page));
}

static bool walk_range(const struct hswep_dram_range *range, const struct hswep_dram_window *ctx,
		       enum hswep_walk mode, bool verify)
{
	for (uint64_t addr = range->start; addr < range->end; ) {
		uint64_t page = ALIGN_DOWN(addr, (uint64_t)PAE_VMEM_SIZE);
		uint64_t end = MIN(page + PAE_VMEM_SIZE, range->end);
		if (addr == range->start || !(addr & (GiB - 1)))
			printk(BIOS_INFO, "DRAM %s %llu MiB\n", verify ? "read" : "write",
			       (unsigned long long)(addr >> 20));
		uintptr_t start = (uintptr_t)hswep_map_window(ctx, addr);
		if (!walk_lines(start, start + (end - addr), addr >> 6, mode, verify, addr))
			return false;
		/* The next mapping or close drains this page exactly once. */
		addr = end;
	}
	return true;
}

bool hswep_open_window(struct hswep_dram_window *ctx)
{
	ctx->cr3 = read_cr3();
	ctx->cr4 = read_cr4();
	if ((read_cr0() & (CR0_PG | CR0_EM | CR0_TS)) || (ctx->cr4 & CR4_PAE) ||
	    !(rdmsr(MTRR_CAP_MSR).lo & MTRR_CAP_WC))
		return false;
	ctx->index = get_free_var_mtrr();
	if (ctx->index < 0 || init_pae_pagetables(page_tables))
		return false;
	write_cr4(read_cr4() | CR4_OSFXSR);
	set_var_mtrr(ctx->index, 0, PAE_VMEM_SIZE, MTRR_TYPE_WRCOMB);
	return true;
}

void hswep_close_window(const struct hswep_dram_window *ctx)
{
	asm volatile ("mfence" ::: "memory");
	clear_var_mtrr(ctx->index);
	paging_disable_pae();
	write_cr3(ctx->cr3);
	write_cr4(ctx->cr4);
}

bool hswep_walk_dram(const struct hswep_memory_map *map, enum hswep_walk mode)
{
	struct hswep_dram_range ranges[HSWEP_DRAM_RANGES];
	unsigned int count = hswep_dram_ranges(map, ranges);
	struct hswep_dram_window ctx;
	if (!count || !hswep_open_window(&ctx))
		return false;
	printk(BIOS_INFO, "DRAM PAE low=%u top=%u MiB mode=%u\n", map->low_mib, map->top_mib, mode);
	bool ok = true;
	unsigned int passes = mode == DRAM_CLEAR || mode == DRAM_FILL_PATTERN ? 1 : 2;
	bool read_only = mode == DRAM_CHECK_ZERO || mode == DRAM_CHECK_PATTERN;
	for (unsigned int pass = read_only; pass < passes && ok; pass++)
		for (unsigned int i = 0; i < count && ok; i++)
			ok = walk_range(&ranges[i], &ctx, mode, pass);
	hswep_close_window(&ctx);
	return ok;
}
