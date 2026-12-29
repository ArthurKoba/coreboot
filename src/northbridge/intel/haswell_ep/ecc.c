/* SPDX-License-Identifier: GPL-2.0-only */

#include <commonlib/helpers.h>
#include <console/console.h>
#include <cpu/x86/msr.h>
#include <timer.h>
#include "ecc.h"
#include "early_fabric.h"
#include "raminit_internal.h"
#include "romstage.h"

struct hswep_mca_record hswep_read_mca(unsigned int bank)
{
	msr_t status = rdmsr(IA32_MC_STATUS(bank));

	if (!mca_valid(status))
		return (struct hswep_mca_record){ 0 };
	return (struct hswep_mca_record) {
		.status = status.raw,
		.addr = mca_addrv(status) ? msr_read(IA32_MC_ADDR(bank)) : 0,
		.misc = mca_miscv(status) ? msr_read(IA32_MC_MISC(bank)) : 0,
	};
}

/* Warm RESET can retain records across boots. Snapshot before SPD and
 * compare every valid field, without acknowledging any machine checks.
 * Destructive diagnostics still require a completely clean starting point. */
bool hswep_check_mca(enum hswep_mca_check mode)
{
	static struct hswep_mca_record before[MCA_BANKS_MASK];
	const unsigned int banks = mca_get_bank_count();
	bool clean = true;

	for (unsigned int bank = 0; bank < banks; bank++) {
		struct hswep_mca_record record = hswep_read_mca(bank);
		if (!record.status) {
			if (mode == HSWEP_MCA_SNAPSHOT)
				before[bank].status = 0;
			continue;
		}
		if (mode == HSWEP_MCA_DELTA && before[bank].status == record.status &&
		    before[bank].addr == record.addr && before[bank].misc == record.misc)
			continue;
		const bool prior = mode == HSWEP_MCA_SNAPSHOT;
		if (prior)
			before[bank] = record;
		else
			clean = false;
		printk(prior ? BIOS_WARNING : BIOS_ERR,
		       "%s MC%u_STATUS=%016llx addr=%llx misc=%llx\n",
		       prior ? "MCA before SPD" : "ECC", bank, (unsigned long long)record.status,
		       (unsigned long long)record.addr, (unsigned long long)record.misc);
	}
	return clean;
}

/* FFE35782: the compare flag selects read instead of write (subsequence
 * type zero). Capture both halves and the ECC byte before the next launch. */
static bool sweep(volatile uint8_t *ras, volatile uint8_t *csr, volatile uint8_t *aux,
		  unsigned int ch, unsigned int ranks, bool reverse, bool compare,
		  const uint32_t pattern[2])
{
	volatile uint8_t *seq = ras + 0x310 + 0x50 * ch;
	uint32_t config = read32(seq) & ~BIT(20);
	if (!imc_write_checked(seq, compare ? config : config | BIT(20)))
		return false;
	for (unsigned int i = 0; i < ranks; i++) {
		unsigned int rank = reverse ? ranks - 1 - i : i;
		uint32_t word = pattern ? pattern[rank] : 0;
		struct stopwatch sw;
		uint32_t errors = 0, dq0;

		if ((!i || (pattern && pattern[0] != pattern[1])) &&
		    !hswep_iosav_constant(aux, word))
			return false;
		if (!imc_write_checked(ras + 0x2ac + 4 * ch, rank))
			return false;
		stopwatch_init(&sw);
		bool ok = hswep_iosav_run_rank(ras, ch);
		if (CONFIG(HASWELL_EP_DIAGNOSTICS) && ok && compare)
			tx_errors(csr, &errors, &dq0);
		printk(BIOS_INFO, "ECC IOSAV CH%u R%u %s %08x ms=%u done=%u errors=%05x\n",
		       ch, rank, compare ? "compare" : "write", word,
		       (unsigned int)stopwatch_duration_msecs(&sw), ok, errors);
		if (!ok || errors)
			return false;
	}
	return true;
}

/* AAX99018 BA, FFE35782 and FFE34643. One monolithic DDR4 rank
 * per launch. The subsequence length is log2(cache lines per rank).
 * Only the RAS sequence word has a 0x50 channel stride. */
static bool scrub_channel(volatile uint8_t *ras, volatile uint8_t *csr,
			  volatile uint8_t *aux, unsigned int ch,
			  const struct dimm_attr_ddr4_st *dimm, enum hswep_ecc_mode mode)
{
	const bool half = read32(ras + 0x200) & BIT(5);
	const unsigned int cols = dimm->column_bits - (half ? 2 : 3);
	const unsigned int rows = dimm->row_bits;
	const unsigned int banks = dimm->bank_address_bits + dimm->bank_group_bits;
	const unsigned int length = cols + rows + banks;
	if (rows > 17 || cols > 10 || banks > 4 ||
	    ((1ULL << length) * dimm->ranks >> (14 + half)) != dimm->size_mb)
		return false;

	const uint32_t last = ((BIT(banks) - 1) << 24) | ((BIT(cols) - 1) << 3);
	const unsigned int offset = 4 * ch;
	struct iosav_register regs[] = {
		/* FFE30AFF, mode 10: release the per-rank overrides for a
		 * full sweep. The short row command masks do not apply here. */
		{ csr, 0x538, 0, UINT32_MAX },
		{ csr, 0x53c, 0, UINT32_MAX },
		{ aux, 0x524, 0, UINT32_MAX },
		{ csr, 0x540, 0, 0x8000003f },
		{ csr, 0x548, half ? 0xff033001 : 0xffff3001, UINT32_MAX },
		{ csr, 0x4a0, 0, UINT32_MAX },
		{ csr, 0x500, 0, UINT32_MAX },
		{ aux, 0x534, 0x4049, UINT32_MAX },
		{ aux, 0x50c, 0xaaaaaa, 0xffffff },
		{ aux, 0x510, 0xcccccc, 0xffffff },
		{ aux, 0x514, 0xf0f0f0, 0xffffff },
		{ aux, 0x518, 0xaaaaaa, 0xffffff },
		{ aux, 0x51c, 0xcccccc, 0xffffff },
		{ aux, 0x520, 0xf0f0f0, 0xffffff },
		{ ras, 0x310 + 0x50 * ch, BIT(26) | BIT(20) | length, 0x04f0ffff },
		{ ras, 0x23c + offset, 0, UINT32_MAX },
		{ ras, 0x468 + offset, 0, UINT32_MAX },
		{ ras, 0x24c + offset, last, UINT32_MAX },
		{ ras, 0x478 + offset, BIT(rows) - 1, UINT32_MAX },
		{ ras, 0x26c + offset, 0, UINT32_MAX },
		{ ras, 0x27c + 8 * ch, (cols << 26) | 0x4001, UINT32_MAX },
		{ ras, 0x280 + 8 * ch, ((cols + rows) << 4) | 1, UINT32_MAX },
		{ ras, 0x450 + offset, 0, UINT32_MAX },
		{ ras, 0x2ec, 0xffff, 0xffff },
		{ ras, 0x314, 0x21000202, 0x25001f1f },
		{ ras, 0x2ac + offset, 0, UINT32_MAX },
	};

	if (!iosav_save_registers(regs, ARRAY_SIZE(regs)))
		return false;

	volatile uint8_t *ctrl = ras + 0x208 + offset;
	/* Keep all populated ranks in the refresh set during the sweep.
	 * The IOSAV rank selector is independent of the CKE mask. */
	uint32_t control = (read32(ctrl) & 0x6f) | 0x580;
	bool ok = imc_write_checked(ctrl, control) &&
		  iosav_apply_registers(regs, ARRAY_SIZE(regs), ch);
	const bool reverse = CONFIG(HASWELL_EP_DIAGNOSTICS) && mode == HSWEP_ECC_REVERSE;
	/* Raw IOSAV data is not a CPU ECC codeword. Compare it while IOSAV
	 * still owns all nine lanes, then initialize the ranks with zeros. */
	if (CONFIG(HASWELL_EP_DIAGNOSTICS) && ok && mode != HSWEP_ECC_ZERO) {
		/* Write both ranks before reading either. Complementary pairs
		 * expose an aliased rank selector as well as stuck data bits.
		 */
		static const uint32_t patterns[][2] = {
			{ HSWEP_DRAM_PATTERN, HSWEP_DRAM_PATTERN },
			{ 0, UINT32_MAX }, { UINT32_MAX, 0 },
			{ 0xaaaaaaaa, 0x55555555 }, { 0x55555555, 0xaaaaaaaa },
			{ HSWEP_DRAM_PATTERN, ~HSWEP_DRAM_PATTERN },
			{ ~HSWEP_DRAM_PATTERN, HSWEP_DRAM_PATTERN },
		};
		const bool pairs = mode == HSWEP_ECC_RANKS;
		unsigned int end = pairs ? ARRAY_SIZE(patterns) : 1;

		for (unsigned int i = pairs ? 1 : 0; ok && i < end; i++) {
			ok = sweep(ras, csr, aux, ch, dimm->ranks, reverse, false, patterns[i]);
			if (ok && mode == HSWEP_ECC_HOLD)
				mdelay(1000);
			if (ok)
				ok = sweep(ras, csr, aux, ch, dimm->ranks, reverse, true,
					   patterns[i]);
		}
	}
	if (ok)
		ok = sweep(ras, csr, aux, ch, dimm->ranks, reverse, false, NULL);
	if (!rcven_quiesce(ras))
		return false;
	write32(ctrl, read32(ctrl) & ~BIT(7));
	return iosav_restore_registers(regs, ARRAY_SIZE(regs)) && ok;
}

bool hswep_iosav_scrub(const struct hswep_memory_map *map, const struct hswep_decoders *dev,
		       enum hswep_ecc_mode mode)
{
	struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL];
	int bus = hswep_uncore_bus();
	if (bus < 0 || !mainboard_get_dimm_slots(hswep_spd_inventory(), slots))
		return false;

	volatile uint8_t *ras = (void *)HSWEP_ECAM_FN(bus, 19, 1);
	struct iosav_register control[HSWEP_CHANNELS] = { 0 };
	if (read32(ras) != 0x2f718086 || (read32(ras + 0x200) & 5))
		return false;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		control[ch].base = ras;
		control[ch].offset = 0x208 + 4 * ch;
		/* FFE34643 only disarms bit 7 on the other channels. */
		control[ch].mask = BIT(7);
	}
	if (!iosav_save_registers(control, ARRAY_SIZE(control)))
		return false;
	bool ok = iosav_apply_registers(control, ARRAY_SIZE(control), 0);
	for (unsigned int ch = 0; ok && ch < HSWEP_CHANNELS; ch++) {
		if (!map->rank_mask[ch])
			continue;
		const struct dimm_attr_ddr4_st *dimm = slots[ch][0].dimm;
		void *aux = (void *)HSWEP_ECAM_FN(bus, 20 + ch / 2, 2 + ch % 2);
		ok = dimm && dimm->ecc_extension && dimm->monolithic &&
		     (dimm->ranks == 2 || (dimm->ranks == 1 && mode != HSWEP_ECC_RANKS)) &&
		     map->rank_mask[ch] == BIT(dimm->ranks) - 1 &&
		     scrub_channel(ras, dev->csr[ch], aux, ch, dimm, mode);
	}
	if (!rcven_quiesce(ras))
		return false;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++)
		control[ch].mask = UINT32_MAX;
	return iosav_restore_registers(control, ARRAY_SIZE(control)) && ok;
}

static bool initialize_ecc(const struct hswep_memory_map *map)
{
	const struct hswep_decoders *dev = hswep_current_decoders();
	struct stopwatch sw;

	if (read32(dev->imc + IMC_MCMTR) != training_mode(true))
		return false;
	stopwatch_init(&sw);
	if (!hswep_iosav_scrub(map, dev, HSWEP_ECC_ZERO)) {
		printk(BIOS_ERR, "IMC IOSAV ECC initialization failed\n");
		return false;
	}
	printk(BIOS_INFO, "IMC IOSAV ECC initialized in %u ms\n",
	       (unsigned int)stopwatch_duration_msecs(&sw));
	return true;
}

/* Both profiles must complete NORMAL and the CPU test before CBMEM. */
bool hswep_finish_boot_memory(void)
{
	const struct hswep_memory_map *map = hswep_current_map();

	if (!hswep_check_mca(HSWEP_MCA_DELTA) || (map->ecc && !initialize_ecc(map)))
		return false;
	if (!hswep_finish_memory() || !hswep_check_mca(HSWEP_MCA_DELTA)) {
		hswep_abort_memory();
		return false;
	}
	return true;
}
