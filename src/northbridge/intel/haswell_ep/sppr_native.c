/* SPDX-License-Identifier: GPL-2.0-only */

#include <commonlib/helpers.h>
#include <console/console.h>
#include <string.h>
#include "raminit_internal.h"
#include "sppr_native.h"

/* Training owns the FIFO and pattern SRAM until NORMAL. Both are scratch.
 * Restore the persistent configuration before returning to the UART.
 */
#define ACTIVE (IMC_PHY_ACTIVE | IMC_DIMM_RESET_N)
#define CONTROL(ch) (0x208 + 4 * (ch))
#define SOFT (1u << 5)
#define HARD (1u << 13)

struct row_io {
	volatile uint8_t *global, *ras, *csr, *aux;
	unsigned int ch, rank;
	struct hswep_ddrio_feedback_config ddrio;
	uint32_t mr0, mr4, cke, mode, state, selector;
	uint32_t nibbles;
	bool entered, refresh_suspended;
	unsigned int launches;
};

struct saved_reg {
	volatile uint8_t *addr;
	uint32_t value;
};

static const uint16_t channel_regs[] = {
	0x4a0, 0x500, 0x504, 0x508, 0x50c, 0x510, 0x514, 0x518, 0x52c,
	0x538, 0x53c, 0x540, 0x544, 0x548, 0x54c, 0x550, 0x554, 0x704,
};
static const uint16_t aux_regs[] = { 0x50c, 0x510, 0x514, 0x518, 0x51c, 0x520, 0x524, 0x530, 0x534 };
static const uint16_t ras_regs[] = { 0x23c, 0x24c, 0x26c, 0x2ac, 0x450, 0x468, 0x478 };

#define REG_COUNT (HSWEP_CHANNELS + ARRAY_SIZE(channel_regs) + ARRAY_SIZE(aux_regs) + \
		   ARRAY_SIZE(ras_regs) + 4)

static bool snapshot(struct row_io *io, struct saved_reg *regs)
{
	unsigned int n = 0;
	unsigned int ch = io->ch;

	if (read32(io->global + IMC_INIT_STATE) != (ACTIVE | IMC_REFRESH_ENABLE) ||
	    read32(io->global + IMC_MCMTR) != training_mode(io->ddrio.ecc) ||
	    (read32(io->ras + 0x200) & 5))
		return false;
	for (unsigned int i = 0; i < HSWEP_CHANNELS; i++)
		regs[n++].addr = io->ras + CONTROL(i);
	for (unsigned int i = 0; i < ARRAY_SIZE(ras_regs); i++)
		regs[n++].addr = io->ras + ras_regs[i] + 4 * ch;
	regs[n++].addr = io->ras + 0x27c + 8 * ch;
	regs[n++].addr = io->ras + 0x280 + 8 * ch;
	regs[n++].addr = io->ras + 0x310 + 0x50 * ch;
	regs[n++].addr = io->ras + 0x318 + 0x50 * ch;
	for (unsigned int i = 0; i < ARRAY_SIZE(channel_regs); i++)
		regs[n++].addr = io->csr + channel_regs[i];
	for (unsigned int i = 0; i < ARRAY_SIZE(aux_regs); i++)
		regs[n++].addr = io->aux + aux_regs[i];
	for (unsigned int i = 0; i < n; i++) {
		regs[i].value = read32(regs[i].addr);
		if (regs[i].value == UINT32_MAX || (i < HSWEP_CHANNELS && (regs[i].value & 5)))
			return false;
	}
	io->cke = read32(io->csr + IOSAV_CH_RANK);
	io->mode = read32(io->csr + 0x500);
	io->state = read32(io->csr + 0x704);
	io->selector = read32(io->aux + 0x530);
	uint32_t present = io->cke & 0xff;

	return (present & (1u << io->rank)) && (io->cke & IOSAV_CKE_MASK) == iosav_rank_bits(present);
}

static bool restore(struct row_io *io, const struct saved_reg *regs)
{
	if (!rcven_quiesce(io->ras))
		return false;
	bool ok = true;

	for (unsigned int i = REG_COUNT; i; i--)
		ok &= imc_write_checked(regs[i - 1].addr, regs[i - 1].value);
	if (io->refresh_suspended) {
		ok &= reset_sampling(io->global, ACTIVE);
		ok &= imc_write_checked(io->global + IMC_INIT_STATE, ACTIVE | IMC_REFRESH_ENABLE);
	}
	return ok && !io->entered;
}

static void update(volatile uint8_t *addr, uint32_t mask, uint32_t value)
{
	write32(addr, (read32(addr) & ~mask) | value);
}

enum workload { WRITE_ROW, READ_ROW, SELECT_DEVICE, PRECHARGE, READ_SELECT, WRITE_TRACE, READ_TRACE };

/* FFE31337, FFE30AFF, FFE34452. DDR4 monolithic devices, slot zero,
 * one rank, 10 column bits. One shared start for exactly one channel.
 */
static void configure(struct row_io *io, enum workload work)
{
	volatile uint8_t *c = io->csr, *r = io->ras, *a = io->aux;
	unsigned int ch = io->ch;
	bool ca = work == PRECHARGE;
	bool single = work == SELECT_DEVICE || work == READ_SELECT;
	unsigned int length = ca ? 2 : single ? 0 :
		(read32(r + 0x200) & 0x20) ? 8 : 7;
	bool read = work == READ_ROW || work == READ_SELECT || work == READ_TRACE;
	uint32_t sequence = (read ? 0 : 1u << 20) | length;
	uint32_t control = (read32(r + CONTROL(ch)) & 0x6f) | 0x580 | (ca ? 1u << 19 : 0);

	write32(c + 0x54c, 0);
	write32(c + 0x550, 0);
	write32(c + 0x554, io->ddrio.ecc ? 0 : 0xff);
	update(c + 0x544, 0xff, 0);
	/* FFE3500E clears both overrides for normal data traffic.
	 * Only the command and device-select sequences force all ranks.
	 */
	uint32_t override = ca || work == SELECT_DEVICE ? 0xff : 0;

	update(c + 0x538, 0xff, override);
	update(c + 0x53c, 0xff, override);
	update(c + 0x540, 0x8000003f, 0);
	write32(r + CONTROL(ch), control);
	update(r + 0x310 + ch * 0x50, 0x00f0ffff, sequence);
	if (ca)
		update(r + 0x318 + ch * 0x50, 0x00f0ffff, length);
	write32(c + 0x548, 0xffff3001 &
		((read32(r + 0x200) & 0x20) ? 0xff03ffff : UINT32_MAX));
	if (!ca) {
		write32(r + 0x2ac + 4 * ch, io->rank);
		write32(r + 0x450 + 4 * ch, 0);
	}
	write32(a + 0x534, ca ? 0x4092 : 0x4049);
	write32(c + 0x4a0, ca ? 0x30000 : 0);
	for (unsigned int i = 0; i < 2; i++) {
		unsigned int off = 0x50c + 12 * i;

		write32(a + off, ca ? (ch & 1 ? 0x555000 : 0xffff00) : 0xaaaaaa);
		write32(a + off + 4, ca ? (ch & 1 ? 0x555 : 0xffff) : 0xcccccc);
		write32(a + off + 8, 0xf0f0f0);
	}
}

static void address(struct row_io *io, const struct hswep_sppr_fields *f, enum workload work)
{
	volatile uint8_t *r = io->ras;
	unsigned int ch = io->ch;
	bool ca = work == PRECHARGE;
	uint32_t rank = io->rank << 24;

	write32(r + 0x23c + 4 * ch, ca ? 0 : f->ras_23c);
	write32(r + 0x468 + 4 * ch, ca ? rank : f->ras_468);
	write32(r + 0x24c + 4 * ch, ca ? 0x07000ff8 : f->ras_24c);
	write32(r + 0x478 + 4 * ch, ca ? rank | 0x1000 : f->ras_478);
	write32(r + 0x27c + 8 * ch, ca ? 0x80030000 :
		(work == SELECT_DEVICE || work == READ_SELECT) ? 0 : 1);
	write32(r + 0x280 + 8 * ch, ca ? 0x204 : 0);
	write32(r + 0x26c + 4 * ch, 0);
}

/* CA selector 3e. Only FIFO entry 4 asserts CS. The first nine
 * entries carry A10 and PRE, the remaining seven are deselected.
 */
static void precharge_fifo(struct row_io *io)
{
	volatile uint8_t *c = io->csr;

	write32(c + 0x52c, 0);
	for (unsigned int i = 0; i < 16; i++) {
		uint32_t cs = i == 4 ? 0x3ff & ~(1u << io->rank) : 0x3ff;

		write32(c + 0x530, i < 9 ? 0x400 : 0);
		write32(c + 0x534, 0xbf000000 | (i < 9 ? 0xa000 : 0xf000) | cs);
	}
	write32(c + 0x500, (io->mode & ~1u) | 0xe);
	write32(c + 0x50c, 0x5555);
	write32(c + 0x510, 0x3333);
	write32(c + 0x514, 0xf0f);
	write32(c + 0x518, 0xff);
	write32(c + 0x508, 0x1111);
}

static bool run(struct row_io *io, const struct hswep_sppr_fields *f,
		enum workload work, uint32_t pattern)
{
	volatile uint8_t *a = io->aux;
	bool select = work == SELECT_DEVICE || work == READ_SELECT;
	bool trace = work == WRITE_TRACE || work == READ_TRACE;

	configure(io, work);
	address(io, f, work);
	if (work == PRECHARGE) {
		precharge_fifo(io);
	} else {
		write32(io->csr + 0x500, 0);
		for (unsigned int i = 0; i < (select ? 8 : 64); i++) {
			write32(a + 0x530, (io->selector & ~0x1ffu) | (i % 8) << 6 | i / 8);
			bool drive = select || (trace && (f->aux.xor_524 || (i & 1)));
			uint32_t idle = trace ? UINT32_MAX : pattern;

			write32(a + 0x550, drive ? f->aux.word_550 : idle);
			write32(a + 0x554, drive ? f->aux.word_554 : idle);
		}
		write32(a + 0x524, (select || trace) ? f->aux.xor_524 : 0);
	}
	io->launches++;
	if (hswep_iosav_launch(io->ras, io->ch))
		return true;

	static const char *const names[] = {
		[WRITE_ROW] = "write", [READ_ROW] = "read",
		[READ_TRACE] = "read-trace",
		[READ_SELECT] = "read-select", [WRITE_TRACE] = "write-trace",
		[SELECT_DEVICE] = "select", [PRECHARGE] = "precharge",
	};

	printk(BIOS_ERR, "IOSAV %s CH%u rank=%u bg=%u bank=%u row=%04x data=%08x "
	       "step=%u ctrl=%08x seq=%08x init=%08x\n", names[work], io->ch, io->rank,
	       f->target.bank_group, f->target.bank, f->ras_468, pattern, io->launches,
	       read32(io->ras + CONTROL(io->ch)), read32(io->ras + 0x310 + io->ch * 0x50),
	       read32(io->global + IMC_INIT_STATE));
	return false;
}

static bool compare(struct row_io *io, const struct hswep_sppr_fields *f,
		    uint32_t expected, uint32_t *mask)
{
	uint32_t dq0;

	if (!run(io, f, READ_ROW, expected))
		return false;
	tx_errors(io->csr, mask, &dq0);
	return true;
}

/* E00/D00 and A00/900. Exercise both polarities even on the first failure. */
static bool probe(struct row_io *io, const struct hswep_sppr_fields *f, uint32_t *mask)
{
	uint32_t ones, zero;

	if (!run(io, f, WRITE_ROW, UINT32_MAX) || !compare(io, f, UINT32_MAX, &ones) ||
	    !run(io, f, WRITE_ROW, 0) || !compare(io, f, 0, &zero))
		return false;
	io->nibbles = (ones | zero) & (io->ddrio.ecc ? 0x3ffff : 0xffff);
	*mask = hswep_sppr_device_mask(io->nibbles, io->ddrio.device_width, io->ddrio.ecc);
	return true;
}

static bool mrs(struct row_io *io, uint32_t value)
{
	/* Workload staging clears the rank-present bits. Direct MRS uses
	 * the trained rank and CKE masks, including RDIMM B-side inversion.
	 */
	return imc_write_checked(io->csr + IOSAV_CH_RANK, io->cke) &&
	       iosav_mrs(io->ras, io->csr, io->ch, &io->ddrio, value);
}

static bool begin_commands(struct row_io *io, const struct hswep_sppr_fields *f)
{
	io->refresh_suspended = true;
	if (!imc_write_checked(io->global + IMC_INIT_STATE, ACTIVE) ||
	    !run(io, f, PRECHARGE, 0) ||
	    !imc_write_checked(io->csr + 0x704, io->state | BIT(25)))
		return false;
	udelay(1); /* tRP */
	return true;
}

static bool end_commands(struct row_io *io)
{
	if (!imc_write_checked(io->csr + 0x704, io->state) ||
	    !imc_write_checked(io->csr + IOSAV_CH_RANK, io->cke) ||
	    !imc_write_checked(io->global + IMC_INIT_STATE, ACTIVE | IMC_REFRESH_ENABLE))
		return false;
	io->refresh_suspended = false;
	return true;
}

/* A completed IOSAV command is not evidence that the RCD forwarded it.
 * Exercise the same PRE and direct MRS path with a readable MR2 field.
 * MPR0 page 2 echoes RTT_WR. No array writes with modified termination.
 */
static enum hswep_row_status check_mrs(struct row_io *io, const struct hswep_sppr_fields *f,
	const struct hswep_row_session *session, const struct saved_reg *regs,
	struct hswep_row_result *result)
{
	struct hswep_rcven_config cfg = session->training;
	const uint32_t mask = 7u << 9;
	const uint32_t changed = (session->mr2[io->ch] & mask) == BIT(9) ? BIT(10) : BIT(9);
	uint32_t mr[7] = { [2] = (session->mr2[io->ch] & ~mask) | changed, [3] = session->mr3 };
	const uint32_t devices = (io->ddrio.ecc ? 72 : 64) / io->ddrio.device_width;
	const uint32_t all = BIT(devices) - 1;

	if (session->mr2[io->ch] >> 20 != 2 || session->mr3 >> 20 != 3)
		return ROW_INVALID;
	cfg.channel[io->ch].ddrio = io->ddrio;
	for (unsigned int pass = 0; pass < 2; pass++) {
		struct hswep_ppr_caps caps = { 0 };

		if (pass)
			mr[2] = session->mr2[io->ch];
		if (!begin_commands(io, f) || !mrs(io, mr[2]))
			return ROW_UNSAFE;
		udelay(1);
		if (!end_commands(io) || !restore(io, regs))
			return ROW_UNSAFE;
		enum mpr_status status = hswep_read_ppr_caps(&cfg, io->ch, io->rank, mr, &caps);

		if (status == MPR_UNSAFE)
			return ROW_UNSAFE;
		for (unsigned int i = 0; i < HSWEP_CHANNELS; i++)
			if (!imc_write_checked(io->ras + CONTROL(i), 0))
				return ROW_UNSAFE;
		if (pass) {
			result->mr2_restored = caps.valid;
			if (status != MPR_COMPLETE || caps.valid != all)
				return ROW_UNSAFE;
		} else if (status == MPR_COMPLETE) {
			result->mr2_changed = caps.valid;
		}
	}
	return result->mr2_changed == all ? ROW_CLEAN : ROW_CONTROL_FAILED;
}

enum selection_mode { CONTROL_WRITE, A5_ONLY, A5_GUARDED };

static bool program(struct row_io *io, const struct hswep_sppr_fields *f,
		    struct hswep_row_result *result, enum selection_mode mode)
{
	static const enum hswep_sppr_step keys[] = {
		SPPR_GUARD_0, SPPR_GUARD_1, SPPR_GUARD_2, SPPR_GUARD_3,
	};
	const bool guarded = mode == A5_GUARDED;
	const bool soft = mode != CONTROL_WRITE;

	if (!begin_commands(io, f))
		return false;
	io->entered = soft;
	if (!mrs(io, io->mr4 | (soft ? SOFT : 0)))
		return false;
	udelay(1); /* tMOD */
	for (unsigned int i = 0; guarded && i < ARRAY_SIZE(keys); i++) {
		uint32_t guard;

		if (!hswep_sppr_guard_key(keys[i], &guard) || !mrs(io, guard))
			return false;
	}
	/* A timed-out select may already have reached the device. */
	if (soft)
		result->issued = ROW_ISSUE_UNKNOWN;
	if (!run(io, f, SELECT_DEVICE, 0))
		return false;
	if (soft)
		result->issued = ROW_ISSUED;
	udelay(1);
	if (!run(io, f, PRECHARGE, 0))
		return false;
	udelay(1);
	if (!mrs(io, io->mr4))
		return false;
	udelay(1); /* tMOD */
	if (guarded) {
		/* Only the key sequence touched MR0. Leave DLL reset clear. */
		if (!mrs(io, io->mr0 & ~BIT(8)))
			return false;
		udelay(1);
	}
	io->entered = false;
	return end_commands(io);
}

/* A BL8 with every target DQ low and all peers high is an ordinary write
 * outside sPPR. Compare the first burst against that exact signature and
 * the full row against the original mixed data. Never infer a repair just
 * because the command sequencer completed. */
static bool selection_readback(struct row_io *io, const struct hswep_sppr_fields *f,
			       uint32_t *changed, uint32_t *errors)
{
	uint32_t dq0;

	if (!compare(io, f, 0x55555555, changed) || !run(io, f, READ_SELECT, 0))
		return false;
	tx_errors(io->csr, errors, &dq0);
	return true;
}

/* Samsung DDR4 Device Operations Rev. 1.1, section 2.33.1.
 * Test the A5-only protocol once per reset on a clean scratch row.
 * This intentionally allows missing sPPR advertisement in the lab. */
static enum hswep_row_status trial(struct row_io *io, const struct hswep_sppr_fields *f,
				   struct hswep_row_result *result)
{
	const uint32_t all = io->ddrio.ecc ? 0x3ffff : 0xffff;
	uint32_t errors;

	/* Match PRE, MR4, rank overrides and refresh ownership on both
	 * passes. Only A5 changes. A control timeout consumes no repair.
	 */
	if (!run(io, f, WRITE_ROW, 0x55555555) ||
	    !program(io, f, result, CONTROL_WRITE) ||
	    !selection_readback(io, f, &result->control, &result->select_errors))
		return ROW_IO_ERROR;
	if (result->control != all || result->select_errors)
		return ROW_CONTROL_FAILED;
	if (!run(io, f, WRITE_ROW, 0x55555555) ||
	    !compare(io, f, 0x55555555, &errors) || errors)
		return ROW_CONTROL_FAILED;
	if (!program(io, f, result, A5_ONLY) ||
	    !selection_readback(io, f, &result->changed, &result->select_errors))
		return ROW_IO_ERROR;
	const bool ordinary = result->changed == all && !result->select_errors;
	if (!probe(io, f, &result->after))
		return ROW_IO_ERROR;
	if (result->after)
		return ROW_FAILED;
	return ordinary ? ROW_NORMAL_WRITE : ROW_INCONCLUSIVE;
}

/* The pre-memory menu services one short transfer between UART polls.
 * Only the selected devices change value. Re-read the prepared pattern
 * so the DIMM drives DQ. ECC XOR is constant within a burst: if a data
 * byte and its check byte differ, alternate entire transfers instead. */
static struct {
	struct row_io io;
	struct hswep_sppr_fields fields[2];
	struct saved_reg regs[REG_COUNT];
	struct hswep_dq_status state;
} loop;

struct hswep_dq_status hswep_dq_state(void)
{
	return loop.state;
}

enum hswep_row_status hswep_dq_stop(void)
{
	if (!loop.state.mask)
		return ROW_CLEAN;
	loop.state.mask = 0;
	loop.state.masks[0] = loop.state.masks[1] = 0;
	return restore(&loop.io, loop.regs) ? ROW_CLEAN : ROW_UNSAFE;
}

static bool trace_transfer(struct row_io *io, const struct hswep_sppr_fields *f)
{
	if (!f->aux.xor_524)
		return hswep_iosav_launch(io->ras, io->ch);
	return run(io, f, WRITE_ROW, UINT32_MAX) && run(io, f, READ_ROW, UINT32_MAX) &&
	       run(io, f, WRITE_TRACE, 0) && run(io, f, READ_TRACE, 0);
}

enum hswep_row_status hswep_dq_poll(void)
{
	if (!loop.state.mask)
		return ROW_CLEAN;
	/* Ranks share DQ. Only one CS may drive a burst. Reprogram the
	 * selected rank, row and pattern together when changing CS. */
	unsigned int rank = loop.io.rank;
	bool switched = loop.state.masks[rank ^ 1] != 0;

	if (switched) {
		rank ^= 1;
		loop.io.rank = loop.io.ddrio.rank = rank;
	}
	const struct hswep_sppr_fields *fields = &loop.fields[rank];
	bool ok = switched && !fields->aux.xor_524 ?
		run(&loop.io, fields, READ_TRACE, 0) : trace_transfer(&loop.io, fields);

	if (!ok)
		return hswep_dq_stop() == ROW_UNSAFE ? ROW_UNSAFE : ROW_IO_ERROR;
	loop.state.transfers[rank]++;
	loop.state.cycles++;
	return ROW_TRACED;
}

static enum hswep_row_status trace_dq(struct row_io *io, const struct hswep_sppr_fields *f,
				      uint32_t mask, struct hswep_row_result *result)
{
	const unsigned int width = io->ddrio.device_width / 4;
	uint32_t expected = 0;

	for (unsigned int i = 0; mask; mask >>= 1, i++)
		if (mask & 1)
			expected |= ((1u << width) - 1) << (width * i);

	if (!run(io, f, WRITE_ROW, UINT32_MAX) ||
	    !compare(io, f, UINT32_MAX, &result->control) || result->control ||
	    !run(io, f, WRITE_TRACE, 0) ||
	    !compare(io, f, UINT32_MAX, &result->changed))
		return ROW_IO_ERROR;
	if (result->changed != expected)
		return ROW_CONTROL_FAILED;
	return run(io, f, READ_TRACE, 0) ? ROW_TRACED : ROW_IO_ERROR;
}

static bool same_row(const struct hswep_sppr_dimm_row *a, const struct hswep_sppr_dimm_row *b)
{
	return a->channel == b->channel && a->slot == b->slot && a->dimm_rank == b->dimm_rank &&
	       a->bank_group == b->bank_group && a->bank == b->bank && a->row == b->row;
}

static enum hswep_row_status diagnose(struct row_io *io, const struct hswep_sppr_fields *f,
	uint32_t requested, uint32_t previous, struct hswep_row_result *result)
{
	struct hswep_sppr_fields other = *f;
	uint32_t negative;

	/* Verify that the comparator can see an intentional mismatch before
	 * accepting an all-clear result. Only data nibbles are deterministic.
	 */
	if (!run(io, f, WRITE_ROW, 0) || !compare(io, f, UINT32_MAX, &negative) ||
	    (negative & 0xffff) != 0xffff)
		return ROW_IO_ERROR;
	other.ras_468 ^= 1;
	if (!probe(io, f, &result->before))
		return ROW_IO_ERROR;
	uint32_t first = io->nibbles;

	if (!probe(io, &other, &result->adjacent))
		return ROW_IO_ERROR;
	result->adjacent_nibbles = io->nibbles;
	if (!probe(io, f, &result->repeat))
		return ROW_IO_ERROR;
	result->checked = true;
	if (first != io->nibbles)
		return ROW_UNSTABLE;
	if (result->adjacent)
		return ROW_SHARED;
	if (!result->before)
		return ROW_CLEAN;
	if (result->before & (result->before - 1))
		return ROW_MULTIPLE;
	if (!requested)
		return ROW_CANDIDATE;
	if (requested != result->before || previous != first)
		return ROW_MISMATCH;
	if (!program(io, f, result, A5_GUARDED))
		return ROW_IO_ERROR;
	uint32_t again, adjacent;

	if (!probe(io, f, &result->after) || !probe(io, &other, &adjacent) ||
	    !probe(io, f, &again))
		return ROW_IO_ERROR;
	result->after |= again;
	result->adjacent |= adjacent;
	return result->after || result->adjacent ? ROW_FAILED : ROW_VERIFIED;
}

static enum hswep_row_status row_run(struct hswep_row_session *session,
	const struct hswep_spd_inventory *inventory, const struct hswep_sppr_request *request,
	enum hswep_row_op op, uint32_t loop_mask, struct hswep_row_result *result)
{
	const bool repair = op == ROW_REPAIR;
	struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL];
	struct hswep_sppr_fields fields;
	struct hswep_sppr_aux_words pattern;
	struct saved_reg regs[REG_COUNT];

	if (!result)
		return ROW_INVALID;
	*result = (struct hswep_row_result){ 0 };
	if (loop.state.mask || !session || !inventory || !request)
		return ROW_INVALID;
	const struct hswep_sppr_dimm_row *target = &request->address;
	const unsigned int ch = target->channel;
	const struct hswep_rcven_config *cfg = &session->training;
	uint32_t prior = session->candidate;

	session->candidate = 0;
	if (ch >= HSWEP_CHANNELS || !(cfg->channel_mask & (1u << ch)) || target->slot ||
	    !mainboard_get_dimm_slots(inventory, slots) ||
	    !hswep_sppr_device_pattern(slots[ch][0].dimm, request->device, &pattern) ||
	    !hswep_sppr_build_fields(slots, target, &pattern, &fields))
		return ROW_INVALID;

	const struct dimm_attr_ddr4_st *dimm = slots[ch][0].dimm;
	const struct hswep_spd_endpoint *ep = hswep_sppr_endpoint(inventory, dimm);
	if (loop_mask) {
		const unsigned int width = 4u << dimm->sdram_width;
		unsigned int devices = (dimm->ecc_extension ? 72 : 64) / width;

		if (loop_mask >> devices ||
		    !hswep_sppr_encode_pattern(width, loop_mask, &fields.aux))
			return ROW_INVALID;
		if (!dimm->ecc_extension)
			fields.aux.xor_524 = 0;
	}

	if (!ep || ep->result != HSWEP_SMBUS_OK || !ep->valid || !ep->geometry_valid ||
	    ep->decode_status != SPD_STATUS_OK || ep->timing_status != SPD_STATUS_OK ||
	    dimm->bus_width != (dimm->ecc_extension ? 11 : 3) ||
	    cfg->channel[ch].ddrio.ranks != dimm->ranks ||
	    cfg->channel[ch].ddrio.ecc != dimm->ecc_extension ||
	    cfg->channel[ch].ddrio.device_width != (4u << dimm->sdram_width) ||
	    !(ep->geometry.rank_mask & (1u << target->dimm_rank)))
		return ROW_INVALID;
	const struct hswep_ppr_caps *caps = &session->caps[ch][target->dimm_rank];
	uint32_t *occupied = &session->occupied[ch][target->dimm_rank][target->bank_group];
	uint32_t soft = caps->valid & caps->soft;

	result->supported = soft & (1u << request->device);
	if (repair && !result->supported)
		return ROW_UNSUPPORTED;
	if (repair && (prior != (1u << request->device) || !same_row(&session->tested, target)))
		return ROW_MISMATCH;
	if (op == ROW_SPPR_A5 && !(caps->valid & BIT(request->device)))
		return ROW_INVALID;
	if ((repair || op == ROW_SPPR_A5) && (*occupied & BIT(request->device)))
		return ROW_OCCUPIED;

	struct row_io io = {
		.global = cfg->global, .ras = cfg->ras, .csr = cfg->channel[ch].csr,
		.aux = cfg->channel[ch].aux, .ddrio = cfg->channel[ch].ddrio,
		.ch = ch, .rank = target->dimm_rank, .mr0 = session->mr0, .mr4 = session->mr4,
	};
	io.ddrio.rcd = dimm->rcd.valid ? &dimm->rcd : NULL;
	io.ddrio.rank = io.rank;
	io.ddrio.rank1_mirrored = dimm->rank1_mirrored;
	if (!io.global || !io.ras || !io.csr || !io.aux ||
	    (io.mr4 >> 20) != 4 || (io.mr4 & (0xfc000u | SOFT | HARD)) ||
	    (io.mr0 & ~0x3fffu) || !snapshot(&io, regs))
		return ROW_INVALID;

	enum hswep_row_status status = ROW_IO_ERROR;

	bool isolated = true;

	for (unsigned int i = 0; i < HSWEP_CHANNELS; i++)
		isolated &= imc_write_checked(io.ras + CONTROL(i), 0);
	if (isolated && op == ROW_DQ_TRACE) {
		const uint32_t mask = loop_mask ? loop_mask : BIT(request->device);

		status = trace_dq(&io, &fields, mask, result);
		if (status == ROW_TRACED && loop_mask) {
			loop.io = io;
			loop.io.ddrio.rcd = NULL;
			loop.fields[io.rank] = fields;
			memcpy(loop.regs, regs, sizeof(regs));
			loop.state = (struct hswep_dq_status) {
				.channel = ch, .rank = io.rank, .mask = mask,
			};
			loop.state.masks[io.rank] = mask;
			return status;
		}
		for (unsigned int i = 0; status == ROW_TRACED && i < 16; i++) {
			for (unsigned int j = 0; j < (fields.aux.xor_524 ? 64 : 8192); j++)
				if (!trace_transfer(&io, &fields)) {
					status = ROW_IO_ERROR;
					break;
				}
			udelay(100000);
		}
	} else if (isolated) {
		status = diagnose(&io, &fields, repair ? prior : 0, session->nibbles, result);
		if (op == ROW_SPPR_A5 && status == ROW_CLEAN)
			status = check_mrs(&io, &fields, session, regs, result);
		if (op == ROW_SPPR_A5 && status == ROW_CLEAN)
			status = trial(&io, &fields, result);
	}
	if (result->issued != ROW_NOT_ISSUED)
		*occupied |= BIT(request->device);
	if (io.entered && rcven_quiesce(io.ras)) {
		/* Best-effort soft exit after an uncertain command. Require
		 * retraining rather than continuing boot with unknown state.
		 */
		mrs(&io, io.mr4);
		udelay(1);
	}
	if (!restore(&io, regs))
		return ROW_UNSAFE;
	if (op == ROW_TEST)
		result->supported = result->before && !(result->before & ~soft);
	if (status == ROW_CANDIDATE && (*occupied & result->before))
		return ROW_OCCUPIED;
	if (status == ROW_CANDIDATE) {
		session->tested = *target;
		session->nibbles = io.nibbles;
		session->candidate = result->before;
	}
	return status;
}

enum hswep_row_status hswep_row_run(struct hswep_row_session *session,
	const struct hswep_spd_inventory *inventory, const struct hswep_sppr_request *request,
	enum hswep_row_op op, struct hswep_row_result *result)
{
	return row_run(session, inventory, request, op, 0, result);
}

enum hswep_row_status hswep_dq_start(struct hswep_row_session *session,
	const struct hswep_spd_inventory *inventory, unsigned int ch, unsigned int rank,
	uint32_t mask)
{
	if (!mask || ch >= HSWEP_CHANNELS || rank > 1)
		return ROW_INVALID;
	const struct hswep_sppr_request request = {
		.address = { .channel = ch, .dimm_rank = rank },
	};
	struct hswep_row_result result;

	return row_run(session, inventory, &request, ROW_DQ_TRACE, mask, &result);
}

/* Prepare each scratch row via the same write/compare/read sequence as
 * single-rank tracing. Restore the controller between preparations so
 * both snapshots describe the original controller configuration. */
enum hswep_row_status hswep_dq_select(struct hswep_row_session *session,
	const struct hswep_spd_inventory *inventory, unsigned int ch, const uint32_t masks[2])
{
	if (!session || !masks || !(masks[0] | masks[1]) || ch >= HSWEP_CHANNELS)
		return ROW_INVALID;
	const struct hswep_ddrio_feedback_config *d = &session->training.channel[ch].ddrio;

	if (d->device_width != 4 && d->device_width != 8)
		return ROW_INVALID;
	for (unsigned int rank = 0; rank < 2; rank++) {
		if (masks[rank] && (rank >= d->ranks ||
		    masks[rank] >> ((d->ecc ? 72 : 64) / d->device_width)))
			return ROW_INVALID;
	}

	for (unsigned int rank = 0; rank < 2; rank++) {
		if (!masks[rank])
			continue;
		enum hswep_row_status status =
			hswep_dq_start(session, inventory, ch, rank, masks[rank]);

		if (status != ROW_TRACED)
			return status;
		if (!rank && masks[1] && hswep_dq_stop() != ROW_CLEAN)
			return ROW_UNSAFE;
	}
	loop.state.masks[0] = masks[0];
	return ROW_TRACED;
}

/* Return the exact address of the first failure or the last completed row.
 * A clean even row may expose a fault on its odd peer. Require the peer's
 * direct test to reproduce the original nibbles before accepting a candidate.
 */
enum hswep_row_status hswep_row_scan(struct hswep_row_session *session,
	const struct hswep_spd_inventory *inventory, struct hswep_sppr_request *request,
	struct hswep_row_result *result, unsigned int *checked)
{
	uint32_t peer = 0;

	if (!session || !request || !result || !checked)
		return ROW_INVALID;
	*checked = 0;
	session->candidate = 0;
	*result = (struct hswep_row_result){ 0 };
	const uint32_t first = request->address.row;

	if (first % HSWEP_ROW_BLOCK_SIZE)
		return ROW_INVALID;
	while (*checked < HSWEP_ROW_BLOCK_SIZE) {
		request->address.row = first + *checked;
		enum hswep_row_status status =
			hswep_row_run(session, inventory, request, ROW_TEST, result);

		if (!result->checked)
			return status;
		(*checked)++;
		if (peer && (status == ROW_CLEAN ||
			     (status == ROW_CANDIDATE && session->nibbles != peer))) {
			session->candidate = 0;
			return ROW_UNSTABLE;
		}
		if (status == ROW_SHARED && !result->before && (*checked & 1))
			peer = result->adjacent_nibbles;
		else if (status != ROW_CLEAN)
			return status;
	}
	return ROW_CLEAN;
}
