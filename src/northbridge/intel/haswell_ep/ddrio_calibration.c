/* SPDX-License-Identifier: GPL-2.0-only */

#include <console/console.h>
#include <string.h>
#include "raminit_internal.h"
#include "training_debug.h"

/* AAX99018 FFE617C2, cold family 0 stepping 2. The two populated
 * channels are odd. Some groups therefore start half a cycle later.
 * Each command register has two independently measured delay fields.
 */
static const struct {
	uint16_t ref, wrap, enable;
	uint32_t feedback, invert;
	uint8_t shift, bias;
} ca[] = {
	{ 0x62c, 0x610, 0x60c, 0x100,  0x9c3,  0,  0 },
	{ 0x62c, 0x610, 0x60c, 0x2000, 0x63c, 22, 32 },
	{ 0xc2c, 0xc10, 0xc0c, 0x100,  0x11f,  0, 32 },
	{ 0xc2c, 0xc10, 0xc0c, 0x2000, 0xee0, 22, 32 },
	{ 0xe2c, 0xe20, 0xe1c, 0xfff00, 0x3ffc0000, 0, 32 },
	{ 0x82c, 0x820, 0x81c, 0xfff00, 0x3ffc0000, 0,  0 },
	{ 0xa1c, 0xa00, 0xa10, 0xf00, 0xf0, 0, 32 },
};

#define PHASE_SAMPLES 50
#define NIBBLES (2 * HSWEP_MAX_LANES)
#define LATCH_A 0x40100000u
#define LATCH_B 0x40200000u
#define LATCH_MASK 0x40300000u

struct edge {
	uint8_t high, falling;
	bool previous, found;
};

struct phase_scan {
	struct edge cmd[ARRAY_SIZE(ca)];
	struct edge data[NIBBLES][3];
	uint32_t ctl[HSWEP_MAX_LANES], wrap[HSWEP_MAX_LANES], delay[HSWEP_MAX_LANES];
	uint32_t enable[ARRAY_SIZE(ca)], invert[ARRAY_SIZE(ca)], ref[ARRAY_SIZE(ca)];
};

static bool update_edge(struct edge *edge, unsigned int step)
{
	const bool high = edge->high >= PHASE_SAMPLES / 2;
	edge->high = 0;
	if (!edge->found && edge->previous && !high) {
		edge->falling = step;
		edge->found = true;
	}
	edge->previous = high;
	return edge->found;
}

static uint32_t pack_delay(unsigned int phase, unsigned int dq, unsigned int dqs)
{
	return ((phase + dq) & 63) | ((phase & 63) << 13) | (((phase + dqs) & 63) << 19);
}

static bool phase_save(struct phase_scan *scan, const struct hswep_ddrio_feedback_config *d)
{
	volatile uint8_t *base = d->group[1];
	for (unsigned int i = 0; i < ARRAY_SIZE(ca); i++) {
		scan->enable[i] = read32(base + ca[i].enable);
		scan->invert[i] = read32(base + ca[i].wrap);
		scan->ref[i] = read32(base + ca[i].ref);
		if (scan->enable[i] == UINT32_MAX || scan->invert[i] == UINT32_MAX ||
		    scan->ref[i] == UINT32_MAX)
			return false;
	}
	for (unsigned int l = 0; l < ddrio_lanes(d); l++) {
		volatile uint8_t *b = ddrio_byte(d, l);
		scan->ctl[l] = read32(b + 0x2e8);
		scan->wrap[l] = read32(b + 0x2ac);
		scan->delay[l] = read32(b + 0x2dc);
		if (scan->ctl[l] == UINT32_MAX || scan->wrap[l] == UINT32_MAX ||
		    scan->delay[l] == UINT32_MAX)
			return false;
	}
	return true;
}

static void phase_restore(const struct phase_scan *scan,
			  const struct hswep_ddrio_feedback_config *d)
{
	volatile uint8_t *base = d->group[1];
	for (unsigned int i = 0; i < ARRAY_SIZE(ca); i++) {
		write32(base + ca[i].ref, scan->ref[i]);
		write32(base + ca[i].wrap, scan->invert[i]);
		write32(base + ca[i].enable, scan->enable[i]);
	}
	for (unsigned int l = 0; l < ddrio_lanes(d); l++) {
		volatile uint8_t *b = ddrio_byte(d, l);
		write32(b + 0x2dc, scan->delay[l]);
		write32(b + 0x2ac, scan->wrap[l]);
		write32(b + 0x2e8, scan->ctl[l]);
	}
}

/* Program both fields in one write. Status bits share the register
 * with the delay fields and must be excluded from readback checks.
 */
static bool program_ca(volatile uint8_t *base, const struct phase_scan *s,
		       unsigned int step, bool extended, bool commit)
{
	uint32_t ref = 0, wrap = 0, mask = 0;
	for (unsigned int i = 0; i < ARRAY_SIZE(ca); i++) {
		if (!ca[i].shift) {
			ref = s->ref[i];
			if (commit && extended) {
				wrap = read32(base + ca[i].wrap);
				if (wrap == UINT32_MAX)
					return false;
			}
			mask = 0;
			if (ca[i].ref == 0xe2c)
				ref &= ~0x700000u;
		}
		unsigned int phase = step;
		if (commit) {
			/* Extended polarity flips on a 64-step boundary. The
			 * short-delay path simply subtracts six modulo 64.
			 */
			phase = s->cmd[i].falling + (extended ? 112 : 64 - 6);
			if (extended && (phase & 64))
				wrap ^= ca[i].invert;
		}
		if (extended)
			phase += ca[i].bias;
		const unsigned int shift = ca[i].shift;
		mask |= 63u << shift;
		ref = (ref & ~(63u << shift)) | ((phase & 63) << shift);
		if (i + 1 < ARRAY_SIZE(ca) && ca[i + 1].ref == ca[i].ref)
			continue;
		if (commit && extended && !imc_write_checked(base + ca[i].wrap, wrap))
			return false;
		write32(base + ca[i].ref, ref);
		uint32_t actual = read32(base + ca[i].ref);
		if (actual == UINT32_MAX || ((actual ^ ref) & mask))
			return false;
	}
	return true;
}

static bool phase_sample(volatile uint8_t *global, const struct hswep_ddrio_feedback_config *d,
			 struct phase_scan *s)
{
	static const uint16_t masks[] = { 0x300, 0x30, 0x0c };
	volatile uint8_t *base = d->group[1];
	if (!reset_sampling(global, IMC_PHY_ACTIVE))
		return false;
	udelay(1);
	uint32_t value = 0;
	for (unsigned int i = 0; i < ARRAY_SIZE(ca); i++) {
		if (!ca[i].shift)
			value = read32(base + ca[i].ref);
		if (value == UINT32_MAX)
			return false;
		s->cmd[i].high += !!(value & ca[i].feedback);
	}
	for (unsigned int l = 0; l < ddrio_lanes(d); l++)
		for (unsigned int n = 0; n < 2; n++) {
			value = read32(ddrio_byte(d, l) + 0x2a8 + 0x100 * n);
			if (value == UINT32_MAX)
				return false;
			for (unsigned int k = 0; k < ARRAY_SIZE(masks); k++)
				s->data[l + n * HSWEP_MAX_LANES][k].high += !!(value & masks[k]);
		}
	return true;
}

static bool phase_search(volatile uint8_t *global, const struct hswep_ddrio_feedback_config *d,
			 struct phase_scan *s, bool extended)
{
	volatile uint8_t *base = d->group[1];
	for (unsigned int i = 0; i < ARRAY_SIZE(ca); i++)
		if (!ca[i].shift)
			write32(base + ca[i].enable, (s->enable[i] & ~6u) |
				0x80000000u | (extended ? 6 : 0));
	if (extended)
		for (unsigned int l = 0; l < ddrio_lanes(d); l++)
			if (!imc_write_checked(ddrio_byte(d, l) + 0x2ac, s->wrap[l] | 3))
				return false;

	for (unsigned int pass = 0; pass <= extended; pass++) {
		/* Retain completed edges and the last sample across the wrap. */
		if (pass) {
			for (unsigned int i = 0; i < ARRAY_SIZE(ca); i++)
				if (!s->cmd[i].found) {
					volatile uint8_t *reg = base + ca[i].wrap;
					uint32_t value = read32(reg);
					if (value == UINT32_MAX ||
					    !imc_write_checked(reg, value | ca[i].invert))
						return false;
				}
			for (unsigned int l = 0; l < ddrio_lanes(d); l++)
				if (!s->data[l][0].found &&
				    !imc_write_checked(ddrio_byte(d, l) + 0x2ac,
						       s->wrap[l] | 0x63))
					return false;
		}
		for (unsigned int step = 0; step < 64; step++) {
			if (!program_ca(base, s, step, extended, false))
				return false;
			for (unsigned int l = 0; l < ddrio_lanes(d); l++) {
				volatile uint8_t *b = ddrio_byte(d, l);
				unsigned int phase = step + (extended && (l & 1) ? 32 : 0);
				if (!imc_write_checked(b + 0x2dc, pack_delay(phase, 0, 0)))
					return false;
				write32(b + 0x2e8, s->ctl[l] | LATCH_A);
				write32(b + 0x2e8, s->ctl[l] | LATCH_B);
			}
			for (unsigned int i = 0; i < PHASE_SAMPLES; i++)
				if (!phase_sample(global, d, s))
					return false;
			bool done = true;
			for (unsigned int i = 0; i < ARRAY_SIZE(ca); i++)
				done &= update_edge(&s->cmd[i], step);
			for (unsigned int l = 0; l < ddrio_lanes(d); l++)
				for (unsigned int n = 0; n < 2; n++)
					for (unsigned int k = 0; k < 3; k++)
						done &= update_edge(
							&s->data[l + n * HSWEP_MAX_LANES][k], step);
			if (done)
				return true;
		}
	}
	return false;
}

static bool phase_commit(volatile uint8_t *global, const struct hswep_ddrio_feedback_config *d,
			 const struct phase_scan *s, bool extended)
{
	volatile uint8_t *base = d->group[1];
	if (!program_ca(base, s, 0, extended, true))
		return false;
	for (unsigned int l = 0; l < ddrio_lanes(d); l++) {
		uint32_t phase = 0;
		for (unsigned int n = 0; n < 2; n++)
			for (unsigned int k = 0; k < 3; k++) {
				unsigned int edge = s->data[l + n * HSWEP_MAX_LANES][k].falling;
				if (edge > phase)
					phase = edge;
			}
		volatile uint8_t *b = ddrio_byte(d, l);
		if (extended && (l & 1))
			phase += 32;
		uint32_t delay = extended ? pack_delay(phase, 34, 40) :
					   pack_delay(phase - 6, 0, 0);
		if (!imc_write_checked(b + 0x2dc, delay))
			return false;
		write32(b + 0x2e8, s->ctl[l]);
		write32(b + 0x2e8, s->ctl[l] | LATCH_A);
		write32(b + 0x2e8, s->ctl[l] | LATCH_B);
	}
	if (!reset_sampling(global, IMC_PHY_ACTIVE))
		return false;
	for (unsigned int i = 0; i < ARRAY_SIZE(ca); i++) {
		if (ca[i].shift)
			continue;
		uint32_t value = s->enable[i];
		if (extended)
			value |= 0x80000006u;
		else
			value &= ~6u;
		if (ca[i].enable == 0xa10 || !extended)
			value &= ~0x80000000u;
		if (ca[i].enable == 0x81c || ca[i].enable == 0xe1c)
			value |= 0x80;
		else if (ca[i].enable != 0xa10 && extended)
			value &= ~0x80u;
		if (!extended && ca[i].enable == 0xa10)
			value = s->enable[i];
		if (!imc_write_checked(base + ca[i].enable, value))
			return false;
	}
	return true;
}

bool ddrio_calibrate_phase(volatile uint8_t *global,
			   const struct hswep_ddrio_feedback_config *d, unsigned int ch,
			   bool extended)
{
	struct phase_scan s = { 0 };
	if (!phase_save(&s, d))
		return false;
	bool ok = phase_search(global, d, &s, extended) && phase_commit(global, d, &s, extended);
	if (!ok) {
		uint32_t cmd = 0, missing[3] = { 0 };
		for (unsigned int i = 0; i < ARRAY_SIZE(ca); i++)
			if (!s.cmd[i].found)
				cmd |= 1u << i;
		for (unsigned int n = 0; n < NIBBLES; n++)
			if (n % HSWEP_MAX_LANES < ddrio_lanes(d))
				for (unsigned int k = 0; k < 3; k++)
					if (!s.data[n][k].found)
						missing[k] |= 1u << n;
		printk(BIOS_ERR, "DDRIO CH%u phase failed missing CA=%02x DQ=%05x/%05x/%05x\n",
		       ch, cmd, missing[0], missing[1], missing[2]);
		phase_restore(&s, d);
		reset_sampling(global, IMC_PHY_ACTIVE);
	} else {
		printk(BIOS_INFO, "DDRIO CH%u CA edges %u %u %u %u %u %u %u lane0=%08x\n",
		       ch, s.cmd[0].falling, s.cmd[1].falling, s.cmd[2].falling,
		       s.cmd[3].falling, s.cmd[4].falling, s.cmd[5].falling,
		       s.cmd[6].falling, read32(ddrio_byte(d, 0) + 0x2dc));
	}
	return ok;
}

/* FFE24D2C. Keep the receiver's working Vref separate from the temporary
 * center used to measure input offsets. The latter is discarded. Only the
 * four 5-bit trims per nibble are copied to all populated ranks.
 */
struct rx_lane {
	volatile uint8_t *base;
	uint32_t ctl, mode, term, vref[2], trim[2][2];
	uint32_t baseline, best_minus, best_plus;
	int best;
	uint8_t left, right, low[8], high[8];
};

struct rx_bank {
	const struct hswep_ddrio_feedback_config *d;
	unsigned int count, ranks, channel;
	uint32_t armed, released, feedback[2];
	struct rx_lane lane[HSWEP_MAX_LANES];
};

static bool rx_save(struct rx_bank *bank, const struct hswep_ddrio_feedback_config *d)
{
	bank->d = d;
	bank->count = ddrio_lanes(d);
	if (!d->ranks || d->ranks > ARRAY_SIZE(bank->lane[0].trim[0]))
		return false;
	bank->ranks = d->ranks;
	for (unsigned int l = 0; l < bank->count; l++) {
		struct rx_lane *p = &bank->lane[l];
		volatile uint8_t *b = ddrio_byte(d, l);
		p->base = b;
		p->ctl = read32(b + 0x2e8);
		p->mode = read32(b + 0x2f0);
		p->term = read32(b + 0x2f4);
		if (p->ctl == UINT32_MAX || p->mode == UINT32_MAX ||
		    p->term == UINT32_MAX)
			return false;
		p->ctl &= ~(LATCH_MASK | (7u << 22));
		for (unsigned int n = 0; n < 2; n++) {
			p->vref[n] = read32(b + 0x2a4 + n * 0x100);
			if (p->vref[n] == UINT32_MAX)
				return false;
			for (unsigned int r = 0; r < bank->ranks; r++) {
				p->trim[n][r] = read32(b + 0x280 + n * 0x100 + r * 4);
				if (p->trim[n][r] == UINT32_MAX)
					return false;
			}
		}
		p->best = -19;
		memset(p->low, 0xff, sizeof(p->low));
		memset(p->high, 0xff, sizeof(p->high));
	}
	return true;
}

static bool rx_vref(const struct rx_lane *p, unsigned int n, unsigned int code)
{
	uint32_t value = (p->vref[n] & 0x80808080u) | code * 0x01010101u;
	if (!imc_write_checked(p->base + 0x2a4 + n * 0x100, value))
		return false;
	udelay(1);
	return true;
}

static unsigned int count_ones(uint32_t value)
{
	unsigned int count = 0;
	for (value &= 0x3ffff; value; value &= value - 1)
		count++;
	return count;
}

enum rx_measure { RX_MINUS, RX_PLUS, RX_BIT };

static void rx_arm(struct rx_bank *bank)
{
	for (unsigned int l = 0; l < bank->count; l++) {
		struct rx_lane *p = &bank->lane[l];
		write32(p->base + 0x2e8, (p->ctl & 0xfe1fffff) | 0x02100008);
	}
	if (CONFIG(HASWELL_EP_DIAGNOSTICS))
		training_debug_apply(DBG_ARM, bank->channel, bank->d, NULL, NULL);
}

/* The feedback window is shared by the byte controls. Read the entire
 * selected bank in selector order before disarming its first lane.
 */
static bool rx_read(struct rx_bank *bank, enum rx_measure mode, unsigned int step)
{
	uint32_t sample[2][HSWEP_MAX_LANES];
	for (unsigned int n = 0; n < (mode == RX_BIT ? 2 : 1); n++)
		for (unsigned int l = 0; l < bank->count; l++) {
			uint32_t raw = read32(bank->lane[l].base + 0x2a8 + 0x100 * n);
			if (raw == UINT32_MAX)
				return false;
			sample[n][l] = raw & 0x3ffff;
			bank->feedback[n] |= sample[n][l];
		}
	if (mode == RX_BIT && !step)
		bank->armed = read32(bank->lane[0].base + 0x2e8);
	for (unsigned int l = 0; l < bank->count; l++) {
		struct rx_lane *p = &bank->lane[l];
		write32(p->base + 0x2e8, (p->ctl & ~8u) | 0x02000000);
	}
	if (mode == RX_BIT && !step)
		bank->released = read32(bank->lane[0].base + 0x2e8);

	for (unsigned int l = 0; l < bank->count; l++) {
		struct rx_lane *p = &bank->lane[l];
		uint32_t raw = sample[0][l];
		if (mode == RX_BIT) {
			const uint32_t bits = (raw & 15) | (sample[1][l] & 0xf0);
			for (unsigned int bit = 0; bit < 8; bit++) {
				if (bits & (1u << bit))
					p->high[bit] = step;
				else if (p->low[bit] == 0xff)
					p->low[bit] = step;
			}
		} else if (mode == RX_MINUS) {
			p->baseline = raw;
		} else {
			const int score = (int)count_ones(raw) - (int)count_ones(p->baseline);
			if (score > p->best) {
				p->best = score;
				p->best_minus = p->baseline;
				p->best_plus = raw;
				p->left = step;
			}
			if (score == p->best)
				p->right = step;
		}
	}
	return true;
}

/* RESET_IO is global. FFE24D2C samples the positive leg together,
 * the negative leg and the per-bit sweep one channel at a time.
 */
static bool rx_measure(volatile uint8_t *global, struct rx_bank bank[2],
		       enum rx_measure mode, unsigned int step)
{
	const uint32_t code = mode == RX_MINUS ? 19 : mode == RX_PLUS ? 11 : step;
	for (unsigned int i = 0; i < 2; i++) {
		for (unsigned int n = 0; n < 2; n++) {
			for (unsigned int l = 0; l < bank[i].count; l++) {
				struct rx_lane *p = &bank[i].lane[l];
				uint32_t value = (p->trim[n][0] & ~0xfffffu) | code * 0x8421u;
				if (!imc_write_checked(p->base + 0x280 + n * 0x100, value))
					return false;
			}
		}
	}
	const unsigned int stride = mode == RX_PLUS ? 2 : 1;
	for (unsigned int i = 0; i < 2; i += stride) {
		if (stride == 1 && !bank[i].count)
			continue;
		for (unsigned int j = i; j < i + stride; j++)
			if (bank[j].count)
				rx_arm(&bank[j]);
		if (!reset_sampling(global, IMC_PHY_ACTIVE | IMC_DIMM_RESET_N))
			return false;
		udelay(1);
		for (unsigned int j = i; j < i + stride; j++)
			if (bank[j].count && !rx_read(&bank[j], mode, step))
				return false;
	}
	return true;
}

static bool rx_scan(volatile uint8_t *global, struct rx_bank bank[2])
{
	for (unsigned int i = 0; i < 2; i++)
		for (unsigned int l = 0; l < bank[i].count; l++) {
			struct rx_lane *p = &bank[i].lane[l];
			if (!imc_write_checked(p->base + 0x2f0, p->mode | 0x60))
				return false;
		}
	for (unsigned int i = 0; i < 2; i++)
		for (unsigned int l = 0; l < bank[i].count; l++) {
			struct rx_lane *p = &bank[i].lane[l];
			write32(p->base + 0x2e8, p->ctl);
		}
	for (unsigned int v = 31; v <= 95; v++) {
		for (unsigned int i = 0; i < 2; i++) {
			for (unsigned int l = 0; l < bank[i].count; l++) {
				struct rx_lane *p = &bank[i].lane[l];
				write32(p->base + 0x2f4, p->term | 0x1c0);
			}
			for (unsigned int n = 0; n < 2; n++)
				for (unsigned int l = 0; l < bank[i].count; l++)
					if (!rx_vref(&bank[i].lane[l], n, v))
						return false;
		}
		if (!rx_measure(global, bank, RX_MINUS, v) ||
		    !rx_measure(global, bank, RX_PLUS, v))
			return false;
	}
	/* FFE25748 uses a signed comparison. This score selects a temporary
	 * Vref, not a pass/fail threshold. Equal maxima extend the interval.
	 * Even a flat sweep (31..95) has a defined test point, 64.
	 */
	for (unsigned int i = 0; i < 2; i++)
		for (unsigned int l = 0; l < bank[i].count; l++) {
			const struct rx_lane *p = &bank[i].lane[l];
			for (unsigned int n = 0; n < 2; n++)
				if (!rx_vref(p, n, (p->left + p->right) / 2 + 1))
					return false;
		}
	for (unsigned int code = 0; code < 32; code++)
		if (!rx_measure(global, bank, RX_BIT, code))
			return false;
	return true;
}

/* Endpoint codes are valid programming values, but a whole byte without
 * transitions is not evidence that the receiver calibrated successfully.
 */
static bool rx_channel_result(const struct rx_bank *bank, unsigned int ch)
{
	unsigned int nonpositive = 0, missing = 0;
	for (unsigned int l = 0; l < bank->count; l++) {
		const struct rx_lane *p = &bank->lane[l];
		if (p->best <= 0)
			nonpositive |= 1u << l;
		unsigned int transitions = 0;
		for (unsigned int b = 0; b < 8; b++)
			if (p->low[b] != 0xff && p->high[b] != 0xff)
				transitions |= 1u << b;
		if (!transitions)
			missing |= 1u << l;
	}
	const unsigned int lane = missing ? __builtin_ctz(missing) :
				  nonpositive ? __builtin_ctz(nonpositive) : 0;
	const struct rx_lane *p = &bank->lane[lane];
	printk(missing ? BIOS_ERR : BIOS_INFO,
	       "DDRIO CH%u RX score<=0=%03x no-edge=%03x byte%u Vref=%u..%u "
	       "raw19=%05x raw11=%05x score=%d\n",
	       ch, nonpositive, missing, lane, p->left, p->right,
	       p->best_minus, p->best_plus, p->best);
	printk(BIOS_INFO, "DDRIO CH%u RX ctl=%08x/%08x feedback OR=%05x/%05x\n",
	       ch, bank->armed, bank->released, bank->feedback[0], bank->feedback[1]);
	if (CONFIG(HASWELL_EP_DIAGNOSTICS))
		training_debug_rx(ch, bank->feedback[0], bank->feedback[1], missing);
	return !missing;
}

static bool rx_finish(struct rx_bank *bank, unsigned int ch, bool commit)
{
	bool ok = true;
	unsigned int saturated = 0;
	for (unsigned int n = 0; n < 2; n++) {
		for (unsigned int l = 0; l < bank->count; l++) {
			const struct rx_lane *p = &bank->lane[l];
			uint32_t offsets = 0;
			for (unsigned int bit = 0; bit < 4; bit++) {
				unsigned int b = n * 4 + bit;
				unsigned int lo = p->low[b], hi = p->high[b];
				if (lo == 0xff || hi == 0xff)
					saturated++;
				unsigned int value = hi == 0xff ? 0 : lo == 0xff ? 31 :
						     (lo + hi) / 2;
				offsets |= value << (5 * bit);
			}
			for (unsigned int r = 0; r < bank->ranks; r++) {
				uint32_t value = p->trim[n][r];
				if (commit)
					value = (value & ~0xfffffu) | offsets;
				ok &= imc_write_checked(p->base + 0x280 + n * 0x100 + 4 * r,
							value);
			}
		}
	}
	/* Load all offsets before changing Vref. Bit 20 is a load request,
	 * not part of the steady-state control image used for RCVEN.
	 */
	const uint32_t load = 1u << 20;
	for (unsigned int l = 0; l < bank->count; l++) {
		const struct rx_lane *p = &bank->lane[l];
		write32(p->base + 0x2e8, p->ctl | load);
	}
	for (unsigned int n = 0; n < 2; n++)
		for (unsigned int l = 0; l < bank->count; l++) {
			const struct rx_lane *p = &bank->lane[l];
			ok &= imc_write_checked(p->base + 0x2a4 + n * 0x100, p->vref[n]);
			udelay(1);
		}
	for (unsigned int l = 0; l < bank->count; l++) {
		const struct rx_lane *p = &bank->lane[l];
		uint32_t actual = read32(p->base + 0x2e8);
		if ((actual & ~load) != p->ctl) {
			printk(BIOS_ERR, "DDRIO CH%u byte%u RX load %08x -> %08x\n",
			       ch, l, p->ctl | load, actual);
			ok = false;
		}
	}
	printk(ok ? BIOS_INFO : BIOS_ERR,
	       "DDRIO CH%u RX load=%08x saturated=%u commit=%u ok=%u\n",
	       ch, read32(bank->lane[0].base + 0x2e8), saturated, commit, ok);
	return ok;
}

bool ddrio_calibrate_offsets(const struct hswep_rcven_config *config, unsigned int *channels)
{
	struct rx_bank bank[2] = { 0 };
	for (unsigned int i = 0; i < 2; i++) {
		bank[i].channel = 2 * i + 1;
		if (!(config->channel_mask & (1u << bank[i].channel)))
			continue;
		if (!rx_save(&bank[i], &config->channel[bank[i].channel].ddrio))
			return false;
	}
	const bool measured = rx_scan(config->global, bank);
	bool ok = measured;
	unsigned int passed = 0;
	for (unsigned int i = 0; i < 2; i++) {
		const unsigned int ch = bank[i].channel;
		if (!bank[i].count)
			continue;
		if (measured && rx_channel_result(&bank[i], ch))
			passed |= 1u << ch;
		ok &= rx_finish(&bank[i], ch, measured);
	}
	/* FFE24D2C restores the byte modes only after both banks have
	 * latched the offsets and returned to their operating Vref.
	 */
	for (unsigned int i = 0; i < 2; i++) {
		for (unsigned int l = 0; l < bank[i].count; l++) {
			const struct rx_lane *p = &bank[i].lane[l];
			ok &= imc_write_checked(p->base + 0x2f0, p->mode);
			ok &= imc_write_checked(p->base + 0x2f4, p->term);
		}
	}
	if (ok)
		*channels = passed;
	return ok;
}
