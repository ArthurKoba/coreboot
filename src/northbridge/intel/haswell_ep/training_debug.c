/* SPDX-License-Identifier: GPL-2.0-only */

#include <console/console.h>
#include <string.h>
#include "raminit_internal.h"
#include "training_debug.h"

/* UART x + tag(4) + up to six records + CRC16-CCITT(4), all hex.
 * Record = checkpoint, channel bitmap, field(2), mask(8), value(8).
 * Only the defined fields of this DDR4 lab profile can be addressed.
 */
enum target { BYTE_CTL, PAIR_CTL, CHANNEL_CTL, RANK_CTL, MR0, JEDEC_AUX, JEDEC_CHANNEL };
static const struct {
	uint8_t target;
	uint16_t offset;
	uint32_t allowed;
} fields[] = {
	{ BYTE_CTL, 0x2e8, 0x83ffffff },
	{ BYTE_CTL, 0x2ec, 0x07ffffff },
	{ BYTE_CTL, 0x2f0, 0x0fffffff },
	{ BYTE_CTL, 0x2f4, 0x7fffffff },
	{ BYTE_CTL, 0x2f8, 0x00ffffff },
	{ BYTE_CTL, 0x2ac, 0x0007ffff },
	{ BYTE_CTL, 0x280, 0x001fffff },
	{ BYTE_CTL, 0x380, 0x001fffff },
	{ PAIR_CTL, 0x128, 0x000003ff },
	{ PAIR_CTL, 0x13c, 0x00004000 },
	{ PAIR_CTL, 0xa00, 0x0000000f },
	{ CHANNEL_CTL, 0x204, 0xc0000007 },
	{ CHANNEL_CTL, 0x540, 0x80000000 },
	{ RANK_CTL, 0x80, 0x0000ffff },
	{ RANK_CTL, 0x8c, 0x000000ff },
	{ RANK_CTL, 0x90, 0x000000ff },
	{ MR0, 0, 8 },
	{ BYTE_CTL, 0x284, 0x001fffff },
	{ BYTE_CTL, 0x384, 0x001fffff },
	{ BYTE_CTL, 0x2a4, 0x7f7f7f7f },
	{ BYTE_CTL, 0x3a4, 0x7f7f7f7f },
	{ BYTE_CTL, 0x2dc, 0x00ffffff },
	{ PAIR_CTL, 0x108, 0x0000003f },
	{ JEDEC_AUX, 0x268, 1 },
	{ JEDEC_AUX, 0x1e0, 8 },
	{ JEDEC_CHANNEL, 0xf4, 3 },
};

struct operation {
	uint8_t point, channels, field, applied;
	uint32_t mask, value, before, actual;
};
struct sample {
	uint32_t feedback[2], missing;
	bool measured;
	struct {
		uint32_t errors[2], flags, changed;
		uint16_t peak[2], active, samples;
		unsigned int attempts, low, below_threshold, mpr;
		struct hswep_mpr_result read;
		struct hswep_wl_result wl;
		bool aligned, swept, read_done, wl_done;
		unsigned int missing_window, silent;
		enum mpr_status read_status;
		enum hswep_wl_status wl_status;
	} rank[2];
};
struct debug_plan {
	unsigned int count, tag;
	struct operation ops[6];
	struct sample sample[HSWEP_CHANNELS];
};
static struct debug_plan plan;

static bool hex_word(const char *s, unsigned int len, uint32_t *value)
{
	*value = 0;
	for (unsigned int i = 0; i < len; i++) {
		unsigned int c = s[i];
		if (c >= '0' && c <= '9')
			c -= '0';
		else if (c >= 'a' && c <= 'f')
			c -= 'a' - 10;
		else
			return false;
		*value = (*value << 4) | c;
	}
	return true;
}

static bool valid_frame(const char *args, unsigned int len, unsigned int *tag)
{
	uint16_t crc = 0xffff;
	for (unsigned int i = 0; i < len - 4; i++) {
		crc ^= (uint8_t)args[i] << 8;
		for (unsigned int bit = 0; bit < 8; bit++)
			crc = (crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0);
	}
	uint32_t check;
	return hex_word(args + len - 4, 4, &check) && check == crc &&
	       hex_word(args, 4, tag) && *tag;
}

bool training_debug_parse(const char *args, unsigned int len)
{
	struct debug_plan next = { 0 };
	if (!args || len < 8 || len > 8 + 20 * ARRAY_SIZE(next.ops) || (len - 8) % 20 ||
	    !valid_frame(args, len, &next.tag))
		return false;
	next.count = (len - 8) / 20;
	for (unsigned int i = 0; i < next.count; i++) {
		struct operation *op = &next.ops[i];
		const char *s = args + 4 + i * 20;
		uint32_t header;
		if (!hex_word(s, 4, &header) || !hex_word(s + 4, 8, &op->mask) ||
		    !hex_word(s + 12, 8, &op->value))
			return false;
		op->point = header >> 12;
		op->channels = (header >> 8) & 15;
		op->field = header & 255;
		if (op->point < DBG_LANES || op->point > DBG_ARM ||
		    !op->channels || op->field >= ARRAY_SIZE(fields) ||
		    !op->mask || (op->value & ~op->mask) ||
		    (op->mask & ~fields[op->field].allowed))
			return false;
		const unsigned int target = fields[op->field].target;
		if (((op->channels & 5) && (op->point != DBG_LANES || op->field != 4)) ||
		    (target == MR0 && (op->point != DBG_JEDEC || op->channels != 10)) ||
		    (target == RANK_CTL && op->point != DBG_RCVEN) ||
		    ((target == JEDEC_AUX || target == JEDEC_CHANNEL) &&
		     op->point != DBG_JEDEC) ||
		    (op->point == DBG_ARM && target != BYTE_CTL))
			return false;
	}
	plan = next;
	return true;
}

static uint32_t modify(struct operation *op, unsigned int ch, uint32_t before)
{
	op->before = before;
	op->applied |= 1u << ch;
	return (before & ~op->mask) | op->value;
}

bool training_debug_requested(enum training_point point, unsigned int ch)
{
	for (unsigned int i = 0; i < plan.count; i++)
		if (plan.ops[i].point == point && (plan.ops[i].channels & (1u << ch)))
			return true;
	return false;
}

void training_debug_mrs(uint32_t mr[7])
{
	for (unsigned int i = 0; i < plan.count; i++) {
		struct operation *op = &plan.ops[i];
		if (fields[op->field].target == MR0) {
			mr[0] = modify(op, 1, mr[0]);
			op->applied = op->channels;
			op->actual = mr[0];
		}
	}
}

void training_debug_apply(enum training_point point, unsigned int ch,
	const struct hswep_ddrio_feedback_config *d, volatile void *csr, volatile void *aux)
{
	for (unsigned int i = 0; i < plan.count; i++) {
		struct operation *op = &plan.ops[i];
		if (op->point != point || !(op->channels & (1u << ch)))
			continue;
		const unsigned int target = fields[op->field].target;
		if (target == MR0)
			continue;
		unsigned int count = 1;
		if (target == BYTE_CTL)
			count = fields[op->field].offset == 0x2f8 ? HSWEP_MAX_LANES : ddrio_lanes(d);
		for (unsigned int l = 0; l < count; l++) {
			volatile uint8_t *base = target == BYTE_CTL ? ddrio_byte(d, l) :
				target == PAIR_CTL ? d->group[1] :
				(target == CHANNEL_CTL || target == JEDEC_CHANNEL) ? csr : aux;
			if (!base)
				continue;
			volatile uint8_t *reg = base + fields[op->field].offset;
			uint32_t before = read32(reg);
			if (before == UINT32_MAX)
				continue;
			write32(reg, modify(op, ch, before));
			op->actual = read32(reg);
		}
	}
}

void training_debug_rx(unsigned int ch, uint32_t lo, uint32_t hi, unsigned int missing)
{
	plan.sample[ch].measured = true;
	plan.sample[ch].feedback[0] = lo;
	plan.sample[ch].feedback[1] = hi;
	plan.sample[ch].missing = missing;
}

void training_debug_read(unsigned int ch, unsigned int rank, volatile void *csr,
	uint16_t counts[HSWEP_MAX_LANES][2], unsigned int lanes, unsigned int phase)
{
	if (!plan.tag || rank > 1)
		return;
	typeof(plan.sample[0].rank[0]) *r = &plan.sample[ch].rank[rank];
	r->samples++;
	volatile uint8_t *base = csr;
	for (unsigned int i = 0; i < 2; i++) {
		uint32_t word = read32(base + 0x558 + 4 * i);
		if (!phase)
			r->errors[i] = word;
		r->changed |= word ^ r->errors[i];
	}
	if (!phase)
		r->flags = read32(base + 0x56c);
	for (unsigned int l = 0; l < lanes; l++)
		for (unsigned int n = 0; n < 2; n++) {
			if (counts[l][n])
				r->active |= 1u << l;
			if (counts[l][n] > r->peak[n])
				r->peak[n] = counts[l][n];
		}
}

void training_debug_preamble(unsigned int ch, unsigned int rank, unsigned int attempt,
	unsigned int low, unsigned int below_threshold, bool aligned)
{
	typeof(plan.sample[0].rank[0]) *r = &plan.sample[ch].rank[rank];
	r->attempts = attempt + 1;
	r->low = low;
	r->below_threshold = below_threshold;
	r->aligned = aligned;
}

void training_debug_mpr(unsigned int ch, unsigned int rank, bool direct, bool sampled)
{
	/* Bit 2 marks completion; bits 0/1 indicate differences, not data validity. */
	plan.sample[ch].rank[rank].mpr = 4 | direct | (sampled << 1);
}

void training_debug_wl(unsigned int ch, unsigned int rank,
	const struct hswep_wl_result *result, enum hswep_wl_status status)
{
	plan.sample[ch].rank[rank].wl = *result;
	plan.sample[ch].rank[rank].wl_done = true;
	plan.sample[ch].rank[rank].wl_status = status;
}
void training_debug_center(unsigned int ch, unsigned int rank,
	const struct hswep_mpr_result *result, enum mpr_status status)
{
	plan.sample[ch].rank[rank].read = *result;
	plan.sample[ch].rank[rank].read_done = true;
	plan.sample[ch].rank[rank].read_status = status;
}

/* Replay the completed sweep from CAR. UART clients may connect long after
 * the verbose byte measurements have scrolled out of the controller ring. */
void training_debug_rcven(unsigned int ch, unsigned int rank, bool aligned,
			  const uint16_t width[][2], const uint16_t peak[][2], unsigned int lanes)
{
	typeof(plan.sample[0].rank[0]) *r = &plan.sample[ch].rank[rank];

	r->swept = true;
	r->aligned = aligned;
	r->missing_window = 0;
	r->silent = 0;
	for (unsigned int lane = 0; lane < lanes; lane++) {
		for (unsigned int n = 0; n < 2; n++) {
			unsigned int bit = 1u << (2 * lane + n);

			if (!width[lane][n])
				r->missing_window |= bit;
			if (!peak[lane][n])
				r->silent |= bit;
		}
	}
}

void training_debug_summary(void)
{
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		const struct sample *s = &plan.sample[ch];

		for (unsigned int rank = 0; rank < 2; rank++) {
			const typeof(s->rank[0]) *r = &s->rank[rank];

			if (!r->swept)
				continue;
			printk(BIOS_INFO, "IMC CH%u rank%u RCVEN aligned=%u errors=%05x silent=%05x\n",
			       ch, rank, r->aligned, r->missing_window, r->silent);
			if (r->read_done)
				printk(BIOS_INFO, "IMC CH%u rank%u MPR valid=%05x errors=%05x min=%u status=%u\n",
				       ch, rank, r->read.valid, r->read.errors, r->read.min_width, r->read_status);
			if (r->wl_done)
				printk(BIOS_INFO, "IMC CH%u rank%u WL valid=%05x min=%u status=%u\n",
				       ch, rank, r->wl.valid, r->wl.min_width, r->wl_status);
		}
	}
}

void training_debug_report(void)
{
	printk(BIOS_INFO, "DBG %04x PLAN %u\n", plan.tag, plan.count);
	for (unsigned int i = 0; i < plan.count; i++) {
		const struct operation *op = &plan.ops[i];
		printk(BIOS_INFO, "DBG %04x OP %u %x %08x %08x\n",
		       plan.tag, i, op->applied, op->before, op->actual);
	}
	for (unsigned int ch = 1; ch < HSWEP_CHANNELS; ch += 2) {
		const struct sample *s = &plan.sample[ch];
		printk(BIOS_INFO, "DBG %04x RX %u %05x %05x %03x %u\n", plan.tag, ch,
		       s->feedback[0], s->feedback[1], s->missing, s->measured);
		for (unsigned int rank = 0; rank < 2; rank++) {
			const typeof(s->rank[0]) *r = &s->rank[rank];
			printk(BIOS_INFO, "DBG %04x RD %u %u %03x %u %u %08x %08x %05x %08x %u "
			       "PRE %u %05x %05x %u MPR %x READ %05x %05x %u WL %05x %u\n",
			       plan.tag, ch, rank, r->active, r->peak[0], r->peak[1],
			       r->errors[0], r->errors[1], r->flags, r->changed, r->samples,
			       r->attempts, r->low, r->below_threshold, r->aligned, r->mpr,
			       r->read.valid, r->read.errors, r->read.min_width, r->wl.valid, r->wl.min_width);
		}
	}
	printk(BIOS_INFO, "DBG %04x END\n", plan.tag);
}

/* The board monitor outlives the romstage stack. Own copies of the RCD
 * descriptors; only the ECAM windows stay valid without copying. */
static struct {
	struct hswep_rcven_config cfg;
	struct ddr4_rcd rcd[HSWEP_CHANNELS];
	uint32_t mr[HSWEP_CHANNELS][7];
	uint8_t aligned[HSWEP_CHANNELS];
	unsigned int probe_mask;
	unsigned int tag, ch, rank, expected;
	enum mpr_status result;
	struct mpr_measurement scan;
} eye;

bool training_debug_armed(void)
{
	return plan.tag != 0;
}

/* Once NORMAL owns the bus, retain the reports but retire IOSAV access. */
void training_debug_release(void)
{
	memset(eye.aligned, 0, sizeof(eye.aligned));
	eye.probe_mask = 0;
}

void training_debug_bind(const struct hswep_rcven_config *cfg, const uint32_t mr[HSWEP_CHANNELS][7],
	const uint8_t aligned[HSWEP_CHANNELS])
{
	eye.cfg = *cfg;
	eye.probe_mask = cfg->channel_mask;
	memcpy(eye.mr, mr, sizeof(eye.mr));
	memcpy(eye.aligned, aligned, sizeof(eye.aligned));
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		struct hswep_ddrio_feedback_config *d = &eye.cfg.channel[ch].ddrio;
		if (d->rcd) {
			eye.rcd[ch] = *d->rcd;
			d->rcd = &eye.rcd[ch];
		}
	}
}

unsigned int training_debug_probe_mask(void)
{
	return eye.probe_mask;
}

void training_debug_probe(unsigned int ch, unsigned int rank)
{
	struct hswep_dqs_sweep sweep;
	if (ch >= HSWEP_CHANNELS || !(eye.probe_mask & (1u << ch))) {
		printk(BIOS_INFO, "DQS unavailable\n");
		return;
	}
	enum mpr_status status = hswep_measure_dqs(&eye.cfg, ch, rank, eye.mr[ch], &sweep);
	if (status == MPR_UNSAFE)
		training_debug_release();
	if (status != MPR_COMPLETE && status != MPR_MISSED) {
		printk(BIOS_ERR, "DQS failed status=%u\n", status);
		return;
	}
	const struct hswep_ddrio_feedback_config *d = &eye.cfg.channel[ch].ddrio;
	printk(BIOS_INFO, "DQS ch=%u rank=%u x=%u peak=", ch, rank, d->device_width);
	for (unsigned int i = 0; i < ddrio_lanes(d); i++)
		printk(BIOS_INFO, "%03x%03x", sweep.peak[i][0], sweep.peak[i][1]);
	printk(BIOS_INFO, " window=");
	for (unsigned int i = 0; i < ddrio_lanes(d); i++)
		printk(BIOS_INFO, "%02x%02x", sweep.width[i][0], sweep.width[i][1]);
	printk(BIOS_INFO, "\n");
}

/* e + tag(4), channel, rank, expected byte(2), CRC16(4). The DIMM
 * always emits A5. Changing only the comparator is a negative control.
 */
bool training_debug_eye(const char *args, unsigned int length)
{
	uint32_t request, tag;
	if (length != 12 || !valid_frame(args, length, &tag) ||
	    !hex_word(args + 4, 4, &request))
		goto reject;
	unsigned int ch = request >> 12, rank = (request >> 8) & 15;
	if (ch >= HSWEP_CHANNELS || rank >= 2 || !(eye.aligned[ch] & (1u << rank)))
		goto reject;
	eye.tag = tag;
	eye.ch = ch;
	eye.rank = rank;
	eye.expected = request & 0xff;
	eye.scan.samples = 0;
	eye.result = hswep_mpr_measure(&eye.cfg, ch, rank, eye.mr[ch][3], eye.expected, &eye.scan);
	printk(BIOS_INFO, "EYE %04x DONE %u %u\n", tag, eye.result, eye.scan.samples);
	return eye.result != MPR_UNSAFE;

reject:
	printk(BIOS_INFO, "EYE ERR request or unaligned rank\n");
	return true;
}

void training_debug_eye_report(void)
{
	printk(BIOS_INFO, "EYE %04x BEGIN %u %u %02x %u %u\n", eye.tag, eye.ch, eye.rank,
	       eye.expected, eye.result, eye.scan.samples);
	for (unsigned int i = 0; i < eye.scan.samples; i++) {
		if (i % 12 == 0)
			printk(BIOS_INFO, "EYE %04x %02u", eye.tag, i);
		printk(BIOS_INFO, " %05x", eye.scan.errors[i]);
		if (i % 12 == 11 || i + 1 == eye.scan.samples)
			printk(BIOS_INFO, "\n");
	}
	printk(BIOS_INFO, "EYE %04x END\n", eye.tag);
}

static struct {
	unsigned int tag, ch, rank, enable;
	enum hswep_wl_status status;
	struct hswep_wl_scan scan;
} level;

/* l + tag(4), channel, rank, MR1 write leveling(00/01), CRC16(4). */
bool training_debug_level(const char *args, unsigned int length)
{
	uint32_t request, tag;
	if (length != 12 || !valid_frame(args, length, &tag) ||
	    !hex_word(args + 4, 4, &request))
		goto reject;
	unsigned int ch = request >> 12, rank = (request >> 8) & 15;
	if (ch >= HSWEP_CHANNELS || rank >= 2 || !(eye.aligned[ch] & (1u << rank)) ||
	    (request & 0xff) > 1)
		goto reject;
	level.tag = tag;
	level.ch = ch;
	level.rank = rank;
	level.enable = request & 1;
	level.status = hswep_measure_write_level(&eye.cfg, ch, rank, eye.mr[ch], level.enable,
						&level.scan);
	printk(BIOS_INFO, "WL %04x DONE %u %u\n", tag, level.status, level.scan.samples);
	return level.status != WL_UNSAFE;

reject:
	printk(BIOS_INFO, "WL ERR request or unaligned rank\n");
	return true;
}

void training_debug_level_report(void)
{
	printk(BIOS_INFO, "WL %04x BEGIN %u %u %u %08x %08x %08x %08x %u %u\n",
	       level.tag, level.ch, level.rank, level.enable,
	       level.scan.changed[0], level.scan.changed[1],
	       level.scan.changed[2], level.scan.changed[3], level.status, level.scan.samples);
	for (unsigned int b = 0; b < ARRAY_SIZE(level.scan.pass); b++) {
		const uint32_t *p = level.scan.pass[b];
		printk(BIOS_INFO, "WL %04x %02u %u %08x %08x %08x %08x\n",
		       level.tag, b, level.scan.peak[b], p[0], p[1], p[2], p[3]);
	}
	printk(BIOS_INFO, "WL %04x END\n", level.tag);
}

static struct {
	unsigned int tag, ch, rank, flags;
	enum hswep_wl_status status;
	bool centering, probe;
	uint32_t mr6_init;
	union {
		struct hswep_rank_probe ranks;
		struct hswep_tx_scan scan;
		struct hswep_tx_eye eye;
	};
} tx;

/* g + tag, channel, rank, options, optional probe 04/05, CRC16.
 * B7:04 options 00/01 select the stock or short comparison. */
bool training_debug_tx(const char *args, unsigned int length)
{
	uint32_t request, tag;
	bool centering = length == 14 && args[8] == '0' && args[9] == '4';
	bool probe = length == 14 && args[8] == '0' && args[9] == '5';
	if ((!centering && !probe && length != 12) || !valid_frame(args, length, &tag) ||
	    !hex_word(args + 4, 4, &request))
		goto reject;
	unsigned int ch = request >> 12, rank = (request >> 8) & 15;
	if (ch >= HSWEP_CHANNELS || rank >= 2 || !(eye.aligned[ch] & (1u << rank)) ||
	    ((centering || probe) && (request & 0xff) > 1) || (probe && rank))
		goto reject;
	const struct hswep_ddrio_feedback_config *d = &eye.cfg.channel[ch].ddrio;
	const unsigned int end = probe ? d->ranks : rank + 1;
	for (unsigned int r = rank; r < end; r++)
		if (plan.sample[ch].rank[r].wl.valid != ddrio_nibble_mask(d))
			goto reject;
	tx.tag = tag;
	tx.ch = ch;
	tx.rank = rank;
	tx.flags = request & 0xff;
	tx.centering = centering;
	tx.probe = probe;
	if (probe) {
		tx.status = hswep_probe_ranks(&eye.cfg, ch, tx.flags, &tx.ranks);
		training_debug_tx_report();
		return tx.status != WL_UNSAFE;
	}
	if (centering) {
		/* Cache the JEDEC command word at measurement time for the report. */
		tx.mr6_init = eye.mr[ch][6];
		tx.status = hswep_measure_tx_eye(&eye.cfg, ch, rank, tx.flags, &tx.eye);
		printk(BIOS_INFO, "TX %04x DONE %u %u\n", tag, tx.status, tx.eye.samples);
		return tx.status != WL_UNSAFE;
	}
	tx.status = hswep_measure_write_read(&eye.cfg, ch, rank, tx.flags, &tx.scan);
	printk(BIOS_INFO, "TX %04x DONE %u %u\n", tag, tx.status, tx.scan.samples);
	return tx.status != WL_UNSAFE;

reject:
	printk(BIOS_INFO, "TX ERR request or untrained rank\n");
	return true;
}

static void report_tx_mr6_shadow(void)
{
	const uint32_t mr6 = tx.mr6_init;

	/* The programmed initializer is not a DIMM register readback. */
	if ((mr6 >> 20) != 6 || (mr6 & 0x80))
		printk(BIOS_INFO, "TX-MR6 %04x %u %u source=unknown\n",
		       tx.tag, tx.ch, tx.rank);
	else
		printk(BIOS_INFO, "TX-MR6 %04x %u %u source=jedec-init-shadow range=%u code=%u\n",
		       tx.tag, tx.ch, tx.rank, 1 + ((mr6 >> 6) & 1), mr6 & 0x3f);
}

void training_debug_tx_report(void)
{
	if (tx.probe) {
		printk(BIOS_INFO, "TX %04x RANKS %u %u %u %05x/%05x %05x/%05x %05x/%05x\n",
		       tx.tag, tx.ch, tx.flags, tx.status,
		       tx.ranks.initial[0], tx.ranks.initial[1], tx.ranks.read[0],
		       tx.ranks.read[1], tx.ranks.inverse[0], tx.ranks.inverse[1]);
		return;
	}
	if (tx.centering) {
		const struct hswep_tx_eye *e = &tx.eye;

		report_tx_mr6_shadow();
		printk(BIOS_INFO, "TX %04x BEGIN %u %u %u %u %u %05x %05x %05x\n",
		       tx.tag, tx.ch, tx.rank, tx.flags, tx.status, e->samples,
		       e->valid, e->errors, e->disagreement);
		for (unsigned int b = 0; b < ARRAY_SIZE(e->pass); b++)
			printk(BIOS_INFO, "TX %04x %02u %u %u %08x %08x %08x %08x\n",
			       tx.tag, b, e->center[b], e->width[b], e->pass[b][0],
			       e->pass[b][1], e->pass[b][2], e->pass[b][3]);
		printk(BIOS_INFO, "TX %04x END\n", tx.tag);
		return;
	}
	printk(BIOS_INFO, "TX %04x BEGIN %u %u %u %u %u %u\n", tx.tag, tx.ch, tx.rank,
	       tx.flags, tx.status, tx.scan.samples, tx.scan.active);
	for (unsigned int i = 0; i < HSWEP_TX_CYCLES; i++)
		for (unsigned int k = 0; k < 2; k++) {
			printk(BIOS_INFO, "TX %04x %u %u", tx.tag, i, k);
			for (unsigned int j = 0; j < HSWEP_TX_OFFSETS; j++)
				printk(BIOS_INFO, " %05x", k ? tx.scan.dq0[i][j] :
				       tx.scan.errors[i][j]);
			printk(BIOS_INFO, "\n");
		}
	printk(BIOS_INFO, "TX %04x END\n", tx.tag);
}
