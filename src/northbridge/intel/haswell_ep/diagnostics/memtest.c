/* SPDX-License-Identifier: GPL-2.0-only */

#include <commonlib/helpers.h>
#include <string.h>
#include "memtest.h"

/* One bounded unit of work between UART polls. All DRAM extents and the
 * PAE window are multiples of this size, including the legacy low range. */
#define CHUNK (128U << 10)
#define WORDS (CHUNK / sizeof(uint32_t))
#define LINE 16
#define FADE_MS 90000
#define ALL_LANES 64
#define FIXED_PATTERNS 8

static bool number(const char **s, uint32_t *value, uint32_t limit, char sep)
{
	uint32_t n = 0;

	if (**s < '0' || **s > '9')
		return false;
	while (**s >= '0' && **s <= '9') {
		n = n * 10 + *(*s)++ - '0';
		if (n > limit)
			return false;
	}
	*value = n;
	if (!sep)
		return !**s || **s == ' ';
	return *(*s)++ == sep;
}

unsigned int mt_phases(unsigned int test)
{
	static const uint8_t phases[MT_COUNT] = { 1, 2, 3, 3, 20, 1, 6, 1 };

	return phases[test];
}

static bool reverse(const struct mt_run *r)
{
	return (r->test == MT_INVERT || r->test == MT_RANDOM) && r->phase == 2;
}

static void begin_phase(struct mt_run *r)
{
	r->done = r->wait = 0;
	if (r->test == MT_LINE) {
		r->cursor = r->line_addr;
		return;
	}
	r->range = reverse(r) ? r->count - 1 : 0;
	r->cursor = reverse(r) ? r->ranges[r->range].end - CHUNK : r->ranges[0].start;
}

static void select_test(struct mt_run *r, unsigned int next)
{
	while (next < MT_COUNT && !(r->mask & BIT(next)))
		next++;
	if (next == MT_COUNT) {
		if (r->passes && r->pass == r->passes) {
			r->state = r->errors ? MT_FAILED : MT_PASSED;
			return;
		}
		r->pass++;
		next = __builtin_ctz(r->mask);
	}
	r->test = next;
	r->phase = 0;
	begin_phase(r);
}

static int device(char c)
{
	if (c >= '0' && c <= '9')
		return c - '0';
	if (c >= 'a' && c <= 'f')
		return c - 'a' + 10;
	return -1;
}

static bool parse_scope(struct mt_run *r, const char *args)
{
	if (strlen(args) != 3 || args[0] < '0' || args[0] >= '0' + HSWEP_CHANNELS)
		return false;
	if (args[1] == '*' ? args[2] != '*' :
	    ((args[1] != '0' && args[1] != '1') || (args[2] != '*' && device(args[2]) < 0)))
		return false;
	memcpy(r->scope, args, sizeof(r->scope));
	return true;
}

/* Exact-address requests use a separate mask and an explicit @ prefix.
 * Never reinterpret a malformed physical address as a range in MiB. */
static bool parse_line(struct mt_run *r, const char *args)
{
	uint64_t addr = 0;
	unsigned int digits = 0;

	if (*args++ != '@')
		return false;
	while (*args != ' ' && *args != '^') {
		int nibble = device(*args++);
		if (nibble < 0 || ++digits > 12)
			return false;
		addr = (addr << 4) | nibble;
	}
	if (!digits)
		return false;
	r->line_addr = addr & ~63ULL;
	if (*args++ == '^' && (!number(&args, &r->pair_bit, 47, ' ') || r->pair_bit < 6))
		return false;
	if (!strncmp(args, "* ", 2)) {
		r->lane = ALL_LANES;
		args += 2;
	} else if (!number(&args, &r->lane, ALL_LANES - 1, ' ')) {
		return false;
	}
	return parse_scope(r, args) && r->scope[1] != '*';
}

static bool parse_request(struct mt_run *r, const char *args)
{
	if (!number(&args, &r->mask, BIT(MT_LINE), ' ') || !r->mask ||
	    !number(&args, &r->passes, 65535, ' ') ||
	    !number(&args, &r->minutes, 1440, ' '))
		return false;
	if (r->mask == BIT(MT_LINE))
		return parse_line(r, args);
	return number(&args, &r->first_mib, 0xffffff, ' ') &&
	       number(&args, &r->end_mib, 0xffffff, 0) &&
	       (!*args || parse_scope(r, args + 1)) &&
	       (!r->end_mib || r->end_mib > r->first_mib);
}

bool mt_valid_request(const char *line)
{
	struct mt_run request;

	return !strncmp(line, "mt-run ", 7) && parse_request(&request, line + 7);
}

/* One socket, one DIMM per channel. Match the TAD and RIR tables built by
 * hswep_plan_memory_map(). Only the larger DIMM owns the asymmetric tail. */
static bool bind_scope(struct mt_run *r, const struct mt_topology *t, uint64_t *limit)
{
	r->bits[0] = r->bits[1] = UINT32_MAX;
	if (!r->scope[0])
		return true;
	unsigned int ch = r->scope[0] - '0';
	if (!t || !t->map || !t->map->rank_mask[ch] || !t->map->spans)
		return false;
	const struct hswep_memory_map *map = t->map;
	if (r->scope[1] != '*') {
		unsigned int rank = r->scope[1] - '0';
		if (!(map->rank_mask[ch] & BIT(rank)))
			return false;
		if (map->rank_mask[ch] == 3)
			r->rank_bit = t->close_page ? 6 : 13;
	}
	if (r->scope[2] != '*') {
		unsigned int width = t->width[ch], d = device(r->scope[2]);
		if ((width != 4 && width != 8 && width != 16) || (d + 1) * width > 64)
			return false;
		r->bits[0] = r->bits[1] = 0;
		r->bits[d * width / 32] = (BIT(width) - 1) << (d * width % 32);
	}
	r->hash = t->ha_features & BIT(21);
	for (unsigned int i = 0; i < map->spans; i++) {
		uint32_t rule = map->tad[i];
		if (rule & BIT(8)) {
			r->way = (rule & 3) != ch;
			r->interleave_end = ((uint64_t)(rule >> 12) + 1) << 26;
		} else if ((rule & 3) != ch) {
			*limit = r->interleave_end;
			break;
		}
	}
	return true;
}

static bool bind_line(struct mt_run *r);

bool mt_start(struct mt_run *run, const char *args, const struct hswep_dram_range *ranges,
	      unsigned int count, const struct mt_topology *topology)
{
	uint64_t limit = UINT64_MAX;
	struct mt_run r = { .pass = 1, .state = MT_RUNNING };

	if (count > HSWEP_DRAM_RANGES || !parse_request(&r, args) ||
	    !bind_scope(&r, topology, &limit))
		return false;
	for (unsigned int i = 0; i < count; i++) {
		uint64_t lo = MAX(ranges[i].start, (uint64_t)r.first_mib << 20);
		uint64_t hi = MIN(ranges[i].end, limit);

		if (r.end_mib)
			hi = MIN(hi, (uint64_t)r.end_mib << 20);

		if (hi <= lo)
			continue;
		if ((lo | hi) & (CHUNK - 1))
			return false;
		r.ranges[r.count++] = (struct hswep_dram_range){ lo, hi };
		r.chunks += (hi - lo) >> 17;
	}
	if (!r.count || (r.mask == BIT(MT_LINE) && !bind_line(&r)))
		return false;
	select_test(&r, 0);
	*run = r;
	return true;
}

static void compare_word(struct mt_run *r, uint64_t addr, uint32_t expected, uint32_t actual)
{
	const unsigned int half = (addr >> 2) & 1;
	uint32_t diff = (actual ^ expected) & r->bits[half];

	if (!diff)
		return;
	r->dq_high |= (uint64_t)(diff & actual) << (32 * half);
	r->dq_low |= (uint64_t)(diff & expected) << (32 * half);
	if (!r->errors) {
		r->fault = addr;
		r->expected = expected;
		r->actual = actual;
	}
	r->errors++;
}

static void fence(void)
{
	asm volatile ("mfence" ::: "memory");
}

/* Read a whole WC cache line before writing back any part of it. */
static __attribute__((target("sse4.1"))) void read_line(uint32_t *out, const volatile uint32_t *p)
{
	asm volatile (
		".irp off,0,16,32,48\n"
		"movntdqa \\off(%0), %%xmm0\n"
		"movdqu %%xmm0, \\off(%1)\n"
		".endr\n" :: "r"(p), "r"(out) : "xmm0", "memory");
}

/* Insert the rank selector before the channel selector. TAD offsets are
 * multiples of 64 MiB, so they don't change either selector. The map uses
 * normal SAD mode (A7 clear). Fold the HA channel hash after insertion. */
static unsigned int insert_bit(unsigned int value, unsigned int bit, unsigned int one)
{
	unsigned int low = value & (BIT(bit) - 1);
	return low | ((value - low) << 1) | (one << bit);
}

static unsigned int words(const struct mt_run *r)
{
	return WORDS >> ((r->cursor < r->interleave_end) + !!r->rank_bit);
}

static unsigned int index_of(const struct mt_run *r, unsigned int i)
{
	if (r->rank_bit)
		i = insert_bit(i, r->rank_bit - 2, r->scope[1] - '0');
	if (r->cursor < r->interleave_end) {
		i = insert_bit(i, 4, r->way);
		if (r->hash) {
			uint32_t addr = (uint32_t)r->cursor + i * 4;
			for (unsigned int bit = 12; bit <= 26; bit += 2)
				i ^= ((addr >> bit) & 1) << 4;
		}
	}
	return i;
}

static bool in_range(const struct mt_run *r, uint64_t address)
{
	for (unsigned int i = 0; i < r->count; i++)
		if (address >= r->ranges[i].start && address < r->ranges[i].end)
			return true;
	return false;
}

static uint64_t select_line(struct mt_run *r, uint64_t address)
{
	r->cursor = address & ~((uint64_t)CHUNK - 1);
	unsigned int i = (address - r->cursor) / 4;
	if (r->cursor < r->interleave_end)
		i = (i & 15) | ((i >> 1) & ~15U);
	if (r->rank_bit) {
		unsigned int mask = BIT(r->rank_bit - 2) - 1;
		i = (i & mask) | ((i >> 1) & ~mask);
	}
	return r->cursor + index_of(r, i) * 4;
}

/* Round-trip the requested line through the exact same TAD and RIR
 * selectors as the sweep. Do not silently retarget a different rank. */
static bool bind_line(struct mt_run *r)
{
	if (!in_range(r, r->line_addr) || select_line(r, r->line_addr) != r->line_addr)
		return false;
	if (r->pair_bit) {
		uint64_t other = r->line_addr ^ (1ULL << r->pair_bit);

		if (!in_range(r, other) || select_line(r, other) != other)
			return false;
	}
	if (r->lane < ALL_LANES) {
		uint32_t mask = 1U << (r->lane % 32);
		if (!(r->bits[r->lane / 32] & mask))
			return false;
		r->bits[0] = r->bits[1] = 0;
		r->bits[r->lane / 32] = mask;
	}
	r->first_lane = r->bits[0] ? __builtin_ctz(r->bits[0]) : 32 + __builtin_ctz(r->bits[1]);
	/* Scope masks are contiguous (one DQ, one device, or the full bus). */
	unsigned int width = 0;
	for (unsigned int i = 0; i < ALL_LANES; i++)
		width += (r->bits[i / 32] >> (i % 32)) & 1;
	r->chunks = FIXED_PATTERNS + 2 * width;
	return true;
}

/* Probe one address bit at a time, remapping even across the PCI hole.
 * Initialise whole lines before sub-line writes on ECC memory. */
static void walk(struct mt_run *r, const struct hswep_dram_window *ctx)
{
	uint64_t base = select_line(r, r->ranges[r->range].start);
	uint64_t top = r->ranges[r->count - 1].end;

	for (uint64_t bit = r->scope[2] && r->scope[2] != '*' ? 8 : 4; bit < top; bit <<= 1) {
		uint64_t peer = select_line(r, base ^ bit);

		if (peer == base || !in_range(r, peer))
			continue;
		for (unsigned int side = 0; side < 2; side++) {
			uint32_t value = side ? ~HSWEP_DRAM_PATTERN : HSWEP_DRAM_PATTERN;
			volatile uint32_t *p = hswep_map_window(ctx, base);
			for (unsigned int i = 0; i < LINE; i++)
				p[i] = value;
			p = hswep_map_window(ctx, peer & ~63ULL);
			/* A2 selects a single half of the same beat. For every
			 * higher address bit exercise both halves of the data bus. */
			const unsigned int halves = bit == 4 ? 1 : 2;
			if (bit < 64) {
				for (unsigned int i = 0; i < halves; i++)
					p[bit / 4 + i] = ~value;
			} else {
				for (unsigned int i = 0; i < LINE; i++)
					p[i] = ~value;
			}
			p = hswep_map_window(ctx, base);
			for (unsigned int i = 0; i < halves; i++)
				compare_word(r, base + i * 4, value, p[i]);
			p = hswep_map_window(ctx, peer);
			for (unsigned int i = 0; i < halves; i++)
				compare_word(r, peer + i * 4, ~value, p[i]);
		}
	}
}

static uint32_t pattern(const struct mt_run *r, unsigned int i)
{
	uint32_t x = ((uint32_t)r->cursor + i * 4) ^ (r->cursor >> 32);

	switch (r->test) {
	case MT_ADDRESS:
		return x;
	case MT_FADE:
		return r->phase >= 3 ? UINT32_MAX : 0;
	case MT_RANDOM:
	case MT_MOVE:
		x ^= r->pass * 0x9e3779b9;
		x = (x ^ (x >> 16)) * 0x7feb352d;
		x = (x ^ (x >> 15)) * 0x846ca68b;
		return x ^ (x >> 16);
	default:
		return 0;
	}
}

static void sweep(struct mt_run *r, volatile uint32_t *p)
{
	bool invert = r->test == MT_INVERT || r->test == MT_RANDOM;
	bool fill = !r->phase || (r->test == MT_FADE && r->phase == 3);
	bool down = reverse(r);

	unsigned int count = words(r);
	for (unsigned int off = 0; off < count; off += LINE) {
		unsigned int base = index_of(r, down ? count - LINE - off : off);
		uint32_t line[LINE];

		if (!fill)
			read_line(line, p + base);
		for (unsigned int j = 0; j < LINE; j++) {
			unsigned int pos = down ? LINE - 1 - j : j;
			unsigned int i = base + pos;
			uint32_t value = pattern(r, i) ^ (down ? UINT32_MAX : 0);

			if (fill) {
				p[i] = value;
			} else {
				compare_word(r, r->cursor + i * 4, value, line[pos]);
				if (invert)
					p[i] = ~value;
			}
		}
	}
}

static void modulo(struct mt_run *r, volatile uint32_t *p)
{
	uint32_t value = r->pass & 1 ? HSWEP_DRAM_PATTERN : ~HSWEP_DRAM_PATTERN;

	unsigned int count = words(r);
	for (unsigned int i = 0; i < count; i += LINE) {
		unsigned int base = index_of(r, i);
		for (unsigned int j = 0; j < LINE; j++)
			p[base + j] = value;
	}
	fence();
	for (unsigned int i = 0; i < count; i += LINE) {
		unsigned int base = index_of(r, i);
		for (unsigned int j = 0; j < LINE; j++)
			if ((i + j) % 20 != r->phase)
				p[base + j] = ~value;
	}
	fence();
	for (unsigned int i = r->phase; i < count; i += 20) {
		unsigned int pos = index_of(r, i);
		compare_word(r, r->cursor + pos * 4, value, p[pos]);
	}
}

static void move_blocks(struct mt_run *r, volatile uint32_t *p)
{
	const unsigned int half = words(r) / 2;
	uint32_t line[LINE];

	for (unsigned int i = 0; i < half; i += LINE) {
		unsigned int src = index_of(r, i);
		for (unsigned int j = 0; j < LINE; j++)
			p[src + j] = pattern(r, src + j);
	}
	fence();
	for (unsigned int i = 0; i < half; i += LINE) {
		unsigned int dst = index_of(r, half + i);
		read_line(line, p + index_of(r, i));
		for (unsigned int j = 0; j < LINE; j++)
			p[dst + j] = line[j];
	}
	fence();
	for (unsigned int i = 0; i < half; i += LINE) {
		unsigned int dst = index_of(r, (i + LINE) % half);
		read_line(line, p + index_of(r, half + i));
		for (unsigned int j = 0; j < LINE; j++)
			p[dst + j] = line[j];
	}
	fence();
	for (unsigned int i = 0; i < half; i += LINE) {
		unsigned int src = index_of(r, i);
		unsigned int dst = index_of(r, (i + LINE) % half);
		read_line(line, p + dst);
		for (unsigned int j = 0; j < LINE; j++)
			compare_word(r, r->cursor + (dst + j) * 4, pattern(r, src + j), line[j]);
	}
}

/* A whole line is the smallest independent write on the ECC path.
 * Repeat the selected walking bit across all eight 64-bit transfers. */
static uint32_t line_word(const struct mt_run *r, unsigned int i)
{
	const uint32_t address = (r->line_addr >> 32) ^ (uint32_t)(r->line_addr + i * 4);
	unsigned int dq = r->stimulus / 2;

	switch (r->stimulus) {
	case 128: return address;
	case 129: return ~address;
	case 130: return 0;
	case 131: return UINT32_MAX;
	case 132: return 0xaaaaaaaa;
	case 133: return 0x55555555;
	case 134: return HSWEP_DRAM_PATTERN;
	case 135: return ~HSWEP_DRAM_PATTERN;
	default: {
		uint32_t bit = (i & 1) == dq / 32 ? 1U << (dq % 32) : 0;
		return r->stimulus & 1 ? ~bit : bit;
	}
	}
}

static void verify_line(struct mt_run *r, const volatile uint32_t *p, uint64_t address)
{
	uint32_t line[LINE];
	bool peer = address != r->line_addr;

	read_line(line, p);
	for (unsigned int i = 0; i < LINE; i++) {
		uint32_t invert = peer ? r->bits[i & 1] : 0;

		compare_word(r, address + i * 4, line_word(r, i) ^ invert, line[i]);
	}
}

/* Vary only the selected logical data bits between the two addresses.
 * The IMC still generates ECC for the whole line. Remap the base before
 * the first read to detect aliasing through the shared PAE window. */
static void test_line(struct mt_run *r, const struct hswep_dram_window *ctx)
{
	volatile uint32_t *p = hswep_map_window(ctx, r->line_addr);
	uint64_t other = r->line_addr ^ (1ULL << r->pair_bit);

	r->stimulus = r->done < FIXED_PATTERNS ? 2 * ALL_LANES + r->done :
		2 * r->first_lane + r->done - FIXED_PATTERNS;
	for (unsigned int i = 0; i < LINE; i++)
		p[i] = line_word(r, i);
	if (r->pair_bit) {
		p = hswep_map_window(ctx, other);
		for (unsigned int i = 0; i < LINE; i++)
			p[i] = line_word(r, i) ^ r->bits[i & 1];
		p = hswep_map_window(ctx, r->line_addr);
	}
	fence();
	verify_line(r, p, r->line_addr);
	if (r->pair_bit)
		verify_line(r, hswep_map_window(ctx, other), other);
}

static void advance(struct mt_run *r)
{
	r->done++;
	if (r->done < r->chunks) {
		if (r->test == MT_LINE)
			return;
		if (reverse(r)) {
			if (r->cursor == r->ranges[r->range].start)
				r->cursor = r->ranges[--r->range].end;
			r->cursor -= CHUNK;
		} else {
			r->cursor += CHUNK;
			if (r->cursor == r->ranges[r->range].end)
				r->cursor = r->ranges[++r->range].start;
		}
		return;
	}
	if (r->phase + 1 == mt_phases(r->test))
		select_test(r, r->test + 1);
	else {
		r->phase++;
		begin_phase(r);
	}
}

bool mt_tick(struct mt_run *r, unsigned int ms)
{
	struct hswep_dram_window ctx;

	if (r->state != MT_RUNNING)
		return false;
	r->elapsed += ms;
	if (r->minutes && r->elapsed >= r->minutes * 60000) {
		r->state = MT_LIMIT;
		return false;
	}
	if (r->test == MT_FADE && r->phase % 3 == 1) {
		r->wait += ms;
		r->done = (r->chunks * (r->wait / 1000)) / (FADE_MS / 1000);
		if (r->wait >= FADE_MS) {
			r->phase++;
			begin_phase(r);
		}
		return false;
	}
	if (!hswep_open_window(&ctx)) {
		r->window_failed = true;
		r->state = MT_FAILED;
		return false;
	}
	if (r->test == MT_WALK) {
		walk(r, &ctx);
		if (++r->range == r->count)
			r->done = r->chunks - 1;
	} else if (r->test == MT_LINE) {
		test_line(r, &ctx);
	} else {
		volatile uint32_t *p = hswep_map_window(&ctx, r->cursor);

		if (r->test == MT_MODULO)
			modulo(r, p);
		else if (r->test == MT_MOVE)
			move_blocks(r, p);
		else
			sweep(r, p);
	}
	hswep_close_window(&ctx);
	if (r->state == MT_RUNNING && (r->test != MT_WALK || r->range == r->count))
		advance(r);
	return true;
}
