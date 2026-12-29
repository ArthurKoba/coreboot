/* SPDX-License-Identifier: GPL-2.0-only */

#include <northbridge/intel/haswell_ep/early_diag.h>
#include <northbridge/intel/haswell_ep/memory_map.h>
#include <northbridge/intel/haswell_ep/raw_diag.h>
#include <commonlib/bsd/helpers.h>
#include <device/dram/ddr4.h>
#include <string.h>

/* A P request is only a typed preview. Never accept other raw arguments. */
static bool sppr_preview_token(const char *text)
{
	if (!text[1])
		return true;
	for (unsigned int i = 1; i <= 11; i++) {
		const char c = text[i];
		if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') ||
		      (c >= 'A' && c <= 'F')))
			return false;
	}
	return text[12] == '\0';
}

bool hswep_early_diag_cached_spd_request(const char *text, unsigned int *ch, unsigned int *slot)
{
	static const char prefix[] = "spd-cached ";
	const size_t pos = sizeof(prefix) - 1;

	if (!text || !ch || !slot || strncmp(text, prefix, pos) || strlen(text) != pos + 2 ||
	    text[pos] < '0' || text[pos] > '3' || text[pos + 1] < '0' || text[pos + 1] > '2')
		return false;
	*ch = text[pos] - '0';
	*slot = text[pos + 1] - '0';
	return true;
}

bool hswep_early_diag_dry_request(const char *text, unsigned int *scenario)
{
	const unsigned int prefix = sizeof(HSWEP_DIAG_SPPR_DRY_PREFIX) - 1;
	const unsigned int end = prefix + 11;

	if (!text || !scenario || strncmp(text, HSWEP_DIAG_SPPR_DRY_PREFIX, prefix))
		return false;
	const size_t len = strlen(text);
	if (len == end) {
		*scenario = 0;
		return true;
	}
	if (len != end + 2 || text[end] != ' ' || text[end + 1] < '0' || text[end + 1] > '2')
		return false;
	*scenario = text[end + 1] - '0';
	return true;
}

static int raw_hex(char c)
{
	if (c >= '0' && c <= '9')
		return c - '0';
	if (c >= 'a' && c <= 'f')
		return c - 'a' + 10;
	if (c >= 'A' && c <= 'F')
		return c - 'A' + 10;
	return -1;
}

bool hswep_early_diag_raw_request(const char *text, struct hswep_raw_diag_request *request)
{
	struct hswep_raw_diag_request r = { 0 };
	if (!text || !request || strlen(text) != 14 || strncmp(text, "raw ", 4) ||
	    text[5] != ' ')
		return false;
	switch (text[4]) {
	case 'Z': r.op = HSWEP_RAW_DIAG_ZQCL; break;
	case 'A': r.op = HSWEP_RAW_DIAG_ACT; break;
	case 'P': r.op = HSWEP_RAW_DIAG_PRE; break;
	case 'R': r.op = HSWEP_RAW_DIAG_RD; break;
	case 'W': r.op = HSWEP_RAW_DIAG_WR; break;
	default: return false;
	}
	int v[8];
	for (unsigned int i = 0; i < ARRAY_SIZE(v); i++) {
		v[i] = raw_hex(text[6 + i]);
		if (v[i] < 0)
			return false;
	}
	r.ch = v[0];
	r.rank = v[1];
	r.bg = v[2];
	r.ba = v[3];
	for (unsigned int i = 4; i < ARRAY_SIZE(v); i++)
		r.row = (r.row << 4) | v[i];
	if (r.ch >= 4 || r.rank >= 2 || r.bg > 3 || r.ba > 3 || r.row > 0x3fff)
		return false;
	*request = r;
	return true;
}

/* ddr-max MT/s [SS LL] sets a ceiling and optional tWTR floors for one boot. */
bool hswep_parse_ddr_limit(const char *text, struct hswep_ddr_limit *limit)
{
	if (!text || !limit || strncmp(text, "ddr-max ", 8))
		return false;
	const size_t len = strlen(text);
	if (len != 12 && len != 18)
		return false;
	struct hswep_ddr_limit result = { 0 };
	for (unsigned int i = 8; i < len; i++) {
		if (i == 12 || i == 15) {
			if (text[i] != ' ')
				return false;
			continue;
		}
		if (text[i] < '0' || text[i] > '9')
			return false;
		unsigned int digit = text[i] - '0';
		if (i < 12)
			result.mts = result.mts * 10 + digit;
		else if (i < 15)
			result.wtr_s = result.wtr_s * 10 + digit;
		else
			result.wtr_l = result.wtr_l * 10 + digit;
	}
	if ((result.mts != 2133 && result.mts != 2400 && result.mts != 2666) ||
	    result.wtr_s > 15 || result.wtr_l > 15 || result.wtr_s > result.wtr_l)
		return false;
	*limit = result;
	return true;
}

/* Apply after rate selection, including a fallback to a standard SPD bin.
 * Manually increased turnarounds are not represented in the training key.
 */
bool hswep_apply_wtr_floors(const struct hswep_ddr_limit *limit, struct ddr4_cycle_minima *t)
{
	uint32_t *m = t->minimum;
	if (m[DDR4_TWTR_S] >= limit->wtr_s && m[DDR4_TWTR_L] >= limit->wtr_l)
		return false;
	m[DDR4_TWTR_S] = MAX(m[DDR4_TWTR_S], (uint32_t)limit->wtr_s);
	m[DDR4_TWTR_L] = MAX(m[DDR4_TWTR_L], (uint32_t)limit->wtr_l);
	return true;
}

/* Channel, slot zero, rank and five hex digits of device mask. */
bool hswep_dq_parse(const char *text, uint32_t *target)
{
	uint32_t value = 0;

	if (!text || !target || strncmp(text, "dq-loop ", 8) || strlen(text) != 16)
		return false;
	for (unsigned int i = 8; i < 16; i++) {
		int digit = raw_hex(text[i]);

		if (digit < 0)
			return false;
		value = (value << 4) | digit;
	}
	if ((value & ~0x3013ffffu) || !(value & 0x3ffff))
		return false;
	*target = value;
	return true;
}

static int decimal_field(const char *s, unsigned int length)
{
	int n = 0;

	for (unsigned int i = 0; i < length; i++) {
		if (s[i] < '0' || s[i] > '9')
			return -1;
		n = n * 10 + s[i] - '0';
	}
	return n;
}

/* dq-set C MMMMM MMMMM HHHH DDD. A zero mask disables that rank.
 * HHHH is burst frequency in Hz, DDD is active duty in percent. */
bool hswep_dq_parse_set(const char *text, struct hswep_dq_request *request)
{
	if (!text || !request || strlen(text) != 29 || strncmp(text, "dq-set ", 7) ||
	    text[20] != ' ' || text[25] != ' ' ||
	    (text[7] != '1' && text[7] != '3') || text[8] != ' ' || text[14] != ' ')
		return false;
	int hz = decimal_field(text + 21, 4);
	int duty = decimal_field(text + 26, 3);

	if (hz < 0 || (!hz ? duty != 100 : (duty < 10 || duty > 90)))
		return false;
	request->channel = text[7] - '0';
	request->hz = hz;
	request->duty = duty;
	for (unsigned int rank = 0; rank < 2; rank++) {
		uint32_t mask = 0;

		for (unsigned int i = 0; i < 5; i++) {
			int digit = raw_hex(text[9 + 6 * rank + i]);

			if (digit < 0)
				return false;
			mask = (mask << 4) | digit;
		}
		if (mask > 0x3ffff)
			return false;
		request->masks[rank] = mask;
	}
	return request->masks[0] || request->masks[1];
}

static enum hswep_early_diag_command parse_command(const char *text)
{
	static const struct {
		const char *text;
		enum hswep_early_diag_command command;
	} commands[] = {
		{ "help", HSWEP_DIAG_HELP },
		{ "ping", HSWEP_DIAG_PING },
		{ "reset", HSWEP_DIAG_RESET },
		{ "identity", HSWEP_DIAG_IDENTITY },
		{ "status", HSWEP_DIAG_STATUS },
		{ "cpu", HSWEP_DIAG_CPU },
		{ "cpu stock", HSWEP_DIAG_CPU_STOCK },
		{ "cpu turbo", HSWEP_DIAG_CPU_TURBO },
		{ "cpu +1", HSWEP_DIAG_CPU_PLUS_ONE },
		{ "fan", HSWEP_DIAG_FAN },
		{ "fan auto", HSWEP_DIAG_FAN_AUTO },
		{ "fan full", HSWEP_DIAG_FAN_FULL },
		{ "memtest", HSWEP_DIAG_MEMTEST },
		{ "memtest-full", HSWEP_DIAG_MEMTEST_FULL },
		{ "ecc-test", HSWEP_DIAG_ECC_TEST },
		{ "ecc-pattern", HSWEP_DIAG_ECC_PATTERN },
		{ "ecc-cpu", HSWEP_DIAG_ECC_CPU },
		{ "ecc-reverse", HSWEP_DIAG_ECC_REVERSE },
		{ "ecc-hold", HSWEP_DIAG_ECC_HOLD },
		{ "ecc-ranks", HSWEP_DIAG_ECC_RANKS },
		{ "row-mode", HSWEP_DIAG_ROW_MODE },
		{ "row-mode 1", HSWEP_DIAG_ISOLATE },
		{ "row-mode 3", HSWEP_DIAG_ISOLATE },
		{ "dq-stop", HSWEP_DIAG_DQ_STOP },
		{ "dq-keep", HSWEP_DIAG_DQ_KEEP },
		{ "raw-status", HSWEP_DIAG_RAW_STATUS },
		{ "step", HSWEP_DIAG_STEP },
		{ "next", HSWEP_DIAG_STEP },
		{ "continue", HSWEP_DIAG_CONTINUE },
		{ "boot-ecc", HSWEP_DIAG_BOOT_ECC },
		{ "exit", HSWEP_DIAG_CONTINUE },
		{ "trace", HSWEP_DIAG_TRACE },
		{ "trace-on", HSWEP_DIAG_TRACE_ON },
		{ "trace-off", HSWEP_DIAG_TRACE_OFF },
		{ "udr", HSWEP_DIAG_UDR },
		{ "mark-on", HSWEP_DIAG_MARK_ON },
		{ "mark-off", HSWEP_DIAG_MARK_OFF },
		{ "pcu", HSWEP_DIAG_PCU },
		{ "imc", HSWEP_DIAG_IMC },
		{ "ddr-plan", HSWEP_DIAG_DDR_PLAN },
		{ "ddr-trace-on", HSWEP_DIAG_DDR_TRACE_ON },
		{ "ddr-trace-off", HSWEP_DIAG_DDR_TRACE_OFF },
	};
	const size_t prefix = sizeof(HSWEP_DIAG_PLAN_PREFIX) - 1;
	if (!strncmp(text, HSWEP_DIAG_SPD_PREFIX, sizeof(HSWEP_DIAG_SPD_PREFIX) - 1))
		return HSWEP_DIAG_SPD_FRAME;
	if (!strncmp(text, "dqs ", 4) && strlen(text) == 6 &&
	    (text[4] == '1' || text[4] == '3') && (text[5] == '0' || text[5] == '1'))
		return HSWEP_DIAG_DQS;
	if (!strncmp(text, "mt-", 3))
		return HSWEP_DIAG_MT;
	if (!strncmp(text, HSWEP_DIAG_PLAN_PREFIX, prefix) &&
	    (text[prefix] == 'x' || text[prefix] == 'a'))
		return HSWEP_DIAG_TRAINING_PLAN;
	struct hswep_ddr_limit limit;
	if (hswep_parse_ddr_limit(text, &limit))
		return HSWEP_DIAG_DDR_LIMIT;
	if (!strncmp(text, "row-scan ", 9) && strlen(text) == 18)
		return HSWEP_DIAG_ROW_SCAN;
	if (!strncmp(text, "row-test ", 9) && strlen(text) == 18)
		return HSWEP_DIAG_ROW_TEST;
	uint32_t target;
	if (!strncmp(text, "dq-set ", 7))
		return HSWEP_DIAG_DQ_SET;
	if (hswep_dq_parse(text, &target))
		return HSWEP_DIAG_DQ_LOOP;
	if (!strncmp(text, "dq-trace ", 9) && strlen(text) == 20)
		return HSWEP_DIAG_DQ_TRACE;
	if (!strncmp(text, "sppr-a5 ", 8) && strlen(text) == 19)
		return HSWEP_DIAG_SPPR_A5;
	if (!strncmp(text, "sppr ", 5) && strlen(text) == 16)
		return HSWEP_DIAG_SOFT_PPR;
	if (!strncmp(text, "raw ", 4))
		return HSWEP_DIAG_RAW;
	if (text[0] == 'P')
		return sppr_preview_token(text) ? HSWEP_DIAG_SPPR_PLAN : HSWEP_DIAG_INVALID;
	unsigned int scenario, ch, slot;
	if (hswep_early_diag_dry_request(text, &scenario))
		return HSWEP_DIAG_SPPR_DRY;
	if (hswep_early_diag_cached_spd_request(text, &ch, &slot))
		return HSWEP_DIAG_SPD_CACHED;
	for (unsigned int i = 0; i < ARRAY_SIZE(commands); i++)
		if (!strcmp(text, commands[i].text))
			return commands[i].command;
	return HSWEP_DIAG_INVALID;
}

bool hswep_early_diag_line_byte(struct hswep_early_diag_line *line, unsigned char byte,
			      enum hswep_early_diag_command *command)
{
	if (byte == '\r' || byte == '\n') {
		if (!line->length && !line->invalid)
			return false;
		line->data[line->length] = '\0';
		*command = line->invalid ? HSWEP_DIAG_INVALID : parse_command(line->data);
		line->length = 0;
		line->invalid = false;
		return true;
	}
	if (byte < ' ' || byte > '~' || line->length == sizeof(line->data) - 1)
		line->invalid = true;
	if (!line->invalid)
		line->data[line->length++] = byte;
	return false;
}

bool hswep_ecc_test_supported(const struct hswep_memory_map *map, enum hswep_ecc_mode mode)
{
	if (!map->ecc)
		return false;

	bool populated = false;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!map->rank_mask[ch])
			continue;
		if (mode == HSWEP_ECC_RANKS && map->rank_mask[ch] != 3)
			return false;
		populated = true;
	}
	return populated;
}

enum hswep_early_diag_stage hswep_early_diag_next(enum hswep_early_diag_stage stage,
						bool completed)
{
	if (!completed)
		return HSWEP_DIAG_FAILED;
	switch (stage) {
	case HSWEP_DIAG_ROWS:
	case HSWEP_DIAG_MEMORY: return HSWEP_DIAG_ECC;
	case HSWEP_DIAG_ECC: return HSWEP_DIAG_CBMEM;
	case HSWEP_DIAG_CBMEM: return HSWEP_DIAG_HANDOFF;
	case HSWEP_DIAG_HANDOFF: return HSWEP_DIAG_HANDOFF;
	default: return HSWEP_DIAG_FAILED;
	}
}

bool hswep_early_diag_can_handoff(enum hswep_early_diag_stage stage,
				 bool map_done, bool cbmem_ready)
{
	return stage == HSWEP_DIAG_HANDOFF && map_done && cbmem_ready;
}

bool hswep_early_diag_sppr_in_window(enum hswep_early_diag_stage stage,
				    bool map_ready, bool cbmem_ready)
{
	return stage == HSWEP_DIAG_ROWS && map_ready && !cbmem_ready;
}

const char *hswep_early_diag_stage_name(enum hswep_early_diag_stage stage)
{
	switch (stage) {
	case HSWEP_DIAG_ROWS: return "rows-ready";
	case HSWEP_DIAG_MEMORY: return "memory-pending";
	case HSWEP_DIAG_ECC: return "map-done";
	case HSWEP_DIAG_CBMEM: return "ecc-ready";
	case HSWEP_DIAG_HANDOFF: return "cbmem-ready";
	default: return "blocked";
	}
}

uint8_t hswep_early_diag_udr(uint8_t current, bool marked)
{
	return (current & ~HSWEP_DIAG_UDR_MASK) | (marked ? HSWEP_DIAG_UDR_MASK : 0u);
}
