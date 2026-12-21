/* SPDX-License-Identifier: GPL-2.0-only */

#include <northbridge/intel/haswell_ep/early_diag.h>
#include <commonlib/bsd/helpers.h>
#include <drivers/uart/uart8250reg.h>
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

static enum hswep_early_diag_command parse_command(const char *text)
{
	static const struct {
		const char *text;
		enum hswep_early_diag_command command;
	} commands[] = {
		{ "help", HSWEP_DIAG_HELP },
		{ "status", HSWEP_DIAG_STATUS },
		{ "step", HSWEP_DIAG_STEP },
		{ "continue", HSWEP_DIAG_CONTINUE },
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

void hswep_early_diag_rx_sample(struct hswep_early_diag_rx_info *info, uint8_t lsr)
{
	if (lsr == 0xff)
		return; /* A missing UART is not a received byte or a line error. */
	info->lsr_errors |= lsr & (UART8250_LSR_OE | UART8250_LSR_PE |
				   UART8250_LSR_FE | UART8250_LSR_BI);
	if ((lsr & UART8250_LSR_DR) && info->bytes < UINT16_MAX)
		info->bytes++;
}

void hswep_early_diag_rx_prefix(struct hswep_early_diag_rx_info *info, unsigned int matched)
{
	info->prefix_max = MAX(info->prefix_max, MIN(matched, 5u));
}

const char *hswep_early_diag_rx_end_name(enum hswep_early_diag_rx_end end)
{
	switch (end) {
	case HSWEP_DIAG_RX_TIMEOUT: return "timeout";
	case HSWEP_DIAG_RX_ACCEPTED: return "accepted";
	case HSWEP_DIAG_RX_OTHER_REQUEST: return "other-request";
	case HSWEP_DIAG_RX_UART_UNAVAILABLE: return "uart-unavailable";
	case HSWEP_DIAG_RX_TIMER_UNAVAILABLE: return "timer-unavailable";
	default: return "unknown";
	}
}

bool hswep_early_diag_entry_suffix(const char *text, unsigned int length)
{
	return (length == 3 || (length == 4 && text[3] == '\r')) &&
	       !memcmp(text, "iag", 3);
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

enum hswep_early_diag_stage hswep_early_diag_next(enum hswep_early_diag_stage stage,
						bool completed)
{
	if (!completed)
		return HSWEP_DIAG_FAILED;
	switch (stage) {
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
				    bool map_done, bool cbmem_ready)
{
	/* ECC is the next stage, not one already completed. */
	return stage == HSWEP_DIAG_ECC && map_done && !cbmem_ready;
}

const char *hswep_early_diag_stage_name(enum hswep_early_diag_stage stage)
{
	switch (stage) {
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
