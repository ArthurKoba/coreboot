/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/mmio.h>
#include <stddef.h>
#include "imc_snapshot.h"

bool hswep_smbus_snapshot(const volatile void *config, struct hswep_smbus_state *out)
{
	struct hswep_smbus_state state;
	const volatile uint8_t *base = config;
	uint32_t id;

	if (!base || !out || ((uintptr_t)base & 0xfff))
		return false;

	id = read32(base);
	if (id != IMC0_ID && id != IMC1_ID)
		return false;

	state.period = read32(base + HSWEP_IMC_SMB_PERIOD);
	if (state.period == UINT32_MAX)
		return false;

	for (unsigned int i = 0; i < 2; i++) {
		struct hswep_smbus_segment *seg = &state.segment[i];

		seg->status = read32(base + HSWEP_IMC_SMB_STAT(i));
		seg->command = read32(base + HSWEP_IMC_SMB_CMD(i));
		seg->control = read32(base + HSWEP_IMC_SMB_CNTL(i));
		if (!segment_readable(seg))
			return false;
	}

	*out = state;
	return true;
}

enum hswep_smbus_result hswep_smbus_read_result(const struct hswep_smbus_segment *seg,
					      uint8_t *data)
{
	if (!seg || !data || !segment_readable(seg))
		return HSWEP_SMBUS_UNAVAILABLE;
	if (seg->command & (SMB_WORD | SMB_WRITE_MASK))
		return HSWEP_SMBUS_UNAVAILABLE;
	if ((seg->command & SMB_TRIGGER) || (seg->status & SMB_BUSY))
		return HSWEP_SMBUS_PENDING;
	if (seg->status & SMB_SBE)
		return HSWEP_SMBUS_ERROR;
	if (!(seg->status & SMB_RDO))
		return HSWEP_SMBUS_PENDING;

	*data = seg->status;
	return HSWEP_SMBUS_OK;
}

uint8_t hswep_smbus_address(const struct hswep_smbus_segment *seg)
{
	return ((seg->control >> 28) << 3) | ((seg->command >> 24) & 7);
}

bool hswep_ddrio_snapshot(const volatile void *config, uint32_t expected_id,
			  struct hswep_ddrio_state *out)
{
	const volatile uint8_t *base = config;
	struct hswep_ddrio_state state;

	if (!base || !out || ((uintptr_t)base & 0xfff) ||
	    (expected_id != HSWEP_DDRIO_PAIR0_ID && expected_id != HSWEP_DDRIO_PAIR1_ID) ||
	    read32(base) != expected_id)
		return false;

	for (unsigned int i = 0; i < HSWEP_DDRIO_RAW_COUNT; i++) {
		state.raw[i] = read32(base + HSWEP_DDRIO_RAW_FIRST + 4 * i);
		if (state.raw[i] == UINT32_MAX)
			return false;
	}
	*out = state;
	return true;
}

static void training_report(const volatile void *window, const char *group,
	const uint16_t *regs, unsigned int count, hswep_training_report report, void *arg)
{
	const volatile uint8_t *base = window;
	uint32_t values[20];

	for (unsigned int i = 0; i < count; i++)
		values[i] = read32(base + regs[i]);
	report(arg, group, regs, values, count);
}

#define SNAPSHOT_ROW(base, name, regs) \
	training_report(base, name, regs, sizeof(regs) / sizeof((regs)[0]), report, arg)

static const volatile uint8_t *trace_window(const struct hswep_training_windows *w,
	unsigned int ch, unsigned int group)
{
	static const uint32_t channel_ids[] = {
		0x2fb08086, 0x2fb18086, 0x2fb48086, 0x2fb58086,
	};
	static const uint32_t data_ids[][2] = {
		{ 0x2fbc8086, 0x2fbd8086 }, { 0x2fbe8086, 0x2fbf8086 },
		{ 0x2fb88086, 0x2fb98086 }, { 0x2fba8086, 0x2fbb8086 },
	};
	if (!w || ch >= 4 || group >= HSWEP_TRACE_WINDOW_COUNT)
		return NULL;
	const volatile void *const windows[] = {
		w->global, w->ras, w->channel, w->aux, w->group[0], w->group[1],
	};
	const uint32_t ids[] = {
		IMC0_ID, 0x2f718086, channel_ids[ch], channel_ids[ch] + 0x20000,
		data_ids[ch][0], data_ids[ch][1],
	};
	const volatile uint8_t *base = windows[group];
	if (!base || ((uintptr_t)base & 0xfff) || read32(base) != ids[group])
		return NULL;
	return base;
}

static bool valid_request(const struct hswep_trace_request *r)
{
	return r && r->channel < 4 && r->window < HSWEP_TRACE_WINDOW_COUNT &&
		r->count && r->count <= HSWEP_TRACE_MAX_DWORDS &&
		!(r->offset & 3) && r->offset <= 0x1000 - 4u * r->count;
}

bool hswep_trace_read(const struct hswep_training_windows *w,
	const struct hswep_trace_request *r, uint32_t values[HSWEP_TRACE_MAX_DWORDS])
{
	if (!values || !valid_request(r))
		return false;
	const volatile uint8_t *base = trace_window(w, r->channel, r->window);
	if (!base)
		return false;
	for (unsigned int i = 0; i < r->count; i++)
		values[i] = read32(base + r->offset + 4 * i);
	return true;
}

bool hswep_trace_parse(const char args[HSWEP_TRACE_ARG_LEN],
	struct hswep_trace_request *request)
{
	if (!args || !request)
		return false;
	unsigned int fields[5] = { 0 };
	static const uint8_t widths[] = { 4, 1, 1, 3, 2 };
	unsigned int pos = 0;
	for (unsigned int f = 0; f < sizeof(widths); f++) {
		for (unsigned int i = 0; i < widths[f]; i++) {
			unsigned int c = (uint8_t)args[pos++], digit;
			if (c >= '0' && c <= '9')
				digit = c - '0';
			else if (c >= 'a' && c <= 'f')
				digit = c - 'a' + 10;
			else if (c >= 'A' && c <= 'F')
				digit = c - 'A' + 10;
			else
				return false;
			fields[f] = (fields[f] << 4) | digit;
		}
	}
	struct hswep_trace_request r = {
		.tag = fields[0], .channel = fields[1], .window = fields[2],
		.offset = fields[3], .count = fields[4],
	};
	if (!valid_request(&r))
		return false;
	*request = r;
	return true;
}

bool hswep_trace_plan_parse(const char *args, unsigned int length,
	struct hswep_trace_plan *plan)
{
	if (!args || !plan || !length || length > HSWEP_TRACE_PLAN_MAX_LEN ||
	    length % HSWEP_TRACE_PLAN_ITEM_LEN)
		return false;

	struct hswep_trace_plan candidate = { 0 };
	candidate.count = length / HSWEP_TRACE_PLAN_ITEM_LEN;
	for (unsigned int i = 0; i < candidate.count; i++) {
		const char *item = args + i * HSWEP_TRACE_PLAN_ITEM_LEN;
		struct hswep_trace_item *out = &candidate.items[i];
		unsigned int stage = (uint8_t)item[0] - '0';
		if (stage < HSWEP_TRACE_PHY_BEFORE || stage > HSWEP_TRACE_RCVEN_AFTER ||
		    !hswep_trace_parse(item + 1, &out->request))
			return false;
		out->stage = stage;
		for (unsigned int j = 0; j < i; j++)
			if (candidate.items[j].request.tag == out->request.tag)
				return false;
	}
	*plan = candidate;
	return true;
}

void hswep_trace_capture(struct hswep_trace_plan *plan, enum hswep_trace_stage stage,
	const struct hswep_training_windows *windows, unsigned int channel)
{
	if (!plan || plan->count > HSWEP_TRACE_PLAN_MAX)
		return;
	for (unsigned int i = 0; i < plan->count; i++) {
		struct hswep_trace_item *item = &plan->items[i];
		if (item->stage != stage || item->request.channel != channel ||
		    item->status != HSWEP_TRACE_PENDING)
			continue;
		item->status = hswep_trace_read(windows, &item->request, item->values) ?
			HSWEP_TRACE_OK : HSWEP_TRACE_UNAVAILABLE;
	}
}

bool hswep_training_snapshot(const struct hswep_training_windows *w,
	unsigned int ch, hswep_training_report report, void *arg)
{
	if (!w || !report || ch >= 4)
		return false;
	for (unsigned int i = 0; i < HSWEP_TRACE_WINDOW_COUNT; i++)
		if (!trace_window(w, ch, i))
			return false;

	/* All offsets are register locations used by the controller's
	 * initialization or receive-enable path. Do not scan reserved space.
	 * Raw all-ones values are retained rather than interpreted as data.
	 */
	static const uint16_t imc[] = { 0x7c, 0xb4, 0xc0 };
	static const uint16_t channel[] = {
		0x200, 0x204, 0x208, 0x20c, 0x210, 0x214, 0x21c,
		0x22c, 0x230, 0x4a0, 0x4a4, 0x500, 0x540, 0x544,
		0x548, 0x54c, 0x550, 0x554, 0x704,
	};
	static const uint16_t aux[] = { 0x80, 0x84, 0x8c, 0x90, 0x524, 0x534 };
	static const uint16_t data[] = {
		0x200, 0x220, 0x240, 0x260, 0x280, 0x2a0, 0x2a4, 0x2a8,
		0x2ac, 0x2d4, 0x2d8, 0x2e8, 0x2ec, 0x2f0, 0x2f4, 0x2f8,
		0x300, 0x360, 0x380,
	};
	static const uint16_t ca[] = {
		0x600, 0x60c, 0x630, 0x810, 0x81c, 0x820, 0x830, 0xa04,
		0xa10, 0xc00, 0xc0c, 0xc30, 0xe10, 0xe1c, 0xe20, 0xe30,
	};
	const uint16_t ras[] = {
		0x200, 0x204, 0x208 + ch * 4, 0x23c + ch * 4,
		0x24c + ch * 4, 0x26c + ch * 4, 0x27c + ch * 8,
		0x280 + ch * 8, 0x2ac + ch * 4, 0x310 + ch * 0x50,
		0x318 + ch * 0x50, 0x450 + ch * 4, 0x468 + ch * 4, 0x478 + ch * 4,
	};
	SNAPSHOT_ROW(w->global, "IMC", imc);
	SNAPSHOT_ROW(w->ras, "RAS", ras);
	SNAPSHOT_ROW(w->channel, "CH", channel);
	SNAPSHOT_ROW(w->aux, "AUX", aux);
	SNAPSHOT_ROW(w->group[0], "BYTE0", data);
	SNAPSHOT_ROW(w->group[1], "BYTE7", data);
	SNAPSHOT_ROW(w->group[1], "CA", ca);
	return true;
}
#undef SNAPSHOT_ROW
