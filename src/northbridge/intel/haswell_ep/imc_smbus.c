/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/mmio.h>
#include <stdbool.h>
#include <stdint.h>
#include "imc_smbus.h"

#define IMC0_ID		0x2fa88086
#define IMC1_ID		0x2f688086
#define SMB_RDO		(1u << 31)
#define SMB_SBE		(1u << 29)
#define SMB_BUSY	(1u << 28)
#define SMB_TRIGGER	(1u << 31)
#define SMB_WORD	(1u << 29)
#define SMB_WRITE_MASK	(3u << 27)

static bool segment_readable(const struct hswep_smbus_segment *seg)
{
	return seg->status != UINT32_MAX && seg->command != UINT32_MAX &&
		seg->control != UINT32_MAX;
}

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
