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
#define SMB_CONTROL_MASK	0xfc000700u
#define SMB_READ_PROFILE	0xac000000u
#define SMB_POLL_LIMIT	200000
#define IMC_MCMTR	0x7c
#define IMC_INIT_STATE	0xb4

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

enum hswep_smbus_result hswep_smbus_read_spd_byte(
	const struct hswep_smbus_io *io, unsigned int segment, unsigned int slave,
	uint8_t offset, uint8_t *data)
{
	struct hswep_smbus_segment seg;
	uint32_t id, tech, init, period;

	if (!io || !io->read32 || !io->write32 || !data || segment > 1 || slave > 7)
		return HSWEP_SMBUS_UNAVAILABLE;

	id = io->read32(io->ctx, 0);
	if (id != IMC0_ID && id != IMC1_ID)
		return HSWEP_SMBUS_UNAVAILABLE;

	tech = io->read32(io->ctx, IMC_MCMTR);
	init = io->read32(io->ctx, IMC_INIT_STATE);
	period = io->read32(io->ctx, HSWEP_IMC_SMB_PERIOD);
	if (tech == UINT32_MAX || init == UINT32_MAX || period == UINT32_MAX ||
	    (tech & 0x100) || (init & 0x80) || !(period & 0xffff) || (period & 1))
		return HSWEP_SMBUS_UNAVAILABLE;

	seg.control = io->read32(io->ctx, HSWEP_IMC_SMB_CNTL(segment));
	seg.status = io->read32(io->ctx, HSWEP_IMC_SMB_STAT(segment));
	seg.command = io->read32(io->ctx, HSWEP_IMC_SMB_CMD(segment));
	if (!segment_readable(&seg) || (seg.control & SMB_CONTROL_MASK) != SMB_READ_PROFILE ||
	    (seg.status & SMB_BUSY) || (seg.command & SMB_TRIGGER))
		return HSWEP_SMBUS_UNAVAILABLE;

	/* Byte-read trigger: no pointer-only, word or write selectors. */
	io->write32(io->ctx, HSWEP_IMC_SMB_CMD(segment),
		    SMB_TRIGGER | (slave << 24) | ((uint32_t)offset << 16));

	for (unsigned int i = 0; i < SMB_POLL_LIMIT; i++) {
		enum hswep_smbus_result result;

		seg.command = io->read32(io->ctx, HSWEP_IMC_SMB_CMD(segment));
		seg.status = io->read32(io->ctx, HSWEP_IMC_SMB_STAT(segment));
		result = hswep_smbus_read_result(&seg, data);
		if (result != HSWEP_SMBUS_PENDING)
			return result;
		__asm__ volatile ("pause" ::: "memory");
	}

	return HSWEP_SMBUS_TIMEOUT;
}
