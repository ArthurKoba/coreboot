/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/mmio.h>
#include <stdbool.h>
#include <stdint.h>
#include <spd_bin.h>
#include <string.h>
#include "imc_smbus.h"

#define SMB_CONTROL_MASK	0xfc000700u
#define SMB_READ_PROFILE	0xac000000u
#define SMB_POLL_LIMIT	200000
#define IMC_MCMTR	0x7c
#define IMC_INIT_STATE	0xb4
#define IMC_DDR_RESET	(1u << 1)
#define IMC_SAFE_SR		(1u << 8)
#define IMC_CS_OE_EN		(0xfu << 9)
#define IMC_PRE_SPD_STATE	0x20u

static bool spd_preconditions(const struct hswep_smbus_io *io, uint32_t *period)
{
	uint32_t id, tech, init;

	if (!io || !io->read32 || !io->write32)
		return false;
	id = io->read32(io->ctx, 0);
	if (id != IMC0_ID && id != IMC1_ID)
		return false;

	tech = io->read32(io->ctx, IMC_MCMTR);
	init = io->read32(io->ctx, IMC_INIT_STATE);
	*period = io->read32(io->ctx, HSWEP_IMC_SMB_PERIOD);
	return tech != UINT32_MAX && init != UINT32_MAX && *period != UINT32_MAX &&
		!(tech & 0x100) && !(init & 0x80) &&
		(*period & 0xffff) && !(*period & 1);
}

static bool spd_segment_idle(const struct hswep_smbus_io *io, unsigned int segment,
			     struct hswep_smbus_segment *seg)
{
	seg->control = io->read32(io->ctx, HSWEP_IMC_SMB_CNTL(segment));
	seg->status = io->read32(io->ctx, HSWEP_IMC_SMB_STAT(segment));
	seg->command = io->read32(io->ctx, HSWEP_IMC_SMB_CMD(segment));
	return segment_readable(seg) &&
		(seg->control & SMB_CONTROL_MASK) == SMB_READ_PROFILE &&
		!(seg->status & SMB_BUSY) && !(seg->command & SMB_TRIGGER);
}

bool hswep_imc_prepare_spd(const struct hswep_smbus_io *io)
{
	struct hswep_smbus_segment seg;
	uint32_t period, init;

	/* 330784-003 §2.1.4 and reference pre-SPD observation:
	   all clocks/refresh/training inactive; RESET_IO remains set.
	   Accept only the observed pre-RAM states, not a trained or resumed MC. */
	if (!spd_preconditions(io, &period) || io->read32(io->ctx, IMC_MCMTR) != 0)
		return false;
	init = io->read32(io->ctx, IMC_INIT_STATE);
	if ((init & ~(IMC_DDR_RESET | IMC_SAFE_SR | IMC_CS_OE_EN)) != IMC_PRE_SPD_STATE)
		return false;
	for (unsigned int i = 0; i < 2; i++)
		if (!spd_segment_idle(io, i, &seg))
			return false;
	/* Start from reset, including CS output enables retained by warm reset. */
	if (init != IMC_PRE_SPD_STATE)
		io->write32(io->ctx, IMC_INIT_STATE, IMC_PRE_SPD_STATE);
	return io->read32(io->ctx, IMC_INIT_STATE) == IMC_PRE_SPD_STATE;
}

bool hswep_smbus_set_period(const struct hswep_smbus_io *io, uint16_t ticks)
{
	struct hswep_smbus_segment seg;
	uint32_t period, value;

	/* SMB_PERIOD_CFG is shared by both segments. The caller must own
	   both buses; never change SCL timing while either is active. */
	if (!ticks || (ticks & 1) || !spd_preconditions(io, &period))
		return false;
	for (unsigned int i = 0; i < 2; i++)
		if (!spd_segment_idle(io, i, &seg))
			return false;

	/* Intel 330784-003, section 2.1.17: preserve reserved high bits. */
	value = (period & 0xffff0000u) | ticks;
	if (value != period)
		io->write32(io->ctx, HSWEP_IMC_SMB_PERIOD, value);
	return io->read32(io->ctx, HSWEP_IMC_SMB_PERIOD) == value;
}

enum hswep_smbus_result hswep_smbus_read_spd_byte(
	const struct hswep_smbus_io *io, unsigned int segment, unsigned int slave,
	uint8_t offset, uint8_t *data)
{
	struct hswep_smbus_segment seg;
	uint32_t period;

	if (!data || segment > 1 || slave > 7 || !spd_preconditions(io, &period) ||
	    !spd_segment_idle(io, segment, &seg))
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

/*
 * EE1004 Read Page Address (RPA) and Set Page Address (SPA).
 * Xeon E5 v3 SMB_CMD pointer-only transactions use DTI 6. Keep the
 * EEPROM write-disable bit set; never send an EEPROM data-write command.
 */
static enum hswep_smbus_result spd_page_op(const struct hswep_smbus_io *io,
					unsigned int segment, unsigned int address,
					bool select)
{
	struct hswep_smbus_segment seg;
	uint32_t period, control, command, status, pending;
	const uint32_t done = select ? SMB_WOD : SMB_RDO;

	if (segment > 1 || (address != SPD_PAGE_0 && address != SPD_PAGE_1) ||
	    (!select && address != SPD_PAGE_0) ||
	    !spd_preconditions(io, &period) || !spd_segment_idle(io, segment, &seg))
		return HSWEP_SMBUS_UNAVAILABLE;

	control = (seg.control & 0x0fffffffu) | (6u << 28);
	io->write32(io->ctx, HSWEP_IMC_SMB_CNTL(segment), control);
	if (io->read32(io->ctx, HSWEP_IMC_SMB_CNTL(segment)) != control)
		return HSWEP_SMBUS_UNAVAILABLE;

	/* SPD page controls: current-address read or send-byte zero. */
	command = SMB_TRIGGER | ((address & 7) << 24);
	command |= select ? (1u << 28) | (1u << 27) : (1u << 30);
	io->write32(io->ctx, HSWEP_IMC_SMB_CMD(segment), command);

	for (unsigned int i = 0; i < SMB_POLL_LIMIT; i++) {
		pending = io->read32(io->ctx, HSWEP_IMC_SMB_CMD(segment));
		status = io->read32(io->ctx, HSWEP_IMC_SMB_STAT(segment));
		if (pending == UINT32_MAX || status == UINT32_MAX)
			return HSWEP_SMBUS_UNAVAILABLE;
		if (!(pending & SMB_TRIGGER) && !(status & SMB_BUSY) &&
		    (status & (SMB_SBE | done))) {
			io->write32(io->ctx, HSWEP_IMC_SMB_CNTL(segment), seg.control);
			if (io->read32(io->ctx, HSWEP_IMC_SMB_CNTL(segment)) != seg.control)
				return HSWEP_SMBUS_UNAVAILABLE;
			return status & SMB_SBE ? HSWEP_SMBUS_ERROR : HSWEP_SMBUS_OK;
		}
		__asm__ volatile ("pause" ::: "memory");
	}
	/* Do not write control registers while completion is uncertain. */
	return HSWEP_SMBUS_TIMEOUT;
}

static enum hswep_smbus_result read_spd_range(const struct hswep_smbus_io *io,
					    unsigned int segment, unsigned int slave,
					    uint8_t *page, unsigned int start,
					    unsigned int end)
{
	for (unsigned int i = start; i < end; i++) {
		enum hswep_smbus_result r =
			hswep_smbus_read_spd_byte(io, segment, slave, i, &page[i]);

		if (r != HSWEP_SMBUS_OK)
			return r;
	}
	return HSWEP_SMBUS_OK;
}

static bool spd_result_uncertain(enum hswep_smbus_result r)
{
	return r == HSWEP_SMBUS_TIMEOUT || r == HSWEP_SMBUS_UNAVAILABLE;
}

static bool valid_ddr4_base(const uint8_t *spd)
{
	return spd[2] == SPD_MEMORY_TYPE_DDR4_SDRAM && (spd[0] & 0x70) == 0x20 &&
		ddr_crc16(spd, 126) == ((uint16_t)spd[127] << 8 | spd[126]);
}

enum hswep_smbus_result hswep_smbus_read_ddr4_spd(
	const struct hswep_smbus_io *io, unsigned int segment, unsigned int slave,
	spd_ddr4_raw_data data)
{
	spd_ddr4_raw_data spd;
	const unsigned int page_size = sizeof(spd) / 2;
	enum hswep_smbus_result r, upper;

	if (!data || segment > 1 || slave > 7)
		return HSWEP_SMBUS_UNAVAILABLE;

	r = hswep_smbus_read_spd_byte(io, segment, slave, 0, &spd[0]);
	if (r == HSWEP_SMBUS_ERROR)
		return HSWEP_SMBUS_NO_RESPONSE;
	if (r != HSWEP_SMBUS_OK)
		return r;
	r = read_spd_range(io, segment, slave, spd, 1, 128);
	if (r != HSWEP_SMBUS_OK)
		return r;

	if (!valid_ddr4_base(spd)) {
		/* A warm reset need not reset an EEPROM's selected page.
		 * Only attempt recovery after a responding endpoint and an
		 * unsuccessful RPA; a NACK alone does not establish page one.
		 */
		r = spd_page_op(io, segment, SPD_PAGE_0, false);
		if (r == HSWEP_SMBUS_OK)
			return HSWEP_SMBUS_BAD_SPD;
		if (spd_result_uncertain(r))
			return r;
		r = spd_page_op(io, segment, SPD_PAGE_0, true);
		if (spd_result_uncertain(r))
			return r;
		r = spd_page_op(io, segment, SPD_PAGE_0, false);
		if (r != HSWEP_SMBUS_OK)
			return HSWEP_SMBUS_UNAVAILABLE;
		r = read_spd_range(io, segment, slave, spd, 0, 128);
		if (r != HSWEP_SMBUS_OK)
			return r;
		if (!valid_ddr4_base(spd))
			return HSWEP_SMBUS_BAD_SPD;
	}

	r = read_spd_range(io, segment, slave, spd, 128, page_size);
	if (r != HSWEP_SMBUS_OK)
		return r;

	r = spd_page_op(io, segment, SPD_PAGE_0, false);
	if (r != HSWEP_SMBUS_OK)
		return r;
	upper = spd_page_op(io, segment, SPD_PAGE_1, true);
	if (spd_result_uncertain(upper))
		return upper;
	if (upper == HSWEP_SMBUS_OK) {
		r = spd_page_op(io, segment, SPD_PAGE_0, false);
		if (spd_result_uncertain(r))
			return r;
		upper = r == HSWEP_SMBUS_ERROR ?
			read_spd_range(io, segment, slave, spd + page_size, 0, page_size) :
			HSWEP_SMBUS_BAD_SPD;
		if (spd_result_uncertain(upper))
			return upper;
	}

	/* A completed NACK may still have selected a page. Restore page zero
	   and verify the actual base bytes, even after a completed failure. */
	r = spd_page_op(io, segment, SPD_PAGE_0, true);
	if (spd_result_uncertain(r))
		return r;
	r = spd_page_op(io, segment, SPD_PAGE_0, false);
	if (r != HSWEP_SMBUS_OK)
		return HSWEP_SMBUS_UNAVAILABLE;
	for (unsigned int i = 0; i < 128; i++) {
		uint8_t byte;

		r = hswep_smbus_read_spd_byte(io, segment, slave, i, &byte);
		if (r != HSWEP_SMBUS_OK || byte != spd[i])
			return HSWEP_SMBUS_UNAVAILABLE;
	}

	if (upper != HSWEP_SMBUS_OK)
		return upper;
	if (!memcmp(spd, spd + page_size, page_size))
		return HSWEP_SMBUS_BAD_SPD;
	memcpy(data, spd, sizeof(spd));
	return HSWEP_SMBUS_OK;
}
