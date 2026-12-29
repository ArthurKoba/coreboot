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

bool hswep_spd_accessible(const struct hswep_smbus_io *io)
{
	uint32_t period;

	return spd_preconditions(io, &period);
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

	/* 330784-003 section 2.1.4 and reference pre-SPD observation:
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

static bool ddr4_header(const uint8_t *spd, bool raw)
{
	if (!raw)
		return valid_ddr4_base(spd);
	return spd[2] == SPD_MEMORY_TYPE_DDR4_SDRAM && (spd[0] & 0x70) == 0x20;
}

static enum hswep_smbus_result read_image(
	const struct hswep_smbus_io *io, unsigned int segment, unsigned int slave,
	spd_ddr4_raw_data data, bool raw)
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

	/* DDR3 has no DDR4 page register. During normal discovery reject it
	 * as a training candidate without sending EE1004 page commands. */
	if (spd[2] == 0x0b && (spd[0] & 0x70) == 0x10) {
		if (!raw)
			return HSWEP_SMBUS_BAD_SPD;
		r = read_spd_range(io, segment, slave, spd, 128, page_size);
		if (r == HSWEP_SMBUS_OK)
			memcpy(data, spd, page_size);
		return r;
	}

	if (!ddr4_header(spd, raw)) {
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
		if (!ddr4_header(spd, raw))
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
	/* Some EE1004 devices change pages without acknowledging SPA1.
	 * Check RPA even after a completed select error. SBE is ambiguous:
	 * require a full, distinct upper page and verified return to page zero.
	 * Never use this fallback to authorize an EEPROM write.
	 */
	r = spd_page_op(io, segment, SPD_PAGE_0, false);
	if (spd_result_uncertain(r))
		return r;
	if (r == HSWEP_SMBUS_ERROR) {
		upper = read_spd_range(io, segment, slave, spd + page_size, 0, page_size);
		if (spd_result_uncertain(upper))
			return upper;
	} else if (upper == HSWEP_SMBUS_OK) {
		upper = HSWEP_SMBUS_BAD_SPD;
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

enum hswep_smbus_result hswep_smbus_read_ddr4_spd(
	const struct hswep_smbus_io *io, unsigned int segment, unsigned int slave,
	spd_ddr4_raw_data data)
{
	return read_image(io, segment, slave, data, false);
}

enum hswep_smbus_result hswep_spd_dump(const struct hswep_smbus_io *io,
	unsigned int segment, unsigned int slave, spd_ddr4_raw_data data)
{
	return read_image(io, segment, slave, data, true);
}

/* 330784-003 sections 2.1.14-15. A locked controller may reject the request
 * outside SMM. Never issue CMD without first observing write permission.
 * This does not change any EEPROM protection register.
 */
static enum hswep_smbus_result program_byte(const struct hswep_smbus_io *io,
	unsigned int seg, unsigned int sa, uint8_t off, uint8_t value,
	void (*delay_us)(unsigned int))
{
	struct hswep_smbus_segment before;
	uint32_t period;
	uint8_t check;

	if (!spd_preconditions(io, &period) || !spd_segment_idle(io, seg, &before))
		return HSWEP_SMBUS_UNAVAILABLE;
	uint32_t control = before.control & ~(1u << 26);
	io->write32(io->ctx, HSWEP_IMC_SMB_CNTL(seg), control);
	uint32_t actual = io->read32(io->ctx, HSWEP_IMC_SMB_CNTL(seg));
	if (actual != control)
		return actual == before.control ? HSWEP_SMBUS_LOCKED : HSWEP_SMBUS_UNAVAILABLE;

	io->write32(io->ctx, HSWEP_IMC_SMB_CMD(seg), SMB_TRIGGER | (1u << 27) |
		    (sa << 24) | ((uint32_t)off << 16) | value);
	for (unsigned int i = 0; i < SMB_POLL_LIMIT; i++) {
		uint32_t cmd = io->read32(io->ctx, HSWEP_IMC_SMB_CMD(seg));
		uint32_t status = io->read32(io->ctx, HSWEP_IMC_SMB_STAT(seg));

		if (cmd == UINT32_MAX || status == UINT32_MAX)
			return HSWEP_SMBUS_UNAVAILABLE;
		if (cmd & SMB_TRIGGER || status & SMB_BUSY || !(status & (SMB_WOD | SMB_SBE))) {
			__asm__ volatile ("pause" ::: "memory");
			continue;
		}
		io->write32(io->ctx, HSWEP_IMC_SMB_CNTL(seg), before.control);
		if (io->read32(io->ctx, HSWEP_IMC_SMB_CNTL(seg)) != before.control)
			return HSWEP_SMBUS_UNAVAILABLE;
		if (status & SMB_SBE)
			return HSWEP_SMBUS_ERROR;
		delay_us(10000);
		enum hswep_smbus_result r = hswep_smbus_read_spd_byte(io, seg, sa, off, &check);

		if (r != HSWEP_SMBUS_OK)
			return r;
		return check == value ? HSWEP_SMBUS_OK : HSWEP_SMBUS_VERIFY;
	}
	return HSWEP_SMBUS_TIMEOUT;
}

static bool crc_matches(const uint8_t *block, unsigned int count)
{
	return ddr_crc16(block, count) == (block[126] | (block[127] << 8));
}

enum hswep_smbus_result hswep_spd_program(const struct hswep_smbus_io *io,
	unsigned int seg, unsigned int sa, const uint8_t *original, const uint8_t *image,
	unsigned int size, void (*delay_us)(unsigned int))
{
	spd_ddr4_raw_data check;
	enum hswep_smbus_result r;
	bool ddr3 = size == 256;

	if (!original || !image || !delay_us || (!ddr3 && size != 512) ||
	    original[2] != image[2] ||
	    (ddr3 ? (image[2] != 0x0b || (image[0] & 0x70) != 0x10 ||
		     !crc_matches(image, image[0] & 0x80 ? 117 : 126)) :
		    (!valid_ddr4_base(image) || !crc_matches(image + 128, 126) ||
		     !memcmp(image, image + 256, 256))))
		return HSWEP_SMBUS_BAD_SPD;
	r = hswep_spd_dump(io, seg, sa, check);
	if (r != HSWEP_SMBUS_OK)
		return r;
	if (check[2] != image[2] || memcmp(check, original, size))
		return HSWEP_SMBUS_CHANGED;

	for (unsigned int base = 0; base < size; base += 256) {
		if (!memcmp(original + base, image + base, 256))
			continue;
		if (base) {
			r = spd_page_op(io, seg, SPD_PAGE_1, true);
			if (r == HSWEP_SMBUS_OK) {
				r = spd_page_op(io, seg, SPD_PAGE_0, false);
				if (!spd_result_uncertain(r))
					r = r == HSWEP_SMBUS_ERROR ? HSWEP_SMBUS_OK :
						HSWEP_SMBUS_VERIFY;
			}
		}
		for (unsigned int i = base; i < base + 256 && r == HSWEP_SMBUS_OK; i++)
			if (original[i] != image[i])
				r = program_byte(io, seg, sa, i - base, image[i], delay_us);
		if (spd_result_uncertain(r))
			return r;
		if (base && (spd_result_uncertain(spd_page_op(io, seg, SPD_PAGE_0, true)) ||
			     spd_page_op(io, seg, SPD_PAGE_0, false) != HSWEP_SMBUS_OK))
			return HSWEP_SMBUS_UNAVAILABLE;
		if (r != HSWEP_SMBUS_OK)
			return r;
	}
	r = hswep_spd_dump(io, seg, sa, check);
	if (r != HSWEP_SMBUS_OK)
		return r;
	return check[2] == image[2] && !memcmp(check, image, size) ?
		HSWEP_SMBUS_OK : HSWEP_SMBUS_VERIFY;
}
