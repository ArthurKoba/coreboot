/* SPDX-License-Identifier: GPL-2.0-only */

#include <device/dram/common.h>
#include <northbridge/intel/haswell_ep/imc_smbus.h>
#include <string.h>
#include "spd_service.h"

/* One outstanding session across both segments. Requests contain a four-byte
 * cookie, channel, operation, block index, optional payload and CRC16 (BE).
 * Responses echo the header and add a status byte before any data.
 */
#define BLOCK_SIZE 64
#define HEADER 7

static struct {
	uint8_t key[5];
	unsigned int size, staged;
	spd_ddr4_raw_data original, image;
} session;

static int nibble(char c)
{
	if (c >= '0' && c <= '9')
		return c - '0';
	if (c >= 'a' && c <= 'f')
		return c - 'a' + 10;
	return -1;
}

static unsigned int be16(const uint8_t *p)
{
	return (p[0] << 8) | p[1];
}

static enum hswep_smbus_result execute(const struct hswep_smbus_io *io,
	const uint8_t *req, unsigned int length, void (*delay_us)(unsigned int))
{
	const unsigned int ch = req[4], seg = ch / 2, sa = (ch & 1) * 4;
	const unsigned int offset = req[6] * BLOCK_SIZE;
	const uint8_t *payload = req + HEADER;
	enum hswep_smbus_result r;

	if (ch >= 4)
		return HSWEP_SMBUS_BAD_SPD;
	if (req[5] == 'R' && !offset && !length) {
		session.size = 0;
		r = hswep_spd_dump(io, seg, sa, session.original);
		if (r != HSWEP_SMBUS_OK)
			return r;
		memcpy(session.key, req, sizeof(session.key));
		session.size = session.original[2] == 0x0b ? 256 : 512;
		session.staged = 0;
	}
	if (!session.size || memcmp(session.key, req, sizeof(session.key)))
		return HSWEP_SMBUS_CHANGED;
	if (req[5] == 'R' && !length && offset < session.size)
		return HSWEP_SMBUS_OK;
	if (req[5] == 'W' && length == BLOCK_SIZE && offset == session.staged &&
	    offset < session.size) {
		memcpy(session.image + offset, payload, BLOCK_SIZE);
		session.staged += BLOCK_SIZE;
		return HSWEP_SMBUS_OK;
	}
	if (req[5] == 'C' && length == 4 && !offset && session.staged == session.size) {
		unsigned int size = session.size;

		session.size = 0;
		if (be16(payload) != ddr_crc16(session.original, size) ||
		    be16(payload + 2) != ddr_crc16(session.image, size))
			return HSWEP_SMBUS_CHANGED;
		return hswep_spd_program(io, seg, sa, session.original, session.image,
					 size, delay_us);
	}
	return HSWEP_SMBUS_CHANGED;
}

bool spd_service(const struct hswep_smbus_io *io, const char *hex, unsigned int length,
		 char reply[SPD_REPLY_SIZE], void (*delay_us)(unsigned int))
{
	static const char digits[] = "0123456789abcdef";
	uint8_t frame[HEADER + 1 + BLOCK_SIZE + 2];
	unsigned int n = length / 2;

	reply[0] = 0;
	if ((length & 1) || length > SPD_FRAME_MAX || n < HEADER + 2)
		return io != NULL;
	for (unsigned int i = 0; i < n; i++) {
		int hi = nibble(hex[2 * i]), lo = nibble(hex[2 * i + 1]);

		if (hi < 0 || lo < 0)
			return io != NULL;
		frame[i] = (hi << 4) | lo;
	}
	if (be16(frame + n - 2) != ddr_crc16(frame, n - 2))
		return io != NULL;

	enum hswep_smbus_result r = io ? execute(io, frame, n - HEADER - 2, delay_us)
				       : HSWEP_SMBUS_UNAVAILABLE;

	n = HEADER;
	frame[n++] = r;
	if (r == HSWEP_SMBUS_OK && frame[5] == 'R') {
		memcpy(frame + n, session.original + frame[6] * BLOCK_SIZE, BLOCK_SIZE);
		n += BLOCK_SIZE;
	}
	uint16_t crc = ddr_crc16(frame, n);

	frame[n++] = crc >> 8;
	frame[n++] = crc;
	for (unsigned int i = 0; i < n; i++) {
		reply[2 * i] = digits[frame[i] >> 4];
		reply[2 * i + 1] = digits[frame[i] & 15];
	}
	reply[2 * n] = 0;
	return r != HSWEP_SMBUS_UNAVAILABLE && r != HSWEP_SMBUS_TIMEOUT;
}
