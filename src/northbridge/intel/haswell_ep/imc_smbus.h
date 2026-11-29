/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef NORTHBRIDGE_INTEL_HASWELL_EP_IMC_SMBUS_H
#define NORTHBRIDGE_INTEL_HASWELL_EP_IMC_SMBUS_H

#include <stdbool.h>
#include <stdint.h>

/* Xeon E5 v3 datasheet, volume 2 (330784-003), sections 2.1.13-19. */
#define HSWEP_IMC_SMB_STAT(seg)	(0x180 + 0x10 * (seg))
#define HSWEP_IMC_SMB_CMD(seg)	(0x184 + 0x10 * (seg))
#define HSWEP_IMC_SMB_CNTL(seg)	(0x188 + 0x10 * (seg))
#define HSWEP_IMC_SMB_PERIOD	0x1a0

struct hswep_smbus_segment {
	uint32_t status;
	uint32_t command;
	uint32_t control;
};

struct hswep_smbus_state {
	uint32_t period;
	struct hswep_smbus_segment segment[2];
};

enum hswep_smbus_result {
	HSWEP_SMBUS_OK = 0,
	HSWEP_SMBUS_PENDING,
	HSWEP_SMBUS_ERROR,
	HSWEP_SMBUS_UNAVAILABLE,
};

/*
 * The caller must establish ECAM decoding and the IMC function's identity
 * using a separate configuration-space access. config is the start of that
 * function, not the global ECAM base. No bus enumeration or register writes.
 * Output is unchanged on invalid or inaccessible configuration space.
 */
bool hswep_smbus_snapshot(const volatile void *config, struct hswep_smbus_state *out);

/* Interpret the completion of a byte read, not the presence of a DIMM. */
enum hswep_smbus_result hswep_smbus_read_result(const struct hswep_smbus_segment *seg,
					      uint8_t *data);

/* Last manual command's 7-bit address, not the TSOD status field. */
uint8_t hswep_smbus_address(const struct hswep_smbus_segment *seg);

#endif
