/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HSWEP_SPPR_NATIVE_H
#define HSWEP_SPPR_NATIVE_H

#include "sppr_lab.h"

/* Kept in CAR. The live DDRIO RCD pointer is rebound to the cached DIMM. */
struct hswep_row_session {
	struct hswep_rcven_config training;
	struct hswep_ppr_caps caps[HSWEP_CHANNELS][2];
	/* One temporary replacement per device and bank group until reset. */
	uint32_t occupied[HSWEP_CHANNELS][2][4];
	uint32_t mr0, mr4;
	struct hswep_sppr_dimm_row tested;
	uint32_t candidate, nibbles;
};

enum hswep_row_status {
	ROW_CLEAN, ROW_CANDIDATE, ROW_UNSTABLE, ROW_MULTIPLE, ROW_SHARED,
	ROW_UNSUPPORTED, ROW_INVALID, ROW_MISMATCH, ROW_VERIFIED, ROW_FAILED,
	ROW_IO_ERROR, ROW_UNSAFE, ROW_OCCUPIED,
};

struct hswep_row_result {
	uint32_t before, repeat, adjacent, after;
	uint32_t adjacent_nibbles;
	enum { ROW_NOT_ISSUED, ROW_ISSUED, ROW_ISSUE_UNKNOWN } issued;
	bool supported, checked;
};

enum hswep_row_status hswep_row_run(struct hswep_row_session *session,
	const struct hswep_spd_inventory *inventory, const struct hswep_sppr_request *request,
	bool repair, struct hswep_row_result *result);

#define HSWEP_ROW_BLOCK_SIZE 64

enum hswep_row_status hswep_row_scan(struct hswep_row_session *session,
	const struct hswep_spd_inventory *inventory, struct hswep_sppr_request *request,
	struct hswep_row_result *result, unsigned int *checked);

#endif
