/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HSWEP_SPPR_NATIVE_H
#define HSWEP_SPPR_NATIVE_H

#include "sppr_lab.h"

/* Kept in CAR. The live DDRIO RCD pointer is rebound to the cached DIMM. */
struct hswep_row_session {
	struct hswep_rcven_config training;
	uint32_t mr0, mr4;
	struct hswep_sppr_dimm_row tested;
	uint32_t candidate;
};

enum hswep_row_status {
	ROW_CLEAN, ROW_CANDIDATE, ROW_UNSTABLE, ROW_MULTIPLE, ROW_SHARED,
	ROW_UNSUPPORTED, ROW_INVALID, ROW_MISMATCH, ROW_VERIFIED, ROW_FAILED,
	ROW_IO_ERROR, ROW_UNSAFE,
};

struct hswep_row_result {
	uint32_t before, repeat, adjacent, after;
	bool issued, supported;
};

enum hswep_row_status hswep_row_run(struct hswep_row_session *session,
	const struct hswep_spd_inventory *inventory, const struct hswep_sppr_request *request,
	bool repair, struct hswep_row_result *result);

#endif
