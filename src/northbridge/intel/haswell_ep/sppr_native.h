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
	uint32_t mr0, mr2[HSWEP_CHANNELS], mr3, mr4;
	struct hswep_sppr_dimm_row tested;
	uint32_t candidate, nibbles;
};

enum hswep_row_op {
	ROW_TEST, ROW_REPAIR, ROW_DQ_TRACE, ROW_SPPR_A5,
};

enum hswep_row_status {
	ROW_CLEAN, ROW_CANDIDATE, ROW_UNSTABLE, ROW_MULTIPLE, ROW_SHARED,
	ROW_UNSUPPORTED, ROW_INVALID, ROW_MISMATCH, ROW_VERIFIED, ROW_FAILED,
	ROW_IO_ERROR, ROW_UNSAFE, ROW_OCCUPIED,
	ROW_TRACED, ROW_NORMAL_WRITE, ROW_INCONCLUSIVE, ROW_CONTROL_FAILED,
};

struct hswep_row_result {
	uint32_t before, repeat, adjacent, after;
	uint32_t adjacent_nibbles;
	uint32_t control, changed, select_errors;
	uint32_t mr2_changed, mr2_restored;
	enum { ROW_NOT_ISSUED, ROW_ISSUED, ROW_ISSUE_UNKNOWN } issued;
	bool supported, checked;
};

struct hswep_dq_status {
	unsigned int channel, rank;
	uint32_t mask, cycles;
	uint32_t masks[2], transfers[2];
};

struct hswep_dq_status hswep_dq_state(void);
enum hswep_row_status hswep_dq_start(struct hswep_row_session *session,
	const struct hswep_spd_inventory *inventory, unsigned int ch, unsigned int rank,
	uint32_t mask);
enum hswep_row_status hswep_dq_select(struct hswep_row_session *session,
	const struct hswep_spd_inventory *inventory, unsigned int ch, const uint32_t masks[2]);
enum hswep_row_status hswep_dq_poll(void);
enum hswep_row_status hswep_dq_stop(void);

enum hswep_row_status hswep_row_run(struct hswep_row_session *session,
	const struct hswep_spd_inventory *inventory, const struct hswep_sppr_request *request,
	enum hswep_row_op op, struct hswep_row_result *result);

#define HSWEP_ROW_BLOCK_SIZE 64

enum hswep_row_status hswep_row_scan(struct hswep_row_session *session,
	const struct hswep_spd_inventory *inventory, struct hswep_sppr_request *request,
	struct hswep_row_result *result, unsigned int *checked);

#endif
