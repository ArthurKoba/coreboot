/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HSWEP_RAW_DIAG_H
#define HSWEP_RAW_DIAG_H

#include "sppr_iosav_transaction.h"

enum hswep_raw_diag_op {
	HSWEP_RAW_DIAG_ZQCL,
	HSWEP_RAW_DIAG_ACT,
	HSWEP_RAW_DIAG_PRE,
	HSWEP_RAW_DIAG_RD,
	HSWEP_RAW_DIAG_WR,
};

#define HSWEP_RAW_DIAG_CAPS (1u << HSWEP_RAW_DIAG_ZQCL)

struct hswep_raw_diag_request {
	enum hswep_raw_diag_op op;
	unsigned int ch, rank, bg, ba;
	uint32_t row;
};

struct hswep_raw_diag_result {
	struct hswep_sppr_iosav_result transport;
	uint32_t initial_global, initial_channels;
	uint32_t last_global, last_channels;
	bool admitted;
};

/*
 * Only the stock-derived ZQCL encoding is admitted. Row coordinates are
 * checked without truncation; ZQCL has no row, bank or bank-group argument.
 * No inferred ACT/WRITE opcode can reach the hardware through this API.
 */
static inline bool hswep_raw_diag_pack(const struct hswep_raw_diag_request *r,
				     struct hswep_sppr_iosav_fifo *fifo)
{
	if (!r || r->ch >= 4 || r->rank >= 2 || r->bg > 3 || r->ba > 3 ||
	    r->row > 0x3fff || r->op != HSWEP_RAW_DIAG_ZQCL ||
	    r->bg || r->ba || r->row)
		return false;

	return hswep_sppr_iosav_pack_fifo(r->rank, 1u << 10, 0, 14, 0x3f, fifo);
}

/*
 * Caller must own the pre-NORMAL training window, with all banks precharged
 * and no competing traffic; never wait for UART during ownership. A held
 * result means do not continue normal boot or issue another command.
 * Results prove the sequencer only, never a CA/DQ waveform or row repair.
 */
struct hswep_raw_diag_result hswep_raw_diag_run(volatile void *global,
	volatile void *ras, volatile void *csr, const struct hswep_raw_diag_request *request);

bool hswep_raw_diag_queue(const struct hswep_raw_diag_request *request);
bool hswep_raw_diag_get_result(struct hswep_raw_diag_result *result);
bool hswep_raw_diag_pending(volatile void *global, volatile void *ras, volatile void *csr,
	unsigned int ch, unsigned int rank);

#endif
