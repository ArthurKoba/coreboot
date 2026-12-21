/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef NORTHBRIDGE_INTEL_HASWELL_EP_SPPR_IOSAV_TRANSACTION_H
#define NORTHBRIDGE_INTEL_HASWELL_EP_SPPR_IOSAV_TRANSACTION_H

#include "sppr_iosav_fifo.h"
#include "sppr_iosav_status.h"

/*
 * Caller holds exclusive ownership and has saved the affected state.
 * stage() verifies the FIFO index/record/count and does NOT launch.
 * A false I/O result does not imply the hardware stayed unchanged.
 * restore() verifies the complete saved state and is called only while
 * IOSAV is observed idle, before launch or after fresh target completion.
 * delay() must not issue DRAM commands.
 */
struct hswep_sppr_iosav_io {
	void *ctx;
	bool (*stage)(void *ctx, const struct hswep_sppr_iosav_fifo *fifo);
	bool (*status)(void *ctx, uint32_t *global, uint32_t *channels);
	bool (*read_control)(void *ctx, uint32_t *control);
	bool (*write_control)(void *ctx, uint32_t control);
	bool (*restore)(void *ctx);
	uint64_t (*now_us)(void *ctx);
	void (*delay)(void *ctx);
};

struct hswep_sppr_iosav_result {
	bool arm_ack;
	bool start_attempted;
	bool start_written;
	bool engine_accepted;
	bool engine_completed;
	bool restored;
	bool held; /* Caller must retain ownership until independently recovered. */
};

/* Software transport evidence only; never proves the selected CA/DQ
 * waveform or that a DRAM operation (including sPPR) took effect.
 * deadline_us is an absolute monotonic deadline for launch and observation.
 */
struct hswep_sppr_iosav_result hswep_sppr_iosav_run_one(const struct hswep_sppr_iosav_io *io,
	unsigned int ch, const struct hswep_sppr_iosav_fifo *fifo, uint64_t deadline_us,
	unsigned int poll_limit);

#endif
