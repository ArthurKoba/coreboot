/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef NORTHBRIDGE_INTEL_HASWELL_EP_SPPR_IOSAV_STATUS_H
#define NORTHBRIDGE_INTEL_HASWELL_EP_SPPR_IOSAV_STATUS_H

#include <stdbool.h>
#include <stdint.h>

/* RAS IOSAV_GLOBAL_STATUS and IOSAV_CHANNEL_STATUS, as used in raminit.c. */
#define HSWEP_SPPR_IOSAV_BUSY 0x5u

enum hswep_sppr_iosav_observation {
	HSWEP_SPPR_IOSAV_PENDING,
	HSWEP_SPPR_IOSAV_STALE_READY,
	HSWEP_SPPR_IOSAV_ENGINE_COMPLETE,
	HSWEP_SPPR_IOSAV_UNKNOWN,
};

struct hswep_sppr_iosav_observer {
	uint32_t ready;
	bool saw_target_not_ready;
	bool invalid;
};

/*
 * Begin while holding exclusive IOSAV ownership, after arm readback and
 * immediately before writing start. A low target ready bit at that point
 * is a valid baseline. An already-ready target must go low after launch;
 * global activity alone might not belong to this channel.
 */
static inline bool hswep_sppr_iosav_begin(struct hswep_sppr_iosav_observer *obs,
					 unsigned int ch, uint32_t global, uint32_t status)
{
	*obs = (struct hswep_sppr_iosav_observer){ .invalid = true };
	if (ch >= 4 || global == UINT32_MAX || status == UINT32_MAX ||
	    (global & HSWEP_SPPR_IOSAV_BUSY))
		return false;
	obs->ready = 1u << (16 + ch);
	obs->saw_target_not_ready = !(status & obs->ready);
	obs->invalid = false;
	return true;
}

/*
 * Sample only after launching. ENGINE_COMPLETE evidences sequencer state,
 * not CA/DQ activity at the DIMM and not successful repair. A caller must
 * enforce a monotonic deadline; STALE_READY expiring is not a refusal.
 */
static inline enum hswep_sppr_iosav_observation
hswep_sppr_iosav_sample(struct hswep_sppr_iosav_observer *obs, uint32_t global, uint32_t status)
{
	if (!obs->ready || obs->invalid || global == UINT32_MAX || status == UINT32_MAX) {
		obs->invalid = true;
		return HSWEP_SPPR_IOSAV_UNKNOWN;
	}
	if (!(status & obs->ready))
		obs->saw_target_not_ready = true;
	if ((global & HSWEP_SPPR_IOSAV_BUSY) || !(status & obs->ready))
		return HSWEP_SPPR_IOSAV_PENDING;
	return obs->saw_target_not_ready ? HSWEP_SPPR_IOSAV_ENGINE_COMPLETE :
		HSWEP_SPPR_IOSAV_STALE_READY;
}

#endif
