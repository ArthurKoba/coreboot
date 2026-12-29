/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HSWEP_TRAINING_DEBUG_H
#define HSWEP_TRAINING_DEBUG_H

#include "raminit.h"

/* Laboratory only. A UART plan lasts for one cold training attempt.
 * No host waits in the training path, no address or I/O port on the wire.
 */
enum training_point {
	DBG_LANES = 1, DBG_JEDEC, DBG_RX, DBG_POST_RX, DBG_RCVEN, DBG_ARM,
};

bool training_debug_parse(const char *args, unsigned int len);
bool training_debug_armed(void);
void training_debug_release(void);
void training_debug_report(void);
void training_debug_summary(void);
unsigned int training_debug_probe_mask(void);
void training_debug_probe(unsigned int ch, unsigned int rank);
void training_debug_rcven(unsigned int ch, unsigned int rank, bool aligned,
			  const uint16_t width[][2], const uint16_t peak[][2], unsigned int lanes);
bool training_debug_requested(enum training_point point, unsigned int ch);
void training_debug_apply(enum training_point point, unsigned int ch,
	const struct hswep_ddrio_feedback_config *d, volatile void *csr, volatile void *aux);
void training_debug_mrs(uint32_t mr[7]);
void training_debug_rx(unsigned int ch, uint32_t lo, uint32_t hi, unsigned int missing);
void training_debug_read(unsigned int ch, unsigned int rank, volatile void *csr,
	uint16_t counts[HSWEP_MAX_LANES][2], unsigned int lanes, unsigned int phase);

void training_debug_preamble(unsigned int ch, unsigned int rank, unsigned int attempt,
	unsigned int low, unsigned int below_threshold, bool aligned);
void training_debug_mpr(unsigned int ch, unsigned int rank, bool direct, bool sampled);

void training_debug_wl(unsigned int ch, unsigned int rank,
	const struct hswep_wl_result *result, enum hswep_wl_status status);
void training_debug_center(unsigned int ch, unsigned int rank,
	const struct hswep_mpr_result *result, enum mpr_status status);
void training_debug_bind(const struct hswep_rcven_config *cfg, const uint32_t mr[HSWEP_CHANNELS][7],
	const uint8_t aligned[HSWEP_CHANNELS]);
bool training_debug_tx(const char *args, unsigned int length);
void training_debug_tx_report(void);
bool training_debug_level(const char *args, unsigned int length);
void training_debug_level_report(void);
bool training_debug_eye(const char *args, unsigned int length);
void training_debug_eye_report(void);

#endif
