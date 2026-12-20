/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef NORTHBRIDGE_INTEL_HASWELL_EP_IMC_SNAPSHOT_H
#define NORTHBRIDGE_INTEL_HASWELL_EP_IMC_SNAPSHOT_H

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
	HSWEP_SMBUS_TIMEOUT,
	HSWEP_SMBUS_BAD_SPD,
	HSWEP_SMBUS_NO_RESPONSE, /* first byte failed; not proof of empty slot */
	HSWEP_SMBUS_LOCKED,
	HSWEP_SMBUS_CHANGED,
	HSWEP_SMBUS_VERIFY,
};

#define IMC0_ID		0x2fa88086
#define IMC1_ID		0x2f688086
#define SMB_RDO		(1u << 31)
#define SMB_WOD		(1u << 30)
#define SMB_SBE		(1u << 29)
#define SMB_BUSY	(1u << 28)
#define SMB_TRIGGER	(1u << 31)
#define SMB_WORD	(1u << 29)
#define SMB_WRITE_MASK	(3u << 27)

static inline bool segment_readable(const struct hswep_smbus_segment *seg)
{
	return seg->status != UINT32_MAX && seg->command != UINT32_MAX &&
		seg->control != UINT32_MAX;
}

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

/* Observed DDRIO multicast functions for the single-HA Haswell-EP
 * profile. These four offsets have been read by the reference MRC;
 * the bit semantics remain unknown. No configuration writes.
 * Caller independently qualifies ECAM and the exact device identity.
 */
#define HSWEP_DDRIO_PAIR0_ID 0x2fbf8086u
#define HSWEP_DDRIO_PAIR1_ID 0x2fbb8086u
#define HSWEP_DDRIO_RAW_FIRST 0x130
#define HSWEP_DDRIO_RAW_COUNT 4

struct hswep_ddrio_state {
	uint32_t raw[HSWEP_DDRIO_RAW_COUNT];
};

bool hswep_ddrio_snapshot(const volatile void *config, uint32_t expected_id,
			  struct hswep_ddrio_state *out);

/* Read-only comparison at receive-enable workload entry. The caller must
 * establish the single-HA ECAM route; all function IDs are checked before
 * accessing the extended registers. Values are observations, not settings.
 */
struct hswep_training_windows {
	const volatile void *global, *ras, *channel, *aux, *group[2];
};

typedef void (*hswep_training_report)(void *arg, const char *group,
	const uint16_t *offsets, const uint32_t *values, unsigned int count);

bool hswep_training_snapshot(const struct hswep_training_windows *windows,
	unsigned int channel, hswep_training_report report, void *arg);

/* A bounded read of DWORDs in one qualified controller configuration
 * function. The caller chooses the offsets; no writes or address-space
 * enumeration are performed. The caller owns the output buffer.
 */
#define HSWEP_TRACE_MAX_DWORDS 16
enum hswep_trace_window {
	HSWEP_TRACE_IMC, HSWEP_TRACE_RAS, HSWEP_TRACE_CHANNEL,
	HSWEP_TRACE_AUX, HSWEP_TRACE_DDRIO0, HSWEP_TRACE_DDRIO1,
	HSWEP_TRACE_WINDOW_COUNT,
};
struct hswep_trace_request {
	uint16_t tag, offset;
	uint8_t channel, window, count;
};
bool hswep_trace_read(const struct hswep_training_windows *windows,
	const struct hswep_trace_request *request, uint32_t values[HSWEP_TRACE_MAX_DWORDS]);

/* Legacy laboratory UART monitor arguments: 4 hex tag digits, channel,
 * window, 3 hex offset digits, 2 hex count digits. Not a new wire framing
 * protocol. Packet-mode transport can supply the same typed request.
 */
#define HSWEP_TRACE_ARG_LEN 11
bool hswep_trace_parse(const char args[HSWEP_TRACE_ARG_LEN],
	struct hswep_trace_request *request);

/* A one-boot, caller-owned capture plan. No UART waits or allocation in
 * the checkpoints. Missing stages stay pending and are reported as such.
 */
enum hswep_trace_stage {
	HSWEP_TRACE_PHY_BEFORE = 1,
	HSWEP_TRACE_PHY_AFTER,
	HSWEP_TRACE_RCVEN_BEFORE,
	HSWEP_TRACE_RCVEN_FIRST,
	HSWEP_TRACE_RCVEN_AFTER,
};
enum hswep_trace_status {
	HSWEP_TRACE_PENDING,
	HSWEP_TRACE_OK,
	HSWEP_TRACE_UNAVAILABLE,
};
#define HSWEP_TRACE_PLAN_MAX 12
#define HSWEP_TRACE_PLAN_ITEM_LEN (1 + HSWEP_TRACE_ARG_LEN)
#define HSWEP_TRACE_PLAN_MAX_LEN (HSWEP_TRACE_PLAN_MAX * HSWEP_TRACE_PLAN_ITEM_LEN)
struct hswep_trace_item {
	struct hswep_trace_request request;
	uint8_t stage, status;
	uint32_t values[HSWEP_TRACE_MAX_DWORDS];
};
struct hswep_trace_plan {
	unsigned int count;
	struct hswep_trace_item items[HSWEP_TRACE_PLAN_MAX];
};

/* Arguments are concatenated stage digits and existing trace requests.
 * The entire plan is validated before replacement; duplicate tags fail.
 */
bool hswep_trace_plan_parse(const char *args, unsigned int length,
	struct hswep_trace_plan *plan);
void hswep_trace_capture(struct hswep_trace_plan *plan, enum hswep_trace_stage stage,
	const struct hswep_training_windows *windows, unsigned int channel);

#endif
