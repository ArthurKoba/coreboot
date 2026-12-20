/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef NORTHBRIDGE_INTEL_HASWELL_EP_RAMINIT_H
#define NORTHBRIDGE_INTEL_HASWELL_EP_RAMINIT_H

#include <device/dram/ddr4.h>

/* Intel 330784-003 section 2.3.2. Only the documented geometry fields.
 * Preserve all other fields. Paired-channel DDR4 mode, rank-disable,
 * empty-slot policy and the actual write sequence belong to IMC setup.
 */
#define HSWEP_DIMMMTR_GEOMETRY_MASK 0x001071ffu

struct hswep_dimm_geometry {
	uint32_t mtr;
	uint32_t size_mib;
	uint8_t rank_mask;
	struct ddr4_rcd rcd;
};

/* Input: successfully decoded SPD for a conventional symmetric monolithic
 * UDIMM or RDIMM. No register access; result unchanged on failure.
 */
bool hswep_plan_dimm_geometry(const struct dimm_attr_ddr4_st *dimm,
			     struct hswep_dimm_geometry *out);

#define HSWEP_CHANNELS 4
#define HSWEP_SLOTS_PER_CHANNEL 3

/* Physical topology is supplied by the mainboard, not inferred from a NACK. */
enum hswep_slot_state {
	HSWEP_SLOT_UNKNOWN,
	HSWEP_SLOT_EMPTY,
	HSWEP_SLOT_POPULATED,
	HSWEP_SLOT_UNROUTED, /* no connector for this slot on the board */
};

struct hswep_dimm_slot {
	enum hswep_slot_state state;
	const struct dimm_attr_ddr4_st *dimm;
};

struct hswep_imc_geometry {
	struct hswep_dimm_geometry slot[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL];
	uint32_t total_mib;
	uint8_t channel_mask;
	bool ecc;
};

/* Build a complete conventional single-HA DDR4 population. Every slot
 * must be independently qualified. Output is unchanged on failure.
 */
bool hswep_plan_imc_geometry(
	const struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL],
	struct hswep_imc_geometry *out);

/* Qualified, single-HA configuration windows (legacy/ECAM identity must
 * already have been checked by the caller). All accesses are pre-training.
 */
struct hswep_imc_config {
	volatile void *global;
	volatile void *channel[HSWEP_CHANNELS];
};

/* Apply only documented DDR4 geometry and controller mode fields; clocks,
 * refresh, address decode, ECC enable and training are separate stages.
 * False means the controller must not advance to the next stage.
 */
bool hswep_configure_imc_geometry(const struct hswep_imc_config *config,
				  const struct hswep_imc_geometry *plan);

/* Request, not a proof of effective DRAM frequency or PLL lock. */
enum hswep_clock_request_result {
	HSWEP_CLOCK_UNAVAILABLE,
	HSWEP_CLOCK_MATCH,
	HSWEP_CLOCK_RESET_REQUIRED,
};

enum hswep_clock_request_result hswep_request_mem_clock(
	volatile void *pcu, volatile void *imc, unsigned int mts, unsigned int max_mts);

/* Package uncore ratio limit, documented for Haswell-E/EP.
 * Prepare the corresponding PCU transaction when a higher minimum is
 * necessary. The caller applies and verifies the returned MSR low word
 * on the qualified local socket. This does not establish PLL lock.
 */
#define HSWEP_UNCORE_RATIO_LIMIT_MSR 0x620
bool hswep_prepare_uncore_ratio(volatile void *pcu, volatile void *imc,
	unsigned int mts, uint32_t current, uint32_t *target);

bool hswep_timing_candidate(const struct ddr4_spd_timings *spd, unsigned int mts,
			    uint64_t allowed_cas, struct ddr4_cycle_minima *out);

/* Per-channel timing CSRs are distinct from the TAD windows used for
 * DIMMMTR. Primary, secondary, bank-group and refresh fields are planned
 * before writing. Turnaround, power policy and JEDEC remain separate.
 */
bool hswep_primary_timing_value(const struct ddr4_cycle_minima *timings,
				unsigned int mts, uint32_t *value);
bool hswep_extended_timing_values(const struct ddr4_cycle_minima *t,
	unsigned int mts, uint32_t *secondary, uint32_t *bank_group, uint32_t *refresh);
bool hswep_program_timings(const struct hswep_imc_config *config,
	volatile void *const csr[HSWEP_CHANNELS], unsigned int channel_mask,
	const struct ddr4_cycle_minima *timings, unsigned int mts);

/* Start DCLK before common/lane initialization; calibrate afterwards.
 * Neither stage releases DIMM reset or marks DRAM usable.
 */
bool hswep_start_ddrio_clock(volatile void *imc);
bool hswep_ddrio_channel_stage(volatile void *imc,
	volatile void *const csr[HSWEP_CHANNELS], unsigned int mask, bool calibrated);
bool hswep_prepare_ddrio(volatile void *imc);

/* Initial common DDRIO settings for the qualified single-HA DDR4
 * Haswell-EP laboratory profile. Caller qualifies the PCI functions,
 * CPU stepping and DIMM topology. This is not a trained PHY state.
 */
bool hswep_ddrio_common_init(volatile void *imc,
	volatile void *const pair[2], unsigned int mts);

/* Initial mode registers for DDR4 UDIMM and RDIMM. The
 * electrical policy is supplied by the board; this is not trained ODT/Vref.
 */
struct hswep_ddr4_policy {
	enum ddr4_mr1_rtt_nom rtt_nom;
	enum ddr4_mr1_odimp drive;
	enum ddr4_mr2_rtt_wr rtt_wr;
	enum ddr4_mr5_rtt_park rtt_park;
	uint8_t vref;
	bool x4;
};

bool mainboard_ddr4_policy(
	const struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL],
	struct hswep_ddr4_policy *policy);

bool hswep_plan_mrs(const struct ddr4_cycle_minima *timings, unsigned int mts,
	const struct hswep_ddr4_policy *policy, uint32_t mr[7]);

/* Encode the common DDR4 command into the EP sequencer's two words.
 * Only MRS and ZQCL are supported here, with an explicit rank number.
 * The encoded CKE-dependent field assumes the active-CKE command path.
 */
bool hswep_encode_ddr4_command(unsigned int rank, uint32_t command, uint32_t words[2]);
bool hswep_encode_mpr_read(unsigned int rank, unsigned int location, uint32_t words[2]);

/* Single-HA byte-lane feedback includes the optional check byte. This is not a
 * training result. Each function must be qualified before accessing CSR.
 */
#define HSWEP_DATA_BYTES 8
#define HSWEP_MAX_LANES (HSWEP_DATA_BYTES + 1)
struct hswep_ddrio_feedback_config {
	volatile void *group[2];
	const struct ddr4_rcd *rcd; /* NULL for an unbuffered DIMM */
	uint8_t rank;
};
/* Initial command/address, byte-lane and per-rank PHY controls for
 * Haswell-EP stepping 2, 1.2 V DDR4, 1Rx8 UDIMM or 2Rx4 RDIMM.
 * Caller qualifies CPU and board topology. Receiver termination and rank
 * register seeds are initialization values, not trained delay settings.
 */
bool hswep_ddrio_lane_init(volatile void *imc,
	const struct hswep_ddrio_feedback_config ddrio[HSWEP_CHANNELS],
	unsigned int channel_mask, unsigned int receiver_ohms);

bool hswep_ddrio_feedback(const struct hswep_ddrio_feedback_config *ddrio,
	unsigned int channel, uint16_t feedback[HSWEP_MAX_LANES][2]);

/* Send MPR reads at locations 0 and 3 and observe the raw feedback fields.
 * True means the observation sequence completed and normal MR3 restored;
 * neither equality nor a change in raw feedback is proof of valid DQ data.
 */
bool hswep_probe_mpr(const struct hswep_imc_config *config, volatile void *ras,
	volatile void *csr, const struct hswep_ddrio_feedback_config *ddrio,
	unsigned int channel, uint32_t normal_mr3);

/* Select a nonconstant passing interval in a circular 128-phase sweep.
 * Width is the distance between its inclusive endpoints.
 */
bool hswep_rcven_window(const uint32_t pass[4], uint16_t *center, uint16_t *width);

/* A missed window permits the next rank only after verified rollback.
 * Controller errors, timeouts and incomplete cleanup stop the sequence.
 */
enum hswep_rcven_result {
	HSWEP_RCVEN_ERROR,
	HSWEP_RCVEN_MISSED,
	HSWEP_RCVEN_ALIGNED,
};

struct hswep_trace_plan;
struct hswep_trace_plan *mainboard_trace_prepare(void);

enum hswep_rcven_result hswep_train_receive_enable(
	const struct hswep_imc_config *config, volatile void *ras,
	volatile void *csr, volatile void *aux, const struct hswep_ddrio_feedback_config *ddrio,
	unsigned int ch, unsigned int mts, const uint32_t mr[7], struct hswep_trace_plan *trace);

/* Cold JEDEC RESET/CKE, MRS and ZQCL for 1DPC DDR4.
 * Completion means the controller executed the command sequence, not that
 * memory reads, leveling or Vref training have passed.
 */
bool hswep_jedec_init(const struct hswep_imc_config *config, volatile void *ras,
	volatile void *const csr[HSWEP_CHANNELS], const struct hswep_imc_geometry *plan,
	unsigned int mts, const uint32_t mr[7]);

#endif
