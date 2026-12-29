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
	bool rank1_mirrored;
};

/* Single-slot training profiles. ECC adds one byte lane, so an x16
 * organization cannot supply it with identical devices. */
static inline bool hswep_training_profile_supported(const struct dimm_attr_ddr4_st *d)
{
	if (d->dimm_type == SPD_DDR4_DIMM_TYPE_RDIMM)
		return d->rcd.valid && (d->ranks == 1 || d->ranks == 2) &&
			d->sdram_width == 0 &&
			d->ecc_extension && d->row_bits <= 17;

	if (d->dimm_type != SPD_DDR4_DIMM_TYPE_UDIMM || d->rcd.valid)
		return false;
	if (d->ranks == 1 && d->sdram_width == 1 && !d->ecc_extension)
		return true;

	return CONFIG(HASWELL_EP_EXPERIMENTAL_DDR4) &&
		(d->ranks == 1 || (d->ranks == 2 && d->rank1_mapping_valid)) &&
		(d->sdram_width == 1 || (d->sdram_width == 2 && !d->ecc_extension));
}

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
 * before writing. Module type selects the DDR4 exit timing profile.
 */
bool hswep_primary_timing_value(const struct ddr4_cycle_minima *timings,
				unsigned int mts, uint32_t *value);
bool hswep_extended_timing_values(const struct ddr4_cycle_minima *t,
	unsigned int mts, uint32_t *secondary, uint32_t *bank_group, uint32_t *refresh);
/* Return zero and leave the standard candidate intact if no OC bin fits. */
unsigned int hswep_select_udimm_oc(const struct hswep_imc_geometry *plan,
	const struct ddr4_spd_timings *common, uint32_t capid1, uint32_t capid3,
	uint32_t uncore, unsigned int max_mts, struct ddr4_cycle_minima *out);

bool hswep_program_timings(const struct hswep_imc_config *config,
	volatile void *const csr[HSWEP_CHANNELS], const struct hswep_imc_geometry *plan,
	const struct ddr4_cycle_minima *timings, unsigned int mts);

/* Start DCLK before common/lane initialization; calibrate afterwards.
 * Neither stage releases DIMM reset or marks DRAM usable.
 */
bool hswep_start_ddrio_clock(volatile void *imc, bool ecc);
bool hswep_ddrio_channel_stage(volatile void *imc,
	volatile void *const csr[HSWEP_CHANNELS], unsigned int mask, bool calibrated);
bool hswep_prepare_ddrio(volatile void *imc);

/* Initial common DDRIO settings for the qualified single-HA DDR4
 * Haswell-EP laboratory profile. Caller qualifies the PCI functions,
 * CPU stepping and DIMM topology. This is not a trained PHY state.
 */
bool hswep_ddrio_common_init(volatile void *imc,
	volatile void *const pair[2], unsigned int mts, bool rdimm);

/* Initial mode registers for DDR4 UDIMM and RDIMM. The
 * electrical policy is supplied by the board; this is not trained ODT/Vref.
 */
struct hswep_ddr4_policy {
	enum ddr4_mr1_rtt_nom rtt_nom;
	enum ddr4_mr1_odimp drive;
	enum ddr4_mr2_rtt_wr rtt_wr;
	enum ddr4_mr5_rtt_park rtt_park;
	uint8_t vref;
	int8_t read_dqs_offset;
	bool x4;
};

bool mainboard_ddr4_policy(
	const struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL],
	unsigned int mts, struct hswep_ddr4_policy policy[HSWEP_CHANNELS]);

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
	uint8_t ranks;
	bool rank1_mirrored;
	bool ecc;
	uint8_t device_width; /* DQ pins per SDRAM device */
};
/* Initial command/address, byte-lane and per-rank PHY controls for
 * Haswell-EP stepping 2, 1.2 V DDR4, 1R/2R UDIMM or 2Rx4 RDIMM.
 * Pass all four physical DDRIO windows. Only compensation uses all nine
 * bytes of every channel. The mask selects channels with populated DIMMs.
 * Caller qualifies CPU and board topology. Receiver termination and rank
 * register seeds are initialization values, not trained delay settings.
 */
bool hswep_ddrio_lane_init(volatile void *imc,
	const struct hswep_ddrio_feedback_config ddrio[HSWEP_CHANNELS],
	unsigned int channel_mask, unsigned int mts, unsigned int receiver_ohms);

/* Cold 1DPC profile on channels 1 and 3. Apply pin phases after
 * resistance compensation and select clock outputs after JEDEC.
 */
bool hswep_ddrio_set_phases(volatile void *imc,
	const struct hswep_ddrio_feedback_config ddrio[HSWEP_CHANNELS],
	unsigned int mask, unsigned int mts, uint32_t capid4);
bool hswep_ddrio_select_clocks(const struct hswep_ddrio_feedback_config ddrio[HSWEP_CHANNELS],
			       unsigned int mask);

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
 * Width counts passing samples, excluding the first failing phase.
 */
bool hswep_rcven_window(const uint32_t pass[4], uint16_t *center, uint16_t *width);

struct hswep_rcven_config {
	volatile void *global;
	volatile void *ras;
	unsigned int channel_mask;
	unsigned int mts;
	int8_t read_dqs_offset;
	uint32_t ubox_b0;
	struct {
		volatile void *csr;
		volatile void *aux;
		struct hswep_ddrio_feedback_config ddrio;
	} channel[HSWEP_CHANNELS];
};

bool hswep_configure_x4_slots(const struct hswep_rcven_config *cfg,
			      const struct hswep_imc_geometry *plan);

/* Complete cold B6 and enable refresh. On success, channels contains
 * the subset with usable receiver offsets (possibly empty). On failure
 * the output is untouched and the IMC must be reinitialized.
 */
bool hswep_ddrio_calibrate_rx(const struct hswep_rcven_config *config, uint32_t mr5,
			       unsigned int *channels);

/* Per-channel rank masks are published only after verified cleanup.
 * An unsafe exit requires a fresh controller initialization.
 */
enum hswep_rcven_result {
	HSWEP_RCVEN_ERROR,
	HSWEP_RCVEN_UNSAFE,
	HSWEP_RCVEN_MISSED,
	HSWEP_RCVEN_ALIGNED,
};

struct hswep_trace_plan;

enum hswep_rcven_result hswep_train_receive_enable(
	const struct hswep_rcven_config *config, const uint32_t mr[7],
	struct hswep_trace_plan *trace, uint8_t aligned[HSWEP_CHANNELS]);

#define HSWEP_MPR_STEPS 72
struct mpr_measurement {
	uint32_t errors[HSWEP_MPR_STEPS];
	unsigned int samples;
};
enum mpr_status { MPR_INCOMPLETE, MPR_COMPLETE, MPR_UNSAFE, MPR_MISSED };
struct hswep_dqs_sweep {
	uint16_t peak[HSWEP_MAX_LANES][2];
	uint16_t width[HSWEP_MAX_LANES][2];
};

enum mpr_status hswep_measure_dqs(const struct hswep_rcven_config *config, unsigned int ch,
				unsigned int rank, const uint32_t mr[7], struct hswep_dqs_sweep *out);

enum mpr_status hswep_mpr_measure(const struct hswep_rcven_config *cfg, unsigned int ch,
	unsigned int rank, uint32_t mr3, uint8_t expected, struct mpr_measurement *out);

/* One bit per DRAM device. Only uniquely matched serial MPR0 values count. */
struct hswep_ppr_caps {
	uint32_t valid, soft, hard;
	enum mpr_status status;
};

enum mpr_status hswep_read_ppr_caps(const struct hswep_rcven_config *cfg, unsigned int ch,
	unsigned int rank, const uint32_t mr[7], struct hswep_ppr_caps *caps);

struct hswep_mpr_result {
	uint32_t valid, errors;
	uint8_t center[2 * HSWEP_MAX_LANES];
	uint8_t min_width;
};

/* B7:03 requires a rank with working RCVEN. Commit only after a new
 * compare with the individual DQS centers. A miss restores the rank.
 */
enum mpr_status hswep_train_read_mpr(const struct hswep_rcven_config *cfg, unsigned int ch,
	unsigned int rank, uint32_t mr3, struct hswep_mpr_result *result);

struct hswep_wl_scan {
	/* Readback differences by route, CTL1, CTL0 and delay. */
	uint32_t changed[4];
	uint32_t pass[2 * HSWEP_MAX_LANES][4];
	uint16_t peak[2 * HSWEP_MAX_LANES];
	unsigned int samples;
};

struct hswep_wl_result {
	uint32_t valid;
	uint16_t delay[2 * HSWEP_MAX_LANES];
	uint16_t min_width;
};

enum hswep_wl_status { WL_ERROR, WL_COMPLETE, WL_UNSAFE, WL_MISSED };
enum hswep_wl_status hswep_train_write_level(const struct hswep_rcven_config *cfg,
	unsigned int ch, unsigned int rank, const uint32_t mr[7], struct hswep_wl_result *result);
enum hswep_wl_status hswep_measure_write_level(const struct hswep_rcven_config *cfg,
	unsigned int ch, unsigned int rank, const uint32_t mr[7], bool enable,
	struct hswep_wl_scan *scan);

/* B7:02 selects one coarse write clock across populated ranks.
 * Each byte contributes two mask bits, including ECC when present. */
#define HSWEP_TX_RANKS 2
struct hswep_tx_result {
	uint32_t valid[HSWEP_TX_RANKS], errors[HSWEP_TX_RANKS];
	unsigned int samples[HSWEP_TX_RANKS];
	int cycle;
	/* A candidate was selected, not necessarily verified or retained. */
	bool cycle_selected;
};

enum hswep_wl_status hswep_train_write_read(const struct hswep_rcven_config *cfg,
	unsigned int ch, struct hswep_tx_result *result);

#define HSWEP_TX_PHASES 128
struct hswep_tx_eye {
	uint32_t pass[2 * HSWEP_MAX_LANES][4];
	uint32_t valid, errors, disagreement;
	uint8_t center[2 * HSWEP_MAX_LANES], width[2 * HSWEP_MAX_LANES];
	unsigned int samples;
};

enum hswep_wl_status hswep_train_tx_eye(const struct hswep_rcven_config *cfg,
	unsigned int ch, unsigned int rank, struct hswep_tx_eye *eye);

struct hswep_rank_probe {
	uint32_t initial[HSWEP_TX_RANKS], read[HSWEP_TX_RANKS], inverse[HSWEP_TX_RANKS];
};

enum hswep_wl_status hswep_probe_ranks(const struct hswep_rcven_config *cfg,
	unsigned int ch, bool invert, struct hswep_rank_probe *probe);

enum hswep_wl_status hswep_measure_tx_eye(const struct hswep_rcven_config *cfg,
	unsigned int ch, unsigned int rank, bool short_pattern, struct hswep_tx_eye *eye);

/* UART write/read probes keep TxDQ relative to the trial TxDQS.
 * Bits 7:4 encode a signed high-nibble phase shift in 8 PI steps. */
#define HSWEP_TX_EXTENDED (1u << 0)
#define HSWEP_TX_EARLY (1u << 1)
#define HSWEP_TX_LATCH (1u << 2)
#define HSWEP_TX_INVERT (1u << 3)
#define HSWEP_TX_OFFSETS 11
#define HSWEP_TX_CYCLES 6
struct hswep_tx_scan {
	uint32_t errors[HSWEP_TX_CYCLES][HSWEP_TX_OFFSETS];
	uint32_t dq0[HSWEP_TX_CYCLES][HSWEP_TX_OFFSETS];
	unsigned int samples, active;
};

enum hswep_wl_status hswep_measure_write_read(const struct hswep_rcven_config *cfg,
	unsigned int ch, unsigned int rank, unsigned int flags, struct hswep_tx_scan *scan);

/* Cold JEDEC RESET/CKE, MRS and ZQCL for 1DPC DDR4.
 * Leaves refresh disabled for hswep_ddrio_calibrate_rx().
 * Completion means the controller executed the command sequence, not that
 * memory reads, leveling or Vref training have passed.
 */
bool hswep_jedec_init(const struct hswep_imc_config *config, volatile void *ras,
	volatile void *const csr[HSWEP_CHANNELS], const struct hswep_imc_geometry *plan,
	unsigned int mts, const uint32_t mrs[HSWEP_CHANNELS][7]);

#endif
