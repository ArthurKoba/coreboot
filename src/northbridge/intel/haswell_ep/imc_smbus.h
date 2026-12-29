/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef NORTHBRIDGE_INTEL_HASWELL_EP_IMC_SMBUS_H
#define NORTHBRIDGE_INTEL_HASWELL_EP_IMC_SMBUS_H

#include <stdbool.h>
#include <stdint.h>
#include <device/dram/ddr4.h>
#include "raminit.h"

#include "imc_snapshot.h"

/*
 * Access to an independently qualified IMC configuration function.
 * The caller owns the SMBus controller for the entire transaction.
 * read32 returns UINT32_MAX when a register cannot be accessed.
 */
struct hswep_smbus_io {
	void *ctx;
	uint32_t (*read32)(void *ctx, unsigned int reg);
	void (*write32)(void *ctx, unsigned int reg, uint32_t value);
};

/*
 * Set the common SMBus SCL period in DCLK ticks (nonzero and even).
 * The caller supplies the qualified timing for its actual DCLK and owns
 * both idle, write-disabled SPD segments. Reserved bits are preserved.
 * If false is returned, do not issue further transactions until the
 * controller state is established again.
 */
bool hswep_smbus_set_period(const struct hswep_smbus_io *io, uint16_t ticks);

/*
 * Read one SPD byte with DTI 0xa using the already initialized controller.
 * Do not change SMB_CNTL, timing, SPD page or write protection.
 * A timeout or unavailable controller must abort subsequent transactions.
 * On failure the output byte remains unchanged.
 */
enum hswep_smbus_result hswep_smbus_read_spd_byte(
	const struct hswep_smbus_io *io, unsigned int segment, unsigned int slave,
	uint8_t offset, uint8_t *data);

/* Match the reference pre-SPD DIMM reset state on a qualified, inactive
 * controller. Do not release DIMM reset here; JEDEC initialization owns
 * that transition. No DDRIO, DCLK, refresh or timing changes.
 */
bool hswep_imc_prepare_spd(const struct hswep_smbus_io *io);

/*
 * Read both EE1004 pages, using only SPD reads and volatile page selection.
 * Qualify page zero by header and CRC, recovering a stale page selection
 * after a responding endpoint if necessary. Restore and verify page zero
 * before reporting success. On failure the output remains unchanged.
 * NO_RESPONSE is a first-byte error; ERROR after a response is incomplete SPD.
 * UNAVAILABLE/TIMEOUT indicate uncertain controller/page state: stop using
 * the controller until qualified again. No SPD EEPROM contents are written.
 */
enum hswep_smbus_result hswep_smbus_read_ddr4_spd(
	const struct hswep_smbus_io *io, unsigned int segment, unsigned int slave,
	spd_ddr4_raw_data data);

/* Service operations only. A dump includes bad CRCs for repair. DDR3 uses
 * the first 256 bytes, DDR4 uses all 512. The caller must own the bus.
 */
enum hswep_smbus_result hswep_spd_dump(const struct hswep_smbus_io *io,
	unsigned int segment, unsigned int slave, spd_ddr4_raw_data data);
enum hswep_smbus_result hswep_spd_program(const struct hswep_smbus_io *io,
	unsigned int seg, unsigned int sa, const uint8_t *original, const uint8_t *image,
	unsigned int size, void (*delay_us)(unsigned int));
bool hswep_spd_io(struct hswep_smbus_io *io);
/* Only before training, when the DIMMs are still held in reset. */
bool hswep_prepare_spd_bus(struct hswep_smbus_io *io);
bool hswep_spd_accessible(const struct hswep_smbus_io *io);

/* Inventory is keyed by the electrical endpoint, not by an inferred DIMM
 * channel or slot. The board mapping is a separate platform contract.
 * All storage is in CAR until RAM initialization is complete.
 */
struct hswep_spd_endpoint {
	spd_ddr4_raw_data raw;
	struct dimm_attr_ddr4_st dimm;
	enum hswep_smbus_result result;
	int decode_status;
	enum spd_status timing_status;
	struct ddr4_spd_timings timings;
	struct hswep_dimm_geometry geometry;
	bool geometry_valid;
	bool valid;
	bool excluded; /* Omitted from the active training population only. */
};

struct hswep_memory_caps {
	uint32_t capid1;
	uint32_t capid3;
	uint32_t capid6;
	unsigned int max_mts;
};

bool hswep_read_memory_caps(struct hswep_memory_caps *caps);

struct hswep_spd_inventory {
	struct hswep_spd_endpoint endpoint[2][8];
	unsigned int count; /* Valid endpoints in the active population. */
	bool scan_complete;
	/* Common minima of the observed, decoded endpoints only. */
	bool timing_constraints_valid;
	struct ddr4_spd_timings common_timings;
	/* SPD/CPU-fuse candidate only: not a qualified IMC configuration. */
	unsigned int candidate_mts;
	struct ddr4_cycle_minima candidate;
};

const struct hswep_spd_inventory *hswep_spd_inventory(void);
bool hswep_collect_spd(void);
/* Board-specific preparation after asserting the qualified pre-SPD state. */
bool mainboard_pre_spd(void);
/* Map a diagnostic channel selection to electrical SPD endpoints. */
bool mainboard_spd_selected(unsigned int mask, unsigned int segment, unsigned int slave);
/* Map the verified electrical inventory to physical DIMM positions. */
bool mainboard_get_dimm_slots(const struct hswep_spd_inventory *inv,
	struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL]);

#endif
