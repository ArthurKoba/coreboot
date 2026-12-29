/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HSWEP_MEMORY_MAP_H
#define HSWEP_MEMORY_MAP_H

#include "raminit.h"

/* Single socket, one HA, up to two channels with a single DIMM each.
 * One common span and one possible asymmetric tail, split at MMIO. */
#define HSWEP_TAD_SPANS 3
struct hswep_memory_map {
	uint32_t low_mib, top_mib;
	bool ecc;
	uint32_t sad[3], tad[HSWEP_TAD_SPANS];
	uint32_t offset[HSWEP_TAD_SPANS];
	unsigned int spans;
	uint8_t rank_mask[HSWEP_CHANNELS];
	uint32_t rir[HSWEP_CHANNELS];
	uint32_t target[HSWEP_CHANNELS][8];
};

struct hswep_decoders {
	volatile uint8_t *sad, *ha, *iio, *imc, *ubox;
	volatile uint8_t *channel[HSWEP_CHANNELS];
	volatile uint8_t *csr[HSWEP_CHANNELS];
	volatile uint8_t *phy[HSWEP_CHANNELS][2];
};

struct hswep_dram_range {
	uint64_t start, end;
};

#define HSWEP_DRAM_RANGES 3
unsigned int hswep_dram_ranges(const struct hswep_memory_map *map,
			       struct hswep_dram_range ranges[HSWEP_DRAM_RANGES]);
#define HSWEP_DRAM_PATTERN 0x96a55a69u
enum hswep_walk { DRAM_SAMPLE, DRAM_TEST, DRAM_CLEAR, DRAM_CHECK_PATTERN, DRAM_CHECK_ZERO,
		  DRAM_FILL_PATTERN };
struct hswep_dram_window {
	uint32_t cr3, cr4;
	int index;
};
bool hswep_open_window(struct hswep_dram_window *ctx);
void *hswep_map_window(const struct hswep_dram_window *ctx, uint64_t address);
void hswep_close_window(const struct hswep_dram_window *ctx);
bool hswep_walk_dram(const struct hswep_memory_map *map, enum hswep_walk mode);
bool hswep_plan_memory_map(const struct hswep_imc_geometry *geometry, uint32_t mmio_mib,
			   struct hswep_memory_map *map);
bool hswep_program_memory_map(const struct hswep_decoders *dev,
			      const struct hswep_memory_map *map);
void hswep_report_decoders(const struct hswep_decoders *dev,
			   const struct hswep_memory_map *map);
bool hswep_leave_normal(const struct hswep_decoders *dev, const struct hswep_memory_map *map);
bool hswep_enter_normal(const struct hswep_decoders *dev, const struct hswep_memory_map *map);
bool hswep_complete_handoff(const struct hswep_decoders *dev, const struct hswep_memory_map *map);
bool hswep_probe_dram(char command, uint32_t low_mib);
bool hswep_test_dram(uint32_t low_mib);

#endif
