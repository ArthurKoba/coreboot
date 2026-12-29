/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HSWEP_ECC_H
#define HSWEP_ECC_H

#include <stdbool.h>
#include <stdint.h>

struct hswep_memory_map;
struct hswep_decoders;

enum hswep_ecc_mode {
	HSWEP_ECC_ZERO,
	HSWEP_ECC_PATTERN,
	HSWEP_ECC_CPU,
	HSWEP_ECC_REVERSE,
	HSWEP_ECC_HOLD,
	HSWEP_ECC_RANKS,
};

struct hswep_mca_record {
	uint64_t status, addr, misc;
};

struct hswep_mca_record hswep_read_mca(unsigned int bank);
enum hswep_mca_check { HSWEP_MCA_STRICT, HSWEP_MCA_SNAPSHOT, HSWEP_MCA_DELTA };
bool hswep_check_mca(enum hswep_mca_check mode);
bool hswep_finish_boot_memory(void);
bool hswep_iosav_scrub(const struct hswep_memory_map *map, const struct hswep_decoders *dev,
		       enum hswep_ecc_mode mode);

#endif
