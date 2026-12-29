/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef HSWEP_MEMTEST_H
#define HSWEP_MEMTEST_H

#include "../memory_map.h"

enum mt_kind { MT_WALK, MT_ADDRESS, MT_INVERT, MT_RANDOM, MT_MODULO, MT_MOVE, MT_FADE, MT_LINE, MT_COUNT };
enum mt_state { MT_IDLE, MT_RUNNING, MT_PAUSED, MT_PASSED, MT_STOPPED, MT_FAILED, MT_LIMIT };

struct mt_topology {
	const struct hswep_memory_map *map;
	uint32_t ha_features;
	uint8_t width[HSWEP_CHANNELS];
	bool close_page;
};

struct mt_run {
	char scope[4]; /* channel, rank or '*', data device in hex or '*' */
	uint32_t bits[2];
	uint64_t interleave_end;
	unsigned int way, rank_bit;
	bool hash;
	struct hswep_dram_range ranges[HSWEP_DRAM_RANGES];
	unsigned int count, mask, passes, minutes, pass, test, phase, range;
	unsigned int elapsed, wait, chunks, done, first_mib, end_mib;
	uint64_t cursor, fault, errors;
	uint64_t line_addr, dq_high, dq_low;
	unsigned int lane, first_lane, stimulus, pair_bit;
	bool window_failed;
	uint32_t expected, actual;
	enum mt_state state;
};

bool mt_valid_request(const char *line);
bool mt_start(struct mt_run *run, const char *args, const struct hswep_dram_range *ranges,
	      unsigned int count, const struct mt_topology *topology);
bool mt_tick(struct mt_run *run, unsigned int ms);
unsigned int mt_phases(unsigned int test);
void mt_report(void);
bool mt_poll(void);
bool mt_command(const char *line);
bool mt_active(void);

#endif
