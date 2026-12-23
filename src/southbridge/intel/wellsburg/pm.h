/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef SOUTHBRIDGE_INTEL_WELLSBURG_PM_H
#define SOUTHBRIDGE_INTEL_WELLSBURG_PM_H

#include <stdbool.h>

#define WELLSBURG_PMBASE	CONFIG_WELLSBURG_PMBASE

/* Establish PM register access without changing sleep or wake policy. */
bool wellsburg_init_pm(void);
bool wellsburg_pm_timer_ready(void);
bool wellsburg_enable_sci(void);

enum wellsburg_dram_init {
	WELLSBURG_DRAM_INIT_UNAVAILABLE,
	WELLSBURG_DRAM_INIT_FRESH,
	WELLSBURG_DRAM_INIT_INTERRUPTED,
};

/* The marker records incomplete DRAM initialization, not the reset cause. */
enum wellsburg_dram_init wellsburg_begin_dram_init(void);
bool wellsburg_finish_dram_init(void);

#endif
