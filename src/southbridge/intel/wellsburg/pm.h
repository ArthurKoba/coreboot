/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef SOUTHBRIDGE_INTEL_WELLSBURG_PM_H
#define SOUTHBRIDGE_INTEL_WELLSBURG_PM_H

#include <stdbool.h>

#define WELLSBURG_PMBASE	CONFIG_WELLSBURG_PMBASE

/* Establish PM register access without changing sleep or wake policy. */
bool wellsburg_init_pm(void);
bool wellsburg_pm_timer_ready(void);
bool wellsburg_power_button_released(void);

/* True only for a newly armed DRAM clock reset. Consume any previous request. */
bool wellsburg_arm_dram_reset(bool requested);

#endif
