/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef SOUTHBRIDGE_INTEL_COMMON_TCO_H
#define SOUTHBRIDGE_INTEL_COMMON_TCO_H

#if CONFIG(TCO_SPACE_NOT_YET_SPLIT)
/* Could get conflicting values. */
#undef TCO1_STS
#undef TCO2_STS
#undef TCO1_CNT
#undef TCO2_CNT
#endif

#include <soc/intel/common/tco.h>
#include <southbridge/intel/common/pmbase.h>

#define PMBASE_TCO_OFFSET	0x60

/* Stop the countdown without clearing the reset history or locking the timer. */
static inline void tco_halt_timer(void)
{
	const uint8_t reg = PMBASE_TCO_OFFSET + TCO1_CNT;

	write_pmbase16(reg, read_pmbase16(reg) | TCO1_TMR_HLT);
}

#endif /* SOUTHBRIDGE_INTEL_COMMON_TCO_H */
