/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef X99Z_V500_HWM_H
#define X99Z_V500_HWM_H

#include <stdbool.h>

#define HWM_BASE	0xa20

void mainboard_hwm_init(void);
void mainboard_hwm_set_full(bool full);
void mainboard_hwm_report(void);

#endif
