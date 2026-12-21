/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef NORTHBRIDGE_INTEL_HASWELL_EP_DDR_DIAG_MENU_H
#define NORTHBRIDGE_INTEL_HASWELL_EP_DDR_DIAG_MENU_H

#include <stdbool.h>
#include <stdint.h>

enum hswep_ddr_menu_action {
	HSWEP_DDR_MENU_PCU,
	HSWEP_DDR_MENU_IMC,
	HSWEP_DDR_MENU_PLAN,
	HSWEP_DDR_MENU_TRACE_ON,
	HSWEP_DDR_MENU_TRACE_OFF,
};

struct hswep_ddr_menu_pcu {
	uint8_t ratio;
	uint8_t reference;
};

/* A readable PCU selector is neither a write acknowledgment nor a CK measurement. */
bool hswep_ddr_menu_decode_pcu(uint32_t raw, struct hswep_ddr_menu_pcu *out);

bool hswep_ddr_menu_dispatch(enum hswep_ddr_menu_action action, bool trained, bool *detail,
			    bool (*inspect)(enum hswep_ddr_menu_action, bool));

/* Invoke only when the early DDR research diagnostics build option is enabled. */
bool hswep_ddr_menu_command(enum hswep_ddr_menu_action action);

#endif
