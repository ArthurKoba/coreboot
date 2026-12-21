/* SPDX-License-Identifier: GPL-2.0-only */

#include "ddr_diag_menu.h"

bool hswep_ddr_menu_decode_pcu(uint32_t raw, struct hswep_ddr_menu_pcu *out)
{
	if (!out || raw == UINT32_MAX)
		return false;

	*out = (struct hswep_ddr_menu_pcu) { .ratio = raw & 0x3f, .reference = (raw >> 8) & 0xf };
	return true;
}

bool hswep_ddr_menu_dispatch(enum hswep_ddr_menu_action action, bool trained, bool *detail,
			    bool (*inspect)(enum hswep_ddr_menu_action, bool))
{
	if (!trained || !detail)
		return false;

	switch (action) {
	case HSWEP_DDR_MENU_PCU:
	case HSWEP_DDR_MENU_IMC:
	case HSWEP_DDR_MENU_PLAN:
		return inspect && inspect(action, *detail);
	case HSWEP_DDR_MENU_TRACE_ON:
	case HSWEP_DDR_MENU_TRACE_OFF:
		*detail = action == HSWEP_DDR_MENU_TRACE_ON;
		return true;
	}
	return false;
}
