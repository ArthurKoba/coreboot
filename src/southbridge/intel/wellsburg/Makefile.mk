# SPDX-License-Identifier: GPL-2.0-only

bootblock-$(CONFIG_SOUTHBRIDGE_INTEL_WELLSBURG) += bootblock.c early_lpc.S pm.c gpio.c
romstage-$(CONFIG_SOUTHBRIDGE_INTEL_WELLSBURG) += gpio.c
