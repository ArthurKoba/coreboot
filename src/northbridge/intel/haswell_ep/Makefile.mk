# SPDX-License-Identifier: GPL-2.0-only

bootblock-$(CONFIG_NORTHBRIDGE_INTEL_HASWELL_EP) += early_fabric.S
romstage-$(CONFIG_NORTHBRIDGE_INTEL_HASWELL_EP) += imc_snapshot.c imc_smbus.c raminit.c training_cache.c ecc.c memory_map.c dram_probe.c ddrio_calibration.c romstage.c
romstage-$(CONFIG_NORTHBRIDGE_INTEL_HASWELL_EP) += ../haswell/native_raminit/ranges.c
romstage-$(CONFIG_HASWELL_EP_DIAGNOSTICS) += diagnostics/memtest.c diagnostics/memtest_uart.c
romstage-$(CONFIG_HASWELL_EP_DIAGNOSTICS) += diagnostics/boot.c diagnostics/ecc.c training_debug.c
romstage-$(CONFIG_HASWELL_EP_DIAGNOSTICS) += early_diag.c raw_diag.c sppr_iosav_transaction.c
romstage-$(CONFIG_HASWELL_EP_DIAGNOSTICS) += sppr_fields.c
romstage-$(CONFIG_HASWELL_EP_SPPR_LAB) += sppr_policy.c sppr_lab.c
romstage-$(CONFIG_HASWELL_EP_SPPR_NATIVE) += sppr_native.c
ifneq ($(filter y,$(CONFIG_HASWELL_EP_DDR4_2400_DRAFT) $(CONFIG_HASWELL_EP_DDR4_2400_RESEARCH_DIAGNOSTICS)),)
romstage-y += ddr4_profile.c diagnostics/ddr.c
endif
romstage-$(CONFIG_HASWELL_EP_DDR4_2400_RESEARCH_DIAGNOSTICS) += ddr_diag_menu.c
ramstage-$(CONFIG_NORTHBRIDGE_INTEL_HASWELL_EP) += northbridge.c pci_root.c
