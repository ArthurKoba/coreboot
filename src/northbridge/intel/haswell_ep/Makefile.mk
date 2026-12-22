# SPDX-License-Identifier: GPL-2.0-only

bootblock-$(CONFIG_NORTHBRIDGE_INTEL_HASWELL_EP) += early_fabric.S
romstage-$(CONFIG_NORTHBRIDGE_INTEL_HASWELL_EP) += imc_snapshot.c imc_smbus.c raminit.c memory_map.c dram_probe.c ddrio_calibration.c training_debug.c romstage.c
romstage-$(CONFIG_NORTHBRIDGE_INTEL_HASWELL_EP) += ../haswell/native_raminit/ranges.c
romstage-$(CONFIG_NORTHBRIDGE_INTEL_HASWELL_EP) += sppr_fields.c
romstage-$(CONFIG_NORTHBRIDGE_INTEL_HASWELL_EP) += sppr_policy.c
romstage-$(CONFIG_X99Z_V500_EARLY_DIAG_MENU) += early_diag.c raw_diag.c sppr_iosav_transaction.c
romstage-$(CONFIG_X99Z_V500_SPPR_LAB) += sppr_lab.c
ifneq ($(filter y,$(CONFIG_X99Z_V500_DDR4_2400_DRAFT) $(CONFIG_X99Z_V500_DDR4_2400_RESEARCH_DIAGNOSTICS)),)
romstage-y += ddr4_profile.c
endif
romstage-$(CONFIG_X99Z_V500_DDR4_2400_RESEARCH_DIAGNOSTICS) += ddr_diag_menu.c
ramstage-$(CONFIG_NORTHBRIDGE_INTEL_HASWELL_EP) += northbridge.c pci_root.c
