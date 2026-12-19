# SPDX-License-Identifier: GPL-2.0-only

bootblock-$(CONFIG_NORTHBRIDGE_INTEL_HASWELL_EP) += early_fabric.S
romstage-$(CONFIG_NORTHBRIDGE_INTEL_HASWELL_EP) += imc_snapshot.c imc_smbus.c raminit.c romstage.c
romstage-$(CONFIG_NORTHBRIDGE_INTEL_HASWELL_EP) += ../haswell/native_raminit/ranges.c
