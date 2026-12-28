# SPDX-License-Identifier: GPL-2.0-only

bootblock-y += early_cpu.S
bootblock-y += ../car/non-evict/cache_as_ram.S
bootblock-y += ../car/bootblock.c
bootblock-y += ../../x86/early_reset.S

postcar-y += ../car/non-evict/exit_car.S

ramstage-y += cpu.c
ramstage-$(CONFIG_HASWELL_EP_CPU_RATIO) += ratio.c
subdirs-$(CONFIG_HASWELL_EP_CPU_RATIO) += ../turbo
subdirs-y += ../smm/gen1
subdirs-y += ../microcode
cpu_microcode_bins += $(wildcard 3rdparty/intel-microcode/intel-ucode/06-3f-*)
