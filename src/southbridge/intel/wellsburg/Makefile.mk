# SPDX-License-Identifier: GPL-2.0-only

bootblock-$(CONFIG_SOUTHBRIDGE_INTEL_WELLSBURG) += bootblock.c early_lpc.S pm.c gpio.c
romstage-$(CONFIG_SOUTHBRIDGE_INTEL_WELLSBURG) += gpio.c dram_init.c
ramstage-$(CONFIG_SOUTHBRIDGE_INTEL_WELLSBURG) += lpc.c sata.c
ifeq ($(CONFIG_SOUTHBRIDGE_INTEL_WELLSBURG),y)
ramstage-$(CONFIG_HAVE_ACPI_TABLES) += acpi.c pm.c
endif

ramstage-$(CONFIG_WELLSBURG_USB_ROUTE_TRACE) += usb_route_trace.c
