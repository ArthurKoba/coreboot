# SPDX-License-Identifier: GPL-2.0-only

bootblock-y += bootblock.c early_serial.S hwm.c

ramstage-y += mainboard.c hwm.c
ramstage-$(CONFIG_X99Z_V500_XHCI_DMA_TEST) += diagnostics/xhci_dma.c

romstage-y += memory.c
romstage-$(CONFIG_X99Z_V500_EARLY_DIAG_MENU) += early_diag.c hwm.c diagnostics/monitor.c spd_service.c
