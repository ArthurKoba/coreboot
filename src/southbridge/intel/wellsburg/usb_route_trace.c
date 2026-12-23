/* SPDX-License-Identifier: GPL-2.0-only */

#include <bootstate.h>
#include <console/console.h>
#include <device/pci.h>
#include <device/pci_ids.h>
#include <stdbool.h>

#define WELLSBURG_XHCI_DID	0x8d31
#define WELLSBURG_EHCI1_DID	0x8d26
#define WELLSBURG_EHCI2_DID	0x8d2d

/* Intel C610/X99 PCH datasheet, sections 17.1.36-39. */
#define XUSB2PR			0xd0
#define XUSB2PRM		0xd4
#define USB3_PSSEN		0xd8
#define USB3PRM			0xdc

static bool trace_usb_pci(unsigned int slot, uint16_t device_id)
{
	const pci_devfn_t bdf = PCI_DEV(0, slot, 0);
	const uint32_t id = pci_s_read_config32(bdf, PCI_VENDOR_ID);

	if (id != ((uint32_t)device_id << 16 | PCI_VID_INTEL)) {
		printk(BIOS_INFO, "USB_PCI handoff 00:%02x.0 ID=%08x unavailable\n", slot, id);
		return false;
	}

	const uint32_t cmd_sts = pci_s_read_config32(bdf, PCI_COMMAND);
	const uint32_t bar = pci_s_read_config32(bdf, PCI_BASE_ADDRESS_0);
	const bool bar64 = !(bar & PCI_BASE_ADDRESS_SPACE_IO) &&
		(bar & PCI_BASE_ADDRESS_MEM_LIMIT_MASK) == PCI_BASE_ADDRESS_MEM_LIMIT_64;
	const uint32_t bar_hi = bar64 ? pci_s_read_config32(bdf, PCI_BASE_ADDRESS_1) : 0;

	printk(BIOS_INFO,
	       "USB_PCI handoff 00:%02x.0 ID=%08x CMD=%04x STS=%04x BAR64=%u BAR0=%08x BAR_HI=%08x\n",
	       slot, id, cmd_sts & 0xffff, cmd_sts >> 16, (unsigned int)bar64, bar, bar_hi);
	return true;
}

static void wellsburg_usb_route_trace(void *unused)
{
	const pci_devfn_t xhci = PCI_DEV(0, 20, 0);
	const bool xhci_present = trace_usb_pci(20, WELLSBURG_XHCI_DID);

	trace_usb_pci(26, WELLSBURG_EHCI2_DID);
	trace_usb_pci(29, WELLSBURG_EHCI1_DID);
	if (!xhci_present)
		return;

	const uint32_t usb2_route = pci_s_read_config32(xhci, XUSB2PR);
	const uint32_t usb2_mask = pci_s_read_config32(xhci, XUSB2PRM);
	const uint32_t usb3_enable = pci_s_read_config32(xhci, USB3_PSSEN);
	const uint32_t usb3_mask = pci_s_read_config32(xhci, USB3PRM);

	printk(BIOS_INFO, "USB_ROUTE handoff 00:14.0 D0=%08x D4=%08x D8=%08x DC=%08x\n",
	       usb2_route, usb2_mask, usb3_enable, usb3_mask);
}

BOOT_STATE_INIT_ENTRY(BS_PAYLOAD_BOOT, BS_ON_ENTRY, wellsburg_usb_route_trace, NULL);
