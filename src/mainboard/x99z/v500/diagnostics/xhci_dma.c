/* SPDX-License-Identifier: GPL-2.0-only */

/* Bench-only xHCI DMA test. No ports, slots or storage commands are used. */
#include <arch/mmio.h>
#include <bootmem.h>
#include <bootstate.h>
#include <commonlib/helpers.h>
#include <console/console.h>
#include <cpu/x86/mp.h>
#include <device/pci.h>
#include <device/pci_ids.h>
#include <device/resource.h>
#include <device/xhci.h>
#include <halt.h>
#include <string.h>
#include <timer.h>

#define WORK_BASE	0x7c000000
#define EVENT_BASE	0x7e000000
#define EVENT_END	0x7f660000
#define SEG_SIZE	(64 * KiB)
#define MAX_SEGMENTS	16
#define BULK_COMMANDS	1024
#define RING_COMMANDS	(2 * BULK_COMMANDS)
#define TRB_CYCLE	BIT(0)
#define TRB_TOGGLE	BIT(1)
#define TRB_TYPE(t)	((t) << 10)
#define CMD_LINK	TRB_TYPE(6)
#define CMD_NOOP	TRB_TYPE(23)
#define CMD_COMPLETION	TRB_TYPE(33)
#define IMAN_IP		BIT(0)
#define ERDP_EHB	BIT(3)
#define USBCMD_RUN	BIT(0)
#define USBCMD_RESET	BIT(1)
#define USBSTS_HALTED	BIT(0)
#define USBSTS_CNR	BIT(11)

struct trb {
	uint32_t lo, hi, status, control;
};

struct xhc {
	volatile uint32_t *op, *intr, *doorbell;
	unsigned int scratch;
};

static void reg64(volatile uint32_t *p, uintptr_t addr)
{
	write32(p, addr);
	write32(p + 1, 0);
}

static bool halt_xhc(struct xhc *x)
{
	write32(x->op, 0);
	return wait_us(16000, read32(x->op + 1) & USBSTS_HALTED);
}

static bool reset_xhc(struct xhc *x)
{
	if (!halt_xhc(x))
		return false;
	write32(x->op, USBCMD_RESET);
	return wait_us(1000000, !(read32(x->op) & USBCMD_RESET)) &&
	       wait_us(1000000, !(read32(x->op + 1) & USBSTS_CNR));
}

static bool test_window(struct xhc *x, uintptr_t addr, unsigned int segments, unsigned int batch)
{
	struct trb *erst = (void *)WORK_BASE;
	uint64_t *dcbaa = (void *)(WORK_BASE + 4096);
	uint64_t *pages = (void *)(WORK_BASE + 8192);
	const size_t scratch = 8192 + ALIGN_UP(x->scratch * sizeof(*pages), 4096);
	struct trb *cmd = (void *)(WORK_BASE + 8 * MiB);
	volatile struct trb *events = (void *)addr;
	if (!reset_xhc(x))
		return false;

	memset(erst, 0, scratch + x->scratch * 4096);
	memset(cmd, 0, SEG_SIZE);
	memset((void *)addr, 0, segments * SEG_SIZE);
	if (x->scratch)
		dcbaa[0] = (uintptr_t)pages;
	for (unsigned int j = 0; j < x->scratch; j++)
		pages[j] = WORK_BASE + scratch + j * 4096;
	for (unsigned int j = 0; j < segments; j++) {
		erst[j].lo = addr + j * SEG_SIZE;
		erst[j].status = SEG_SIZE / sizeof(*events);
	}

	write32(x->op + 14, 1);
	reg64(x->op + 12, (uintptr_t)dcbaa);
	reg64(x->op + 6, (uintptr_t)cmd | TRB_CYCLE);
	write32(x->intr + 1, 0); /* No interrupt moderation during the test. */
	write32(x->intr + 2, segments);
	reg64(x->intr + 6, addr);
	reg64(x->intr + 4, (uintptr_t)erst);
	write32(x->op, USBCMD_RUN);
	if (!wait_us(16000, !(read32(x->op + 1) & USBSTS_HALTED)))
		return false;

	uint32_t cycle = TRB_CYCLE;
	for (unsigned int off = 0; off < segments * SEG_SIZE; off += batch * sizeof(*cmd)) {
		unsigned int head = off / sizeof(*cmd) % RING_COMMANDS;
		if (head + batch == RING_COMMANDS) {
			cmd[RING_COMMANDS].lo = (uintptr_t)cmd;
			cmd[RING_COMMANDS].control = CMD_LINK | TRB_TOGGLE | cycle;
		}
		for (unsigned int j = 1; j < batch; j++)
			cmd[head + j].control = CMD_NOOP | cycle;
		mfence();
		cmd[head].control = CMD_NOOP | cycle;
		mfence();
		write32(x->doorbell, 0);
		if (!wait_us(500000, read32(x->intr) & IMAN_IP)) {
			printk(BIOS_ERR, "DMA no event %08lx sts=%x iman=%x erdp=%x\n",
			       addr + off, read32(x->op + 1), read32(x->intr), read32(x->intr + 6));
			return false;
		}
		write32(x->intr, IMAN_IP);
		/* No-Op completions are ordered. Wait for the batch to be
		 * published before inspecting the individual completions. */
		volatile struct trb *first = &events[off / sizeof(*cmd)];
		volatile struct trb *last = &first[batch - 1];
		if (!wait_us(500000, last->control & TRB_CYCLE)) {
			printk(BIOS_ERR, "DMA timeout %p sts=%x\n", last, read32(x->op + 1));
			return false;
		}
		asm volatile("lfence" ::: "memory");
		for (unsigned int j = 0; j < batch; j++) {
			volatile struct trb *e = &first[j];
			if ((e->control & (TRB_TYPE(63) | TRB_CYCLE)) != (CMD_COMPLETION | TRB_CYCLE) ||
			    e->lo != (uintptr_t)&cmd[head + j] || e->hi || e->status >> 24 != 1) {
				printk(BIOS_ERR, "DMA mismatch %p cmd=%x status=%x ctrl=%x\n",
				       e, e->lo, e->status, e->control);
				return false;
			}
		}
		/* A cycle mismatch on the next entry marks the empty ring. */
		unsigned int next = off + batch * sizeof(*cmd);
		if (next != segments * SEG_SIZE) {
			if (last[1].control & TRB_CYCLE) {
				printk(BIOS_ERR, "DMA unexpected event at %p\n", last + 1);
				return false;
			}
			reg64(x->intr + 6, (addr + next) | ERDP_EHB | ((next / SEG_SIZE) & 7));
		}
		if (head + batch == RING_COMMANDS)
			cycle ^= TRB_CYCLE;
	}
	return true;
}

static bool xhc_init(struct xhc *x, const struct resource *bar)
{
	uint8_t *base = (void *)(uintptr_t)bar->base;
	const struct xhci_capability_regs *cap = (void *)base;
	const uint32_t op = read8(&cap->caplength);
	const uint32_t rt = read32(base + offsetof(struct xhci_capability_regs, rtsoff)) & ~31u;
	const uint32_t db = read32(base + offsetof(struct xhci_capability_regs, dboff)) & ~3u;
	const uint32_t params = read32(base + offsetof(struct xhci_capability_regs, hcsparams2));

	/* Include CONFIG, interrupter zero and the command doorbell in the BAR. */
	if (op < sizeof(*cap) || op > bar->size - 0x3c || (op & 3) ||
	    rt < op + 0x3c || rt > bar->size - 0x40 ||
	    db < op + 0x3c || db > bar->size - 4 || params == UINT32_MAX)
		return false;

	x->op = (void *)(base + op);
	x->intr = (void *)(base + rt + 32);
	x->doorbell = (void *)(base + db);
	x->scratch = (params >> 27) | ((params >> 16) & 0x3e0);
	return (read32(x->op + 2) & 1) && (read32(x->op + 1) & USBSTS_HALTED) &&
	       (1u << ((params >> 4) & 15)) >= MAX_SEGMENTS;
}

static void xhci_dma_test(void *unused)
{
	struct device *dev = pcidev_on_root(0x14, 0);
	if (!dev || !dev->enabled || dev->vendor != PCI_VID_INTEL ||
	    !bootmem_region_targets_type(WORK_BASE, EVENT_END - WORK_BASE, BM_MEM_RAM))
		die("DMA test unavailable\n");
	const struct resource *bar = probe_resource(dev, PCI_BASE_ADDRESS_0);
	if (!bar || !bar->base || bar->size < 0x4000 || resource_end(bar) > UINT32_MAX)
		die("DMA invalid BAR\n");
	const uint16_t orig = pci_read_config16(dev, PCI_COMMAND);
	pci_write_config16(dev, PCI_COMMAND, orig | PCI_COMMAND_MEMORY);
	struct xhc x;
	if (!xhc_init(&x, bar)) {
		pci_write_config16(dev, PCI_COMMAND, orig);
		die("DMA unsupported xHCI state\n");
	}

	pci_write_config16(dev, PCI_COMMAND, orig | PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER);
	bool ok = true;
	const unsigned int batches[] = { BULK_COMMANDS, 1 };
	for (unsigned int pass = 0; ok && pass < ARRAY_SIZE(batches); pass++) {
		for (uintptr_t p = EVENT_BASE; p < EVENT_END; p += MAX_SEGMENTS * SEG_SIZE) {
			unsigned int n = MIN((EVENT_END - p) / SEG_SIZE, MAX_SEGMENTS);
			printk(BIOS_NOTICE, "DMA window %08lx batch=%u\n", p, batches[pass]);
			if (!test_window(&x, p, n, batches[pass])) {
				ok = false;
				break;
			}
		}
	}
	bool reset = reset_xhc(&x);
	pci_write_config16(dev, PCI_COMMAND, orig);
	if (!ok || !reset)
		die("DMA failed\n");
	printk(BIOS_NOTICE, "DMA complete %u events\n",
	       (unsigned int)(ARRAY_SIZE(batches) * (EVENT_END - EVENT_BASE) / sizeof(struct trb)));
}

BOOT_STATE_INIT_ENTRY(BS_PAYLOAD_LOAD, BS_ON_ENTRY, xhci_dma_test, NULL);
