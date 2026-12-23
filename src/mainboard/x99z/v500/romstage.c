/* SPDX-License-Identifier: GPL-2.0-only */

#include <acpi/acpi.h>
#include <arch/cpu.h>
#include <arch/io.h>
#include <cpu/x86/msr.h>
#include <arch/mmio.h>
#include <arch/pci_io_cfg.h>
#include <arch/romstage.h>
#include <console/console.h>
#include <console/uart.h>
#include <drivers/uart/uart8250reg.h>
#include <delay.h>
#include <timer.h>
#include <cf9_reset.h>
#include <halt.h>
#include <reset.h>
#include <device/dram/common.h>
#include <device/pnp_ops.h>
#include <superio/nuvoton/common/nuvoton.h>
#include <superio/nuvoton/nct6779d/nct6779d.h>
#include <northbridge/intel/haswell_ep/early_diag.h>
#include <northbridge/intel/haswell_ep/early_fabric.h>
#include <northbridge/intel/haswell_ep/imc_smbus.h>
#include <northbridge/intel/haswell_ep/training_debug.h>
#if CONFIG(X99Z_V500_SPPR_LAB)
#include <northbridge/intel/haswell_ep/sppr_lab.h>
#endif
#include <northbridge/intel/haswell_ep/memory_map.h>
#include <southbridge/intel/common/pmbase.h>
#include <southbridge/intel/common/pmutil.h>
#include <southbridge/intel/wellsburg/pm.h>
#include <southbridge/intel/wellsburg/gpio.h>
#include "spd_service.h"

static uint32_t imc_read32(void *ctx, unsigned int reg)
{
	return read32((uint8_t *)ctx + reg);
}

/*
 * Initial board-specific DDRIO qualification before SPD access.
 * The semantics of 0x13c are not documented. Test only the observed
 * single-HA reset profile; do not assume this setting applies to other
 * boards or substitute it for DDRIO training.
 */
bool mainboard_pre_spd(void)
{
	struct hswep_memory_caps caps;
	struct hswep_ddrio_state pair[2];
	int bus = hswep_uncore_bus();
	const unsigned int dev[] = { 20, 23 };
	const uint32_t ids[] = { HSWEP_DDRIO_PAIR0_ID, HSWEP_DDRIO_PAIR1_ID };

	if (bus < 0 || !hswep_read_memory_caps(&caps) ||
	    caps.capid6 == UINT32_MAX || (caps.capid6 & (1u << 29)))
		return false;
	for (unsigned int i = 0; i < ARRAY_SIZE(dev); i++) {
		uintptr_t cfg = HSWEP_ECAM_FN(bus, dev[i], 7);
		uint32_t saved = inl(PCI_IO_CONFIG_INDEX);
		uint32_t id = pci_io_read_config32(PCI_DEV(bus, dev[i], 7), 0);
		outl(saved, PCI_IO_CONFIG_INDEX);
		if (id != ids[i] || !hswep_ddrio_snapshot((void *)cfg, ids[i], &pair[i]))
			return false;
		if (pair[i].raw[0] != 0xe0000000 || pair[i].raw[1] != 0x400e4500 ||
		    pair[i].raw[2] || (pair[i].raw[3] & ~(i ? 0u : (1u << 14))))
			return false;
	}
	void *reg = (void *)(HSWEP_ECAM_FN(bus, dev[0], 7) + 0x13c);
	uint32_t target = pair[0].raw[3] | (1u << 14);
	if (target != pair[0].raw[3])
		write32(reg, target);
	uint32_t actual = read32(reg);
	printk(BIOS_INFO, "Pre-SPD DDRIO D20:F7 13c %08x -> %08x\n", pair[0].raw[3], actual);
	return actual == target;
}

/* LOCAL LAB ONLY: do not commit or publish this diagnostic monitor. */

static void lab_gpio_report(void)
{
	struct pch_gpio_bank_state state[PCH_GPIO_BANKS];

	if (!wellsburg_gpio_snapshot(state)) {
		printk(BIOS_INFO, "LAB GPIO unavailable\n");
		return;
	}
	for (unsigned int i = 0; i < PCH_GPIO_BANKS; i++)
		printk(BIOS_INFO, "LAB GPIO%u USE=%08x DIR=%08x LVL=%08x RST=%08x\n",
		       i, state[i].use, state[i].direction, state[i].level, state[i].reset);
}

static void lab_capid_report(void)
{
	struct hswep_memory_caps caps;
	int bus = hswep_uncore_bus();

	if (bus < 0 || !hswep_read_memory_caps(&caps)) {
		printk(BIOS_INFO, "LAB CAPID unavailable: uncore map or PCU\n");
		return;
	}
	const uint32_t saved = inl(PCI_IO_CONFIG_INDEX);
	uint32_t imc1 = pci_io_read_config32(PCI_DEV(bus, 22, 0), 0);
	outl(saved, PCI_IO_CONFIG_INDEX);
	printk(BIOS_INFO, "LAB UNCORE_BUS=%02x\n", bus);
	printk(BIOS_INFO, "LAB CAPID1=%08x CAPID3=%08x CAPID6=%08x IMC1_ID=%08x\n",
	       caps.capid1, caps.capid3, caps.capid6, imc1);
	printk(BIOS_INFO, "LAB CAPID CH_DISABLE=%x UDIMM_DISABLE=%u standard limit=%u MT/s\n",
	       caps.capid3 & 15, !!(caps.capid3 & (1 << 14)), caps.max_mts);
	if (caps.capid6 != UINT32_MAX)
		printk(BIOS_INFO, "LAB CAPID SECOND_HA=%u\n", !!(caps.capid6 & (1u << 29)));
}

/* Reference DRS23 observed the MRC probing slot zero of each channel.
 * Only CH1 and CH3 acknowledged; the physical connector labels and the
 * mapping of other DIMM slots remain unqualified. Never turn NO_RESPONSE
 * into an empty-slot register value.
 */
static void lab_channel_geometry_report(void)
{
	const struct hswep_spd_inventory *inv = hswep_spd_inventory();
	struct hswep_memory_caps caps;
	int bus = hswep_uncore_bus();

	if (bus < 0 || !hswep_read_memory_caps(&caps) ||
	    caps.capid6 == UINT32_MAX || (caps.capid6 & (1u << 29)))
		return;

	const uint32_t saved = inl(PCI_IO_CONFIG_INDEX);
	for (unsigned int ch = 0; ch < 4; ch++) {
		unsigned int seg = ch / 2, sa = (ch & 1) * 4;
		const struct hswep_spd_endpoint *ep = &inv->endpoint[seg][sa];
		pci_devfn_t dev = PCI_DEV(bus, 19, ch + 2);
		uintptr_t cfg = HSWEP_ECAM_FN(bus, 19, ch + 2);
		uint32_t expected = 0x2faa8086u + (ch << 16);
		uint32_t id = pci_io_read_config32(dev, 0);

		if (id != expected || read32((void *)cfg) != expected) {
			printk(BIOS_INFO, "LAB CH%u TAD identity unavailable ID=%08x\n", ch, id);
			continue;
		}
		printk(BIOS_INFO, "LAB CH%u DIMMMTR current=%08x/%08x/%08x reference SPD=%u:%02x\n",
		       ch, read32((void *)(cfg + 0x80)), read32((void *)(cfg + 0x84)),
		       read32((void *)(cfg + 0x88)), seg, 0x50 + sa);
		if (inv->scan_complete && ep->valid && ep->geometry_valid)
			printk(BIOS_INFO, "LAB CH%u slot0 DIMMMTR expected=%08x mask=%08x\n",
			       ch, ep->geometry.mtr, HSWEP_DIMMMTR_GEOMETRY_MASK);
		else
			printk(BIOS_INFO, "LAB CH%u slot0 population unqualified\n", ch);
	}
	/* The reference selector 0x0d05413c resolves to these functions in
	   the observed family/profile. No documented semantics, no writes. */
	const unsigned int devices[] = { 20, 23 };
	for (unsigned int i = 0; i < ARRAY_SIZE(devices); i++) {
		unsigned int dev = devices[i];
		uint32_t id = pci_io_read_config32(PCI_DEV(bus, dev, 7), 0);
		uintptr_t cfg = HSWEP_ECAM_FN(bus, dev, 7);

		const uint32_t expected = i ? HSWEP_DDRIO_PAIR1_ID : HSWEP_DDRIO_PAIR0_ID;
		struct hswep_ddrio_state state;

		if (id == expected && hswep_ddrio_snapshot((void *)cfg, expected, &state))
			printk(BIOS_INFO, "LAB DDRIO D%u:F7 ID=%08x REG130=%08x REG134=%08x REG138=%08x REG13C=%08x\n",
			       dev, id, state.raw[0], state.raw[1], state.raw[2], state.raw[3]);
		else
			printk(BIOS_INFO, "LAB REF D%u:F7 identity unqualified ID=%08x\n",
			       dev, id);
	}
	outl(saved, PCI_IO_CONFIG_INDEX);
}

static void lab_thermal_report(void)
{
	if (!(cpuid_eax(6) & 1))
		return;

	const uint32_t status = rdmsr(0x19c).lo; /* IA32_THERM_STATUS */
	const unsigned int target = (rdmsr(0x1a2).lo >> 16) & 0xff;
	const unsigned int delta = (status >> 16) & 0x7f;
	printk(BIOS_INFO, "LAB DTS status=%08x target=%u delta=%u valid=%u hot=%u\n",
	       status, target, delta, status >> 31, status & 1);
}

static void lab_report(void)
{
	lab_thermal_report();
	struct hswep_smbus_state state;
	void *config = hswep_imc0_config();

	if (!config || !hswep_smbus_snapshot(config, &state)) {
		printk(BIOS_INFO, "LAB IMC unavailable\n");
		return;
	}
	printk(BIOS_INFO, "LAB IMC MCMTR=%08x INIT=%08x PERIOD=%08x\n",
	       imc_read32(config, 0x7c), imc_read32(config, 0xb4), state.period);
	for (unsigned int i = 0; i < 2; i++)
		printk(BIOS_INFO, "LAB SMB%u STAT=%08x CMD=%08x CNTL=%08x\n",
		       i, state.segment[i].status, state.segment[i].command,
		       state.segment[i].control);
}

static void lab_post_route(void)
{
	const pci_devfn_t lpc = PCI_DEV(0, 31, 0);
	const uint32_t saved = inl(PCI_IO_CONFIG_INDEX);
	const uint32_t id = pci_io_read_config32(lpc, 0);
	uint32_t rcba = UINT32_MAX;
	uint32_t gcs = UINT32_MAX;

	if (id == 0x8d448086) {
		rcba = pci_io_read_config32(lpc, 0xf0);
		if (rcba == (CONFIG_FIXED_RCBA_MMIO_BASE | 1))
			gcs = read32((void *)(CONFIG_FIXED_RCBA_MMIO_BASE + 0x3410));
	}
	outl(saved, PCI_IO_CONFIG_INDEX);
	printk(BIOS_INFO, "LAB POST LPC=%08x RCBA=%08x GCS=%08x configured=%04x\n",
	       id, rcba, gcs, CONFIG_POST_IO_PORT);
}

static void lab_post_test(uint16_t port, uint8_t value)
{
	printk(BIOS_INFO, "LAB POST issuing port=%04x code=%02x\n", port, value);
	outb(value, port);
	printk(BIOS_INFO, "LAB POST completed port=%04x code=%02x\n", port, value);
}

/* C610/X99 PCH datasheet 330788-003, sections 12.1.13-14, 12.9.3.
 * Local experiment: use the previously measured board PMBASE, without
 * installing an SMI handler or enabling interrupt sources.
 */
#define LAB_PMBASE		WELLSBURG_PMBASE

/* Intel 330788-003 sections 16.1.20, 19.1.11, 19.1.16, 24.1.1.
 * PCI configuration only: never assign BARs or enable a decoder for a dump.
 * EHCI PME status/enable reside in the suspend well.
 */
static void lab_s5_device_report(void)
{
	const pci_devfn_t ehci[] = { PCI_DEV(0, 29, 0), PCI_DEV(0, 26, 0) };
	const uint32_t ids[] = { 0x8d268086, 0x8d2d8086 };
	const pci_devfn_t smb = PCI_DEV(0, 31, 3);
	const pci_devfn_t me = PCI_DEV(0, 22, 0);

	for (unsigned int i = 0; i < ARRAY_SIZE(ehci); i++) {
		if (pci_io_read_config32(ehci[i], 0) != ids[i])
			continue;
		printk(BIOS_INFO, "LAB S5 EHCI%u CMD=%04x BAR=%08x PMCSR=%04x\n",
		       i + 1, pci_io_read_config16(ehci[i], 4),
		       pci_io_read_config32(ehci[i], 0x10),
		       pci_io_read_config16(ehci[i], 0x54));
	}
	if (pci_io_read_config32(smb, 0) == 0x8d228086)
		printk(BIOS_INFO, "LAB S5 PCH_SMB CMD=%04x BASE=%08x HOSTC=%02x\n",
		       pci_io_read_config16(smb, 4), pci_io_read_config32(smb, 0x20),
		       pci_io_read_config8(smb, 0x40));
	if (pci_io_read_config32(me, 0) == 0x8d3a8086)
		printk(BIOS_INFO, "LAB S5 ME HFS=%08x GMES=%08x GMES2=%08x\n",
		       pci_io_read_config32(me, 0x40), pci_io_read_config32(me, 0x48),
		       pci_io_read_config32(me, 0x60));
	/* Intel section 5.14.6.2 requires BME clear for software Sx entry.
	   Inventory present bus-zero functions, but do not modify ownership. */
	unsigned int present = 0, masters = 0, invalid = 0;
	for (unsigned int dev = 0; dev < 32; dev++) {
		pci_devfn_t fn0 = PCI_DEV(0, dev, 0);
		if (pci_io_read_config16(fn0, 0) == UINT16_MAX)
			continue;
		unsigned int functions = pci_io_read_config8(fn0, 0xe) & 0x80 ? 8 : 1;
		for (unsigned int fn = 0; fn < functions; fn++) {
			pci_devfn_t pci = PCI_DEV(0, dev, fn);
			uint32_t id = pci_io_read_config32(pci, 0);
			if (id == UINT32_MAX)
				continue;
			uint16_t cmd = pci_io_read_config16(pci, 4);
			present++;
			if (cmd == UINT16_MAX) {
				invalid++;
				continue;
			}
			if (cmd & 4) {
				masters++;
				printk(BIOS_INFO, "LAB S5 BME 00:%02x.%u ID=%08x CMD=%04x\n",
				       dev, fn, id, cmd);
			}
		}
	}
	printk(BIOS_INFO, "LAB S5 BUS0 present=%u BME=%u invalid=%u\n",
	       present, masters, invalid);
}

/* NCT6779D ACPI LDN: upstream nuvoton/common/smm.c S5 handling.
 * Preserve the LDN selector and all unrelated register bits. The S5
 * experiment is opt-in; merely reporting the state does not change policy.
 */
#define LAB_SIO_ACPI PNP_DEV(0x2e, NCT6779D_ACPI)
#define LAB_SIO_KBD_WAKE (1 << 6)
#define LAB_SIO_SAVED_OFF (1 << 4)
#define LAB_SIO_CASEOPEN_CLR (1 << 5)

struct lab_sio_s5_state {
	uint8_t e0, e6;
	bool valid;
};

static bool lab_sio_s5_access(struct lab_sio_s5_state *state, bool prepare, bool restore)
{
	const pnp_devfn_t dev = LAB_SIO_ACPI;
	uint8_t selector, e0, e4, e5, e6, e7, target0, target6;
	bool ok = false;

	nuvoton_pnp_enter_conf_state(dev);
	if (((uint16_t)pnp_read_config(dev, 0x20) << 8 |
	     pnp_read_config(dev, 0x21)) != 0xc562)
		goto exit;
	selector = pnp_read_config(dev, 0x07);
	pnp_set_logical_device(dev);
	if (pnp_read_config(dev, 0x07) != NCT6779D_ACPI)
		goto restore_selector;
	/* LDN 0x0a has no activate register at 0x30 (NCT6779D map). */
	e0 = pnp_read_config(dev, 0xe0);
	e4 = pnp_read_config(dev, 0xe4);
	e5 = pnp_read_config(dev, 0xe5);
	e6 = pnp_read_config(dev, 0xe6);
	e7 = pnp_read_config(dev, 0xe7);
	printk(BIOS_INFO, "LAB S5 SIO ACPI E0=%02x E4=%02x E5=%02x E6=%02x E7=%02x\n",
	       e0, e4, e5, e6, e7);
	if (e0 == UINT8_MAX || e4 == UINT8_MAX || e5 == UINT8_MAX ||
	    e6 == UINT8_MAX || e7 == UINT8_MAX)
		goto restore_selector;

	/*
	 * NCT6779D LDN A CRE4[6:5] selects what to do after G3:
	 * 00 = off, 01 = on, 10 = pre-state, 11 = user flag in CRE6[4].
	 * A read-back of CRE6 alone is not evidence of an S5 wake policy.
	 */
	const unsigned int g3_policy = (e4 >> 5) & 3;
	printk(BIOS_INFO, "LAB S5 SIO G3 policy=%u user-off=%u user-flag-selected=%u\n",
	       g3_policy, !!(e6 & LAB_SIO_SAVED_OFF), g3_policy == 3);

	if (!prepare && !restore) {
		ok = true;
		goto restore_selector;
	}
	if (restore && !state->valid)
		goto restore_selector;
	if (prepare) {
		state->e0 = e0;
		state->e6 = e6;
		state->valid = true;
	}
	target0 = (e0 & ~LAB_SIO_KBD_WAKE) |
		(restore ? state->e0 & LAB_SIO_KBD_WAKE : 0);
	target6 = (e6 & ~LAB_SIO_SAVED_OFF) |
		(restore ? state->e6 & LAB_SIO_SAVED_OFF : LAB_SIO_SAVED_OFF);
	if (target0 != e0)
		pnp_write_config(dev, 0xe0, target0);
	/* E6[5] is a self-clearing CASEOPEN0 acknowledge; never set it. */
	if ((target6 ^ e6) & LAB_SIO_SAVED_OFF)
		pnp_write_config(dev, 0xe6, target6 & ~LAB_SIO_CASEOPEN_CLR);
	e0 = pnp_read_config(dev, 0xe0);
	e6 = pnp_read_config(dev, 0xe6);
	ok = e0 == target0 && e6 != UINT8_MAX &&
	     !((e6 ^ target6) & ~(LAB_SIO_CASEOPEN_CLR | (1 << 6)));
	printk(BIOS_INFO, "LAB S5 SIO %s E0=%02x E6=%02x verified=%u\n",
	       restore ? "restore" : "prepare", e0, e6, ok);
restore_selector:
	pnp_write_config(dev, 0x07, selector);
exit:
	nuvoton_pnp_exit_conf_state(dev);
	return ok;
}

/* 330788-003 sections 10.1.49-51 and 12.9.1: preserve reset evidence. */
static bool lab_pm_policy(void)
{
	const pci_devfn_t lpc = PCI_DEV(0, 31, 0);
	const uint32_t saved = inl(PCI_IO_CONFIG_INDEX);
	const uintptr_t rcba = CONFIG_FIXED_RCBA_MMIO_BASE;
	uint32_t cfg, prsts, pmsts;
	uint16_t pmcon1, pmcon3;
	bool ready = false;

	if (pci_io_read_config32(lpc, 0) != 0x8d448086 ||
	    pci_io_read_config32(lpc, 0xf0) != (rcba | 1))
		goto out;

	pmcon1 = pci_io_read_config16(lpc, 0xa0);
	pmcon3 = pci_io_read_config16(lpc, 0xa4);
	printk(BIOS_INFO, "LAB PMCON1=%04x PMCON2=%04x PMCON3=%04x LOCK=%02x\n",
	       pmcon1, pci_io_read_config16(lpc, 0xa2),
	       pmcon3, pci_io_read_config8(lpc, 0xa6));
	prsts = read32((void *)(rcba + 0x3310));
	cfg = read32((void *)(rcba + 0x3318));
	pmsts = read32((void *)(rcba + 0x331c));
	printk(BIOS_INFO, "LAB PRSTS=%08x PM_CFG=%08x PCH_PM_STS=%08x\n",
	       prsts, cfg, pmsts);
	if (pmcon1 == UINT16_MAX || prsts == UINT32_MAX || cfg == UINT32_MAX ||
	    pmsts == UINT32_MAX)
		goto out;

	/*
	 * Intel 330788-003 sections 10.1.50 and 12.9.1.3: AG3_LS_EN
	 * only selects last-state recovery when AFTERG3_EN is clear.
	 * This is the PCH policy after AC returns, not S5 or CF9.
	 */
	if (pmcon3 != UINT16_MAX) {
		const bool stay_sx = pmcon3 & BIT(0);
		const bool last_state = cfg & BIT(20);

		printk(BIOS_INFO,
		       "LAB G3 PCH AFTERG3_EN=%u AG3_LS_EN=%u PWR_FLR=%u policy=%s\n",
		       stay_sx, last_state, !!(pmcon3 & BIT(1)),
		       stay_sx ? "stay-sx" : last_state ? "last-state" : "power-up");
	}

	/* Read-only evidence for the S5 transition. Do not initialize devices
	   merely because the vendor SMM sleep handler references them.
	   330788-003 sections 10.1.54-55, 10.1.61-62. */
	printk(BIOS_INFO, "LAB S5 DEEP_S5_POL=%08x DSX_CFG=%08x BUC=%02x FD=%08x\n",
	       read32((void *)(rcba + 0x3330)), read32((void *)(rcba + 0x3334)),
	       read8((void *)(rcba + 0x3414)), read32((void *)(rcba + 0x3418)));
	printk(BIOS_INFO, "LAB S5 PCI LAN=%08x EHCI1=%08x EHCI2=%08x SMB=%08x ME=%08x\n",
	       pci_io_read_config32(PCI_DEV(0, 25, 0), 0),
	       pci_io_read_config32(PCI_DEV(0, 29, 0), 0),
	       pci_io_read_config32(PCI_DEV(0, 26, 0), 0),
	       pci_io_read_config32(PCI_DEV(0, 31, 3), 0),
	       pci_io_read_config32(PCI_DEV(0, 22, 0), 0));
	lab_s5_device_report();
	lab_sio_s5_access(NULL, false, false);
	ready = (cfg & (7u << 24)) == (5u << 24) && (pmcon1 & (1 << 11));
out:
	outl(saved, PCI_IO_CONFIG_INDEX);
	return ready;
}

static bool lab_pm_snapshot(void)
{
	const pci_devfn_t lpc = PCI_DEV(0, 31, 0);
	const uint32_t saved = inl(PCI_IO_CONFIG_INDEX);
	uint32_t pmbase, gpiobase;
	uint8_t acpi;
	bool ready = false;

	if (pci_io_read_config32(lpc, 0) != 0x8d448086)
		goto out;

	pmbase = pci_io_read_config32(lpc, 0x40);
	acpi = pci_io_read_config8(lpc, 0x44);
	gpiobase = pci_io_read_config32(lpc, 0x48);
	printk(BIOS_INFO, "LAB PM PMBASE=%08x ACPI_CNTL=%02x GPIOBASE=%08x\n",
	       pmbase, acpi, gpiobase);
	if (pmbase != (LAB_PMBASE | 1) || acpi != 0x80)
		goto out;

	uint32_t t0 = inl(LAB_PMBASE + 8);
	udelay(100);
	uint32_t t1 = inl(LAB_PMBASE + 8);
	uint16_t sts = inw(LAB_PMBASE);
	uint16_t en = inw(LAB_PMBASE + 2);
	uint32_t cnt = inl(LAB_PMBASE + 4);
	uint32_t smi = inl(LAB_PMBASE + 0x30);

	printk(BIOS_INFO, "LAB PM STS=%04x EN=%04x CNT=%08x SMI_EN=%08x TMR=%08x/%08x\n",
	       sts, en, cnt, smi, t0, t1);
	printk(BIOS_INFO, "LAB GPE0_STS=%08x/%08x GPE0_EN=%08x/%08x SMI_STS=%08x\n",
	       inl(LAB_PMBASE + 0x20), inl(LAB_PMBASE + 0x24),
	       inl(LAB_PMBASE + 0x28), inl(LAB_PMBASE + 0x2c),
	       inl(LAB_PMBASE + 0x34));
	ready = sts != UINT16_MAX && en != UINT16_MAX && cnt != UINT32_MAX &&
		smi != UINT32_MAX && t0 != UINT32_MAX && t1 != UINT32_MAX &&
		((t1 - t0) & 0xffffff) != 0;
out:
	outl(saved, PCI_IO_CONFIG_INDEX);
	return ready;
}

/* C610/X99 PCH 330788-003, section 12.9.1.1: debounced PWRBTN# level. */
static bool lab_button_released(void)
{
	const uint32_t saved = inl(PCI_IO_CONFIG_INDEX);
	uint16_t value = pci_io_read_config16(PCI_DEV(0, 31, 0), 0xa0);

	outl(saved, PCI_IO_CONFIG_INDEX);
	return value != UINT16_MAX && (value & (1 << 9));
}

/* Require a continuous released interval; do not enter S5 on a held button.
 * A prolonged hold remains the PCH's hardware override, not a software request.
 */
static bool lab_wait_button_release(void)
{
	unsigned int stable = 0;

	for (unsigned int i = 0; i < 300; i++) {
		if (lab_button_released()) {
			if (++stable == 5)
				return true;
		} else {
			stable = 0;
		}
		udelay(10000);
	}
	return false;
}

/* Start a fresh observation interval after recording the prior status.
 * Acknowledge only recorded reset/power-sequence flags and WAK_STS;
 * preserve thermal trip evidence and all power-policy settings.
 */
static bool lab_clear_transition_status(void)
{
	const pci_devfn_t lpc = PCI_DEV(0, 31, 0);
	const uint32_t saved = inl(PCI_IO_CONFIG_INDEX);
	/* GEN_PMCON_2: SRS, SLP_S4 width violation, SYS/PCH_PWROK failures.
	   Preserve CTS (W1C bit 3) and every ordinary configuration field.
	   GEN_PMCON_3: SUS_PWR_FLR, GEN_RST_STS and PWR_FLR (all W1C).
	   The caller has already logged the old status and qualified PM decode.
	   This baseline is only established on an explicit S5 experiment. */
	const uint16_t flags2 = 0x0017;
	const uint16_t flags3 = 0x4202;
	uint16_t before2 = pci_io_read_config16(lpc, 0xa2);
	uint16_t before3 = pci_io_read_config16(lpc, 0xa4);
	uint16_t after2, after3, status;

	if (before2 == UINT16_MAX || before3 == UINT16_MAX) {
		outl(saved, PCI_IO_CONFIG_INDEX);
		return false;
	}
	printk(BIOS_INFO, "LAB S5 baseline old PMCON2=%04x PMCON3=%04x\n",
	       before2, before3);
	uart_tx_flush(CONFIG_UART_FOR_CONSOLE);
	if (before2 & flags2)
		pci_io_write_config16(lpc, 0xa2, before2 & ~(1 << 3));
	if (before3 & flags3)
		pci_io_write_config16(lpc, 0xa4, before3);
	after2 = pci_io_read_config16(lpc, 0xa2);
	after3 = pci_io_read_config16(lpc, 0xa4);
	outl(saved, PCI_IO_CONFIG_INDEX);
	outw(1 << 15, LAB_PMBASE);
	status = inw(LAB_PMBASE);
	printk(BIOS_INFO, "LAB PM fresh baseline PMCON2=%04x PMCON3=%04x STS=%04x\n",
	       after2, after3, status);
	return after2 != UINT16_MAX && after3 != UINT16_MAX &&
	       status != UINT16_MAX &&
	       !(after2 & flags2) && !(after3 & flags3) &&
	       !(status & (1 << 15)) &&
	       !((before2 ^ after2) & 0x3880) &&
	       !((before3 ^ after3) & ~flags3);
}

/* Request S5 only from a qualified, quiescent pre-memory environment.
 * The direct variant eliminates the station's PWRBTN# pulse from the test.
 * PCIEXPWAK_DIS is an independent diagnostic option, not a platform policy.
 */
static void lab_request_s5(bool disable_pcie_wake, bool prepare_sio)
{
	struct lab_sio_s5_state sio = { 0 };
	bool sleep_type_staged = false;
	const uint32_t cnt = inl(LAB_PMBASE + 4);
	uint16_t en = inw(LAB_PMBASE + 2);
	uint32_t smi = inl(LAB_PMBASE + 0x30);

	if (cnt == UINT32_MAX || en == UINT16_MAX || smi == UINT32_MAX ||
	    (cnt & 1) || (en & ~(1 << 14)) || (smi & 0x11) ||
	    inl(LAB_PMBASE + 0x28) != 0 || inl(LAB_PMBASE + 0x2c) != 0 ||
	    !lab_wait_button_release()) {
		printk(BIOS_INFO, "LAB PM S5 preconditions not qualified\n");
		return;
	}

	lab_pm_policy();
	lab_pm_snapshot();
	/* Clear only recorded stale button/override events. */
	outw(PWRBTN_STS | (1 << 11), LAB_PMBASE);
	if (!lab_clear_transition_status() || !lab_button_released() ||
	    (inw(LAB_PMBASE) & (PWRBTN_STS | (1 << 11))))
		goto abort;

	if (disable_pcie_wake) {
		outw(en | (1 << 14), LAB_PMBASE + 2);
		if (inw(LAB_PMBASE + 2) != (en | (1 << 14)))
			goto abort;
	}
	printk(BIOS_INFO, "LAB PM PCIEXPWAK_DIS=%u\n",
	       !!(inw(LAB_PMBASE + 2) & (1 << 14)));

	/* PM1_CNT has only BM_RLD and SCI_EN as ordinary low R/W bits.
	 * SCI_EN is qualified zero; do not copy reserved or write-only bits.
	 */
	sleep_type_staged = true;
	outl((cnt & BM_RLD) | (SLP_TYP_S5 << SLP_TYP_SHIFT), LAB_PMBASE + 4);
	if ((inl(LAB_PMBASE + 4) & SLP_TYP) != (SLP_TYP_S5 << SLP_TYP_SHIFT))
		goto abort;

	if (prepare_sio && !lab_sio_s5_access(&sio, true, false))
		goto abort;
	printk(BIOS_INFO, "LAB PM requesting S5 (PCIe mask test=%u SIO test=%u)\n",
	       disable_pcie_wake, prepare_sio);
	uart_tx_flush(CONFIG_UART_FOR_CONSOLE);
	if (!lab_button_released() || (inw(LAB_PMBASE) & PWRBTN_STS))
		goto abort;
	/* Use the common Intel ACPI shutdown entry after qualifying PMBASE.
	 * Early poweroff is a lab test, not the normal SMM/OS sleep path.
	 */
	if (lpc_get_pmbase() != LAB_PMBASE)
		goto abort;
	poweroff();
	udelay(500000);
	printk(BIOS_INFO, "LAB PM S5 returned to CPU; shutdown unconfirmed\n");
abort:
	if (sleep_type_staged) {
		const uint32_t mask = SLP_TYP | BM_RLD | SCI_EN;

		/* Do not leave an S5 selector after a failed experiment. */
		outl(cnt & mask, LAB_PMBASE + 4);
		if ((inl(LAB_PMBASE + 4) & mask) != (cnt & mask))
			printk(BIOS_ERR, "LAB S5 PM1_CNT restore unconfirmed\n");
	}
	if (sio.valid && !lab_sio_s5_access(&sio, false, true))
		printk(BIOS_ERR, "LAB S5 SIO restore unconfirmed\n");
	if (disable_pcie_wake) {
		outw(en, LAB_PMBASE + 2);
		printk(BIOS_INFO, "LAB PM restored PM1_EN=%04x\n", inw(LAB_PMBASE + 2));
	}
	printk(BIOS_INFO, "LAB PM S5 test returned\n");
}

/* Explicit, bounded experiment only. Never arm on boot or on stale status. */
static void lab_power_button(void)
{
	if (!lab_pm_policy() || !lab_pm_snapshot()) {
		printk(BIOS_INFO, "LAB PM decoder/timer not qualified\n");
		return;
	}
	if ((inw(LAB_PMBASE + 2) & PWRBTN_STS) ||
	    (inl(LAB_PMBASE + 4) & 1) ||
	    (inl(LAB_PMBASE + 0x30) & 0x11)) {
		printk(BIOS_INFO, "LAB PM interrupt ownership not qualified\n");
		return;
	}
	if (!lab_wait_button_release()) {
		printk(BIOS_INFO, "LAB PM button not released before arm\n");
		return;
	}
	outw(PWRBTN_STS, LAB_PMBASE);
	if (inw(LAB_PMBASE) & PWRBTN_STS) {
		printk(BIOS_INFO, "LAB PM button event did not clear\n");
		return;
	}
	printk(BIOS_INFO, "LAB PM armed for next power-button press (30 seconds)\n");
	for (unsigned int i = 0; i < 3000; i++) {
		uint16_t status = inw(LAB_PMBASE);
		if (status == UINT16_MAX)
			break;
		if (status & PWRBTN_STS) {
			printk(BIOS_INFO, "LAB PM fresh PWRBTN_STS=%04x\n", status);
			lab_request_s5(false, false);
			return;
		}
		udelay(10000);
	}
	printk(BIOS_INFO, "LAB PM test ended without confirmed S5 request\n");
}

static void lab_direct_s5(bool disable_pcie_wake, bool prepare_sio)
{
	if (!lab_pm_policy() || !lab_pm_snapshot()) {
		printk(BIOS_INFO, "LAB PM decoder/timer not qualified\n");
		return;
	}
	printk(BIOS_INFO, "LAB PM direct UART test\n");
	lab_request_s5(disable_pcie_wake, prepare_sio);
}

/* Read-only request over the existing laboratory monitor. The ESP32
 * forwards the bytes unchanged. The request names a qualified controller
 * window, never an arbitrary physical address.
 */
static void lab_trace_read(const char args[HSWEP_TRACE_ARG_LEN])
{
	struct hswep_trace_request req;
	uint32_t values[HSWEP_TRACE_MAX_DWORDS];
	if (!hswep_trace_parse(args, &req)) {
		printk(BIOS_INFO, "TRACE ERR request\n");
		return;
	}
	int bus = hswep_uncore_bus();
	if (bus < 0) {
		printk(BIOS_INFO, "TRACE %04x ERR route\n", req.tag);
		return;
	}
	unsigned int dev = 20 + req.channel / 2;
	unsigned int fn = req.channel & 1;
	unsigned int phy_dev = req.channel < 2 ? 20 : 23;
	unsigned int phy_fn = 4 + 2 * fn;
	const struct hswep_training_windows w = {
		.global = hswep_imc0_config(),
		.ras = (void *)HSWEP_ECAM_FN(bus, 19, 1),
		.channel = (void *)HSWEP_ECAM_FN(bus, dev, fn),
		.aux = (void *)HSWEP_ECAM_FN(bus, dev, fn + 2),
		.group = {
			(void *)HSWEP_ECAM_FN(bus, phy_dev, phy_fn),
			(void *)HSWEP_ECAM_FN(bus, phy_dev, phy_fn + 1),
		},
	};
	if (!hswep_trace_read(&w, &req, values)) {
		printk(BIOS_INFO, "TRACE %04x ERR unavailable\n", req.tag);
		return;
	}
	printk(BIOS_INFO, "TRACE %04x BEGIN %u %u %03x %02x\n",
	       req.tag, req.channel, req.window, req.offset, req.count);
	for (unsigned int i = 0; i < req.count; i++)
		printk(BIOS_INFO, "TRACE %04x %03x=%08x\n", req.tag,
		       req.offset + 4 * i, values[i]);
	printk(BIOS_INFO, "TRACE %04x END %u\n", req.tag, req.count);
}

/* An optional one-boot plan is accepted before touching the IMC. The plan
 * remains in CAR until the diagnostic monitor returns. Captures never wait
 * for the host, especially while periodic refresh is suspended.
 */
static struct hswep_trace_plan boot_trace;

#if CONFIG(X99Z_V500_EARLY_DIAG_MENU)
static bool early_diag_requested;
static bool early_diag_extended_window;
#define EARLY_DIAG_WINDOW_MS CONFIG_X99Z_V500_EARLY_DIAG_WINDOW_MS

bool mainboard_early_diag_requested(void)
{
	return early_diag_requested;
}

bool mainboard_early_diag_extended_window(void)
{
	return early_diag_extended_window;
}
#else
#define EARLY_DIAG_WINDOW_MS HSWEP_DIAG_DEFAULT_WINDOW_MS
#endif

static void early_diag_rx_report(enum hswep_early_diag_rx_end end,
				 const struct hswep_early_diag_rx_info *info)
{
	printk(BIOS_INFO, "EARLY DIAG RX result=%s bytes=%u lsr-errors=%02x "
	       "prefix=%u/5 diag-selector=%u\n",
	       hswep_early_diag_rx_end_name(end), info->bytes, info->lsr_errors,
	       info->prefix_max, info->diag_selector);
}

struct hswep_trace_plan *mainboard_trace_prepare(void)
{
	static const char prefix[] = "!DRS:";
	bool debug = false;
	bool diagnostic = false;
	const uintptr_t base = uart_platform_base(CONFIG_UART_FOR_CONSOLE);
	char args[HSWEP_TRACE_PLAN_MAX_LEN];
	unsigned int pos = 0, len = 0;
	struct stopwatch sw;
	struct hswep_early_diag_rx_info rx = { 0 };
	enum hswep_early_diag_rx_end end = HSWEP_DIAG_RX_TIMEOUT;

	boot_trace.count = 0;
	if (!base || !CONFIG(HAVE_MONOTONIC_TIMER)) {
		if (CONFIG(X99Z_V500_EARLY_DIAG_RX_TRACE))
			early_diag_rx_report(base ? HSWEP_DIAG_RX_TIMER_UNAVAILABLE :
					     HSWEP_DIAG_RX_UART_UNAVAILABLE, &rx);
		return &boot_trace;
	}
#if CONFIG(X99Z_V500_EARLY_DIAG_BOOT_TO_MENU)
	if (inb(base + UART8250_LSR) == 0xff) {
		printk(BIOS_INFO, "EARLY DIAG bench profile: no console, normal boot\n");
		return &boot_trace;
	}
	early_diag_requested = true;
	printk(BIOS_INFO, "EARLY DIAG bench profile: entering before SPD\n");
	return &boot_trace;
#endif
	printk(BIOS_INFO, "TRACE READY %u\n", HSWEP_TRACE_PLAN_MAX);
#if CONFIG(X99Z_V500_EARLY_DIAG_MENU)
	if (EARLY_DIAG_WINDOW_MS > HSWEP_DIAG_DEFAULT_WINDOW_MS) {
		early_diag_extended_window = true;
		printk(BIOS_INFO, "EARLY DIAG READY: !DRS:diag followed by LF; window-ms=%u\n",
		       EARLY_DIAG_WINDOW_MS);
	} else {
		printk(BIOS_INFO, "EARLY DIAG READY: !DRS:diag followed by LF\n");
	}
#endif
	stopwatch_init_msecs_expire(&sw, EARLY_DIAG_WINDOW_MS);
	while (!stopwatch_expired(&sw)) {
		uint8_t status = inb(base + 5);
		if (status == 0xff) {
			end = HSWEP_DIAG_RX_UART_UNAVAILABLE;
			break;
		}
		if (CONFIG(X99Z_V500_EARLY_DIAG_RX_TRACE) && (status & 0x1f))
			hswep_early_diag_rx_sample(&rx, status);
		if (status & 0x1e) {
			if (status & 1)
				(void)inb(base);
			pos = len = 0;
			continue;
		}
		if (!(status & 1)) {
			udelay(10);
			continue;
		}
		uint8_t c = inb(base);
		if (c == '!') {
			pos = 1;
			len = 0;
			if (CONFIG(X99Z_V500_EARLY_DIAG_RX_TRACE))
				hswep_early_diag_rx_prefix(&rx, pos);
			continue;
		}
		if (pos < sizeof(prefix) - 1) {
			pos = c == prefix[pos] ? pos + 1 : 0;
			if (CONFIG(X99Z_V500_EARLY_DIAG_RX_TRACE))
				hswep_early_diag_rx_prefix(&rx, pos);
			continue;
		}
		if (pos == sizeof(prefix) - 1) {
			debug = c == 'x';
			diagnostic = CONFIG(X99Z_V500_EARLY_DIAG_MENU) && c == 'd';
			if (CONFIG(X99Z_V500_EARLY_DIAG_RX_TRACE))
				rx.diag_selector |= diagnostic;
			pos = debug || diagnostic || c == 'a' ? pos + 1 : 0;
			continue;
		}
		if (c == '\n') {
#if CONFIG(X99Z_V500_EARLY_DIAG_MENU)
			if (diagnostic) {
				if (hswep_early_diag_entry_suffix(args, len)) {
					early_diag_requested = true;
					end = HSWEP_DIAG_RX_ACCEPTED;
					if (early_diag_extended_window)
						printk(BIOS_INFO, "EARLY DIAG ENTRY: accepted source=uart\n");
					break;
				}
				printk(BIOS_INFO, "EARLY DIAG ERR entry token\n");
				pos = len = 0;
				continue;
			}
#endif
			if (debug && training_debug_parse(args, len)) {
				end = HSWEP_DIAG_RX_OTHER_REQUEST;
				printk(BIOS_INFO, "DBG ARMED\n");
				break;
			}
			if (!debug && hswep_trace_plan_parse(args, len, &boot_trace)) {
				end = HSWEP_DIAG_RX_OTHER_REQUEST;
				printk(BIOS_INFO, "TRACE ARMED %u\n", boot_trace.count);
				break;
			}
			printk(BIOS_INFO, "TRACE ERR plan\n");
			pos = len = 0;
			continue;
		}
		if (len == sizeof(args)) {
			pos = len = 0;
			continue;
		}
		args[len++] = c;
	}
	if (CONFIG(X99Z_V500_EARLY_DIAG_RX_TRACE))
		early_diag_rx_report(end, &rx);
	return &boot_trace;
}

static void lab_trace_capture_report(void)
{
	printk(BIOS_INFO, "TRACE CAPTURE BEGIN %u\n", boot_trace.count);
	for (unsigned int i = 0; i < boot_trace.count; i++) {
		const struct hswep_trace_item *item = &boot_trace.items[i];
		const struct hswep_trace_request *r = &item->request;
		printk(BIOS_INFO, "TRACE CAPTURE %04x %u %u %u %03x %02x %u",
		       r->tag, item->stage, r->channel, r->window, r->offset, r->count,
		       item->status);
		if (item->status == HSWEP_TRACE_OK)
			for (unsigned int n = 0; n < r->count; n++)
				printk(BIOS_INFO, " %08x", item->values[n]);
		printk(BIOS_INFO, "\n");
	}
	printk(BIOS_INFO, "TRACE CAPTURE END %u\n", boot_trace.count);
}

#if CONFIG(X99Z_V500_SPPR_LAB)
static void lab_sppr_preview(const char *args, unsigned int count)
{
	struct hswep_sppr_request request;

	if (!hswep_sppr_lab_parse(args, count, &request)) {
		printk(BIOS_INFO, "SPPR1 ERR expected Pcsrbbrrrrdd (11 hex digits)\n");
		return;
	}

	/* Do not provide transport, timing or physical-route evidence. This
	 * monitor command can only show a plan from the cached SPD inventory. */
	const struct hswep_sppr_lab_report report =
		hswep_sppr_lab_run(hswep_spd_inventory(), &request, NULL, NULL, NULL);

	printk(BIOS_INFO, "SPPR1 CH%u slot=%u rank=%u BG=%u BA=%u row=%04x device=%u status=%s\n",
	       request.address.channel, request.address.slot, request.address.dimm_rank,
	       request.address.bank_group, request.address.bank, request.address.row,
	       request.device, hswep_sppr_lab_outcome_name(report.outcome));
	printk(BIOS_INFO, "SPPR1 planned=%06x attempted=%06x confirmed=%06x admission=%02x "
	       "ACT=unverified ECC-DQ=unverified native-transport=absent timing=unqualified\n",
	       report.planned, report.attempted, report.confirmed, report.admission_blockers);
	printk(BIOS_INFO, "SPPR1 planned order:");
	for (enum hswep_sppr_step step = SPPR_CLAIM; step <= SPPR_RELEASE; step++)
		printk(BIOS_INFO, " %s", hswep_sppr_step_name(step));
	printk(BIOS_INFO, "\n");
}

#if CONFIG(X99Z_V500_EARLY_DIAG_MENU)
void mainboard_early_diag_sppr_preview(const char *args, unsigned int length)
{
	lab_sppr_preview(args, length);
}
#endif
#endif

void mainboard_romstage_entry(void)
{
	static const char prefix[] = "!DRS:";
	const uintptr_t base = uart_platform_base(CONFIG_UART_FOR_CONSOLE);
	unsigned int pos = 0, received = 0, errors = 0, rejected = 0;
	uint8_t command = 0;
	char args[SPD_FRAME_MAX];
	unsigned int arg_len = 0;
	bool scan_allowed;

	lab_capid_report();
	lab_report();
	scan_allowed = hswep_spd_inventory()->scan_complete;
	lab_channel_geometry_report();

	if (!base)
		return;
	printk(BIOS_INFO, "LAB ONLY: native full SPD diagnostic monitor ready\n");
	lab_post_route();
	printk(BIOS_INFO, "Send !DRS:p/i/s/r/m/b/o/w/n/R/F/8/9/c/j/e/k/l/v/g/u/a/N/T/V/Z/H/A/G/K/?/q or !DRS:tTAGCGOOONN followed by LF\n");
	lab_post_test(0x80, 0xa5);
	printk(BIOS_INFO, "TRACE AVAILABLE %u\n", boot_trace.count);
	for (;;) {
		uint8_t status = inb(base + 5);
		uint8_t ch;

		if (status == 0xff)
			return;
		if (status & 0x1e) {
			if (status & 1)
				(void)inb(base);
			errors++;
			pos = 0;
			udelay(100);
			continue;
		}
		if (!(status & 1)) {
			udelay(1);
			continue;
		}

		ch = inb(base);
		received++;
		/* Synchronize on the full prefix. Never log individual invalid bytes. */
		if (ch == '!') {
			pos = 1;
			arg_len = 0;
			continue;
		}
		if (pos < sizeof(prefix) - 1) {
			if (ch == prefix[pos])
				pos++;
			else {
				pos = 0;
				rejected++;
			}
			continue;
		}
		if (pos == sizeof(prefix) - 1) {
			if (ch != '?' && ch != 'p' && ch != 'i' && ch != 's' && ch != 'q' &&
			    ch != 'r' && ch != 'm' && ch != 'b' &&
			    ch != 'o' && ch != 'w' && ch != 'n' && ch != 'R' && ch != 'F' &&
			    ch != '8' && ch != '9' && ch != 't' && ch != 'c' && ch != 'd' &&
			    ch != 'j' && ch != 'e' && ch != 'k' && ch != 'l' && ch != 'v' &&
			    ch != 'g' && ch != 'u' && ch != 'a' &&
			    ch != 'A' && ch != 'H' && ch != 'G' && ch != 'K' &&
			    ch != 'N' && ch != 'T' && ch != 'V' && ch != 'Z' &&
			    !(CONFIG(X99Z_V500_SPPR_LAB) && ch == 'P')) {
				pos = 0;
				rejected++;
				continue;
			}
			command = ch;
			arg_len = 0;
			pos++;
			continue;
		}
		if ((command == 't' || command == 'd' || command == 'e' ||
		     command == 'l' || command == 'g' ||
		     (CONFIG(X99Z_V500_SPPR_LAB) && command == 'P')) && ch != '\n') {
			if (arg_len == (command == 't' ? HSWEP_TRACE_ARG_LEN : sizeof(args))) {
				pos = 0;
				rejected++;
			} else {
				args[arg_len++] = ch;
			}
			continue;
		}
		if (ch != '\n') {
			pos = 0;
			rejected++;
			continue;
		}
		pos = 0;

		switch (command) {
#if CONFIG(X99Z_V500_SPPR_LAB)
		case 'P':
			lab_sppr_preview(args, arg_len);
			break;
#endif
		case 'd': {
			struct hswep_smbus_io io;
			char reply[SPD_REPLY_SIZE];
			bool ready = scan_allowed && hswep_spd_service_io(&io);

			scan_allowed = spd_service(ready ? &io : NULL, args, arg_len,
						   reply, udelay);
			if (reply[0])
				printk(BIOS_INFO, "SPD1 %s\n", reply);
			break;
		}
		case 'a':
		case 'N':
		case 'A':
		case 'G':
		case 'K':
		case 'H':
		case 'T':
		case 'V':
		case 'Z':
			hswep_debug_map(command);
			break;
		case 'g':
			if (!training_debug_tx(args, arg_len))
				die("IOSAV write/read cleanup failed; reset required\n");
			break;
		case 'u':
			training_debug_tx_report();
			break;
		case 'l':
			if (!training_debug_level(args, arg_len))
				die("Write leveling cleanup failed; reset required\n");
			break;
		case 'v':
			training_debug_level_report();
			break;
		case 'e':
			if (!training_debug_eye(args, arg_len))
				die("MPR cleanup failed; reset required\n");
			break;
		case 'k':
			training_debug_eye_report();
			break;
		case 'j':
			training_debug_report();
			break;
		case 'c':
			lab_trace_capture_report();
			break;
		case 't':
			if (arg_len == HSWEP_TRACE_ARG_LEN)
				lab_trace_read(args);
			else
				printk(BIOS_INFO, "TRACE ERR length\n");
			break;
		case '?':
			if (CONFIG(X99Z_V500_SPPR_LAB))
				printk(BIOS_INFO, "LAB sPPR plan only: !DRS:Pcsrbbrrrrdd followed by LF\n");
			printk(BIOS_INFO, "LAB commands: !DRS:p ping; i IMC; a decoder status; N finish training; T CPU DRAM test; V three windows; Z row aliases; H sparse physical test; A full physical test; G initialize ECC and boot; K full test and boot; s SPD; d SPD service; r route; m PM; b arm button test; o direct S5; w direct S5 without PCIe wake; n S5 with SIO preparation; R board reset; F full reset; 8 POST80; 9 POST90; q halt (LF)\n");
			break;
		case 'p':
			printk(BIOS_INFO, "LAB PONG RX=%u ERR=%u REJECT=%u\n",
			       received, errors, rejected);
			break;
		case 'i':
			lab_gpio_report();
			lab_capid_report();
			lab_report();
			lab_channel_geometry_report();
			break;
		case 's':
			if (scan_allowed)
				scan_allowed = hswep_collect_spd();
			else
				printk(BIOS_INFO, "LAB scan disabled after uncertain transaction\n");
			break;
		case 'r':
			lab_post_route();
			break;
		case 'm':
			lab_pm_policy();
			lab_pm_snapshot();
			break;
		case 'b':
			lab_power_button();
			break;
		case 'o':
			lab_direct_s5(false, false);
			break;
		case 'w':
			lab_direct_s5(true, false);
			break;
		case 'n':
			lab_direct_s5(false, true);
			break;
		case 'R':
			printk(BIOS_INFO, "LAB common board_reset requested\n");
			uart_tx_flush(CONFIG_UART_FOR_CONSOLE);
			board_reset();
		case 'F':
			printk(BIOS_INFO, "LAB common full_reset requested\n");
			uart_tx_flush(CONFIG_UART_FOR_CONSOLE);
			full_reset();
		case '8':
			lab_post_test(0x80, 0xa5);
			break;
		case '9':
			lab_post_test(0x90, 0x5a);
			break;
		case 'q':
			return;
		}
	}
}
