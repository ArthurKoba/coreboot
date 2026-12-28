/* SPDX-License-Identifier: GPL-2.0-only */

#include <acpi/acpi.h>
#include <arch/io.h>
#include <arch/mmio.h>
#include <arch/pci_io_cfg.h>
#include <console/console.h>
#include <device/pci_ops.h>
#include <stdint.h>
#include <southbridge/intel/common/lpc_def.h>
#include <southbridge/intel/common/pmbase.h>
#include <southbridge/intel/common/pmutil.h>
#include <southbridge/intel/common/rcba.h>
#include <southbridge/intel/common/tco.h>

#include "lpc.h"
#include "pm.h"

#define PMCON2_DRAM_INIT	(1 << 7)
#define PMCON2_W1C		0x1f
#define PMCON1_PWRBTN_LVL	(1 << 9)
#define PMCON1_FIELD1	(1 << 11)
#define PMBASE_RTE	1
#define RCBA_PRSTS	0x3310
#define PRSTS_FIELD1	(1 << 4)
#define RCBA_PM_CFG	0x3318
#define PM_CFG_FIELD1_MASK	(7u << 24)
#define PM_CFG_FIELD1_VALUE	(5u << 24)
#define PM_TMR_MASK	0xffffff

_Static_assert(WELLSBURG_PMBASE >= 0x100 && WELLSBURG_PMBASE <= LPC_BASE_MASK &&
	       !(WELLSBURG_PMBASE & (LPC_IO_SIZE - 1)), "Invalid Wellsburg PMBASE");

_Static_assert(GPE0_STS == 0x20 && GPE0_EN == 0x28 &&
	       GPE0_EN + 2 * sizeof(uint32_t) <= LPC_IO_SIZE, "Invalid Wellsburg GPE0 range");

/*
 * Sample only after the PM I/O aperture, RCBA and PM timer are available.
 * RTC register C clears on read and is deliberately not sampled.
 * Take the register samples before UART output. GPE fields are high:low.
 */
static void wellsburg_log_early_wake(uint32_t pm_cfg)
{
	const uint16_t pm1_sts = inw(WELLSBURG_PMBASE + PM1_STS);
	const uint16_t pm1_en = inw(WELLSBURG_PMBASE + PM1_EN);
	const uint32_t pm1_cnt = inl(WELLSBURG_PMBASE + PM1_CNT);
	const uint32_t gpe_sts_lo = inl(WELLSBURG_PMBASE + GPE0_STS);
	const uint32_t gpe_sts_hi = inl(WELLSBURG_PMBASE + GPE0_STS + 4);
	const uint32_t gpe_en_lo = inl(WELLSBURG_PMBASE + GPE0_EN);
	const uint32_t gpe_en_hi = inl(WELLSBURG_PMBASE + GPE0_EN + 4);
	const uint16_t pmcon2 = pci_io_read_config16(LPC_DEV, D31F0_GEN_PMCON_2);
	const uint16_t pmcon3 = pci_io_read_config16(LPC_DEV, D31F0_GEN_PMCON_3);
	const uint32_t prsts = read32((void *)(uintptr_t)(CONFIG_FIXED_RCBA_MMIO_BASE + RCBA_PRSTS));

	printk(BIOS_INFO, "Wellsburg: early PM wake PMBASE=%04x PM1_STS=%04x PM1_EN=%04x "
	       "PM1_CNT=%08x GPE0_STS=%08x:%08x GPE0_EN=%08x:%08x GEN_PMCON_3=%04x PRSTS=%08x\n",
	       WELLSBURG_PMBASE, pm1_sts, pm1_en, pm1_cnt, gpe_sts_hi, gpe_sts_lo,
	       gpe_en_hi, gpe_en_lo, pmcon3, prsts);
	printk(BIOS_INFO, "Wellsburg: early PM context GEN_PMCON_2=%04x PM_CFG=%08x\n",
	       pmcon2, pm_cfg);
}

/*
 * C610/X99 PCH datasheet 330788-003, sections 12.1.13-14, 12.9.1.1
 * and 10.1.49-50. Keep the wake snapshot ahead of changes
 * to status and interrupt enables.
 */
bool wellsburg_init_pm(void)
{
	const uint32_t saved = inl(PCI_IO_CONFIG_INDEX);
	const uint32_t base = WELLSBURG_PMBASE | PMBASE_RTE;
	void *const pm_cfg = (void *)(uintptr_t)(CONFIG_FIXED_RCBA_MMIO_BASE + RCBA_PM_CFG);
	uint32_t pmbase, gpiobase, cfg;
	uint16_t pmcon1;
	uint8_t acpi;
	bool ready = false;

	if (pci_io_read_config32(LPC_DEV, 0) != LPC_ID ||
	    pci_io_read_config32(LPC_DEV, RCBA) != (CONFIG_FIXED_RCBA_MMIO_BASE | 1))
		goto out;

	pmbase = pci_io_read_config32(LPC_DEV, D31F0_PMBASE);
	acpi = pci_io_read_config8(LPC_DEV, ACPI_CNTL);
	gpiobase = pci_io_read_config32(LPC_DEV, GPIOBASE);
	/* Accept only the reset or board-qualified allocation. Never move an
	   enabled decoder or overwrite an unrelated SCI routing selection. */
	if ((pmbase != PMBASE_RTE && pmbase != base) ||
	    (acpi != 0 && acpi != ACPI_EN) ||
	    ((acpi & ACPI_EN) && pmbase != base) ||
	    gpiobase == UINT32_MAX || (gpiobase & LPC_BASE_MASK) == WELLSBURG_PMBASE)
		goto out;

	cfg = read32(pm_cfg);
	pmcon1 = pci_io_read_config16(LPC_DEV, D31F0_GEN_PMCON_1);
	if (cfg == UINT32_MAX || pmcon1 == UINT16_MAX)
		goto out;

	if (pmbase != base) {
		pci_io_write_config32(LPC_DEV, D31F0_PMBASE, base);
		if (pci_io_read_config32(LPC_DEV, D31F0_PMBASE) != base)
			goto out;
	}
	if (!(acpi & ACPI_EN)) {
		pci_io_write_config8(LPC_DEV, ACPI_CNTL, acpi | ACPI_EN);
		if (pci_io_read_config8(LPC_DEV, ACPI_CNTL) != ACPI_EN)
			goto out;
	}
	if ((cfg & PM_CFG_FIELD1_MASK) != PM_CFG_FIELD1_VALUE) {
		write32(pm_cfg, (cfg & ~PM_CFG_FIELD1_MASK) | PM_CFG_FIELD1_VALUE);
		cfg = read32(pm_cfg);
		if (cfg == UINT32_MAX ||
		    (cfg & PM_CFG_FIELD1_MASK) != PM_CFG_FIELD1_VALUE)
			goto out;
	}
	if (!(pmcon1 & PMCON1_FIELD1)) {
		pci_io_write_config16(LPC_DEV, D31F0_GEN_PMCON_1, pmcon1 | PMCON1_FIELD1);
		pmcon1 = pci_io_read_config16(LPC_DEV, D31F0_GEN_PMCON_1);
		if (pmcon1 == UINT16_MAX || !(pmcon1 & PMCON1_FIELD1))
			goto out;
	}

	ready = wellsburg_pm_timer_ready();
	if (!ready)
		goto out;
	if (CONFIG(WELLSBURG_PM_WAKE_TRACE))
		wellsburg_log_early_wake(cfg);

	/* The second TCO timeout can reset the system even before ramstage. */
	tco_halt_timer();
	if (read_pmbase16(PMBASE_TCO_OFFSET + TCO2_STS) & TCO2_STS_SECOND_TO)
		printk(BIOS_WARNING, "Wellsburg: TCO second timeout recorded\n");

	/* PM1_EN survives S5. Leave the button latched for polling until
	 * the permanent handler is installed. Respect an active SCI or SMI.
	 */
	const uint16_t en = read_pmbase16(PM1_EN);
	if ((en & PWRBTN_EN) && !(read_pmbase32(PM1_CNT) & SCI_EN) &&
	    !(read_pmbase32(SMI_EN) & GBL_SMI_EN))
		write_pmbase16(PM1_EN, en & ~PWRBTN_EN);

	/*
	 * As on Lynx Point, acknowledge PRSTS Field 1 after sampling wake
	 * status. Leaving it set across a reset causes immediate wake from
	 * soft-off on Wellsburg. Do not acknowledge other W1C sources.
	 */
	write32(DEFAULT_RCBA + RCBA_PRSTS, PRSTS_FIELD1);
out:
	outl(saved, PCI_IO_CONFIG_INDEX);
	return ready;
}

/* The payload uses this counter for delays, even with LAPIC interrupts.
   Bound the probe independently of the clock being tested. */
bool wellsburg_pm_timer_ready(void)
{
	if (pci_s_read_config8(LPC_DEV, ACPI_CNTL) != ACPI_EN ||
	    lpc_get_pmbase() != WELLSBURG_PMBASE)
		return false;

	const uint32_t start = read_pmbase32(PM1_TMR);
	if (start == UINT32_MAX)
		return false;
	for (unsigned int i = 0; i < 1024; i++) {
		uint32_t now = read_pmbase32(PM1_TMR);
		if (now == UINT32_MAX)
			return false;
		if ((now ^ start) & PM_TMR_MASK)
			return true;
	}
	return false;
}

/* GEN_PMCON_1 reflects the debounced active-low PWRBTN# pin. */
bool wellsburg_power_button_released(void)
{
	const uint16_t value = pci_s_read_config16(LPC_DEV, D31F0_GEN_PMCON_1);

	return value != UINT16_MAX && (value & PMCON1_PWRBTN_LVL);
}

/* C610/X99 PCH datasheet 12.9.1.2. DRAM_INIT survives PLTRST# until
 * software clears it or RSMRST# is asserted. Only touch the low byte.
 * Writing back the status bits would acknowledge unrelated events.
 */
bool wellsburg_arm_dram_reset(bool requested)
{
	const uint32_t saved = inl(PCI_IO_CONFIG_INDEX);
	const uint8_t old = pci_io_read_config8(LPC_DEV, D31F0_GEN_PMCON_2);
	const bool pending = old & PMCON2_DRAM_INIT;
	bool armed = false;

	if (old != UINT8_MAX && (pending || requested)) {
		uint8_t value = old & ~(PMCON2_W1C | PMCON2_DRAM_INIT);

		if (!pending)
			value |= PMCON2_DRAM_INIT;
		pci_io_write_config8(LPC_DEV, D31F0_GEN_PMCON_2, value);
		if (!pending) {
			uint8_t actual = pci_io_read_config8(LPC_DEV, D31F0_GEN_PMCON_2);
			armed = actual != UINT8_MAX && (actual & PMCON2_DRAM_INIT);
		}
	}
	outl(saved, PCI_IO_CONFIG_INDEX);
	return armed;
}
