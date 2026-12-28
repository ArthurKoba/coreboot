/* SPDX-License-Identifier: GPL-2.0-only */

#include <southbridge/intel/wellsburg/pm.h>
#include <tests/test.h>

#define LPC_DEV		PCI_DEV(0, 31, 0)
#define RCBA		0xfed1c000u
#define PRSTS_ADDR	(RCBA + 0x3310)
#define PM_CFG_ADDR	(RCBA + 0x3318)
#define SAVED_CF8	0x80028000u

enum pm_write {
	WRITE_PMBASE = 1,
	WRITE_ACPI,
	WRITE_PM_CFG,
	WRITE_PMCON1,
};

static struct {
	uint32_t id, rcba, pmbase, gpiobase, cfg, selector, timer;
	uint16_t pmcon1, tco1_cnt, tco2_sts, pm1_en;
	uint32_t pm1_cnt, smi_en;
	uint8_t acpi, pmcon2;
	bool dram_bit_locked, tco_status_read;
	unsigned int writes, timer_reads, restore, prsts_acks;
	enum pm_write locked, last_write;
	bool stalled, invalid_timer;
} hw;

static void reset_hw(void)
{
	hw = (typeof(hw)) {
		.id = 0x8d448086, .rcba = RCBA | 1,
		.pmbase = 1, .gpiobase = 1,
		.cfg = 0x008f0020, .pmcon1 = 0x0200,
		.selector = SAVED_CF8, .timer = 0x123456,
	};
}

static void record_write(enum pm_write reg)
{
	/* A failed readback must stop the sequence before further writes. */
	assert_true(hw.writes < 4);
	assert_true(reg > hw.last_write);
	assert_true(hw.locked == 0 || hw.last_write < hw.locked);
	hw.last_write = reg;
	hw.writes++;
}

uint32_t pci_io_read_config32(pci_devfn_t dev, uint16_t reg)
{
	assert_int_equal(dev, LPC_DEV);
	hw.selector = 0x8000f800 | reg;
	switch (reg) {
	case 0: return hw.id;
	case 0xf0: return hw.rcba;
	case 0x40: return hw.pmbase;
	case 0x48: return hw.gpiobase;
	default: fail_msg("Unexpected PCI read %x", reg);
	}
	return UINT32_MAX;
}

uint8_t pci_io_read_config8(pci_devfn_t dev, uint16_t reg)
{
	assert_int_equal(dev, LPC_DEV);
	if (reg == 0xa2) {
		hw.selector = 0x8000f8a0;
		return hw.pmcon2;
	}
	assert_int_equal(reg, 0x44);
	hw.selector = 0x8000f844;
	return hw.acpi;
}

uint16_t pci_io_read_config16(pci_devfn_t dev, uint16_t reg)
{
	assert_int_equal(dev, LPC_DEV);
	hw.selector = 0x8000f800 | reg;
	if (reg == 0x40)
		return hw.pmbase;
	assert_int_equal(reg, 0xa0);
	return hw.pmcon1;
}

void pci_io_write_config32(pci_devfn_t dev, uint16_t reg, uint32_t value)
{
	assert_int_equal(dev, LPC_DEV);
	assert_int_equal(reg, 0x40);
	assert_int_equal(value, 0x401);
	assert_int_equal(hw.acpi, 0);
	record_write(WRITE_PMBASE);
	if (hw.locked != WRITE_PMBASE)
		hw.pmbase = value;
}

void pci_io_write_config8(pci_devfn_t dev, uint16_t reg, uint8_t value)
{
	assert_int_equal(dev, LPC_DEV);
	if (reg == 0xa2) {
		assert_int_equal(value & 0x1f, 0);
		assert_int_equal(value & 0x60, hw.pmcon2 & 0x60);
		if (!hw.dram_bit_locked)
			hw.pmcon2 = (hw.pmcon2 & 0x1f) | value;
		hw.writes++;
		return;
	}
	assert_int_equal(reg, 0x44);
	assert_int_equal(value, 0x80);
	assert_int_equal(hw.pmbase, 0x401);
	record_write(WRITE_ACPI);
	if (hw.locked != WRITE_ACPI)
		hw.acpi = value;
}

void pci_io_write_config16(pci_devfn_t dev, uint16_t reg, uint16_t value)
{
	assert_int_equal(dev, LPC_DEV);
	assert_int_equal(reg, 0xa0);
	assert_int_equal(value, hw.pmcon1 | (1 << 11));
	assert_int_equal(hw.cfg & 0x07000000, 0x05000000);
	record_write(WRITE_PMCON1);
	if (hw.locked != WRITE_PMCON1)
		hw.pmcon1 = value;
}

uint32_t read32(const volatile void *addr)
{
	assert_int_equal((uintptr_t)addr, PM_CFG_ADDR);
	assert_int_equal(hw.rcba, RCBA | 1);
	return hw.cfg;
}

void write32(volatile void *addr, uint32_t value)
{
	if ((uintptr_t)addr == PRSTS_ADDR) {
		assert_int_equal(hw.rcba, RCBA | 1);
		assert_int_equal(value, 1 << 4);
		assert_true(hw.timer_reads >= 2 && !hw.stalled && !hw.invalid_timer);
		hw.prsts_acks++;
		return;
	}
	assert_int_equal((uintptr_t)addr, PM_CFG_ADDR);
	assert_int_equal(hw.acpi, 0x80);
	assert_int_equal(value, (hw.cfg & ~0x07000000u) | 0x05000000u);
	record_write(WRITE_PM_CFG);
	if (hw.locked != WRITE_PM_CFG)
		hw.cfg = value;
}

uint16_t inw(uint16_t port)
{
	if (port == 0x402)
		return hw.pm1_en;
	if (port == 0x466) {
		assert_true(hw.tco1_cnt & (1 << 11));
		hw.tco_status_read = true;
		return hw.tco2_sts;
	}
	assert_int_equal(port, 0x468);
	assert_int_equal(hw.pmbase, 0x401);
	assert_int_equal(hw.acpi, 0x80);
	assert_true(hw.timer_reads >= 2 && !hw.stalled && !hw.invalid_timer);
	return hw.tco1_cnt;
}

void outw(uint16_t value, uint16_t port)
{
	if (port == 0x402) {
		assert_int_equal(value, hw.pm1_en & ~0x100);
		hw.pm1_en = value;
		return;
	}
	assert_int_equal(port, 0x468);
	assert_int_equal(value, hw.tco1_cnt | (1 << 11));
	hw.tco1_cnt = value;
}

uint32_t inl(uint16_t port)
{
	if (port == PCI_IO_CONFIG_INDEX)
		return hw.selector;
	if (port == 0x404)
		return hw.pm1_cnt;
	if (port == 0x430)
		return hw.smi_en;
	assert_int_equal(port, 0x408);
	assert_int_equal(hw.pmbase, 0x401);
	assert_int_equal(hw.acpi, 0x80);
	assert_int_equal(hw.cfg & 0x07000000, 0x05000000);
	assert_true(hw.pmcon1 & (1 << 11));
	hw.timer_reads++;
	if (hw.invalid_timer)
		return UINT32_MAX;
	if (!hw.stalled)
		hw.timer = (hw.timer + 1) & 0xffffff;
	return hw.timer;
}

void outl(uint32_t value, uint16_t port)
{
	assert_int_equal(port, PCI_IO_CONFIG_INDEX);
	assert_int_equal(value, SAVED_CF8);
	hw.selector = value;
	hw.restore++;
}

static void assert_selector_restored(void)
{
	assert_int_equal(hw.selector, SAVED_CF8);
	assert_int_equal(hw.restore, 1);
}

static void test_cold(void **unused)
{
	reset_hw();
	assert_true(wellsburg_init_pm());
	assert_int_equal(hw.writes, 4);
	assert_int_equal(hw.tco1_cnt, 0x0800);
	assert_int_equal(hw.prsts_acks, 1);
	assert_int_equal(hw.pmbase, 0x401);
	assert_int_equal(hw.acpi, 0x80);
	assert_int_equal(hw.cfg, 0x058f0020);
	assert_int_equal(hw.pmcon1, 0x0a00);
	assert_int_equal(hw.timer_reads, 2);
	assert_selector_restored();
}

static void test_watchdog_reset(void **unused)
{
	reset_hw();
	hw.tco2_sts = 0x0003;
	assert_true(wellsburg_init_pm());
	assert_true(hw.tco_status_read);
	/* Preserve SECOND_TO and the unrelated intrusion bit until ramstage. */
	assert_int_equal(hw.tco2_sts, 0x0003);
	assert_selector_restored();
}

static void test_existing(void **unused)
{
	reset_hw();
	hw.pmbase = 0x401;
	hw.acpi = 0x80;
	hw.cfg = 0x05bf0310;
	hw.pmcon1 = 0x4a23;
	hw.timer = 0xfffffe;
	hw.tco1_cnt = 0x0200;
	assert_true(wellsburg_init_pm());
	assert_int_equal(hw.writes, 0);
	assert_int_equal(hw.timer, 0);
	assert_int_equal(hw.tco1_cnt, 0x0a00);
	assert_int_equal(hw.prsts_acks, 1);
	assert_int_equal(hw.cfg, 0x05bf0310);
	assert_int_equal(hw.pmcon1, 0x4a23);
	assert_selector_restored();
}

static void test_button_after_s5(void **unused)
{
	reset_hw();
	hw.pm1_en = 0x4100;
	hw.pm1_cnt = 0x1c00;
	assert_true(wellsburg_init_pm());
	assert_int_equal(hw.pm1_en, 0x4000);

	reset_hw();
	hw.pm1_en = 0x0100;
	hw.pm1_cnt = 1;
	assert_true(wellsburg_init_pm());
	assert_int_equal(hw.pm1_en, 0x0100);

	reset_hw();
	hw.pm1_en = 0x0100;
	hw.smi_en = 0x23;
	assert_true(wellsburg_init_pm());
	assert_int_equal(hw.pm1_en, 0x0100);
}

static void test_partial(void **unused)
{
	reset_hw();
	hw.pmbase = 0x401;
	hw.acpi = 0x80;
	hw.pmcon1 = 0x4a23;
	assert_true(wellsburg_init_pm());
	assert_int_equal(hw.writes, 1);
	assert_int_equal(hw.last_write, WRITE_PM_CFG);
	assert_int_equal(hw.cfg, 0x058f0020);
	assert_int_equal(hw.pmcon1, 0x4a23);
	assert_selector_restored();

	reset_hw();
	hw.pmbase = 0x401;
	assert_true(wellsburg_init_pm());
	assert_int_equal(hw.writes, 3);
	assert_selector_restored();
}

static void assert_rejected(void)
{
	assert_false(wellsburg_init_pm());
	assert_int_equal(hw.writes, 0);
	assert_int_equal(hw.prsts_acks, 0);
	assert_int_equal(hw.timer_reads, 0);
	assert_selector_restored();
}

static void test_unqualified(void **unused)
{
	reset_hw(); hw.id = 0xffffffff; assert_rejected();
	reset_hw(); hw.rcba = 0; assert_rejected();
	reset_hw(); hw.pmbase = 0x601; assert_rejected();
	reset_hw(); hw.acpi = 0x80; assert_rejected();
	reset_hw(); hw.acpi = 0x01; assert_rejected();
	reset_hw(); hw.gpiobase = 0x401; assert_rejected();
	reset_hw(); hw.gpiobase = UINT32_MAX; assert_rejected();
	reset_hw(); hw.cfg = UINT32_MAX; assert_rejected();
	reset_hw(); hw.pmcon1 = UINT16_MAX; assert_rejected();
}

static void test_readback_failure(void **unused)
{
	for (enum pm_write reg = WRITE_PMBASE; reg <= WRITE_PMCON1; reg++) {
		reset_hw();
		hw.locked = reg;
		assert_false(wellsburg_init_pm());
		assert_int_equal(hw.writes, reg);
		assert_int_equal(hw.timer_reads, 0);
		assert_selector_restored();
	}
}

static void test_timer_failure(void **unused)
{
	reset_hw();
	hw.stalled = true;
	assert_false(wellsburg_init_pm());
	assert_int_equal(hw.timer_reads, 1025);
	assert_selector_restored();
	reset_hw();
	hw.invalid_timer = true;
	assert_false(wellsburg_init_pm());
	assert_int_equal(hw.timer_reads, 1);
	assert_selector_restored();
}

static void test_dram_clock_reset(void **unused)
{
	reset_hw();
	hw.pmcon2 = 0x3f;
	assert_false(wellsburg_arm_dram_reset(false));
	assert_int_equal(hw.writes, 0);
	assert_selector_restored();

	assert_true(wellsburg_arm_dram_reset(true));
	assert_int_equal(hw.pmcon2, 0xbf);
	assert_false(wellsburg_arm_dram_reset(true));
	assert_int_equal(hw.pmcon2, 0x3f);
	assert_true(wellsburg_arm_dram_reset(true));
	assert_false(wellsburg_arm_dram_reset(false));
	assert_int_equal(hw.pmcon2, 0x3f);
	assert_int_equal(hw.selector, SAVED_CF8);

	reset_hw();
	hw.dram_bit_locked = true;
	assert_false(wellsburg_arm_dram_reset(true));
	assert_int_equal(hw.pmcon2, 0);
	assert_int_equal(hw.writes, 1);
	hw.pmcon2 = UINT8_MAX;
	assert_false(wellsburg_arm_dram_reset(true));
	assert_int_equal(hw.writes, 1);
}

int main(void)
{
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(test_dram_clock_reset),
		cmocka_unit_test(test_cold),
		cmocka_unit_test(test_watchdog_reset),
		cmocka_unit_test(test_existing),
		cmocka_unit_test(test_button_after_s5),
		cmocka_unit_test(test_partial),
		cmocka_unit_test(test_unqualified),
		cmocka_unit_test(test_readback_failure),
		cmocka_unit_test(test_timer_failure),
	};

	return cb_run_group_tests(tests, NULL, NULL);
}
