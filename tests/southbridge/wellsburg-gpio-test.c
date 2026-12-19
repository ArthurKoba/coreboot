/* SPDX-License-Identifier: GPL-2.0-only */

#include <gpio.h>
#include <southbridge/intel/wellsburg/gpio.h>
#include <tests/test.h>

#define LPC_DEV	PCI_DEV(0, 31, 0)
#define BASE	0x500
#define CF8	0xcf8
#define SELECTOR	0x80028000u

static const struct pch_gpio_masked_bank policy[3] = {
	{ 0x067f69ff, 0x0008683d, 0x0000603d, 0x00080800 },
	{ 0x212bf0f6, 0x00285010, 0x00005000, 0x00080010 },
	{ 0x00000330, 0x00000300, 0x00000300, 0 },
};

static struct {
	uint32_t id, rcba, pm, base, cf8;
	uint8_t acpi, gc;
	uint32_t regs[32], latch[3];
	unsigned int config_writes, gpio_writes, restores;
	uint16_t fail_port;
	bool fail_base, fail_enable;
} hw;

static const unsigned int u[3] = {0, 0x30, 0x40};
static const unsigned int d[3] = {4, 0x34, 0x44};
static const unsigned int l[3] = {0xc, 0x38, 0x48};

static void reset_hw(void)
{
	hw = (typeof(hw)) {
		.id = 0x8d448086, .rcba = 0xfed1c001, .pm = 0x401,
		.base = 1, .acpi = 0x80, .cf8 = SELECTOR,
	};
	const uint32_t use[] = {0x9f7fb1ff, 0x23fff0ff, 0x330};
	const uint32_t dir[] = {0x88eb6eff, 0x1f57fff6, 0xff0};
	const uint32_t level[] = {0xaafe5f3f, 0xfffdafe1, 0xfcf};

	for (unsigned int i = 0; i < 3; i++) {
		hw.regs[u[i]/4] = use[i];
		hw.regs[d[i]/4] = dir[i];
		hw.regs[l[i]/4] = level[i];
		hw.latch[i] = level[i];
	}
	hw.regs[0x60/4] = 0x01000000;
}

uint32_t pci_io_read_config32(pci_devfn_t dev, uint16_t reg)
{
	assert_int_equal(dev, LPC_DEV);
	hw.cf8 = 0x8000f800 | reg;
	switch (reg) {
	case 0: return hw.id;
	case 0xf0: return hw.rcba;
	case 0x40: return hw.pm;
	case 0x48: return hw.base;
	default: fail_msg("Unexpected PCI read");
	}
	return UINT32_MAX;
}

uint16_t pci_io_read_config16(pci_devfn_t dev, uint16_t reg)
{
	assert_int_equal(dev, LPC_DEV);
	assert_int_equal(reg, 0x48);
	hw.cf8 = 0x8000f848;
	return hw.base;
}

uint8_t pci_io_read_config8(pci_devfn_t dev, uint16_t reg)
{
	assert_int_equal(dev, LPC_DEV);
	hw.cf8 = 0x8000f800 | (reg & ~3);
	switch (reg) {
	case 0x44: return hw.acpi;
	case 0x4c: return hw.gc;
	default: fail_msg("Unexpected PCI read");
	}
	return UINT8_MAX;
}

void pci_io_write_config32(pci_devfn_t dev, uint16_t reg, uint32_t value)
{
	assert_int_equal(dev, LPC_DEV);
	assert_int_equal(reg, 0x48);
	assert_int_equal(value, 0x501);
	assert_int_equal(hw.gc, 0);
	hw.config_writes++;
	if (!hw.fail_base)
		hw.base = value;
}

void pci_io_write_config8(pci_devfn_t dev, uint16_t reg, uint8_t value)
{
	assert_int_equal(dev, LPC_DEV);
	assert_int_equal(reg, 0x4c);
	assert_int_equal(value, 0x10);
	assert_int_equal(hw.base, 0x501);
	hw.config_writes++;
	if (!hw.fail_enable)
		hw.gc = value;
}

uint32_t inl(uint16_t port)
{
	if (port == CF8)
		return hw.cf8;
	assert_int_equal(hw.base, 0x501);
	assert_true(hw.gc & 0x10);
	assert_true(port >= BASE && port < BASE + 128 && !(port & 3));
	unsigned int off = port - BASE;
	for (unsigned int i = 0; i < 3; i++) {
		if (off == l[i]) {
			uint32_t outputs = hw.regs[u[i]/4] & ~hw.regs[d[i]/4];

			return (hw.regs[off/4] & ~outputs) | (hw.latch[i] & outputs);
		}
	}
	return hw.regs[off/4];
}

void outl(uint32_t value, uint16_t port)
{
	if (port == CF8) {
		assert_int_equal(value, SELECTOR);
		hw.cf8 = value;
		hw.restores++;
		return;
	}
	assert_int_equal(hw.base, 0x501);
	assert_int_equal(hw.gc, 0x10);
	hw.gpio_writes++;
	unsigned int off = port - BASE;
	for (unsigned int i = 0; i < 3; i++) {
		const uint32_t outputs = policy[i].gpio & ~policy[i].input;
		if (off == l[i]) {
			assert_int_equal(value & outputs, policy[i].high);
			if (port != hw.fail_port)
				hw.latch[i] = value;
			return;
		}
		if (off == u[i]) {
			if (hw.fail_port != BASE + l[i])
				assert_int_equal(hw.latch[i] & outputs, policy[i].high);
			assert_int_equal((value ^ hw.regs[off/4]) & ~policy[i].mux_mask, 0);
			if (port != hw.fail_port)
				hw.regs[off/4] = value;
			return;
		}
		if (off == d[i]) {
			assert_int_equal(hw.regs[u[i]/4] & policy[i].mux_mask, policy[i].gpio);
			assert_int_equal((value ^ hw.regs[off/4]) & ~policy[i].gpio, 0);
			if (port != hw.fail_port)
				hw.regs[off/4] = (hw.regs[off/4] & ~hw.regs[u[i]/4]) |
					(value & hw.regs[u[i]/4]);
			return;
		}
	}
	fail_msg("Unexpected GPIO write");
}

static void test_apply(void **unused)
{
	struct pch_gpio_bank_state state[3];

	reset_hw();
	assert_true(wellsburg_configure_gpio(policy));
	assert_int_equal(hw.config_writes, 2);
	assert_true(wellsburg_gpio_snapshot(state));
	for (unsigned int i = 0; i < 3; i++) {
		assert_int_equal(state[i].use & policy[i].mux_mask, policy[i].gpio);
		assert_int_equal(state[i].direction & policy[i].gpio, policy[i].input);
		assert_int_equal(state[i].level & (policy[i].gpio & ~policy[i].input), policy[i].high);
	}
	assert_int_equal(state[0].reset, 0x01000000);
	assert_int_equal(hw.cf8, SELECTOR);

	hw.config_writes = hw.gpio_writes = 0;
	assert_true(wellsburg_configure_gpio(policy));
	assert_int_equal(hw.config_writes, 0);
	assert_int_equal(hw.gpio_writes, 0);
	assert_int_equal(hw.restores, 3);
}

static void rejected(void)
{
	assert_false(wellsburg_configure_gpio(policy));
	assert_int_equal(hw.config_writes, 0);
	assert_int_equal(hw.gpio_writes, 0);
	assert_int_equal(hw.cf8, SELECTOR);
}

static void test_guards(void **unused)
{
	reset_hw(); hw.id = 0; rejected();
	reset_hw(); hw.rcba = 0; rejected();
	reset_hw(); hw.pm = 0x501; rejected();
	reset_hw(); hw.acpi = 0; rejected();
	reset_hw(); hw.base = 0x601; rejected();
	reset_hw(); hw.gc = 0x10; rejected();
	reset_hw(); hw.gc = 1; rejected();
	reset_hw(); hw.gc = 0x11; hw.base = 0x501; rejected();
}

static void test_common_pin_api(void **unused)
{
	reset_hw();
	assert_true(wellsburg_configure_gpio(policy));

	/* GPIO2: native/output -> GPIO input, preserving all other pins. */
	hw.regs[u[0] / 4] &= ~(1u << 2);
	hw.regs[d[0] / 4] &= ~(1u << 2);
	assert_true(gpio_is_native(2));
	gpio_input(2);
	assert_false(gpio_is_native(2));
	assert_true(hw.regs[d[0] / 4] & (1u << 2));

	/* GPIO11: input -> driven high. The common API must write the
	   value to the port, not the port number to the value. */
	hw.regs[d[0] / 4] |= 1u << 11;
	hw.latch[0] &= ~(1u << 11);
	gpio_output(11, 1);
	assert_false(hw.regs[d[0] / 4] & (1u << 11));
	assert_int_equal(gpio_get(11), 1);
}

static void test_invalid_map(void **unused)
{
	struct pch_gpio_masked_bank map[PCH_GPIO_BANKS];

	for (unsigned int i = 0; i < PCH_GPIO_BANKS; i++)
		map[i] = policy[i];
	reset_hw();
	map[2].mux_mask |= 1u << 12;
	assert_false(wellsburg_configure_gpio(map));
	assert_int_equal(hw.config_writes, 0);
	assert_int_equal(hw.gpio_writes, 0);
	assert_int_equal(hw.cf8, SELECTOR);
}

static void test_decode_failure(void **unused)
{
	reset_hw(); hw.fail_base = true;
	assert_false(wellsburg_configure_gpio(policy));
	assert_int_equal(hw.config_writes, 1);
	assert_int_equal(hw.gpio_writes, 0);
	reset_hw(); hw.fail_enable = true;
	assert_false(wellsburg_configure_gpio(policy));
	assert_int_equal(hw.config_writes, 2);
	assert_int_equal(hw.gpio_writes, 0);
}

static void test_readback_failure(void **unused)
{
	reset_hw(); hw.fail_port = 0x500;
	assert_false(wellsburg_configure_gpio(policy));
	assert_int_equal(hw.gpio_writes, 2);
	reset_hw(); hw.fail_port = 0x504;
	assert_false(wellsburg_configure_gpio(policy));
	assert_int_equal(hw.gpio_writes, 3);
	reset_hw(); hw.fail_port = 0x50c;
	/* Make the initial output latch differ even when the mux changes. */
	hw.latch[0] &= ~policy[0].high;
	/* The mock checks preload ordering only for successful level writes. */
	assert_false(wellsburg_configure_gpio(policy));
}

int main(void)
{
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(test_apply),
		cmocka_unit_test(test_guards),
		cmocka_unit_test(test_invalid_map),
		cmocka_unit_test(test_common_pin_api),
		cmocka_unit_test(test_decode_failure),
		cmocka_unit_test(test_readback_failure),
	};
	return cb_run_group_tests(tests, NULL, NULL);
}
