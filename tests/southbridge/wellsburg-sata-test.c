/* SPDX-License-Identifier: GPL-2.0-only */

#include <southbridge/intel/wellsburg/sata.h>
#include <tests/test.h>

static void test_abar(void **unused)
{
	struct resource bar = {
		.base = 0xc0000000, .size = 0x800,
		.flags = IORESOURCE_MEM | IORESOURCE_ASSIGNED,
	};

	assert_true(wellsburg_abar_valid(&bar, bar.base));
	assert_false(wellsburg_abar_valid(NULL, 0));
	assert_false(wellsburg_abar_valid(&bar, 0));
	bar.flags = IORESOURCE_MEM;
	assert_false(wellsburg_abar_valid(&bar, bar.base));
	bar.flags |= IORESOURCE_ASSIGNED;
	bar.size = AHCI_PI;
	assert_false(wellsburg_abar_valid(&bar, bar.base));
	bar.size = 0x800;
	bar.base += 1ULL << 32;
	assert_false(wellsburg_abar_valid(&bar, (uint32_t)bar.base));
}

static void test_port_readback(void **unused)
{
	assert_true(wellsburg_ports_valid(0x3f, 0x3f));
	assert_true(wellsburg_ports_valid(0x0f, 0x0f));
	assert_false(wellsburg_ports_valid(0, 0));
	assert_false(wellsburg_ports_valid(0x3f, 0));
	assert_false(wellsburg_ports_valid(0x3f, 0x0f));
	assert_false(wellsburg_ports_valid(0x0f, UINT32_MAX));
}

int main(void)
{
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(test_abar),
		cmocka_unit_test(test_port_readback),
	};

	return cmocka_run_group_tests(tests, NULL, NULL);
}
