/* SPDX-License-Identifier: GPL-2.0-only */

#include <cbmem.h>
#include <device/device.h>
#include <northbridge/intel/haswell_ep/pci_root.h>
#include <tests/test.h>

struct device dev_root = { .path.type = DEVICE_PATH_ROOT };
static struct upl_pci_root_info info;

void *cbmem_add(u32 id, u64 size)
{
	assert_int_equal(id, CBMEM_ID_RB_INFO);
	assert_int_equal(size, sizeof(info));
	return &info;
}

static void test_pci_root(void **unused)
{
	struct resource mem64 = {
		.index = IOINDEX_SUBTRACTIVE(2, 0), .base = 8ULL << 30, .limit = (1ULL << 46) - 1,
	};
	struct resource mem = {
		.index = IOINDEX_SUBTRACTIVE(1, 0), .base = 0x90000000, .limit = 0xfdffffff,
		.next = &mem64,
	};
	struct resource io = {
		.index = IOINDEX_SUBTRACTIVE(0, 0), .limit = 0xffff, .next = &mem,
	};
	struct bus root = { .dev = &dev_root };
	struct device domain = {
		.path.type = DEVICE_PATH_DOMAIN, .upstream = &root, .resource_list = &io,
	};
	struct bus pci = { .dev = &domain, .subordinate = 1 };
	struct resource legacy = {
		.size = 0x1000, .flags = IORESOURCE_IO | IORESOURCE_FIXED | IORESOURCE_ASSIGNED,
	};
	struct device lpc = {
		.path.type = DEVICE_PATH_PCI, .upstream = &pci,
		.enabled = 1, .resource_list = &legacy,
	};
	struct resource window = {
		.base = 0xc0000000, .size = 0x100000,
		.flags = IORESOURCE_MEM | IORESOURCE_PCI_BRIDGE | IORESOURCE_ASSIGNED,
	};
	struct device bridge = {
		.path.type = DEVICE_PATH_PCI, .upstream = &pci,
		.enabled = 1, .resource_list = &window,
	};
	struct bus secondary = { .dev = &bridge, .secondary = 1 };
	struct resource bar = {
		.base = window.base, .size = 4096, .flags = IORESOURCE_MEM | IORESOURCE_ASSIGNED,
	};
	struct device endpoint = {
		.path.type = DEVICE_PATH_PCI, .upstream = &secondary,
		.enabled = 1, .resource_list = &bar,
	};

	dev_root.next = &domain;
	domain.downstream = &pci;
	domain.next = pci.children = &lpc;
	lpc.next = lpc.sibling = &bridge;
	bridge.downstream = &secondary;
	bridge.next = secondary.children = &endpoint;

	hsw_ep_publish_pci_root(&domain);
	assert_int_equal(info.length, 188);
	assert_int_equal(info.resource_assigned, 1);
	assert_int_equal(info.bus.limit, 1);
	assert_int_equal(info.mem.base, window.base);
	assert_int_equal(info.mem.limit, 0xc00fffff);
	assert_true(info.io.base > info.io.limit);
	assert_true(info.mem64.base > info.mem64.limit);

	/* A missing child BAR requires allocation, even with a valid bridge window. */
	bar.flags = IORESOURCE_IO;
	bar.base = 0;
	hsw_ep_publish_pci_root(&domain);
	assert_int_equal(info.resource_assigned, 0);
	assert_int_equal(info.io.base, legacy.size);
	assert_int_equal(info.io.limit, io.limit);
	assert_int_equal(info.mem.base, mem.base);
	assert_int_equal(info.mem.limit, mem.limit);
	assert_int_equal(info.mem64.base, mem64.base);
	assert_int_equal(info.mem64.limit, mem64.limit);

	endpoint.enabled = 0;
	hsw_ep_publish_pci_root(&domain);
	assert_int_equal(info.resource_assigned, 1);
	dev_root.next = NULL;
}

static void test_wellsburg_usb_windows(void **unused)
{
	struct resource mem64 = {
		.index = IOINDEX_SUBTRACTIVE(2, 0), .base = 0x480000000,
		.limit = 0x3fffffffffff,
	};
	struct resource mem = {
		.index = IOINDEX_SUBTRACTIVE(1, 0), .base = 0x90000000,
		.limit = 0xfdffffff, .next = &mem64,
	};
	struct resource io = {
		.index = IOINDEX_SUBTRACTIVE(0, 0), .limit = 0xffff, .next = &mem,
	};
	struct bus root = { .dev = &dev_root };
	struct device domain = {
		.path.type = DEVICE_PATH_DOMAIN, .upstream = &root, .resource_list = &io,
	};
	struct bus pci = { .dev = &domain, .subordinate = 0x11 };
	const unsigned long assigned_mem = IORESOURCE_MEM | IORESOURCE_ASSIGNED;
	struct resource prefetch = {
		.base = 0xfdf00000, .size = 0x100000,
		.flags = assigned_mem | IORESOURCE_PCI_BRIDGE | IORESOURCE_PREFETCH,
	};
	/* Wellsburg xHCI uses a 64 KiB BAR, regardless of its 64-bit address type. */
	struct resource bars[] = {
		{ .base = 0xfddf0000, .size = 0x10000, .flags = assigned_mem },
		{ .base = 0xfddc6000, .size = 0x400, .flags = assigned_mem },
		{ .base = 0xfddc5000, .size = 0x400, .flags = assigned_mem },
		{ .base = 0xfde00000, .size = 0x100000,
		  .flags = assigned_mem | IORESOURCE_PCI_BRIDGE, .next = &prefetch },
	};
	struct device devs[ARRAY_SIZE(bars)] = {};

	for (size_t i = 0; i < ARRAY_SIZE(devs); i++) {
		struct device *next = i + 1 < ARRAY_SIZE(devs) ? &devs[i + 1] : NULL;

		devs[i] = (struct device) {
			.path.type = DEVICE_PATH_PCI, .upstream = &pci, .enabled = 1,
			.resource_list = &bars[i], .next = next, .sibling = next,
		};
	}

	dev_root.next = &domain;
	domain.downstream = &pci;
	domain.next = pci.children = &devs[0];

	hsw_ep_publish_pci_root(&domain);
	assert_int_equal(info.revision, 1);
	assert_int_equal(info.length, 188);
	assert_int_equal(info.count, 1);
	assert_int_equal(info.resource_assigned, 1);
	assert_int_equal(info.segment, 0);
	assert_int_equal(info.bus.base, 0);
	assert_int_equal(info.bus.limit, 0x11);
	assert_int_equal(info.mem.base, 0xfddc5000);
	assert_int_equal(info.mem.limit, 0xfdffffff);
	assert_true(info.mem64.base > info.mem64.limit);
	assert_true(info.pmem.base > info.pmem.limit);

	bars[0].flags &= ~IORESOURCE_ASSIGNED;
	hsw_ep_publish_pci_root(&domain);
	assert_int_equal(info.resource_assigned, 0);
	assert_int_equal(info.mem.base, mem.base);
	assert_int_equal(info.mem.limit, mem.limit);
	assert_int_equal(info.mem64.base, mem64.base);
	assert_int_equal(info.mem64.limit, mem64.limit);
	assert_int_equal(info.dma_above_4g, 0);

	devs[0].enabled = 0;
	hsw_ep_publish_pci_root(&domain);
	assert_int_equal(info.resource_assigned, 1);
	assert_int_equal(info.mem.base, 0xfddc5000);
	dev_root.next = NULL;
}

int main(void)
{
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(test_pci_root),
		cmocka_unit_test(test_wellsburg_usb_windows),
	};

	return cmocka_run_group_tests(tests, NULL, NULL);
}
