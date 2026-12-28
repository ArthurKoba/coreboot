# SPDX-License-Identifier: GPL-2.0-only

tests-y += wellsburg-pm-test
wellsburg-pm-test-srcs += tests/southbridge/wellsburg-pm-test.c
wellsburg-pm-test-srcs += src/southbridge/intel/wellsburg/pm.c
wellsburg-pm-test-srcs += src/southbridge/intel/common/pmbase.c
wellsburg-pm-test-srcs += tests/stubs/console.c
wellsburg-pm-test-stage := bootblock
wellsburg-pm-test-cflags += -include tests/southbridge/wellsburg-pm-mock.h
wellsburg-pm-test-config += CONFIG_ECAM_MMCONF_SUPPORT=0
wellsburg-pm-test-config += CONFIG_FIXED_RCBA_MMIO_BASE=0xfed1c000
wellsburg-pm-test-config += CONFIG_WELLSBURG_PMBASE=0x400

tests-y += wellsburg-gpio-test
wellsburg-gpio-test-srcs += tests/southbridge/wellsburg-gpio-test.c
wellsburg-gpio-test-srcs += src/southbridge/intel/wellsburg/gpio.c
wellsburg-gpio-test-srcs += src/southbridge/intel/common/gpio.c
wellsburg-gpio-test-cflags += -Isrc/southbridge/intel/common/include
wellsburg-gpio-test-config += CONFIG_SOUTHBRIDGE_INTEL_COMMON_NUM_GPIOS=76
wellsburg-gpio-test-stage := bootblock
wellsburg-gpio-test-cflags += -include tests/southbridge/wellsburg-pm-mock.h
wellsburg-gpio-test-config += CONFIG_ECAM_MMCONF_SUPPORT=0
wellsburg-gpio-test-config += CONFIG_FIXED_RCBA_MMIO_BASE=0xfed1c000
wellsburg-gpio-test-config += CONFIG_WELLSBURG_PMBASE=0x400
wellsburg-gpio-test-config += CONFIG_WELLSBURG_GPIOBASE=0x500


tests-y += wellsburg-sata-test
wellsburg-sata-test-srcs += tests/southbridge/wellsburg-sata-test.c
