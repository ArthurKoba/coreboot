# SPDX-License-Identifier: GPL-2.0-only

tests-y += haswell-ep-imc-smbus-test
haswell-ep-imc-smbus-test-srcs += tests/northbridge/haswell-ep-imc-smbus-test.c
haswell-ep-imc-smbus-test-srcs += src/northbridge/intel/haswell_ep/imc_smbus.c
haswell-ep-imc-smbus-test-stage := romstage
