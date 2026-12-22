# SPDX-License-Identifier: GPL-2.0-only

tests-y += haswell-ep-imc-smbus-test
haswell-ep-imc-smbus-test-srcs += tests/northbridge/haswell-ep-imc-smbus-test.c
haswell-ep-imc-smbus-test-srcs += src/northbridge/intel/haswell_ep/imc_snapshot.c
haswell-ep-imc-smbus-test-srcs += src/northbridge/intel/haswell_ep/imc_smbus.c
haswell-ep-imc-smbus-test-srcs += src/mainboard/x99z/v500/memory.c
haswell-ep-imc-smbus-test-srcs += src/mainboard/x99z/v500/spd_service.c
haswell-ep-imc-smbus-test-srcs += src/northbridge/intel/haswell_ep/raminit.c
haswell-ep-imc-smbus-test-srcs += src/northbridge/intel/haswell_ep/ddr4_profile.c
haswell-ep-imc-smbus-test-srcs += src/northbridge/intel/haswell_ep/ddr_diag_menu.c
haswell-ep-imc-smbus-test-srcs += src/northbridge/intel/haswell_ep/memory_map.c
haswell-ep-imc-smbus-test-srcs += src/northbridge/intel/haswell_ep/ddrio_calibration.c
haswell-ep-imc-smbus-test-srcs += src/northbridge/intel/haswell_ep/training_debug.c
haswell-ep-imc-smbus-test-srcs += src/northbridge/intel/haswell/native_raminit/ranges.c
haswell-ep-imc-smbus-test-srcs += src/device/dram/ddr_common.c
haswell-ep-imc-smbus-test-srcs += src/device/dram/ddr4.c
haswell-ep-imc-smbus-test-srcs += tests/stubs/console.c tests/stubs/die.c
haswell-ep-imc-smbus-test-stage := romstage

tests-y += haswell-ep-sppr-fields-test
haswell-ep-sppr-fields-test-srcs += tests/northbridge/haswell-ep-sppr-fields-test.c
haswell-ep-sppr-fields-test-srcs += src/northbridge/intel/haswell_ep/sppr_fields.c
haswell-ep-sppr-fields-test-stage := romstage

tests-y += haswell-ep-sppr-policy-test
haswell-ep-sppr-policy-test-srcs += tests/northbridge/haswell-ep-sppr-policy-test.c
haswell-ep-sppr-policy-test-srcs += src/northbridge/intel/haswell_ep/sppr_policy.c
haswell-ep-sppr-policy-test-srcs += src/northbridge/intel/haswell_ep/sppr_fields.c
haswell-ep-sppr-policy-test-srcs += src/mainboard/x99z/v500/memory.c
haswell-ep-sppr-policy-test-srcs += src/device/dram/ddr_common.c src/device/dram/ddr4.c
haswell-ep-sppr-policy-test-srcs += tests/stubs/console.c tests/stubs/die.c
haswell-ep-sppr-policy-test-stage := romstage

tests-y += haswell-ep-sppr-pipeline-test
haswell-ep-sppr-pipeline-test-srcs += tests/northbridge/haswell-ep-sppr-pipeline-test.c
haswell-ep-sppr-pipeline-test-srcs += src/northbridge/intel/haswell_ep/sppr_policy.c
haswell-ep-sppr-pipeline-test-srcs += src/northbridge/intel/haswell_ep/sppr_lab.c
haswell-ep-sppr-pipeline-test-srcs += src/northbridge/intel/haswell_ep/sppr_fields.c
haswell-ep-sppr-pipeline-test-srcs += src/northbridge/intel/haswell_ep/raminit.c
haswell-ep-sppr-pipeline-test-srcs += src/mainboard/x99z/v500/memory.c
haswell-ep-sppr-pipeline-test-srcs += src/device/dram/ddr_common.c src/device/dram/ddr4.c
haswell-ep-sppr-pipeline-test-srcs += tests/stubs/console.c tests/stubs/die.c
haswell-ep-sppr-pipeline-test-syssrcs += tests/northbridge/haswell-ep-sppr-pipeline-input.c
haswell-ep-sppr-pipeline-test-stage := romstage

tests-y += haswell-ep-early-diag-test
haswell-ep-early-diag-test-srcs += tests/northbridge/haswell-ep-early-diag-test.c
haswell-ep-early-diag-test-srcs += src/northbridge/intel/haswell_ep/early_diag.c
haswell-ep-early-diag-test-stage := romstage

tests-y += haswell-ep-sppr-iosav-mrs-test
haswell-ep-sppr-iosav-mrs-test-srcs += tests/northbridge/haswell-ep-sppr-iosav-mrs-test.c
haswell-ep-sppr-iosav-mrs-test-srcs += src/northbridge/intel/haswell_ep/sppr_lab.c
haswell-ep-sppr-iosav-mrs-test-stage := romstage

tests-y += haswell-ep-sppr-iosav-transaction-test
haswell-ep-sppr-iosav-transaction-test-srcs += tests/northbridge/haswell-ep-sppr-iosav-transaction-test.c
haswell-ep-sppr-iosav-transaction-test-srcs += src/northbridge/intel/haswell_ep/sppr_iosav_transaction.c
haswell-ep-sppr-iosav-transaction-test-stage := romstage

tests-y += haswell-ep-raw-diag-test
haswell-ep-raw-diag-test-srcs += tests/northbridge/haswell-ep-raw-diag-test.c
haswell-ep-raw-diag-test-stage := romstage
