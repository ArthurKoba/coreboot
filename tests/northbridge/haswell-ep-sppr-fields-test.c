/* SPDX-License-Identifier: GPL-2.0-only */

#include <commonlib/helpers.h>
#include <northbridge/intel/haswell_ep/sppr_fields.h>
#include <string.h>
#include <tests/test.h>

static const struct dimm_attr_ddr4_st rdimm = {
	.dram_type = SPD_MEMORY_TYPE_DDR4_SDRAM,
	.dimm_type = SPD_DDR4_DIMM_TYPE_RDIMM,
	.rcd = { .valid = true }, .rank1_mirrored = true,
	.monolithic = true,
	.symmetric_ranks = true,
	.sdram_width = 0, /* x4 */
	.ranks = 2,
	.row_bits = 16,
	.column_bits = 10,
	.bank_group_bits = 2,
	.bank_address_bits = 2,
};

static const struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL] = {
	[3][1] = { .state = HSWEP_SLOT_POPULATED, .dimm = &rdimm },
};

static const struct hswep_sppr_dimm_row row = {
	.channel = 3, .slot = 1, .dimm_rank = 1, .bank_group = 2, .bank = 1, .row = 0xd367,
};

static const struct hswep_sppr_aux_words aux = {
	.word_550 = 0x01234567, .word_554 = 0x89abcdef,
};

static void test_a14_a15(void **state)
{
	const struct {
		uint32_t row;
		uint16_t low;
		bool a14;
		bool a15;
	} vectors[] = {
		{ 0x0000, 0x0000, 0, 0 },
		{ 0x3fff, 0x3fff, 0, 0 },
		{ 0x4000, 0x0000, 1, 0 },
		{ 0x7fff, 0x3fff, 1, 0 },
		{ 0x8000, 0x0000, 0, 1 },
		{ 0xbfff, 0x3fff, 0, 1 },
		{ 0xc000, 0x0000, 1, 1 },
		{ 0xd367, 0x1367, 1, 1 },
		{ 0xffff, 0x3fff, 1, 1 },
	};

	for (unsigned int i = 0; i < ARRAY_SIZE(vectors); i++) {
		struct hswep_sppr_dimm_row target = row;
		struct hswep_sppr_fields out;

		target.row = vectors[i].row;
		assert_true(hswep_sppr_build_fields(slots, &target, &aux, &out));
		assert_int_equal(out.target.row, vectors[i].row);
		assert_int_equal(out.ras_468, vectors[i].row);
		assert_int_equal(out.ras_23c, 0x09000000);
		assert_int_equal(out.ras_24c, 0x0f0003f8);
		assert_int_equal(out.ras_478, 0x7fff);
		assert_int_equal(out.a13_a0, vectors[i].low);
		assert_int_equal(out.a14, vectors[i].a14);
		assert_int_equal(out.a15, vectors[i].a15);
	}
}

static void test_rank_and_reported_mirroring(void **state)
{
	struct hswep_sppr_dimm_row target = row;
	struct hswep_sppr_fields out;

	assert_true(hswep_sppr_build_fields(slots, &target, &aux, &out));
	assert_int_equal(out.target.channel, 3);
	assert_int_equal(out.target.slot, 1);
	assert_int_equal(out.target.dimm_rank, 1);
	assert_int_equal(out.dimm_rank_mask, 2);
	assert_int_equal(out.target.bank_group, 2);
	assert_int_equal(out.target.bank, 1);
	assert_true(out.rank_mirroring_reported);

	target.dimm_rank = 0;
	assert_true(hswep_sppr_build_fields(slots, &target, &aux, &out));
	assert_int_equal(out.target.dimm_rank, 0);
	assert_int_equal(out.dimm_rank_mask, 1);
	assert_int_equal(out.target.row, 0xd367);
	assert_true(out.rank_mirroring_reported);
}

static void test_iosav_pattern(void **state)
{
	struct hswep_sppr_aux_words aux_out;

	for (unsigned int width = 4; width <= 8; width *= 2) {
		for (unsigned int device = 0; device < 72 / width; device++) {
			uint64_t data = UINT64_MAX;
			unsigned int bit = device * width;
			unsigned int mask = width == 4 ? 0xf : 0xff;

			if (bit < 64)
				data ^= (uint64_t)mask << bit;
			assert_true(hswep_sppr_encode_pattern(width, 1u << device, &aux_out));
			assert_int_equal(aux_out.word_550, (uint32_t)data);
			assert_int_equal(aux_out.word_554, data >> 32);
			assert_int_equal(aux_out.xor_524, (bit % 64 < 8) ?
					 mask << (bit % 8) : 0);
		}
	}
	assert_true(hswep_sppr_encode_pattern(4, 0x10003, &aux_out));
	assert_int_equal(aux_out.word_550, 0xffffff00);
	assert_int_equal(aux_out.xor_524, 0xf0);
	assert_true(hswep_sppr_encode_pattern(8, 0x101, &aux_out));
	assert_int_equal(aux_out.xor_524, 0);
	assert_false(hswep_sppr_encode_pattern(4, 1u << 18, &aux_out));
	assert_false(hswep_sppr_encode_pattern(8, 1u << 9, &aux_out));
	assert_false(hswep_sppr_encode_pattern(0, 1, &aux_out));
	assert_false(hswep_sppr_encode_pattern(4, 1, NULL));
}

static void test_independent_aux_words(void **state)
{
	const struct hswep_sppr_aux_words words[] = {
		{ 0x01234567, 0x89abcdef, 0 },
		{ 0xfedcba98, 0x89abcdef, 0 },
		{ 0x01234567, 0x76543210, 0 },
		{ 0, UINT32_MAX, 0 },
	};

	for (unsigned int i = 0; i < ARRAY_SIZE(words); i++) {
		struct hswep_sppr_fields out;

		assert_true(hswep_sppr_build_fields(slots, &row, &words[i], &out));
		assert_int_equal(out.aux.word_550, words[i].word_550);
		assert_int_equal(out.aux.word_554, words[i].word_554);
		assert_int_equal(out.ras_468, 0xd367);
		assert_int_equal(out.dimm_rank_mask, 2);
	}
}

static void assert_unchanged_on_failure(const struct hswep_dimm_slot
		population[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL],
		const struct hswep_sppr_dimm_row *target)
{
	struct hswep_sppr_fields out;
	unsigned char before[sizeof(out)];

	memset(&out, 0xa5, sizeof(out));
	memcpy(before, &out, sizeof(out));
	assert_false(hswep_sppr_build_fields(population, target, &aux, &out));
	assert_memory_equal(&out, before, sizeof(out));
}

static void test_outside_selected_population_or_geometry(void **state)
{
	const struct hswep_sppr_dimm_row bad[] = {
		{ 4, 1, 0, 2, 1, 0 },
		{ 1, 1, 0, 2, 1, 0 },
		{ 3, 0, 0, 2, 1, 0 },
		{ 3, 3, 0, 2, 1, 0 },
		{ 3, 1, 2, 2, 1, 0 },
		{ 3, 1, 0, 4, 1, 0 },
		{ 3, 1, 0, 2, 4, 0 },
		{ 3, 1, 0, 2, 1, 0x10000 },
		{ 3, 1, 0, 2, 1, 0x14000 },
		{ 3, 1, 0, 2, 1, UINT32_MAX },
	};

	for (unsigned int i = 0; i < ARRAY_SIZE(bad); i++)
		assert_unchanged_on_failure(slots, &bad[i]);
	assert_unchanged_on_failure(slots, NULL);
}

static void test_unqualified_population(void **state)
{
	struct dimm_attr_ddr4_st dimm = rdimm;
	struct hswep_dimm_slot other[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL] = {
		[3][1] = { .state = HSWEP_SLOT_POPULATED, .dimm = &dimm },
	};

	dimm.ranks = 1;
	assert_unchanged_on_failure(other, &row);
	dimm = rdimm;
	dimm.row_bits = 17;
	assert_unchanged_on_failure(other, &row);
	dimm = rdimm;
	dimm.sdram_width = 2; /* x16 */
	assert_unchanged_on_failure(other, &row);
	dimm = rdimm;
	dimm.rcd.valid = false;
	assert_unchanged_on_failure(other, &row);
	other[3][1].dimm = NULL;
	assert_unchanged_on_failure(other, &row);
}

static void test_unbuffered_x8(void **state)
{
	struct dimm_attr_ddr4_st dimm = rdimm;
	struct hswep_dimm_slot other[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL] = {
		[3][1] = { .state = HSWEP_SLOT_POPULATED, .dimm = &dimm },
	};
	struct hswep_sppr_dimm_row target = row;
	struct hswep_sppr_fields fields;
	struct hswep_sppr_aux_words pattern;

	dimm.dimm_type = SPD_DDR4_DIMM_TYPE_UDIMM;
	dimm.rcd = (struct ddr4_rcd){ 0 };
	dimm.sdram_width = 1;
	dimm.row_bits = 15;
	target.row = 0x8000;
	assert_unchanged_on_failure(other, &target);
	target.row--;
	assert_true(hswep_sppr_build_fields(other, &target, &aux, &fields));
	assert_false(fields.a15);
	assert_false(hswep_sppr_device_pattern(&dimm, 8, &pattern));
	assert_true(hswep_sppr_device_pattern(&dimm, 7, &pattern));
	assert_int_equal(pattern.word_554, 0x00ffffff);
	assert_true(hswep_sppr_device_pattern(&dimm, 0, &pattern));
	assert_int_equal(pattern.xor_524, 0);
	assert_int_equal(hswep_sppr_device_mask(0x3c003, 8, false), 0x81);
	assert_int_equal(hswep_sppr_device_mask(0x3c003, 8, true), 0x181);
	assert_int_equal(hswep_sppr_device_mask(0x20001, 4, true), 0x20001);
}

int main(void)
{
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(test_unbuffered_x8),
		cmocka_unit_test(test_a14_a15),
		cmocka_unit_test(test_rank_and_reported_mirroring),
		cmocka_unit_test(test_independent_aux_words),
		cmocka_unit_test(test_iosav_pattern),
		cmocka_unit_test(test_outside_selected_population_or_geometry),
		cmocka_unit_test(test_unqualified_population),
	};

	return cmocka_run_group_tests(tests, NULL, NULL);
}
