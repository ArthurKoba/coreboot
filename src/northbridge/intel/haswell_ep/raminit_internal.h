/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef NORTHBRIDGE_INTEL_HASWELL_EP_RAMINIT_INTERNAL_H
#define NORTHBRIDGE_INTEL_HASWELL_EP_RAMINIT_INTERNAL_H

#include <arch/mmio.h>
#include <delay.h>
#include "raminit.h"

/* The extended PI mode uses the same TX cycle and eye search at all three rates. */
static inline bool hswep_tx_rate_supported(unsigned int mts)
{
	return mts == 2133 || mts == 2400 || mts == 2666;
}

/* Intel 330784-003, sections 2.1.2, 2.1.4 and 2.3.2. */
#define RCVEN_RANK_RT		0x80
#define RCVEN_RANK_IO		0x8c
#define RCVEN_IO_COMP		0x90
#define IMC_MCMTR 0x7c
#define IMC_INIT_STATE 0xb4
#define IMC_DDR4_MODE (1u << 14)
/* The pre-PHY controller configuration also sets bit 10. Its full
 * semantics are not documented by the available register description.
 */
#define IMC_DDR4_TRAINING_MODE (IMC_DDR4_MODE | (1u << 10))
#define IMC_ECC_ENABLE (1u << 2)
/* AAX99018 sets this override after PHY calibration and clears it before NORMAL. */
#define HSWEP_CH_CSR_4A4 0x4a4
#define HSWEP_CH_TRAINING_OVERRIDE (1u << 31)
#define IOSAV_CH_RANK 0x544
#define IOSAV_CKE_MASK 0x007f80ffu
#define IMC_NORMAL (1u << 8)
#define IMC_MRC_DONE (1u << 7)
#define IMC_RESET_IO (1u << 5)
#define IMC_DCLK_ENABLE (1u << 2)
#define IMC_CS_OE_ENABLE 0x1e00u
#define IMC_CS_RESET (IMC_CS_OE_ENABLE | IMC_RESET_IO)
#define IMC_PHY_ACTIVE (IMC_CS_OE_ENABLE | IMC_DCLK_ENABLE)
#define IMC_DIMM_RESET_N (1u << 1)
#define IMC_REFRESH_ENABLE (1u << 3)

/* PCU request register as seen in the stock Haswell-EP firmware. */
#define PCU_CLOCK_RAW 0x98
#define HSWEP_TC_PRIMARY 0x200
#define HSWEP_TC_SECONDARY 0x204
#define HSWEP_TC_REFRESH 0x214
#define HSWEP_TC_BANK_GROUP 0x2a0

/* Intel 330784, 2.5. One 16-bit counter and one 8-bit tag per rank.
 * Preserve the overflow and substitution bits in the raw snapshot.
 */
struct hswep_rank_ecc {
	uint16_t counter;
	uint8_t tag;
};

static inline struct hswep_rank_ecc hswep_rank_ecc(uint32_t counts, uint32_t tags,
						  unsigned int rank)
{
	return (struct hswep_rank_ecc) {
		.counter = counts >> (16 * (rank % 2)),
		.tag = tags >> (8 * (rank % 4)),
	};
}

/* MPR0[7:6] = hard/soft, [5] = MR2.A11, [4:3] = temperature,
 * [2] = MR2.A12, [1:0] = MR2.A10:A9, in serial burst order.
 */
static inline uint8_t hswep_mpr0_pattern(uint32_t mr2, unsigned int variable)
{
	return (variable & 3) | ((variable & 12) << 1) |
		((mr2 >> 9) & 4) | ((mr2 >> 7) & 0x20) |
		((mr2 >> 4) & 0x40) | ((mr2 >> 2) & 0x80);
}

/* A-side and B-side devices are identified with complementary page 0
 * data. A nibble must match exactly one side. On page 2, BA=0 selects
 * MPR0 for the A side and BA=3 selects it behind the inverting RCD.
 * Never accept a coincidental match from another MPR location.
 */
static inline uint32_t hswep_mpr_side_errors(uint32_t miss_a, uint32_t miss_b,
					   uint32_t ba0, uint32_t ba3)
{
	return ~(miss_a ^ miss_b) | (ba0 & miss_b) | (ba3 & miss_a);
}

/* All nibbles of a device must agree on a single complete burst. */
static inline void hswep_decode_mpr0(const uint32_t errors[16], unsigned int nibbles,
				     unsigned int width, struct hswep_ppr_caps *caps)
{
	*caps = (struct hswep_ppr_caps){ 0 };
	if (width != 4 && width != 8 && width != 16)
		return;
	const unsigned int step = width / 4;
	const unsigned int mask = (1u << step) - 1;
	for (unsigned int n = 0; n + step <= nibbles; n += step) {
		uint32_t bit = 1u << (n / step);
		int match = -1;

		for (unsigned int i = 0; i < 16; i++) {
			if ((errors[i] >> n) & mask)
				continue;
			if (match >= 0) {
				match = -1;
				break;
			}
			match = i;
		}
		if (match < 0)
			continue;
		caps->valid |= bit;
		if (match & 2)
			caps->soft |= bit;
		if (match & 1)
			caps->hard |= bit;
	}
}

static inline uint32_t training_mode(bool ecc)
{
	return IMC_DDR4_TRAINING_MODE | (ecc ? IMC_ECC_ENABLE : 0);
}

static inline uint32_t iosav_rank_bits(unsigned int ranks)
{
	return ranks | (ranks << 15);
}

static inline bool imc_write_checked(volatile uint8_t *reg, uint32_t value)
{
	write32(reg, value);
	return read32(reg) == value;
}

static inline unsigned int ddrio_lanes(const struct hswep_ddrio_feedback_config *ddrio)
{
	return HSWEP_DATA_BYTES + ddrio->ecc;
}

static inline unsigned int ddrio_nibbles(const struct hswep_ddrio_feedback_config *d)
{
	return 2 * ddrio_lanes(d);
}

static inline uint32_t ddrio_nibble_mask(const struct hswep_ddrio_feedback_config *d)
{
	return (1u << ddrio_nibbles(d)) - 1;
}

static inline volatile uint8_t *ddrio_byte(const struct hswep_ddrio_feedback_config *ddrio,
	unsigned int lane)
{
	return (volatile uint8_t *)ddrio->group[lane >= 7] + (lane % 7) * 0x200;
}

/* All four DQ bits in a nibble use the same fine phase. The reference
 * comes from this boot's DDRIO calibration, including after a warm reset.
 */
static inline uint32_t tx_phase_word(uint32_t reference, int offset)
{
	return (((reference >> 13) + offset) & 63) * 0x41041;
}

static inline bool reset_sampling(volatile uint8_t *global, uint32_t init)
{
	write32(global + IMC_INIT_STATE, init | IMC_RESET_IO);
	udelay(20);
	write32(global + IMC_INIT_STATE, init);
	udelay(20);
	return read32(global + IMC_INIT_STATE) == init;
}

struct iosav_register {
	volatile uint8_t *base;
	unsigned int offset;
	uint32_t value;
	uint32_t mask;
	uint32_t saved;
};

bool iosav_save_registers(struct iosav_register *regs, size_t count);
bool iosav_apply_registers(struct iosav_register *regs, size_t count, unsigned int ch);
bool iosav_restore_registers(const struct iosav_register *regs, size_t count);

/* Direct MRS, pattern launch and comparison shared by training and row diagnostics. */
bool iosav_mrs(volatile void *ras, volatile void *csr, unsigned int ch,
	       const struct hswep_ddrio_feedback_config *target, uint32_t command);
bool hswep_iosav_launch(volatile uint8_t *ras, unsigned int ch);
bool hswep_iosav_run_rank(volatile uint8_t *ras, unsigned int ch);
bool hswep_iosav_constant(volatile uint8_t *aux, uint32_t value);
bool rcven_quiesce(volatile uint8_t *ras);
void tx_errors(volatile uint8_t *csr, uint32_t *all, uint32_t *dq0);

bool ddrio_calibrate_phase(volatile uint8_t *global,
			   const struct hswep_ddrio_feedback_config *d, unsigned int ch,
			   bool extended);
bool ddrio_calibrate_offsets(const struct hswep_rcven_config *config, unsigned int *channels);

#endif
