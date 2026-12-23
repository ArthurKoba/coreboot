/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/mmio.h>
#include <delay.h>
#include <timer.h>
#include "early_fabric.h"
#include "raminit_internal.h"
#include "raw_diag.h"

#define RAW_RAS_ID 0x2f718086u
#define RAW_GLOBAL_STATUS 0x200
#define RAW_CHANNEL_STATUS 0x204
#define RAW_CONTROL(ch) (0x208 + 4 * (ch))
#define RAW_MODE 0x500
#define RAW_COUNT 0x504
#define RAW_INDEX 0x52c
#define RAW_WORD0 0x530
#define RAW_WORD1 0x534

struct raw_diag_io {
	volatile uint8_t *ras, *csr;
	unsigned int channel;
	uint32_t mode, count, word0, word1, control;
	struct hswep_raw_diag_result *result;
};

static bool qualified(volatile uint8_t *global, volatile uint8_t *ras,
		      volatile uint8_t *csr, const struct hswep_raw_diag_request *r)
{
	static const uint32_t ids[] = { 0x2fb08086, 0x2fb18086, 0x2fb48086, 0x2fb58086 };
	const uint32_t init = IMC_PHY_ACTIVE | IMC_DIMM_RESET_N;
	if (!global || !ras || !csr ||
	    (((uintptr_t)global | (uintptr_t)ras | (uintptr_t)csr) & 0xfff) ||
	    read32(global) != HSWEP_IMC0_ID || read32(ras) != RAW_RAS_ID ||
	    read32(csr) != ids[r->ch] || read32(global + IMC_MCMTR) != IMC_DDR4_TRAINING_MODE ||
	    read32(global + IMC_INIT_STATE) != init)
		return false;

	const uint32_t ranks = read32(csr + IOSAV_CH_RANK);
	const uint32_t mask = ranks & IOSAV_CKE_MASK;
	return ranks != UINT32_MAX && (mask == iosav_rank_bits(1) ||
		mask == iosav_rank_bits(3)) && (mask & (1u << r->rank));
}

static bool status(void *context, uint32_t *global, uint32_t *channels)
{
	struct raw_diag_io *io = context;

	*global = read32(io->ras + RAW_GLOBAL_STATUS);
	*channels = read32(io->ras + RAW_CHANNEL_STATUS);
	io->result->last_global = *global;
	io->result->last_channels = *channels;
	return *global != UINT32_MAX && *channels != UINT32_MAX;
}

static bool save_slot_zero(struct raw_diag_io *io)
{
	/* Restrict access to a known zero index; never replace another entry. */
	if (read32(io->csr + RAW_INDEX) != 0)
		return false;
	io->mode = read32(io->csr + RAW_MODE);
	io->count = read32(io->csr + RAW_COUNT);
	io->word0 = read32(io->csr + RAW_WORD0);
	io->word1 = read32(io->csr + RAW_WORD1);
	io->control = read32(io->ras + RAW_CONTROL(io->channel));
	return read32(io->csr + RAW_INDEX) == 0 && io->mode != UINT32_MAX &&
		io->count != UINT32_MAX && io->word0 != UINT32_MAX &&
		io->word1 != UINT32_MAX && io->control != UINT32_MAX && !(io->control & 1);
}

static bool stage(void *context, const struct hswep_sppr_iosav_fifo *fifo)
{
	struct raw_diag_io *io = context;

	return imc_write_checked(io->csr + RAW_MODE, io->mode & ~0xbu) &&
		imc_write_checked(io->csr + RAW_INDEX, 0) &&
		imc_write_checked(io->csr + RAW_WORD0, fifo->word0) &&
		imc_write_checked(io->csr + RAW_WORD1, fifo->word1) &&
		read32(io->csr + RAW_INDEX) == 0 &&
		imc_write_checked(io->csr + RAW_COUNT, 6);
}

static bool read_control(void *context, uint32_t *control)
{
	struct raw_diag_io *io = context;

	*control = read32(io->ras + RAW_CONTROL(io->channel));
	return *control != UINT32_MAX;
}

static bool write_control(void *context, uint32_t control)
{
	struct raw_diag_io *io = context;

	/* Launch is self-timed; the transaction qualifies a fresh target edge. */
	write32(io->ras + RAW_CONTROL(io->channel), control);
	return read32(io->ras + RAW_CONTROL(io->channel)) != UINT32_MAX;
}

static bool restore(void *context)
{
	struct raw_diag_io *io = context;

	/* Preserve the native ZQCL settling interval before relinquishing ownership. */
	udelay(2);
	return imc_write_checked(io->csr + RAW_INDEX, 0) &&
		imc_write_checked(io->csr + RAW_WORD0, io->word0) &&
		imc_write_checked(io->csr + RAW_WORD1, io->word1) &&
		read32(io->csr + RAW_INDEX) == 0 &&
		imc_write_checked(io->csr + RAW_COUNT, io->count) &&
		imc_write_checked(io->csr + RAW_MODE, io->mode) &&
		imc_write_checked(io->ras + RAW_CONTROL(io->channel), io->control);
}

static uint64_t now_us(void *context)
{
	struct mono_time zero, now;

	(void)context;
	mono_time_set_usecs(&zero, 0);
	timer_monotonic_get(&now);
	return mono_time_diff_microseconds(&zero, &now);
}

static void raw_diag_delay(void *context)
{
	(void)context;
	udelay(1);
}

static struct hswep_sppr_iosav_result run_one(struct raw_diag_io *ctx,
					    const struct hswep_sppr_iosav_fifo *fifo)
{
	const struct hswep_sppr_iosav_io io = {
		.ctx = ctx,
		.stage = stage,
		.status = status,
		.read_control = read_control,
		.write_control = write_control,
		.restore = restore,
		.now_us = now_us,
		.delay = raw_diag_delay,
	};

	return hswep_sppr_iosav_run_one(&io, ctx->channel, fifo, now_us(ctx) + 64, 64);
}

struct hswep_raw_diag_result hswep_raw_diag_run(volatile void *global,
	volatile void *ras, volatile void *csr, const struct hswep_raw_diag_request *r)
{
	struct hswep_raw_diag_result result = { 0 };
	struct hswep_sppr_iosav_fifo fifo;
	if (!hswep_raw_diag_pack(r, &fifo) || !qualified(global, ras, csr, r))
		return result;

	struct raw_diag_io ctx = { .ras = ras, .csr = csr, .channel = r->ch, .result = &result };
	if (!status(&ctx, &result.initial_global, &result.initial_channels) ||
	    (result.initial_global & HSWEP_SPPR_IOSAV_BUSY) || !save_slot_zero(&ctx))
		return result;

	result.admitted = true;
	result.transport = run_one(&ctx, &fifo);
	return result;
}

static struct hswep_raw_diag_request pending_request;
static struct hswep_raw_diag_result last_result;
static bool pending, available;

bool hswep_raw_diag_queue(const struct hswep_raw_diag_request *request)
{
	struct hswep_sppr_iosav_fifo fifo;

	if (pending || available || !hswep_raw_diag_pack(request, &fifo))
		return false;
	pending_request = *request;
	pending = true;
	return true;
}

bool hswep_raw_diag_get_result(struct hswep_raw_diag_result *result)
{
	if (!result || !available)
		return false;
	*result = last_result;
	return true;
}

bool hswep_raw_diag_pending(volatile void *global, volatile void *ras, volatile void *csr,
	unsigned int ch, unsigned int rank)
{
	if (!pending || pending_request.ch != ch || pending_request.rank != rank)
		return true;

	pending = false;
	last_result = hswep_raw_diag_run(global, ras, csr, &pending_request);
	available = true;
	return !last_result.transport.held;
}
