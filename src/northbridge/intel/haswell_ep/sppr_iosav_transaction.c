/* SPDX-License-Identifier: GPL-2.0-only */

#include "sppr_iosav_transaction.h"

#define IOSAV_ARM 0x200u
#define IOSAV_START 0x205u

static bool valid_io(const struct hswep_sppr_iosav_io *io)
{
	return io && io->stage && io->status && io->read_control && io->write_control &&
		io->restore && io->now_us && io->delay;
}

static bool sample_status(const struct hswep_sppr_iosav_io *io, uint32_t *global, uint32_t *ch)
{
	return io->status(io->ctx, global, ch) && *global != UINT32_MAX && *ch != UINT32_MAX;
}

static bool sample_idle(const struct hswep_sppr_iosav_io *io, uint32_t *global, uint32_t *ch)
{
	return sample_status(io, global, ch) && !(*global & HSWEP_SPPR_IOSAV_BUSY);
}

static bool arm(const struct hswep_sppr_iosav_io *io)
{
	uint32_t control;

	return io->write_control(io->ctx, IOSAV_ARM) &&
		io->read_control(io->ctx, &control) && control != UINT32_MAX &&
		(control & IOSAV_START) == IOSAV_ARM;
}

static bool wait_completion(const struct hswep_sppr_iosav_io *io,
			    struct hswep_sppr_iosav_observer *obs, uint64_t deadline,
			    unsigned int polls, struct hswep_sppr_iosav_result *result)
{
	for (; polls && io->now_us(io->ctx) < deadline; polls--) {
		uint32_t global, ch;

		if (!sample_status(io, &global, &ch))
			return false;
		if (!obs->saw_target_not_ready && !(ch & obs->ready))
			result->engine_accepted = true;
		if (hswep_sppr_iosav_sample(obs, global, ch) == HSWEP_SPPR_IOSAV_ENGINE_COMPLETE) {
			result->engine_accepted = true;
			return true;
		}
		io->delay(io->ctx);
	}
	return false;
}

static bool disarm(const struct hswep_sppr_iosav_io *io)
{
	uint32_t control, global, ch;

	return sample_idle(io, &global, &ch) && io->read_control(io->ctx, &control) &&
		control != UINT32_MAX && io->write_control(io->ctx, (control & ~1u) | 4u);
}

static void restore_owned(const struct hswep_sppr_iosav_io *io,
			  struct hswep_sppr_iosav_result *result)
{
	uint32_t global, ch;

	result->restored = sample_idle(io, &global, &ch) && io->restore(io->ctx);
	result->held = !result->restored;
}

static bool prepare(const struct hswep_sppr_iosav_io *io, unsigned int ch,
		    const struct hswep_sppr_iosav_fifo *fifo, uint64_t deadline,
		    struct hswep_sppr_iosav_observer *obs, struct hswep_sppr_iosav_result *result)
{
	uint32_t global, channels;

	if (!io->stage(io->ctx, fifo) || io->now_us(io->ctx) >= deadline)
		return false;
	result->arm_ack = arm(io);
	return result->arm_ack && sample_idle(io, &global, &channels) &&
		hswep_sppr_iosav_begin(obs, ch, global, channels) &&
		io->now_us(io->ctx) < deadline;
}

static bool launch(const struct hswep_sppr_iosav_io *io, struct hswep_sppr_iosav_observer *obs,
		   uint64_t deadline, unsigned int poll_limit, struct hswep_sppr_iosav_result *result)
{
	result->start_attempted = true;
	result->start_written = io->write_control(io->ctx, IOSAV_START);
	/* A failed write is ambiguous even if later idle status looks normal.
	 * Do not launch again or restore potentially in-use state.
	 */
	if (!result->start_written)
		return false;
	result->engine_completed = wait_completion(io, obs, deadline, poll_limit, result);
	return result->engine_completed && disarm(io);
}

struct hswep_sppr_iosav_result hswep_sppr_iosav_run_one(const struct hswep_sppr_iosav_io *io,
	unsigned int ch, const struct hswep_sppr_iosav_fifo *fifo, uint64_t deadline_us,
	unsigned int poll_limit)
{
	struct hswep_sppr_iosav_result result = { 0 };
	struct hswep_sppr_iosav_observer obs;
	uint32_t global, channels;

	if (!valid_io(io) || !fifo || ch >= 4 || !poll_limit ||
	    io->now_us(io->ctx) >= deadline_us || !sample_idle(io, &global, &channels))
		return result;

	if (prepare(io, ch, fifo, deadline_us, &obs, &result) &&
	    !launch(io, &obs, deadline_us, poll_limit, &result)) {
		result.held = true;
		return result;
	}
	restore_owned(io, &result);
	return result;
}
