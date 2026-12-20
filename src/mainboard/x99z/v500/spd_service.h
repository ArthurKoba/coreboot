/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef X99Z_SPD_SERVICE_H
#define X99Z_SPD_SERVICE_H

#include <stdbool.h>

#define SPD_FRAME_MAX (2 * (7 + 64 + 2))

#define SPD_REPLY_SIZE (SPD_FRAME_MAX + 3)

struct hswep_smbus_io;

bool spd_service(const struct hswep_smbus_io *io, const char *hex, unsigned int length,
		 char reply[SPD_REPLY_SIZE], void (*delay_us)(unsigned int));

#endif
