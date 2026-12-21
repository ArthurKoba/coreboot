/* SPDX-License-Identifier: GPL-2.0-only */

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

/* Host-only fixture reader. Neither the file nor its path is part of the ROM. */
int hswep_sppr_load_archive(uint8_t *raw, size_t size)
{
	const char *path = getenv("HSWEP_SPPR_ARCHIVED_CH3_SPD");

	if (!path)
		return 1;

	FILE *file = fopen(path, "rb");

	if (!file)
		return -1;

	const size_t read_size = fread(raw, 1, size, file);
	const int trailing = fgetc(file);
	const int error = ferror(file);
	const int closed = fclose(file);

	return (read_size == size && trailing == EOF && !error && !closed) ? 0 : -1;
}
