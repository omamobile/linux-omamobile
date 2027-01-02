/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _HIMAX_EVENT_H
#define _HIMAX_EVENT_H
#include <linux/types.h>

/* Transport integrity check, not an authentication or cryptographic primitive. */
static inline bool himax_event_valid(const u8 *data, size_t length)
{
	unsigned int sum = 0;
	bool nonzero = false;
	size_t i;

	if (!data || (length != 56 && length != 80))
		return false;
	for (i = 0; i < length; i++) {
		sum += data[i];
		nonzero |= data[i] != 0;
	}
	/*
	 * Samsung's 80-byte extended report can arrive as all-zero; do not turn
	 * that into a false release. Keep the original checksum-only rule for the
	 * 56-byte report used by existing boards.
	 */
	if (length == 80 && !nonzero)
		return false;
	return !(sum & 0xff);
}
#endif
