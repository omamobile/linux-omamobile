/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _SM5714_FG_TEMP_H
#define _SM5714_FG_TEMP_H

#include <linux/errno.h>
#include <linux/math64.h>

struct sm5714_temp_point {
	int raw;
	int deci_c;
};

static inline int sm5714_temp_table_valid(const struct sm5714_temp_point *p,
					unsigned int count)
{
	unsigned int i;

	if (!p || count < 2 || count > 64)
		return 0;
	for (i = 0; i < count; i++) {
		if (p[i].raw < 0 || p[i].raw > 65535)
			return 0;
		if (i && (p[i].raw <= p[i - 1].raw ||
			  p[i].deci_c >= p[i - 1].deci_c))
			return 0;
	}
	return 1;
}

/* Preserve Samsung's signed integer interpolation, not a fitted offset. */
static inline int sm5714_battery_temp_from_adc(const struct sm5714_temp_point *p,
				unsigned int count, int raw, int *deci_c)
{
	unsigned int i;
	s64 delta;

	if (!deci_c || !sm5714_temp_table_valid(p, count))
		return -EINVAL;
	/* Open/short/out-of-table readings are unknown, not clamped safe values. */
	if (raw < p[0].raw || raw > p[count - 1].raw)
		return -ERANGE;
	for (i = 1; i < count; i++) {
		if (raw <= p[i].raw) {
			delta = (s64)p[i].deci_c - p[i - 1].deci_c;
			delta *= raw - p[i - 1].raw;
			*deci_c = p[i - 1].deci_c +
				div_s64(delta, p[i].raw - p[i - 1].raw);
			return 0;
		}
	}
	return -ERANGE;
}
/* Gauge SRAM sensor only: preserve Samsung's conversion and propagate I/O errors. */
static inline int sm5714_sram_temp_from_raw(int raw, long *millic)
{
	int deci_c;

	if (raw < 0)
		return raw;
	if (!millic)
		return -EINVAL;
	if (raw > 65535)
		return -ERANGE;
	deci_c = (((raw & 0x7fff) * 10) * 2989) >> 19;
	*millic = (raw & 0x8000) ? -deci_c * 100L : deci_c * 100L;
	return 0;
}
#endif
