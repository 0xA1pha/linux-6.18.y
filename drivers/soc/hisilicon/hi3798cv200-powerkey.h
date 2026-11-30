/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _HI3798CV200_POWERKEY_H
#define _HI3798CV200_POWERKEY_H

#include <linux/jiffies.h>
#include <linux/types.h>

/* Pure press transitions: no input, workqueue or power-management side effects. */
enum cvpm_key_edge {
	CVPM_KEY_NONE,
	CVPM_KEY_SHORT,
	CVPM_KEY_LONG,
};

struct cvpm_key_state {
	unsigned long deadline;
	bool down;
	bool consumed;
	bool passthrough;
};

/* Repeats never create a press; cancellation lasts until its release. */
static inline enum cvpm_key_edge
cvpm_key_event(struct cvpm_key_state *state, int value, bool passthrough,
	       bool enabled, unsigned long now, unsigned long hold)
{
	if (value == 1 && !state->down) {
		state->down = true;
		state->consumed = !enabled;
		state->passthrough = passthrough;
		state->deadline = now + hold;
	} else if (!value && state->down) {
		state->down = false;
		if (!state->consumed) {
			state->consumed = true;
			return time_after_eq(now, state->deadline) ?
				CVPM_KEY_LONG : CVPM_KEY_SHORT;
		}
	}
	return CVPM_KEY_NONE;
}

static inline enum cvpm_key_edge
cvpm_key_expire(struct cvpm_key_state *state, unsigned long now)
{
	if (state->down && !state->consumed &&
	    time_after_eq(now, state->deadline)) {
		state->consumed = true;
		return CVPM_KEY_LONG;
	}
	return CVPM_KEY_NONE;
}

static inline void cvpm_key_cancel(struct cvpm_key_state *state)
{
	state->consumed = true;
}

#endif
