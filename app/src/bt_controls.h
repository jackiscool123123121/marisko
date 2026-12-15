/*
 * Gesture and LED timing adapted from chattock/sp1-tape-looper
 * gesture.h and lifecycle.h. See LICENSES/sp1-tape-looper.txt.
 */
#pragma once
#include "bt_link.h"

enum bt_action { BT_NONE, BT_TOGGLE, BT_PAIR, BT_DISABLE, BT_PICK_1 };
struct bt_gesture {
	uint32_t down, up;
	unsigned taps;
	bool held, third, fired, blocked;
};

/* Called every UI tick with a debounced FN. A chord cancels the whole
 * sequence until release. Triple tap toggles. A held third press follows
 * Tape Looper's 1 s search / 3 s radio-off gesture. */
static inline enum bt_action bt_gesture_step(struct bt_gesture *g,
                                           uint32_t now, bool fn, bool blocked)
{
	if (blocked) {
		g->blocked = true;
		g->taps = 0;
	}
	if (g->blocked) {
		if (!fn) *g = (struct bt_gesture){0};
		return BT_NONE;
	}
	if (fn && !g->held) {
		if (now - g->up > 350) g->taps = 0;
		g->down = now;
		g->held = true;
		g->third = g->taps == 2;
	}
	uint32_t age = now - g->down;
	if (fn && g->third) {
		if (age >= 3000) {
			g->blocked = true;
			return BT_DISABLE;
		}
		if (!g->fired && age >= 1000) {
			g->fired = true;
			return BT_PAIR;
		}
	}
	if (!fn && g->held) {
		bool tap = age >= 25 && age < 300;
		bool toggle = g->third && tap && !g->fired;
		g->taps = tap && !g->third ? g->taps + 1 : 0;
		g->up = now;
		g->held = g->third = g->fired = false;
		if (toggle) return BT_TOGGLE;
	}
	return BT_NONE;
}

static inline unsigned bt_breathe(uint32_t ms)
{
	static const uint8_t ease[] = {0,2,8,18,30,44,61,78,96,114,131,148,162,174,184,190,192};
	unsigned x = ms % 2400;
	if (x > 1200) x = 2400 - x;
	unsigned i = x / 75;
	unsigned y = i == 16 ? 192 : ease[i] + (ease[i + 1] - ease[i]) * (x % 75) / 75;
	return (y * 255 + 96) / 192;
}

static inline bool bt_pattern(enum bt_phase phase, unsigned count,
                              uint32_t age, uint8_t leds[4])
{
	unsigned mask = 15, duty = 255;
	if (phase == BT_CHOICE) {
		mask = (1u << count) - 1;
		duty = age % 750 < 500 ? 255 : 32;
	} else if (phase == BT_LIVE || phase == BT_OFF || phase == BT_FAILED) {
		if (age >= 1000) return false;
		if (phase == BT_FAILED) mask = (age / 125) & 1 ? 15 : 0;
		else mask = phase == BT_LIVE ? (1u << (age / 250)) : (8u >> (age / 250));
	} else {
		duty = bt_breathe(age);
	}
	for (int i = 0; i < 4; i++) leds[i] = mask & (1u << i) ? duty : 0;
	return true;
}
