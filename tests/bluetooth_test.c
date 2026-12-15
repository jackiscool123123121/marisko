/* Run with cc -std=c11 -Iapp/src tests/bluetooth_test.c app/src/bt_link.c -o /tmp/bt-test */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "bt_controls.h"

static struct bt_link b;
static struct { unsigned op, n, sent; uint8_t p[256]; } tx;

void bt_send(uint16_t op, const uint8_t *p, uint16_t n)
{
	assert((op == 5 && n >= 2 && n <= sizeof(tx.p)) ||
	       (op == 7 && n == 1 && p[0] <= 1) ||
	       (op == 0x501 && n == 7 && p[6] == 0) ||
	       (op == 0x503 && n == 4 && p[2] == 3 && p[3] == 1) ||
	       (op == 0xff02 && !n));
	tx.op = op;
	tx.n = n;
	if (n) memcpy(tx.p, p, n);
	tx.sent++;
}

static void frame(uint32_t now, uint16_t op, const void *p, uint16_t n)
{
	const uint8_t *data = p;
	uint8_t hdr[] = {0x19, (uint8_t)op, op >> 8, (uint8_t)n, n >> 8};
	for (unsigned i = 0; i < sizeof(hdr); i++) bt_receive(&b, now, hdr + i, 1);
	for (unsigned i = 0; i < n; i++) bt_receive(&b, now, data + i, 1);
}

static void tap(struct bt_gesture *g, uint32_t t, unsigned duration, enum bt_action action)
{
	assert(bt_gesture_step(g, t, true, false) == BT_NONE);
	assert(bt_gesture_step(g, t + duration, false, false) == action);
}

static void gestures(void)
{
	struct bt_gesture g = {0};
	tap(&g, 0, 50, BT_NONE);
	tap(&g, 125, 50, BT_NONE);
	tap(&g, 250, 50, BT_TOGGLE);
	tap(&g, 1100, 25, BT_NONE);
	tap(&g, 1475, 299, BT_NONE);
	assert(!bt_gesture_step(&g, 2000, true, false) && g.third);
	assert(!bt_gesture_step(&g, 2999, true, false));
	assert(bt_gesture_step(&g, 3000, true, false) == BT_PAIR);
	assert(!bt_gesture_step(&g, 3020, true, false));
	assert(bt_gesture_step(&g, 5000, true, false) == BT_DISABLE);
	assert(!bt_gesture_step(&g, 5600, false, false));
	tap(&g, 6000, 40, BT_NONE);
	tap(&g, 6391, 40, BT_NONE); /* late */
	tap(&g, 6500, 40, BT_NONE);
	assert(!bt_gesture_step(&g, 6600, true, false));
	assert(!bt_gesture_step(&g, 6610, true, true)); /* FN+rocker */
	assert(!bt_gesture_step(&g, 9800, true, false));
	assert(!bt_gesture_step(&g, 9810, false, false));
	tap(&g, 9900, 24, BT_NONE); /* bounce */
	tap(&g, 10000, 70, BT_NONE);
	tap(&g, 10100, 70, BT_NONE);
	tap(&g, 10200, 300, BT_NONE);
	tap(&g, 12000, 3500, BT_NONE); /* ordinary power hold */
	tap(&g, UINT32_MAX-200, 70, BT_NONE);
	tap(&g, UINT32_MAX-60, 70, BT_NONE);
	tap(&g, 100, 70, BT_TOGGLE);
	uint8_t leds[4];
	assert(bt_pattern(BT_INQUIRY, 0, 1200, leds));
	for (size_t i = 0; i < 4; i++) assert(leds[i] == 255);
	for (int t = 0; t < 2400; t++) assert(bt_breathe(t) <= 255);
	assert(bt_pattern(BT_CHOICE, 2, 100, leds) && leds[0] && leds[1] && !leds[2]);
	assert(bt_pattern(BT_LIVE, 1, 775, leds) && leds[3] && !leds[0]);
	assert(bt_pattern(BT_OFF, 1, 775, leds) && leds[0] && !leds[3]);
	assert(!bt_pattern(BT_FAILED, 0, 1000, leds));
	puts("PASS  FN timing, debounce limits, hold, chord cancellation, rollover, LEDs");
}

static const uint8_t buds[] = {11,22,33,44,55,66, 0x18,4,0x24,216, 5,9,'B','u','d','s'};
static const uint8_t open_evt[] = {11,22,33,44,55,66, 0x01,0x02,0};
static const uint8_t speaker[] = {42,21,33,44,55,66, 0x14,4,4,215};
static const uint8_t phone[] = {1,2,3,4,5,6, 0x0c,2,0x20,253};

static void scan(void)
{
	bt_begin(&b, 0, true);
	assert(b.phase == BT_BOOT);
	frame(200, 5, NULL, 0);
	assert(b.phase == BT_INQUIRY && tx.op == 7 && tx.p[0] == 1);
	frame(210, 6, phone, sizeof(phone));
	frame(211, 6, buds, 9);
	frame(212, 6, (uint8_t[10]){[7]=4}, 10);
	assert(b.count == 0);
	frame(220, 6, buds, sizeof(buds));
	frame(221, 6, buds, sizeof(buds));
	assert(b.count == 1 && !strcmp(b.targets[0].name, "Buds"));
}

static void pairing(void)
{
	scan();
	frame(250, 7, NULL, 0);
	assert(b.phase == BT_CONNECT && tx.op == 0x501 && !memcmp(buds, tx.p, 6));
	frame(300, 0x502, speaker, sizeof(speaker));
	frame(330, 0x507, open_evt+6, 2);
	assert(b.phase == BT_CONNECT);
	uint8_t sample[256] = {0,1,2,3,0x19,0x07,5,0,0};
	frame(350, 4, sample, sizeof(sample));
	assert(!b.dirty);
	frame(400, 0x502, open_evt, sizeof(open_evt));
	assert(b.phase == BT_PREROLL);
	bt_tick(&b, 599);
	assert(b.phase == BT_PREROLL);
	bt_tick(&b, 600);
	assert(b.phase == BT_START && tx.op == 0x503 && !memcmp(tx.p,"\1\2\3\1",4));
	frame(650, 0x507, "\1\0", 2);
	assert(b.phase == BT_START && !b.dirty);
	frame(670, 0x507, open_evt+6, 2);
	assert(b.phase == BT_LIVE && b.dirty && bt_valid_bond(&b.saved));
	assert(!memcmp(sample, b.saved.data, sizeof(sample)));
	b.dirty = false;
	frame(700, 0x505, "\3\0", 2);
	assert(b.phase == BT_LIVE);
	frame(710, 0x505, open_evt+6, 2);
	assert(b.phase == BT_FAILED && b.error == BT_LOST);
	bt_begin(&b, 1000, false);
	frame(1200, 5, NULL, 0);
	assert(b.phase == BT_RESTORE && tx.op == 5 && !memcmp(sample, tx.p, 256));
	bt_tick(&b, 1349);
	assert(b.phase == BT_RESTORE);
	bt_tick(&b, 1350);
	assert(b.phase == BT_CONNECT && tx.op == 0x501 && !memcmp(tx.p, buds, 6));
	for (unsigned i = 0; i < 2; i++) {
		frame(1400+i*2600, 0x504, NULL, 0);
		assert(b.phase == BT_RESTORE);
		bt_tick(&b, 3900+i*2600);
		assert(b.phase == BT_CONNECT);
	}
	frame(6800, 0x504, NULL, 0);
	assert(b.phase == BT_FAILED && b.attempts == 3);
	puts("PASS  discovery, fragmented framing, valid peer and handle, stereo start, loss, reconnect");
	scan();
	frame(222, 6, speaker, sizeof(speaker));
	frame(230, 7, NULL, 0);
	assert(b.phase == BT_CHOICE && b.count == 2 && b.targets[0].addr[0] == 11);
	bt_choose(&b, 240, 2);
	assert(b.phase == BT_CHOICE);
	bt_choose(&b, 241, 1);
	assert(b.phase == BT_CONNECT && tx.op == 0x501 && !memcmp(tx.p, speaker, 6));
	frame(250, 4, sample, 16);
	frame(260, 0x503, NULL, 0);
	assert(b.phase == BT_FAILED && !b.dirty && !memcmp(b.saved.addr, buds, 6));
	puts("PASS  multiple receivers, explicit selection, failed pairing preserves previous bond");
}

static void timeouts(void)
{
	bt_begin(&b, UINT32_MAX - 1999, true);
	bt_tick(&b, 0);
	assert(tx.op == 0xff02);
	bt_tick(&b, 2000);
	assert(b.error == BT_NO_RADIO);
	bt_begin(&b, 0, true);
	frame(100,5,NULL,0);
	bt_tick(&b, 20100);
	assert(b.error == BT_NO_RECEIVER && tx.op == 7 && !tx.p[0]);
	scan();
	frame(222,6,speaker,sizeof(speaker));
	frame(223,7,NULL,0);
	bt_tick(&b, 30223);
	assert(b.error == BT_NO_SELECTION);
	scan();
	frame(250,7,NULL,0);
	bt_tick(&b,20250);
	assert(b.error == BT_LINK_FAILED);
	scan();
	frame(250,7,NULL,0);
	frame(260,0x502,open_evt,sizeof(open_evt));
	bt_tick(&b,460);
	bt_tick(&b,6460);
	assert(b.error == BT_START_FAILED);
	puts("PASS  bounded boot, discovery, selection, connection and startup timeouts");
}

static void noise(void)
{
	uint32_t x = 42;
	uint8_t chunk[80];
	for (unsigned i = 0; i < 25000; i++) {
		if (!(i % 25)) bt_begin(&b, i, true);
		for (size_t j = 0; j < sizeof(chunk); j++) {
			x = x * 1664525 + 1013904223;
			chunk[j] = x >> 24;
		}
		bt_receive(&b, i, chunk, sizeof(chunk));
		assert(b.used < sizeof(b.packet) && b.count <= BT_TARGETS);
		assert(b.phase != BT_LIVE);
	}
	puts("PASS  two million bytes of deterministic UART noise");
}

int main(void)
{
	gestures();
	pairing();
	timeouts();
	noise();
	return 0;
}
