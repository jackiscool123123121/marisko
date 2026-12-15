/*
 * Factory WICED A2DP source. Packet layout, power sequence and reconnect
 * behavior based on chillingartist/sp-mix (see LICENSES/sp-mix.txt).
 * Audio always comes from the shared I2S bus. No HCI passthrough.
 */
#include "bt_link.h"
#include <string.h>

enum {
	PUSH_BOND = 0x0005, INQUIRY = 0x0007, CONNECT_I2S = 0x0501,
	START_STEREO = 0x0503, VERSION = 0xff02,
};
enum {
	EV_STATUS = 1, EV_BOND = 4, EV_READY = 5, EV_FOUND = 6, EV_DONE = 7,
	EV_PAIRED = 8, EV_ERROR = 12, EV_AUDIO_STATUS = 0x501,
	EV_OPEN = 0x502, EV_NO_SERVICE = 0x503, EV_FAILED = 0x504,
	EV_CLOSED = 0x505, EV_STARTED = 0x507, EV_STOPPED = 0x508,
};

static uint16_t le16(const uint8_t *p)
{
	return p[0] | ((uint16_t)p[1] << 8);
}

static bool valid_addr(const uint8_t *p)
{
	static const uint8_t zero[6], ones[6] = {255,255,255,255,255,255};
	return memcmp(p, zero, 6) && memcmp(p, ones, 6);
}

bool bt_valid_bond(const struct bt_bond *bond)
{
	return bond->magic == BT_BOND_MAGIC && valid_addr(bond->addr) &&
	       bond->len >= 2 && bond->len <= sizeof(bond->data);
}

static void change(struct bt_link *b, uint32_t now, enum bt_phase phase)
{
	b->phase = phase;
	b->since = now;
}

void bt_fail(struct bt_link *b, uint32_t now, enum bt_error error)
{
	if (b->phase == BT_FAILED) return;
	b->error = error;
	change(b, now, BT_FAILED);
}

void bt_begin(struct bt_link *b, uint32_t now, bool fresh)
{
	b->pending = (struct bt_bond){0};
	b->restore = !fresh && bt_valid_bond(&b->saved);
	b->error = BT_OK;
	b->attempts = b->count = b->status = 0;
	b->used = b->want = b->discard = b->handle = b->last_event = 0;
	b->queried = false;
	memset(b->version, 0, sizeof(b->version));
	memset(b->targets, 0, sizeof(b->targets));
	change(b, now, BT_BOOT);
}

static void ready(struct bt_link *b, uint32_t now)
{
	if (b->restore) {
		/* Restore only the last successful headset's RAM record. */
		bt_send(PUSH_BOND, b->saved.data, b->saved.len);
		change(b, now, BT_RESTORE);
	} else {
		bt_send(INQUIRY, (uint8_t[]){1}, 1);
		change(b, now, BT_INQUIRY);
	}
}

static void connect(struct bt_link *b, uint32_t now, const uint8_t addr[6])
{
	uint8_t p[7] = {0}; /* byte 6 = route 0, I2S */
	memcpy(p, addr, 6);
	memcpy(b->pending.addr, addr, 6);
	b->pending.magic = BT_BOND_MAGIC;
	++b->attempts;
	change(b, now, BT_CONNECT);
	bt_send(CONNECT_I2S, p, sizeof(p));
}

void bt_choose(struct bt_link *b, uint32_t now, unsigned index)
{
	if (b->phase == BT_CHOICE && index < b->count)
		connect(b, now, b->targets[index].addr);
}

/* Classic Class of Device, followed by optional extended inquiry fields.
 * Ignore phones/computers with an Audio service, deduplicate addresses,
 * and retain up to four receivers, strongest first. */
static void found(struct bt_link *b, const uint8_t *p, uint16_t n)
{
	if (n < 10 || !valid_addr(p)) return;
	unsigned major = p[7] & 31u, minor = (p[6] >> 2) & 63u;
	bool sink = major == 4 && (minor == 0 || minor == 1 || minor == 2 ||
	                          (minor >= 5 && minor <= 8) || (p[8] & 4));
	struct bt_target t = { .rssi = (int8_t)p[9] };
	memcpy(t.addr, p, 6);
	for (unsigned i = 10; i < n && p[i] && i + p[i] < n; i += p[i] + 1) {
		uint8_t type = p[i + 1];
		if (type == 8 || type == 9) {
			for (unsigned j = 0; j + 1 < p[i] && j + 1 < sizeof(t.name); j++) {
				uint8_t ch = p[i + 2 + j];
				t.name[j] = ch >= 32 && ch <= 126 ? (char)ch : '?';
			}
		} else if (type == 2 || type == 3) {
			for (unsigned j = 2; j < p[i]; j += 2)
				if (le16(p + i + j) == 0x110b) sink = true;
		}
	}
	if (!sink) return;
	unsigned i;
	for (i = 0; i < b->count; i++)
		if (!memcmp(b->targets[i].addr, p, 6)) break;
	if (i < b->count) {
		if (b->targets[i].rssi > t.rssi) t.rssi = b->targets[i].rssi;
		if (!t.name[0]) memcpy(t.name, b->targets[i].name, sizeof(t.name));
	} else if (i == BT_TARGETS) {
		if (b->targets[--i].rssi >= t.rssi) return;
	} else {
		b->count++;
	}
	while (i && b->targets[i - 1].rssi < t.rssi) {
		b->targets[i] = b->targets[i - 1];
		i--;
	}
	b->targets[i] = t;
}

static void finish_search(struct bt_link *b, uint32_t now)
{
	if (b->count == 1) connect(b, now, b->targets[0].addr);
	else if (b->count > 1) change(b, now, BT_CHOICE);
	else bt_fail(b, now, BT_NO_RECEIVER);
}

static void save_bond(struct bt_link *b)
{
	if (bt_valid_bond(&b->pending) &&
	    memcmp(&b->pending, &b->saved, sizeof(b->saved))) {
		b->saved = b->pending;
		b->dirty = true;
	}
}

static void link_failed(struct bt_link *b, uint32_t now)
{
	if (b->restore && b->phase == BT_CONNECT && b->attempts < 3) {
		b->pending.len = 0;
		change(b, now, BT_RESTORE);
	} else {
		bt_fail(b, now, b->phase == BT_LIVE ? BT_LOST : BT_LINK_FAILED);
	}
}

static void event(struct bt_link *b, uint32_t now, uint16_t op,
                  const uint8_t *p, uint16_t n)
{
	b->frames++;
	b->last_event = op;
	switch (op) {
	case EV_READY:
		if (n != 0) break;
		if (b->phase != BT_BOOT) {
			bt_fail(b, now, BT_LOST);
			break;
		}
		ready(b, now);
		break;
	case VERSION:
		if (n < 9) break;
		memcpy(b->version, p, sizeof(b->version));
		if (b->phase == BT_BOOT && b->queried) {
			if (memchr(p + 9, 5, n - 9)) ready(b, now);
			else bt_fail(b, now, BT_UNSUPPORTED);
		}
		break;
	case EV_STATUS:
	case EV_AUDIO_STATUS:
		if (n) b->status = p[0];
		if (n && p[0] > 1 && op == EV_AUDIO_STATUS &&
		    (b->phase == BT_START || b->phase == BT_CONNECT))
			bt_fail(b, now, b->phase == BT_START ? BT_START_FAILED : BT_LINK_FAILED);
		break;
	case EV_FOUND:
		if (b->phase == BT_INQUIRY) found(b, p, n);
		break;
	case EV_DONE:
		if (b->phase != BT_INQUIRY) break;
		if (!b->count && now - b->since < 12000)
			bt_send(INQUIRY, (uint8_t[]){1}, 1);
		else finish_search(b, now);
		break;
	case EV_BOND:
		/* No key material in USB diagnostics. Commit only after START. */
		if (b->phase < BT_CONNECT || b->phase > BT_LIVE || n < 2) break;
		memset(b->pending.data, 0, sizeof(b->pending.data));
		memcpy(b->pending.data, p, n);
		b->pending.len = n;
		if (b->phase == BT_LIVE) save_bond(b);
		break;
	case EV_PAIRED:
		if (n >= 7 && p[0] && b->phase == BT_CONNECT &&
		    !memcmp(p + 1, b->pending.addr, 6)) link_failed(b, now);
		break;
	case EV_OPEN:
		if (b->phase != BT_CONNECT || n < 8 || memcmp(p, b->pending.addr, 6)) break;
		b->handle = le16(p + 6);
		/* Drain the queued full-scale I2S blocks before asking the
		 * transmitter to start. The local outputs stay enabled. */
		change(b, now, BT_PREROLL);
		break;
	case EV_STARTED:
		if (b->phase != BT_START || n < 2 || le16(p) != b->handle) break;
		change(b, now, BT_LIVE);
		save_bond(b);
		break;
	case EV_FAILED:
	case EV_NO_SERVICE:
		if (b->phase == BT_CONNECT) link_failed(b, now);
		break;
	case EV_CLOSED:
	case EV_STOPPED:
		if (b->phase >= BT_PREROLL && b->phase <= BT_LIVE &&
		    (!n || (n >= 2 && le16(p) == b->handle))) link_failed(b, now);
		else if (op == EV_CLOSED && b->phase == BT_CONNECT) link_failed(b, now);
		break;
	case EV_ERROR:
		bt_fail(b, now, BT_LOST);
		break;
	}
}

void bt_receive(struct bt_link *b, uint32_t now, const uint8_t *bytes, size_t n)
{
	if ((b->used || b->discard) && now - b->last_rx > 250) {
		b->used = b->discard = 0;
		b->malformed++;
	}
	b->last_rx = now;
	while (n-- && b->phase != BT_FAILED && b->phase != BT_OFF) {
		uint8_t c = *bytes++;
		if (b->discard) {
			b->discard--;
			continue;
		}
		if (!b->used && c != 0x19) continue;
		b->packet[b->used++] = c;
		if (b->used < 5) continue;
		if (b->used == 5) {
			b->want = le16(b->packet + 3);
			if (b->want > BT_MAX_DATA) {
				/* A long trace can contain 0x19. Discard the entire body
				 * so it cannot be mistaken for a control event. */
				b->discard = b->want;
				b->malformed++;
				b->used = 0;
				continue;
			}
		}
		if (b->used == 5 + b->want) {
			event(b, now, le16(b->packet + 1), b->packet + 5, b->want);
			b->used = 0;
		}
	}
}

void bt_tick(struct bt_link *b, uint32_t now)
{
	uint32_t age = now - b->since;
	switch (b->phase) {
	case BT_BOOT:
		if (age >= 4000) bt_fail(b, now, BT_NO_RADIO);
		else if (age >= 1200 && !b->queried) {
			b->queried = true;
			bt_send(VERSION, NULL, 0);
		}
		break;
	case BT_RESTORE:
		if (age >= (b->attempts ? 2500u : 150u)) connect(b, now, b->saved.addr);
		break;
	case BT_INQUIRY:
		if (age >= 20000) {
			bt_send(INQUIRY, (uint8_t[]){0}, 1);
			finish_search(b, now);
		}
		break;
	case BT_CHOICE:
		if (age >= 30000) bt_fail(b, now, BT_NO_SELECTION);
		break;
	case BT_CONNECT:
		if (age >= 20000) bt_fail(b, now, BT_LINK_FAILED);
		break;
	case BT_PREROLL:
		if (age >= 200) {
			uint8_t cmd[] = {(uint8_t)b->handle, (uint8_t)(b->handle >> 8),
			                 3, 1}; /* 48 kHz, stereo */
			change(b, now, BT_START);
			bt_send(START_STEREO, cmd, sizeof(cmd));
		}
		break;
	case BT_START:
		if (age >= 6000) bt_fail(b, now, BT_START_FAILED);
		break;
	default: break;
	}
}
