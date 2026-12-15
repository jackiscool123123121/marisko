/* Factory CYBT-353027-02 WICED control protocol. No Zephyr dependencies. */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define BT_TARGETS 4
#define BT_MAX_DATA 256
#define BT_NAME_LEN 24
#define BT_BOND_MAGIC 0x3154424du  /* MBT1 */

enum bt_phase {
	BT_OFF, BT_BOOT, BT_RESTORE, BT_INQUIRY, BT_CHOICE, BT_CONNECT,
	BT_PREROLL, BT_START, BT_LIVE, BT_FAILED
};
enum bt_error {
	BT_OK, BT_UART, BT_NO_RADIO, BT_NO_RECEIVER, BT_NO_SELECTION,
	BT_LINK_FAILED, BT_START_FAILED, BT_LOST, BT_NO_I2S, BT_UNSUPPORTED
};
struct bt_bond {
	uint32_t magic;
	uint8_t addr[6];
	uint16_t len;
	uint8_t data[BT_MAX_DATA];
};
struct bt_target {
	uint8_t addr[6];
	int8_t rssi;
	char name[BT_NAME_LEN];
};
struct bt_link {
	enum bt_phase phase;
	enum bt_error error;
	uint32_t since, last_rx;
	struct bt_bond saved, pending;
	bool dirty, restore, queried;
	uint8_t count, attempts, status, version[5];
	struct bt_target targets[BT_TARGETS];
	uint16_t handle, last_event;
	uint16_t used, want, discard;
	uint8_t packet[5 + BT_MAX_DATA];
	uint32_t frames, malformed;
};

/* Provided by the board, or a capture sink in the host tests. */
void bt_send(uint16_t opcode, const uint8_t *payload, uint16_t n);
void bt_begin(struct bt_link *b, uint32_t now, bool fresh);
void bt_fail(struct bt_link *b, uint32_t now, enum bt_error error);
void bt_receive(struct bt_link *b, uint32_t now, const uint8_t *bytes, size_t n);
void bt_tick(struct bt_link *b, uint32_t now);
void bt_choose(struct bt_link *b, uint32_t now, unsigned index);
bool bt_valid_bond(const struct bt_bond *bond);
