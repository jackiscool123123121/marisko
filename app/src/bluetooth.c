/*
 * SP-1 factory radio adapter. UART pin sequencing and DMA approach adapted
 * from chattock/sp1-tape-looper, factory settings from chillingartist/sp-mix.
 * See LICENSES/. No radio programming, SPI access or audio over UART.
 */
#include "bluetooth.h"
#include "audio.h"
#include "util.h"
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/fs/nvs.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/ring_buffer.h>
#include <zephyr/sys/byteorder.h>
#include <string.h>

#define RESET_PIN 10
#define RTS_PIN 1
#define BOND_NODE DT_NODELABEL(bt_bond_partition)
#define BOND_ID 0x4d42
BUILD_ASSERT(DT_REG_ADDR(BOND_NODE) == 0xdd000 && DT_REG_SIZE(BOND_NODE) == 8192);
BUILD_ASSERT(DT_REG_ADDR(DT_NODELABEL(app_partition)) +
             DT_REG_SIZE(DT_NODELABEL(app_partition)) == DT_REG_ADDR(BOND_NODE));

#ifdef CONFIG_PARTITION_MANAGER_ENABLED
#include <pm_config.h>
BUILD_ASSERT(PM_NVS_STORAGE_ADDRESS == DT_REG_ADDR(BOND_NODE));
BUILD_ASSERT(PM_NVS_STORAGE_SIZE == DT_REG_SIZE(BOND_NODE));
#endif

static struct nvs_fs fs = {
	.flash_device = DEVICE_DT_GET(DT_NODELABEL(flash_controller)),
	.offset = DT_REG_ADDR(BOND_NODE),
	.sector_size = 4096, .sector_count = 2,
};
static struct bt_link link;
static bool storage_ok, storage_error, radio_ok;
static const struct device *const radio = DEVICE_DT_GET(DT_NODELABEL(uart0));
static atomic_t request, view, view_since;
static atomic_t receiving, rx_fault;
static uint8_t dma[2][256] __aligned(4);
static bool busy[2];
RING_BUF_DECLARE(control_rx, 1536);
static enum { DOWN, RESETTING, STRAPPED, RUNNING } power;
static uint32_t power_since, queue_barrier;
static bool drain_local;

/* Two dedicated pages inside the Marisko app slot. Never ask NVS to
 * re-initialize a foreign region. A blank one stays untouched until pairing. */
static void storage_init(void)
{
	if (!device_is_ready(fs.flash_device)) return;
	bool owned = false;
	for (int i = 0; i < 2; i++) {
		uint32_t word;
		if (flash_read(fs.flash_device, fs.offset + i * fs.sector_size,
		               &word, sizeof(word))) return;
		if (word == BT_BOND_MAGIC) owned = true;
		else if (word != UINT32_MAX) return;
	}
	if (!owned) {
		/* Some other apps use part of our image area. Refuse to format
		 * anything but two completely blank pages on first pairing. */
		uint32_t words[32];
		for (unsigned i = 0; i < DT_REG_SIZE(BOND_NODE); i += sizeof(words)) {
			if (flash_read(fs.flash_device, fs.offset + i, words, sizeof(words))) return;
			for (unsigned j = 0; j < ARRAY_SIZE(words); j++)
				if (words[j] != UINT32_MAX) return;
		}
		storage_ok = true;
		return;
	}
	storage_ok = true;
	if (nvs_mount(&fs)) {
		storage_ok = false;
		return;
	}
	if (nvs_read(&fs, BOND_ID, &link.saved, sizeof(link.saved)) != sizeof(link.saved)
	    || !bt_valid_bond(&link.saved))
		link.saved = (struct bt_bond){0};
}

static void save_if_needed(void)
{
	if (!link.dirty || !storage_ok || storage_error) return;
	if ((!fs.ready && nvs_mount(&fs)) ||
	    nvs_write(&fs, BOND_ID, &link.saved, sizeof(link.saved)) < 0) {
		storage_error = true;
		return;
	}
	link.dirty = false;
}

/* Single producer in the UART callback. Keep parsing, sending, LED policy,
 * codec I/O and storage out of interrupt context. */
static void uart_event(const struct device *dev, struct uart_event *event, void *ctx)
{
	ARG_UNUSED(ctx);
	switch (event->type) {
	case UART_RX_RDY: {
		const uint8_t *p = event->data.rx.buf + event->data.rx.offset;
		size_t n = event->data.rx.len;
		if (ring_buf_put(&control_rx, p, n) != n) atomic_set(&rx_fault, 1);
		break;
	}
	case UART_RX_BUF_REQUEST:
		for (int i = 0; i < 2; i++) {
			if (busy[i]) continue;
			busy[i] = true;
			if (uart_rx_buf_rsp(dev, dma[i], sizeof(dma[i]))) {
				busy[i] = false;
				atomic_set(&rx_fault, 2);
			}
			break;
		}
		break;
	case UART_RX_BUF_RELEASED:
		for (int i = 0; i < 2; i++)
			if (event->data.rx_buf.buf == dma[i]) busy[i] = false;
		break;
	case UART_RX_STOPPED:
		atomic_set(&rx_fault, 3);
		break;
	case UART_RX_DISABLED:
		atomic_clear(&receiving);
		break;
	default: break;
	}
}

void bt_send(uint16_t op, const uint8_t *payload, uint16_t n)
{
	if (power != RUNNING || n > BT_MAX_DATA) return;
	uint8_t header[] = {0x19, op & 255, op >> 8, n & 255, n >> 8};
	for (size_t i = 0; i < sizeof(header); i++) uart_poll_out(radio, header[i]);
	for (size_t i = 0; i < n; i++) uart_poll_out(radio, payload[i]);
}

static void power_down(void)
{
	NRF_P0->OUTCLR = BIT(RESET_PIN);
	NRF_P0->PIN_CNF[RESET_PIN] = GPIO_OUT_CNF;
	NRF_P1->OUTCLR = BIT(RTS_PIN);
	NRF_P1->PIN_CNF[RTS_PIN] = GPIO_OUT_CNF;
	if (atomic_get(&receiving)) uart_rx_disable(radio);
	power = DOWN;
}

void bluetooth_init(void)
{
	power_down();
	radio_ok = device_is_ready(radio) && !uart_callback_set(radio, uart_event, NULL);
	storage_init();
}

void bluetooth_shutdown(void)
{
	power_down();
	save_if_needed();
}

static void start(bool fresh, uint32_t now)
{
	power_down();
	bt_begin(&link, now, fresh);
	if (!radio_ok || !audio_running()) {
		bt_fail(&link, now, radio_ok ? BT_NO_I2S : BT_UART);
		return;
	}
	/* Normal app boot requires module CTS high at reset release. */
	NRF_P1->OUTSET = BIT(RTS_PIN);
	power_since = now;
	power = RESETTING;
}

static void service(uint32_t now)
{
	uint32_t age = now - power_since;
	if (power == RESETTING && age >= 100) {
		if (atomic_get(&receiving)) {
			if (age > 1000) bt_fail(&link, now, BT_UART);
			return;
		}
		ring_buf_reset(&control_rx);
		atomic_clear(&rx_fault);
		busy[0] = true;
		busy[1] = false;
		atomic_set(&receiving, 1);
		if (uart_rx_enable(radio, dma[0], sizeof(dma[0]), 2000)) {
			atomic_clear(&receiving);
			bt_fail(&link, now, BT_UART);
			return;
		}
		NRF_P0->OUTSET = BIT(RESET_PIN);
		power_since = now;
		power = STRAPPED;
	} else if (power == STRAPPED && age >= 50) {
		NRF_P1->OUTCLR = BIT(RTS_PIN);
		power = RUNNING;
	}
	if (power != RUNNING) return;
	if (atomic_get(&rx_fault) || !atomic_get(&receiving)) {
		bt_fail(&link, now, BT_UART);
		return;
	}
	uint8_t block[64];
	/* Bound even a noisy UART so the watchdog and USB are always serviced. */
	for (int i = 0; i < 24; i++) {
		size_t n = ring_buf_get(&control_rx, block, sizeof(block));
		if (!n) break;
		bt_receive(&link, now, block, n);
	}
	/* Time alone cannot prove the old full-level blocks have drained.
	 * Do not start a stalled stream or present it as a live connection. */
	if (link.phase == BT_PREROLL && !audio_queue_passed(queue_barrier)) {
		if (now - link.since > 2000) bt_fail(&link, now, BT_NO_I2S);
		return;
	}
	bt_tick(&link, now);
}

void bluetooth_poll(bool uploading)
{
	uint32_t now = k_uptime_get_32();
	enum bt_action action = atomic_set(&request, BT_NONE);
	enum bt_phase old = link.phase;
	if (uploading)
		action = power != DOWN && old != BT_LIVE ? BT_DISABLE : BT_NONE;
	if (action == BT_DISABLE || (action == BT_TOGGLE && power != DOWN)) {
		power_down();
		link.phase = BT_OFF;
		link.error = BT_OK;
	} else if (action == BT_PAIR || action == BT_TOGGLE) {
		start(action == BT_PAIR, now);
	} else if (action >= BT_PICK_1) {
		bt_choose(&link, now, action - BT_PICK_1);
	}
	service(now);
	if (link.phase == BT_FAILED && power != DOWN) power_down();
	if (old != BT_PREROLL && link.phase == BT_PREROLL)
		queue_barrier = audio_queue_barrier();
	if (old == BT_LIVE && link.phase == BT_FAILED) {
		/* Keep both analog paths muted through the stop ramp and every
		 * previously queued frame. Never leak a wireless tail on link loss. */
		audio_pause();
		drain_local = true;
		queue_barrier = audio_queue_barrier();
	}
	if (drain_local) {
		if (audio_busy() && !audio_is_playing()) queue_barrier = audio_queue_barrier();
		else if (audio_queue_passed(queue_barrier)) drain_local = false;
	}
	if (old != link.phase || action == BT_DISABLE) {
		atomic_set(&view_since, now);
		atomic_set(&view, 1 + link.phase + (link.count << 8));
	}
	if (!uploading && !audio_busy()) save_if_needed();
}

void bluetooth_request(enum bt_action action)
{
	if (action != BT_NONE) atomic_set(&request, action);
}

bool bluetooth_mute_local(void) { return link.phase == BT_LIVE || drain_local; }
bool bluetooth_preparing(void) { return link.phase == BT_PREROLL || link.phase == BT_START; }
bool bluetooth_selecting(void) { return (atomic_get(&view) & 255) == BT_CHOICE + 1; }

bool bluetooth_leds(uint32_t now, uint8_t leds[4])
{
	unsigned v = atomic_get(&view);
	return v && bt_pattern((v & 255) - 1, v >> 8, now - atomic_get(&view_since), leds);
}

/* Versioned read-only USB response. Never include addresses or bond data. */
void bluetooth_diag(uint8_t data[120])
{
	memset(data, 0, 120);
	data[0] = 1;
	data[1] = link.phase;
	data[2] = link.error;
	data[3] = link.count;
	data[4] = bt_valid_bond(&link.saved);
	data[5] = link.dirty;
	data[6] = storage_ok && !storage_error;
	data[7] = link.status;
	sys_put_le32(link.frames, data + 8);
	sys_put_le32(link.malformed, data + 12);
	sys_put_le16(link.last_event, data + 16);
	data[18] = atomic_get(&rx_fault);
	memcpy(data + 19, link.version, 5);
	for (unsigned i = 0; i < link.count; i++)
		memcpy(data + 24 + i * BT_NAME_LEN, link.targets[i].name, BT_NAME_LEN);
}
