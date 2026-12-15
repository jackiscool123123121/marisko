#pragma once
#include "bt_controls.h"

/* Main thread owns hardware, protocol and persistence. */
void bluetooth_init(void);
void bluetooth_poll(bool uploading);
void bluetooth_shutdown(void);
bool bluetooth_mute_local(void);
bool bluetooth_preparing(void);
void bluetooth_diag(uint8_t data[120]);

/* UI thread only. */
void bluetooth_request(enum bt_action action);
bool bluetooth_selecting(void);
bool bluetooth_leds(uint32_t now, uint8_t leds[4]);
