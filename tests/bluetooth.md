# SP-1 Bluetooth output validation

## What this build drives

The SP-1's factory CYBT-353027-02 handles Classic Bluetooth discovery,
A2DP negotiation and audio encoding. The nRF52840 sends control messages
on UART0 at 115200 baud. Stereo audio stays on the shared 48 kHz I2S bus.
Both analog outputs can be muted while the CS42L42 continues providing
the frame clock. Volume is applied to the final 24-bit stereo frames with
a short ramp. Local playback returns to unity digital gain.

The [Tape Looper release](https://github.com/chattock/sp1-tape-looper#bluetooth)
provides audio input. Marisko adopts its
[gesture timing](https://github.com/chattock/sp1-tape-looper/blob/5c5835d5e4713868b02de918d0de5885c80d3d0e/tools/capacity422/runtime/bt/runtime/gesture.h)
and [LED feedback](https://github.com/chattock/sp1-tape-looper/blob/5c5835d5e4713868b02de918d0de5885c80d3d0e/tools/capacity422/runtime/bt/runtime/lifecycle.h),
plus the separate quick triple tap. The factory radio sequence follows
[SP-Mix v0.2.0](https://github.com/chillingartist/sp-mix/blob/fdb085f0dffe5122a2007b08859e9058a97fe292/src/platform/bt.c).
Its author reports playback on stock hardware with SDK 6.4.0.61.
The Marisko build targets that factory software. A radio previously
replaced by a different application can require a different protocol.
Do not run a Tape Looper radio update for this build.

## On-device check

1. Start at low volume. Put one pair of Classic Bluetooth headphones in
   pairing mode and tap Function three times. The lights breathe together.
2. A single receiver is selected automatically. With multiple receivers,
   press one of the pulsing track buttons within 30 seconds. T1 is the
   strongest signal, then T2–T4. Signal strength alone cannot identify a
   headset. The USB status tool shows any names advertised during inquiry.
3. The four LEDs sweep when the module confirms streaming for the matching
   connection. Check both channels, all faders, volume zero, pause, resume,
   Function + Next and Function + Previous. The speaker and jack should
   remain quiet throughout wireless playback.
4. Pause and allow the bond to save. Triple tap to leave Bluetooth.
   The LEDs sweep in reverse and the current wired or speaker volume returns.
   Triple tap again to reconnect. Repeat after a power cycle.
5. With the music playing wirelessly, power off the headphones. Playback
   should pause. The speaker should stay quiet while queued samples drain.
   Press Play to resume locally.

A failed search, incompatible radio, rejected connection, missed stream
start or UART fault gives four quick flashes. Try a fresh search by
tapping twice and holding the third press for one second. A normal three-
second hold powers off the player. A three-second hold on the third press
only turns off Bluetooth.

## Read-only status

Install pyserial and run the following with the serial port free.

```sh
python3 scripts/bluetooth_status.py -c 30
```

The script requests only Bluetooth status (0x13) and audio counters (0x0F).
It does not initiate discovery or change playback, storage or firmware.
No radio programming, arbitrary UART forwarding or pairing-record export
commands are included. Status can contain advertised receiver names.
To check stuttering, compare the recovery, write failure and CRC counts
before and after the gesture. These counters are cumulative.

Bluetooth status version 1 has 120 bytes. Offsets 0–7 hold version, state,
error, receiver count, bond present, save pending, storage available and last
radio command status. Offsets 8 and 12 hold little-endian 32-bit event and
malformed-frame counts. Offsets 16–17 hold the last event code. Offset 18
holds a UART fault code. Offsets 19–23 hold the radio version if available.
Offsets 24–119 hold four 24-byte receiver names in track order.

## Storage

There are no writes to the Bluetooth module's flash or to the music disk
for Bluetooth pairing. After a successful stream start, one headset's
pairing record can be saved on the nRF52840. An idle transport or normal
shutdown permits a pending save. Repeated identical records do not trigger
extra writes. Zephyr NVS uses two 4 KiB pages at 0xdd000–0xdefff inside
the old application area. It checks record CRCs. Pairing information is
private to the device and is not encrypted at rest. If the area is
unavailable, the session still works without persistent reconnect.

A clean build picks up `app/pm_static.yml`. The stripped application begins
at 0x20000 and ends before the pairing pages. Use the project's normal
application-only build instructions. The existing repository binary is
older than these changes.

## Reproduce the automated checks

From the repository root after building, with Unicorn, Capstone and
pyelftools installed for Python, run the following.

```sh
cc -std=c11 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined \
  -Iapp/src tests/bluetooth_test.c app/src/bt_link.c -o /tmp/marisko-bt-test
/tmp/marisko-bt-test
elf=build/app/zephyr/zephyr.elf
python3 tests/bluetooth_sim.py "$elf"
python3 tests/transport_sim.py "$elf"
BT_LEVEL=3 python3 tests/transport_sim.py "$elf"
BT_LEVEL=7 PITCH_TEST=1 python3 tests/transport_sim.py "$elf"
BT_LEVEL=0 python3 tests/transport_sim.py "$elf"
BT_LEVEL=3 SLOW_CARD=1 python3 tests/transport_sim.py "$elf"
```

The C tests check button timing, status transitions, byte-by-byte UART
framing, duplicate receivers, retry limits, timeouts and two million
bytes of deterministic noise. The Cortex-M4 simulator runs the linked
UI, UART callbacks, pairing logic, I2S gain code and Zephyr NVS. It
injects synthetic radio events and models the clock, GPIO, flash and
codec calls. It covers both flash pages across 40 pairing changes.
Tests use synthetic records and never open a USB device.

## Bluetooth v2 results

| Check | Result |
| --- | --- |
| Stripped image | 94,440 bytes |
| Static RAM including reserved stacks | 256,312 of 262,144 bytes |
| RAM remaining | 5,832 bytes |
| Mixer stack touched | 208 of 2,048 bytes |
| UI stack touched in simulated calls | 272 of 1,024 bytes |
| Main stack touched in simulated calls | 256 of 4,096 bytes |
| Estimated 2.5× mixer CPU, local / Bluetooth | 35.6% / 36.7% |
| 300–550 µs per block | Zero modeled underruns |
| 1,048 µs per block, slow storage control | 49 modeled underruns |
| 375 Hz / 750 Hz test tones during fast-forward | 472.47 Hz / 944.94 Hz |

The mixer model reserves 10% for other work and charges storage separately.
See [transport validation](transport.md) for assumptions. The slow control
demonstrates that sustained 2.5× depends on the faster read path.
Stack high-water readings cover simulated calls only. These tests cannot
measure real radio range, headset latency, codec behavior or actual card
speed. The physical listening check is separate.
