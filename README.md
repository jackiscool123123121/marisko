# marisko

**custom firmware for the teenage engineering sp-1 stem player.**  

![GitHub Downloads (all assets, all releases)](https://img.shields.io/github/downloads/jackiscool123123121/marisko/total)

![Marisko SP-1 controls: Bluetooth, transport and power](docs/controls.svg)

[Bluetooth controls in text](#bluetooth-headphones) · [Live transport](#live-transport) · [Original illustrated guide](download.png)


named after the [marisko flower](https://en.wikipedia.org/wiki/Cypripedium_calceolus)  
originally forked from [softmodded/marisko](https://github.com/softmodded/marisko)

> **status: work in progress.** the firmware has been fixed with ai help but is not
> finished yet. flashing instructions will be added here once it is stable — for
> now i'd hold off flashing production hardware. see [releases](https://github.com/jackiscool123123121/marisko/releases).

## rome

**[rome](https://github.com/jackiscool123123121/rome)** is the companion cli — flash firmware, enter the bootloader, and manage stems on the device over USB. **it is required to use marisko.**

install it with a one-liner:

**macOS / Linux (sh):**
```
curl -sSL https://raw.githubusercontent.com/jackiscool123123121/rome/main/install.sh | sh
```

**Windows (PowerShell):**
```
irm https://raw.githubusercontent.com/jackiscool123123121/rome/main/install.ps1 | iex
```

on a fresh device you **must run `rome format` before loading any music** —
it writes the disk header (v3) that stems get stored against:

```
rome format --yes
```

then upload songs:
```
rome song add "my song" drums.wav vocals.wav bass.wav other.wav
```

## Bluetooth headphones

Use the Marisko Bluetooth build with the SP-1’s factory radio software.
It sends the live 48 kHz stereo mix, including faders, loops and transport
effects, over Bluetooth Classic A2DP. No separate radio setup is required.
The [prebuilt firmware](#prebuilt-firmware) includes this Bluetooth build.

1. Put your headphones in pairing mode. Start with the volume low.
2. **Tap Function three times** with less than 350 ms between taps.
   The four track LEDs fade together during the search. If a headset is
   already saved, three taps reconnect to it.
3. If multiple receivers are found, the available track LEDs pulse.
   Press one lit track button to choose. T1 has the strongest signal.
   To see receiver names over USB, run `python3 scripts/bluetooth_status.py`
   with pyserial installed and other serial tools closed.
4. A sweep across the four LEDs confirms streaming. Use the normal volume
   buttons. Four quick flashes mean the attempt failed.

**Three more taps** switch Bluetooth off and return to the jack or speaker.
To pair a different headset, tap twice, **hold the third press for one
second**, then release when the LEDs start breathing. Holding that third press for three seconds switches
the radio off. A single uninterrupted three-second Function hold still powers
down the player.

Bluetooth starts off after a reboot. Marisko remembers one successful bond
in the main processor's flash once playback is idle or on normal shutdown.
If that space is unavailable, pairing still works for the session.
An unexpected disconnect pauses the music and drains the wireless audio
before restoring local output. Press Play to resume.

The [Bluetooth validation notes](tests/bluetooth.md) cover compatibility,
status codes, storage and the limits of the simulations.

## features

`this project is in the very early stages of development, so as of now pretty much anything could pass as a "feature"`

- **hold function for 3s to power on/off** — symmetric with a progressive
  power-on/power-off LED animation across both led rows; a brief tap or bump
  no longer toggles power (it used to fire instantly on any press)
- **boot animation** — a light bounces across the 4 playback leds on every boot
- **upload progress indicator** — the 4 playback leds blink in quarters
  (1 lit in the first quarter of the transfer, up to all 4 near the end)
  while `rome song add` is streaming
- **volume persists across boots** — saved to the disk header on release of a
  vol +/- press, restored at boot
- **debounced buttons** — play/pause, the prev/next rocker, vol +/-, and
  track-button solo/mute all require 2 consecutive stable ladder reads before
  registering a press; a single noisy ADC sample used to be enough to fire an
  edge twice ("one click registers as two"), which on the rocker meant an
  occasional single push skipped two tracks instead of one
- **reliable large stem uploads** — the eMMC write busy-wait was ~1s, too
  short for an occasional NAND garbage-collection pause on real hardware;
  widened to ~5s so a large upload (tens of thousands of blocks) doesn't fail
  partway through
- **function button powers off** device (`SYSTEM_OFF`) and returns it to the bootloader
- **watchdog is fed** preventing bootloops
- **audio playback** — IMA-ADPCM stems decoded from eMMC and streamed to the CS42L42 / TAS2505 codecs via I2S
- **stem management over USB CDC-ACM** — songs uploaded, listed, and removed via [rome](#rome) at ~390 KB/s
- **HW stack protection** — stack overflows surface as faults instead of silent corruption

## hardware

- CYBT-353027-02 Bluetooth Classic module on UART0 and the shared I2S bus
- nRF52840 (runs a stripped [Zephyr RTOS](https://www.zephyrproject.org/) app at flash `0x20000`, app ends by `0xdcfff`, pairing pages `0xdd000–0xdefff`)
- eMMC storage for stems (eMMC protocol via `emmc.c`/`disk.c`)
- CS42L42 (headphone codec) + TAS2505 (speaker amp) over I2C/I2S
- saadc / pwm for the volume & transport ladder and playback leds

## power on / off

**hold function for 3 seconds** to turn the device off — both led rows fill
progressively over the hold as feedback, and releasing early cancels it (no
power-off, no accidental trigger from a bump or brief tap).

while off, **hold function for 3 seconds** to turn it back on — same
animation in reverse. a touch shorter than 3s is ignored and the device goes
straight back to sleep without ever spinning up audio/storage for it.

## return to bootloader

the sp-1 has no hard reset so to get back:

1. hold **function** for 3s and wait for the leds go dark, this means device shut off
2. press any button (or plug in usb) — bootloader opens
3. use the [solderless firmware utility](https://solderless.engineering) or `rome flash` to flash new firmware

> you can also trigger step 1 from the host: `rome bootloader` powers the
> device off (`SYSTEM_OFF`), then pressing **function** wakes it into the
> bootloader. this path is per the documented mechanism in the
> [sp-1 dev wiki](https://github.com/timknapen/SP-1-dev/wiki/Bootloader)
> (`SYSTEM_OFF` + a cleared `RESETREAS`) — it has not been independently
> verified against every possible bootloader build, so if it doesn't land you
> in the bootloader on your unit, fall back to the physical function-button
> hold above.

## building

see **[building.md](BUILDING.md)** for setup, compilation, and flashing instructions.

## contributing

see **[contributing.md](CONTRIBUTING.md)** for rules & guidelines.

## credits

- [Tape Looper](https://github.com/chattock/sp1-tape-looper/tree/5c5835d5e4713868b02de918d0de5885c80d3d0e) by chattock provided the Function timing, LED patterns and radio startup reference. [MIT notice](LICENSES/sp1-tape-looper.txt)
- [SP-Mix](https://github.com/chillingartist/sp-mix/tree/fdb085f0dffe5122a2007b08859e9058a97fe292) by chillingartist documented the factory WICED A2DP source, I2S routing and reconnect sequence. [MIT notice](LICENSES/sp-mix.txt)

- **[zephyr rtos](https://www.zephyrproject.org/)** + **[nrf connect sdk](https://www.nordicsemi.com/Products/Development-software/nrf-connect-sdk)** — the foundation this firmware runs on
- **[sp-1 developer wiki](https://github.com/timknapen/SP-1-dev)** by tim knapen — hardware documentation, pinouts, and bootloader specs
- **[solderless](https://solderless.engineering)** — the web-based firmware and stem loader that makes all of this possible without opening the device
- **[original marisko](https://github.com/softmodded/marisko)** the original version this was forked from
## project structure

- `app/` — firmware source (`main.c` + modular `audio` / `codec` / `emmc` / `disk` / `usb` / `leds` / `saadc` / `pwm`)
- `boards/arm/sp1/` — custom zephyr board definition for the sp-1
- `patches/` — required zephyr tree patches (i2s ratio + fast cdc-acm upload)

## prebuilt firmware

[`marisko.bin`](marisko.bin) is the same Bluetooth v2 binary shipped in the
[v0.9.0 release](https://github.com/jackiscool123123121/marisko/releases/tag/v0.9.0).
Use the release checksum to verify the download. V2 passed automated link
and playback tests; physical headphone testing of v2 has not been independently
verified. Keep a known-good firmware copy and see [BUILDING.md](BUILDING.md)
for flashing instructions.

## license

[MIT](LICENSE)

## Live transport

Tap Play to start or pause with an 85 ms pitch sweep. Hold Play for
300 ms to loop.

Following Basic mode on page 2 of the TE manual, use the rocker alone to
skip tracks. Hold Function first, then use the rocker to shuttle. Next
ramps to 2.5× over 128 ms while raising the pitch by four semitones
(a major third). Previous ramps through zero to 1× backward. Release
either button to return to normal playback at the new position.

Reverse uses up to about 82 seconds of recent decoder history in this song.
It stops at the oldest available position until release. The reverse mix
updates once per decoded window (up to 128 ms). Forward playback uses the
live stem gains on every source block.

Audio reads use SPIM3 at 16 MHz, with an 8 MHz retry and finally GPIO
if DMA reads fail. Fast-forward always targets 2.5×. GPIO alone is too
slow for sustained 2.5× on the tested player. Run `rome audio -c 30`
during playback to check read timings and changes in recovery, write
failure and CRC counters. The printed 2670 µs budget is for ordinary
playback only.

See [transport validation](tests/transport.md) for test conditions.
