# SP-1 transport validation

Build using BUILDING.md, then run the following with a Python environment
containing unicorn, pyelftools and capstone.

```sh
python tests/transport_sim.py build/app/zephyr/zephyr.elf
PITCH_TEST=1 python tests/transport_sim.py build/app/zephyr/zephyr.elf
SLOW_CARD=1 python tests/transport_sim.py build/app/zephyr/zephyr.elf
```

The simulator executes the linked ARM mixer in Unicorn with 256 KiB SRAM
and 1 MiB flash. It supplies encoded blocks in place of eMMC and models
the cycle counter. The test covers start, stop, resume, ten seconds of
fast-forward, release, reverse and return. It checks the cursor, rates,
sample bounds, pause silence, stack and queue margin.

The pitch test feeds different triangle waves to the two channels. During
the fast hold the playhead advances at 2.5×, while the mixer pitches
375 and 750 Hz up to 472.47 and 944.94 Hz. Both return to their original
frequencies on release. The test accepts a relative error below 0.3%.

Timing uses estimated instruction costs at 64 MHz, 10% reserved time,
45 output blocks of queue capacity and 300 µs overhead per read batch.
The controller, actual DMA traffic, buttons, scheduling, interrupts, CRC
retries and physical audio output are outside the emulation. The mixer
stack result excludes the real storage driver and surrounding RTOS calls.

## December 15, 2026

| Build | SRAM reserved | Free |
| --- | ---: | ---: |
| Original | 234,808 B | 27,336 B |
| Transport | 252,920 B | 9,224 B |

The extra 18,112 bytes include 15,360 bytes of decoder history, 1,152
bytes of per-window state and 1,024 bytes of PCM scratch space, plus a
second DMA buffer and alignment changes. Reducing the prefetch batch
from 64 to 48 blocks freed 8 KiB for the stereo pitch buffer. The emulated
mixer touched 208 bytes of its 2,048-byte stack. Stack reservation is
included in the firmware total.

| Modeled read time per block | Peak target | Minimum queue | Underruns |
| --- | ---: | ---: | ---: |
| 300 µs | 2.5× | 86.8 ms | 0 |
| 350 µs | 2.5× | 81.5 ms | 0 |
| 400 µs | 2.5× | 76.1 ms | 0 |
| 500 µs | 2.5× | 65.5 ms | 0 |
| 530 µs | 2.5× | 62.3 ms | 0 |
| 550 µs | 2.5× | 60.1 ms | 0 |
| 1,048 µs (GPIO control) | 2.5× | depleted | 49 |

The slow-card run is a negative control and checks that the model detects
queue exhaustion. Counts depend on the assumed full refill after each
underrun. The 2.5× phase used an estimated 35.6% CPU for mixing alone.
Storage time is charged separately. The faster read times are assumptions
for SPIM3. One 514-byte data and CRC transfer takes 257 µs at 16 MHz or
514 µs at 8 MHz before overhead. CRC processing overlaps the next transfer.

The previously installed firmware reported 1,046–1,051 µs per 512 bytes
over USB, with a median of 1,048 µs across 35 advancing samples. Its
recovery and write-failure counters rose at playback starts. No CRC errors
were reported. This is a baseline only. A physical test of the new build
is still needed to establish real timing and sustained speed.

## Four-semitone pitch check

Fast-forward uses a shared stereo splice point and an 8 ms crossfade
between short segments of the live mix. The transport still decodes
all source blocks. The phase advances by about 1.26 frames per sample
within each segment while the playhead covers 2.5 frames per sample.

The ARM render of a 440 Hz input measured 554.44 Hz. Test tones from
80 Hz to 1 kHz measured between +3.99 and +4.01 semitones. In the demo
render, the output was sample-identical to the prior build before the
rocker gesture at 2.400 s and after the return to normal at 4.528 s.
The 6 s comparison uses the same 2.8 s section of each render, with a
0.4 s gap. The previous version plays first.
