# Silicon Guitar Pedal

## My attempt at a guitar pedal in a 2x2 Tiny Tapeout digital design

Since the tile itself is digital, I chose to use an external ADC to turn the
guitar's analog signal into digital values that the tile can act on, and an
external DAC to turn the result back into an analog signal. Apparently I2S is
not too difficult to implement, so that's what I went with.

The design is the I2S master (MCLK 24.576 MHz on `uio[0]`, BCLK 3.072 MHz on
`uio[6]`, LRCLK 48 kHz on `uo[4]`; ADC data in on `uio[1]`, DAC data out on
`uo[3]`) and runs a serial effect chain over the digitized audio:

**compressor -> distortion -> tone + noise gate -> phaser -> tremolo -> delay**

- **Compressor** (`ui[0]`): smoothed envelope, 1.5 dB gain table, slewed gain.
- **Distortion** (`ui[1]`): fixed drive (x7.97) into a soft diode knee.
- **Tone + gate**: a low-pass (K1) and a noise gate, active automatically
  when the distortion is on.
- **Phaser** (`ui[2]`): Phase 90-style, four allpass stages mixed 50/50 with
  the dry signal (two sweeping notches).
- **Tremolo** (`ui[3]`): smooth triangle LFO; K2 sets the depth.
- **Delay** (`ui[4]`): PT2399-style echo, about 50-593 ms (K4), stored in an
  external SPI PSRAM (QSPI Pmod). K2 sets the echo level; each repeat gets a
  little darker.
- **Freeze** (`ui[5]`): the current echo loops forever; play over it.
- **K3 repeats** (`ui[6]`): K3 also sets the delay repeats, from a single
  echo to long tails. The top eighth of K3 makes the delay self-oscillate
  into a drone (capped at -6 dBFS).

The effects are switched by plain switches on `ui[0]`-`ui[6]`, debounced on
chip, so an effect engages within about 5-11 ms. Every DIP setting is safe
(the `ui` pins carry only switches); `ui[7]` is unused. Four optional knobs
sit on `uio[2]`-`uio[5]`, read by RC timing (a pot and a capacitor per pin,
no ADC chip):

| Knob | Pin | Sets |
|---|---|---|
| K1 | `uio[2]` | tone after the distortion |
| K2 | `uio[3]` | echo level and tremolo depth |
| K3 | `uio[4]` | tremolo and phaser speed (and the delay repeats with `ui[6]` on) |
| K4 | `uio[5]` | delay time |

With no knobs fitted the defaults apply (tie unused knob pins to GND). The
PSRAM uses `uo[0]`-`uo[2]` (SCK, CE#, MOSI) and `uio[7]` (MISO); `uo[6]` is
held high to keep the Pmod's flash deselected. On the 7-segment display,
segment f (`uo[5]`) lights when the PSRAM is detected and the decimal point
(`uo[7]`) is a clip LED. True bypass is an external 3PDT footswitch; the
ASIC has no bypass role.

The clock can be any integer-divided clock near 24.576 MHz; the sample rate is
clk / 512.

See [docs/info.md](docs/info.md) for the full datasheet: pin map, per-effect
behavior, knob circuit, and how to test.

## AI Usage

This project uses AI heavily. The earlier work used open-weight models
provided through API access, Kimi K2.7 Code and GLM-5.3-Flash, via opencode.
The later rounds (the voicing, knobs, 2x2, delay and freeze work) used
Claude: Opus 5.5 as the controller with Sonnet and Opus subagents.
