# Tests for the Silicon Guitar Pedal

- `test.py` — cocotb suite (54 tests): I2S framing, every effect stage, the
  enable matrix, debounce, the K1..K4 knob reader, serial multiplier, the
  PSRAM engine (probe, auto-reprobe, status LED), delay, freeze, K3 repeats
  and runaway, clip LED. `make -B` (RTL), `make -B FILL_FRAMES=64` (short
  delay-fill variant) or `make -B GATES=yes` (gate-level, needs
  `gate_level_netlist.v`). Run it from a venv with `requirements.txt` installed,
  first on `PATH` (the cocotb bundled with oss-cad-suite fails on `uio_in`
  indexing).
- `golden_model.py` — independent Python model of the whole chain.
- `psram_model.v` — behavioral SPI PSRAM for the testbenches.
- `wav_tool.py` — listening/regression renders of the guitar riff
  (`audio_in.wav`, git-ignored): `check` (6 s excerpt, RTL vs golden model,
  bit-exact, 32 modes including the knob, delay, freeze, repeats and runaway
  modes), `run` (full riff through the RTL → `audio_out/`),
  `model` (golden renders → `audio_model/`), `model-parity`. See the
  docstring at the top of the file and `gl_wav_tool.md` for the gate-level
  variant.

The rest of this file is the Tiny Tapeout template's generic testbench guide.

---

## Sample testbench for a Tiny Tapeout project

This is a sample testbench for a Tiny Tapeout project. It uses [cocotb](https://docs.cocotb.org/en/stable/) to drive the DUT and check the outputs.
See below to get started or for more information, check the [website](https://tinytapeout.com/hdl/testing/).

## Setting up

1. Edit [Makefile](Makefile) and modify `PROJECT_SOURCES` to point to your Verilog files.
2. Edit [tb.v](tb.v) and replace `tt_um_example` with your module name.

## How to run

To run the RTL simulation:

```sh
make -B
```

To run gatelevel simulation, first harden your project and copy `../runs/wokwi/results/final/verilog/gl/{your_module_name}.v` to `gate_level_netlist.v`.

Then run:

```sh
make -B GATES=yes
```

If you wish to save the waveform in VCD format instead of FST format, edit tb.v to use `$dumpfile("tb.vcd");` and then run:

```sh
make -B FST=
```

This will generate `tb.vcd` instead of `tb.fst`.

## How to view the waveform file

Using GTKWave

```sh
gtkwave tb.fst tb.gtkw
```

Using Surfer

```sh
surfer tb.fst
```
