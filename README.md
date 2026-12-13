![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg)

# protoemu lab-c: wide rows, readback, private programs, pin map

Variant **C** of Ansh Choubey's entry for the Jane Street Protocol Emulator ASIC
competition (Tiny Tapeout, IHP, 8x4 tiles). The plans live in `protoemu-lab-a`;
lab-b and lab-c build two different versions of the same idea.

## The idea (shared by both variants)

A program describes a protocol between two parties, **A** and **B**. Every lane
action in every row says which party drives it. An engine's role register (A, B
or MON) decides what it does with each row: the owner drives, the other side
checks constants and captures data at a defined instant, MON never drives. So
the same rows are a transmitter, a receiver and a protocol checker. See
`ISA.md`.

## What lab-c chooses

| | lab-b | lab-c (this repo) |
|---|---|---|
| Row width | 40 bits, 4 lanes | **48 bits, 6 lanes + readback bit** |
| Program memory | one shared image, 64 x 40 | **one private image per engine, 32 x 48 each** |
| Fetch | fixed turns, always 3 cycles | private port, always 2 cycles |
| Listener timing | `obs=track`: re-centre on every edge (N14) | fixed timing from the sync edge |
| Pins | fixed nibbles + modes | **per-lane pin map: any uio pad, input, output or internal net** |
| Best at | one program serving talker and listener; drifting streams | I2C arbitration and clock stretching, wide buses, unrelated programs per engine |

**Readback (`rb`).** At the sample instant the engine also checks the lanes it
drives itself, constants and data. With `soft` the result goes to the flag
instead of raising an error. That makes two things that usually need dedicated
hardware into a few rows:

* **Clock stretching** (`asm/programs/i2c_stretch.pasm`): release SCL, read it
  back, `jf` retry while a target holds it low. No clock completes while SCL is
  held, and the clock resumes when it's released.
* **Arbitration** (`asm/programs/arb.pasm`): two controllers send different
  bytes on one open-drain line; the one that releases a 1 but reads a 0 lets go
  and halts; the winner's byte arrives intact.

The readback lemma (`tests/test_lemma_and_detect.py`) shows a clean drive never
reads back wrong at P >= 4, the same bound as an observer.

**Private memories.** No turns and no shared timing: each engine runs its own
program at FL = 2. The cost is a second read port and a copy of any program
both engines use (the host's broadcast write loads both at once).

**Pin map.** Six 5-bit pad selects per engine. Pads 0-7 are uio, 8-15 ui_in,
16-23 uo_out, 24-31 internal nets with pull-ups, so a round trip or a sniffer
can run entirely on-chip and any lane can reach any pin.

## What's in the repo

| Path | What |
|---|---|
| `src/protoemu_engine.v` | one engine (48-bit rows, 6 lanes, readback, async `rst_n`) |
| `src/protoemu_cluster.v` | NENG engines, each with a private program memory |
| `src/protoemu_spi.v` | host SPI target (mode 0) |
| `src/project.v` | `tt_um_watcher_protoemu_c`: registers, loader, pin map, run mask |
| `model/protoemu.py` | cycle-accurate Python reference model |
| `asm/pasm.py`, `asm/programs/` | assembler; UART, SPI mode 0, I2C write, clock stretching, arbitration |
| `tests/` | model tests: round trips, broken waveforms, readback lemma, stretching, arbitration |
| `test/engine/` | RTL vs model, cycle for cycle (3 engines, random 48-bit programs) |
| `test/test.py` | top-level tests through the pins only (also run on the gate-level netlist) |
| `synth/` | yosys area estimate against the IHP SG13G2 liberty |

## Numbers (Dec 13 2026, yosys + abc, typical corner, before placement)

* One engine: 1,820 cells, about 29,100 µm² (lab-b's engine: about 27,300 µm²).
* Whole top (2 engines, 2 x 32 x 48 flop images, SPI host, pin map): 17,230 cells,
  about 370,800 µm² (lab-b: about 300,300 µm²). 8x4 tiles are about 1,000,000 µm².

## Status and open decisions

* **Program memories are flip-flops (32 rows each) for now.** The IHP SRAM macro
  choice is still open; one macro per engine is what this variant would need.
* Clock: `src/config.json` still has the template's 20 ns (50 MHz); the board runs
  at 60 MHz.
* The GDS viewer job is skipped while the repo is private (GitHub Pages isn't
  available); it runs again once the repo is public.

## Run it

```
pip install -r test/requirements.txt hypothesis
python -m pytest -q tests            # model
python test/engine/run.py            # RTL vs model
cd test && make selfcheck            # pure Verilog: UART, SPI, I2C round trips (self-checking)
cd test && make                      # top level, through the pins (cocotb)
sh synth/synth.sh                    # area
```

## AI use

Drafted with Claude (Anthropic) from Ansh's design notes and strategy log: RTL,
model, assembler, programs, tests and this README. Ansh reviews and decides.
