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
| Lane polarity (N15) | 4-bit mask in register 7 (with the open-drain mask) | **polarity bit in each lane's pin-map register, next to its pad**; readback lemma also holds with every lane inverted |
| Engine-to-engine bridge (N17) | no (lab-b has NRZI lanes, N16) | **register 0x7C: engine e's received bytes go straight into the next engine's TX FIFO**, so the chip translates protocols (UART in, SPI out) with no host in the loop |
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

The readback lemma (`test/tb_selfcheck.v`) shows a clean drive never
reads back wrong at P >= 4, the same bound as an observer.

**Private memories.** No turns and no shared timing: each engine runs its own
program at FL = 2. The cost is a second read port and a copy of any program
both engines use (the host's broadcast write loads both at once).

**Pin map.** Six 5-bit pad selects per engine. Pads 0-7 are uio, 8-15 ui_in,
16-23 uo_out, 24-31 internal nets with pull-ups, so a round trip or a sniffer
can run entirely on-chip and any lane can reach any pin.

## Plan mapping (protoemu plan.mmd and CHECKLIST.md)

Every piece of this repo maps to a step of the protoemu plan (the same plan as the 3D model).

| Plan step | Here | Checklist |
|---|---|---|
| B1 ISA spec | `ISA.md` (48-bit rows, 6 lanes, readback) | 2, 7 |
| B2 Listen semantics | engine roles; readback extends checking to the driver's own lanes | 2 |
| B3 Reference model | replaced by the Verilog testbench (`test/tb_selfcheck.v`) | 8 |
| B4 Assembler / toolchain | `asm/pasm.py` (`rb`, 6 lanes), `asm/isa.py`, `asm/gen_mem.py` | 7 |
| B5 Engine RTL | `src/protoemu_engine.v`, `src/protoemu_cluster.v`, one IHP `RM_IHPSG13_1P_256x48` SRAM per engine in `src/project.v` (`src/sram_bb.v`, power step from the Tiny Tapeout CMOS5L SRAM example), `src/protoemu_spi.v` loader, pin map | 2, 6 |
| D1 Fits 8x4, 60 MHz? | `synth/`, gds workflow at 60 MHz (`CLOCK_PERIOD` 16.667 ns) with the two SRAM macros | 6 |
| B6 Programs | UART, SPI modes 0-3 (two programs + the SCK lane's polarity bit, N15), I2C write, I2C clock stretching, I2C arbitration in `asm/programs/`; 400 kHz not yet | 1, 5, 7 |
| B7 Round-trip tests | `test/tb_selfcheck.v` (`make selfcheck`), `test/test.py` | 8 |
| B8 Formal + gate-level | gate-level: gds workflow `gl_test`; single-row and readback lemmas checked exhaustively in the testbench; SymbiYosys not yet | 8 |
| C1 Engines share the pins | per-lane pin map, internal nets; SPI next to a stretched clock in `test/test.py`; N17 bridge: UART in -> SPI out and UART -> UART at another speed with no host in the loop (`make selfcheck`, `test_bridge_uart_to_spi`) | 4, 5 |
| C2 Identify unknown signals | groundwork: three MON engines at three baud guesses (testbench "detector") | 4 |
| C5 Interposer (maybe) | groundwork: the pin map can put an engine between two pads or internal nets | 4 |
| E1/E3 Docs, GDS, precheck, GL | `ISA.md`, `docs/info.md`, gds workflow | 6, 9 |

## What's in the repo

The layout is protoemu's, from the TT IHP template: `src/project.v` is the top, modules in `src/*.v`, `test/` with cocotb and the Makefile, `info.yaml` at 8x4, `docs/info.md`.

| Path | What |
|---|---|
| `src/project.v` | top `tt_um_watcher_protoemu_c`: registers, loader, pin map, run mask |
| `src/protoemu_engine.v` | one engine (48-bit rows, 6 lanes, readback, async `rst_n`) |
| `src/protoemu_cluster.v` | NENG engines, each with a private program memory |
| `src/protoemu_spi.v` | host SPI target (mode 0) |
| `test/tb_selfcheck.v` | **pure-Verilog self-checking testbench** (`make selfcheck`): round trips, broken waveforms, watchdog, detector, lemma, arbitration, clock stretching, readback lemma (plain and with every lane inverted), N15 SPI modes 0-3 vs an independent pin sniffer and reference controller, N17 bridge (UART -> SPI checked by a MON engine and the pin sniffer, matched and 6x slower output with full FIFOs; UART -> UART at another speed) |
| `test/test.py`, `test/tb.v`, `test/Makefile` | template cocotb tests through the pins only (also run on the gate-level netlist) |
| `asm/pasm.py`, `asm/isa.py`, `asm/programs/` | assembler and row encoding; UART, SPI mode 0, I2C write, clock stretching, arbitration |
| `asm/gen_mem.py` → `test/programs/` | assembled programs as `.mem` files for the Verilog testbench |
| `synth/` | yosys area estimate against the IHP SG13G2 liberty |
| `ISA.md`, `NOTES.md`, `docs/info.md` | row format and timing; walkthrough and plan mapping; datasheet |

## Numbers (Dec 13 2026, yosys + abc, typical corner, before placement)

* One engine: 1,820 cells, about 29,100 µm² (lab-b's engine: about 27,300 µm²).
* Whole top before the SRAM (2 engines, 2 x 32 x 48 flop images, SPI host, pin map): 17,230 cells,
  about 370,800 µm² (lab-b: about 300,300 µm²). 8x4 tiles are about 1,000,000 µm².
  With the SRAM (Dec 17): 7,126 cells, about 124,500 µm² of logic plus 2 x 70,850 µm² macros
  (about 266,000 µm², 22% of the 8x4 core); real placed numbers are in the gds run summary.

## Status and open decisions

* **Program memory (Dec 17): one IHP `RM_IHPSG13_1P_256x48_c2_bm_bist` SRAM per engine**
  (256 rows each, 70,850 µm² per macro), hooked up the way the Tiny Tapeout example
  `TinyTapeout/ttihp-cmos5l-sram-example` does it: `src/sram_bb.v` black box, `MACROS` and
  `PDN_MACRO_CONNECTIONS` in `src/config.json`, `src/pdn_cfg.tcl`, and the
  `Project.ExtendPowerStripes` step (`librelane_plugin_sram_pdn.py`, `odb_stripes.py`).
  The macro has one port: each edge it writes a loader row or reads the engine's next row
  into its output register, which is exactly where the flop version's read register sat.
  So the fetch is still 2 cycles per row (FL = 2), with no added cycle, and each engine
  fetches on its own. Rows are written only while that engine is stopped; a row write
  to a running engine is ignored. Register 0x7B (row page) reaches rows 32-255.
* `test/tb_selfcheck.v` runs the old flip-flop build as a twin in lockstep and compares
  every output on every clock edge of every test (about 590,000 running cycles): the
  SRAM build behaves identically, cycle for cycle.
* Clock: 60 MHz (`CLOCK_PERIOD` 16.667 ns), the board's clock.

## Run it

```
cd test && make selfcheck            # pure Verilog, self-checking (Icarus)
cd test && make                      # template cocotb tests, through the pins
python3 asm/gen_mem.py               # after editing a program
sh synth/synth.sh                    # area
```

## AI use

Drafted with Claude (Anthropic) from Ansh's design notes and strategy log: RTL,
assembler, programs, testbenches and this README. Ansh reviews and decides.
