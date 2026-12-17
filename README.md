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
| Engines | 4 | 4 |
| Program memory | one shared 256 x 48 IHP SRAM, fixed turns | **one private 256 x 48 IHP SRAM per engine** |
| Fetch | fixed turns, always 5 cycles per row with 4 engines | private port, always 2 cycles |
| Listener timing | `obs=track`: re-centre on every edge (N14) | the same, ported from lab-b (Dec 17) |
| NRZI lanes (N16, USB style) | yes | yes, ported from lab-b (Dec 17) |
| Lane polarity (N15) | 4-bit mask in register 7 (with the open-drain mask) | **polarity bit in each lane's pin-map register, next to its pad**; readback lemma also holds with every lane inverted |
| Engine-to-engine bridge (N17) | yes, ported from lab-c (Dec 17) | **register 0x7C: engine e's received bytes go straight into the next engine's TX FIFO**, so the chip translates protocols (UART in, SPI out) with no host in the loop |
| Pins | fixed nibbles + modes | **per-lane pin map: any uio pad, input, output or internal net** |
| Edit rule on the bridge (idea 3) | yes | yes |
| Edge probe on any pad (idea 2) | yes, over the 16 input pins | yes, over all 32 pads including internal nets |
| Best at | one program serving talker and listener; drifting streams; least area | I2C arbitration and clock stretching, wide buses, unrelated programs per engine |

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

## Ansh's three ideas (Dec 17, minimum working versions)

1. **Programs that run both ways (talk, listen, check).** Every program here is
   already one image for all three roles. Dec 17 adds lab-b's `obs=track`
   listener timing (N14, survives about ±4% clock drift) and NRZI lanes (N16)
   to lab-c, next to readback, arbitration and clock stretching, which lab-b
   can't fit in its 40-bit rows.
2. **Several listeners at once to identify unknown signals.** Four engines
   listen to one pad together, each with its own guess (a baud rate, or UART vs
   SPI vs I2C). The edge probe (registers 0x77, 0xF8-0xFA) measures the
   shortest gap between edges on any pad, which is one bit time. The guess with
   zero errors and full frames wins; the probe has to agree. Tests: a UART at a
   bit time the chip isn't told (41, 59, 92 cycles in `make selfcheck`, 47 in
   `test_identify_unknown_baud`), and a UART, SPI or I2C stream told apart by
   three listeners at once (`make selfcheck`).
3. **The interposer that tampers with traffic in flight.** The N17 bridge plus
   one edit rule: a bridged byte `d` with `(d & k) == (m & k)` leaves as `r`
   (registers 0x78 m, 0x79 k, 0x7A r, bit 7 of 0x7C on; 0xFB counts edits).
   Tests: 'A' becomes 'Z' between a UART in and a UART out, and a masked rule
   (any 0x3? becomes '#'), checked byte by byte (`make selfcheck`,
   `test_interposer_edit_rule` decodes the output pad).

## Plan mapping (protoemu plan.mmd and CHECKLIST.md)

Every piece of this repo maps to a step of the protoemu plan (the same plan as the 3D model).

| Plan step | Here | Checklist |
|---|---|---|
| B1 ISA spec | `ISA.md` (48-bit rows, 6 lanes, readback) | 2, 7 |
| B2 Listen semantics | engine roles; readback extends checking to the driver's own lanes | 2 |
| B3 Reference model | replaced by the Verilog testbench (`test/tb_selfcheck.v`) | 8 |
| B4 Assembler / toolchain | `asm/pasm.py` (`rb`, 6 lanes), `asm/isa.py`, `asm/gen_mem.py` | 7 |
| B5 Engine RTL | `src/protoemu_engine.v`, `src/protoemu_cluster.v`, one IHP `RM_IHPSG13_1P_256x48` SRAM per engine in `src/project.v` (`src/sram_bb.v`, power step from the Tiny Tapeout CMOS5L SRAM example), `src/protoemu_spi.v` loader, pin map | 2, 6 |
| D1 Fits 8x4, 60 MHz? | `synth/`, gds workflow at 60 MHz (`CLOCK_PERIOD` 16.667 ns) with the four SRAM macros | 6 |
| B6 Programs | UART, SPI modes 0-3 (two programs + the SCK lane's polarity bit, N15), I2C write, I2C clock stretching, I2C arbitration in `asm/programs/`; 400 kHz not yet | 1, 5, 7 |
| B7 Round-trip tests | `test/tb_selfcheck.v` (`make selfcheck`), `test/test.py` | 8 |
| B8 Formal + gate-level | gate-level: gds workflow `gl_test`; single-row and readback lemmas checked exhaustively in the testbench; SymbiYosys not yet | 8 |
| C1 Engines share the pins | per-lane pin map, internal nets; SPI next to a stretched clock in `test/test.py`; N17 bridge: UART in -> SPI out and UART -> UART at another speed with no host in the loop (`make selfcheck`, `test_bridge_uart_to_spi`) | 4, 5 |
| C2 Identify unknown signals | idea 2: `src/protoemu_probe.v` edge probe on any of the 32 pads; three listeners at three guesses; unknown baud and UART/SPI/I2C tests in `make selfcheck` and `test_identify_unknown_baud` | 4 |
| C5 Interposer (maybe) | idea 3: edit rule on the N17 bridge in `src/protoemu_cluster.v`; `make selfcheck` and `test_interposer_edit_rule` | 4 |
| E1/E3 Docs, GDS, precheck, GL | `ISA.md`, `docs/info.md`, gds workflow | 6, 9 |

## What's in the repo

The layout is protoemu's, from the TT IHP template: `src/project.v` is the top, modules in `src/*.v`, `test/` with cocotb and the Makefile, `info.yaml` at 8x4, `docs/info.md`.

| Path | What |
|---|---|
| `src/project.v` | top `tt_um_watcher_protoemu_c`: registers, loader, pin map, run mask |
| `src/protoemu_engine.v` | one engine (48-bit rows, 6 lanes, readback, async `rst_n`) |
| `src/protoemu_cluster.v` | NENG = 4 engines, each with a private program memory; N17 bridge and the edit rule |
| `src/protoemu_probe.v` | edge probe: counts edges and the shortest gap between them on one pad |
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
* Four engines and ideas 1-3 (Dec 17): 15,428 cells, about 249,400 µm² of logic plus
  4 x 70,850 µm² macros (about 532,800 µm², 44% of the 8x4 core); one engine about 31,200 µm².
  Dec 18, unused config bytes dropped: about 226,500 µm² of logic (about 509,900 µm² with the macros, 42%).

## Status and open decisions

* **Four engines (Dec 17, ideas 1-3), floorplan of Dec 18.** The first 4-engine layout (macros over the left
  half, two of them at mid-height) could not be routed: its global route was overfull from the start and detailed
  routing ran into the 6-hour Actions limit. All 43 tile pins sit at x 29-191 on the top edge, so the macros now keep
  clear of the left 450 um: two at the bottom with pins up, two at the top with pins down, the logic in the
  full-height left column and the band between them. A local OpenROAD place and global route of this design shows
  0 overfull cells (the old floorplan: 17,811). Each engine's config block keeps the 22 bytes it uses (bytes 22-31
  read 0), 320 flops fewer. `GRT_ALLOW_CONGESTION` is 0, so an overfull route now fails in minutes.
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
