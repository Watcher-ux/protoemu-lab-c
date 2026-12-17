# protoemu ISA, lab-c (v0.1-W48: 48-bit rows, 6 lanes, readback)

Status: draft. The RTL (`src/protoemu_engine.v`) is the definition; `test/tb_selfcheck.v` checks it. Decisions that are yours are marked **OPEN**.

## 1. The idea in one paragraph

A program describes a protocol between two parties, **A** and **B**. Every lane action in every row says which party drives it. Each engine has a **role register**: A, B or MON. If the engine is the owner of a lane action, it drives the pin. If it isn't, it lets go of the pin and **checks** it instead: constants are compared, data bits are captured. MON owns nothing, so it never drives and checks everything. One program, unchanged, is a talker, a listener or a passive checker. That is strategies #1 and #2 in STRATEGIES.md.

## 2. Engine resources

| Resource | Size | Notes |
|---|---|---|
| Lanes | 6 logical (L0-L5) | per-engine pin map to physical pins (strategy #5) |
| PC | 8 bits | 256 rows |
| Row register | 48 bits | current row, held for the whole row |
| Timer / wait counter | 16 bits | row duration and watchdog |
| Period registers | P0, P1, P2: 16 bits each; P3 fixed at 1 | per engine, not per program (strategy #6) |
| Shift registers | SR_A, SR_B: 8 bits each | data belongs to the party that drives it |
| Loop counters | c0, c1: 8 bits | nested loops (bits x bytes) |
| Flag | 1 bit | result of the last `soft` compare |
| FIFOs | TX and RX, 4 x 8 bits | host side; depth **OPEN** |
| Score counters | err_count, valid_count: 8 bits, saturating | strategy #7 |
| Error latch | code(2), pc(8), tick(16), lane(3) | first error since clear (strategy #2) |
| Config | role(2), od(6), inv(6), lsb_first, errvec(8), entry(8), wdt(16) | host registers; `inv` = lane polarity (N15), bit 7 of each lane's pin-map register |

Why two shift registers: in SPI both parties shift at the same time, and a sniffer wants both directions. Rule: a D lane owned by A always uses SR_A. In role A, SR_A shifts out and SR_B captures; in role B the reverse; in MON both capture. No direction bits are needed in the row.

## 3. Row format (48 bits, lab-c)

| Bits | Field | Width | Meaning |
|---|---|---|---|
| 0-17 | lanes[6] | 6 x 3 | per lane: op(2) + owner(1) |
| 18 | shift | 1 | shift SR_A and/or SR_B at row end |
| 19-21 | sync_lane | 3 | lane to watch for the edge (6, 7: none) |
| 22-23 | sync_edge | 2 | none / rise / fall / any |
| 24 | towner | 1 | timing owner: A or B |
| 25-26 | tsel | 2 | P0, P1, P2, or 3 = one cycle |
| 27-28 | omode | 2 | observer timing: edge / full / half (3 reserved) |
| 29-31 | fifo | 3 | none, ld.A, ld.B, st.A, st.B |
| 32 | soft | 1 | compares set the flag instead of raising an error |
| 33 | frame | 1 | count one valid frame |
| 34-37 | ctl | 4 | next, jmp, jnz c0, jnz c1, ldc c0, ldc c1, jf, jnf, halt |
| 38-45 | target | 8 | branch target or counter immediate |
| 46 | nowdt | 1 | this row's edge wait never times out |
| 47 | rb | 1 | readback: at the sample instant also check the lanes this engine drives (constants against the constant, D against the bit it drove; open-drain 1 = released, expects 1) |

Lane ops: `-` (no change, no check), `0`, `1`, `D` (data bit from the owner's shift register).

**Row width (lab-c).** 48 bits: the 8 bits beyond lab-b's 40 go to lanes 5 and 6 (6 bits), a wider sync lane (1) and readback (1).

## 4. Execution semantics (exact, the RTL matches this)

Inputs go through a 2-flop synchronizer. Outputs are registered.

A row runs in three phases:

1. **FETCH**: `fetch_latency` cycles (2 with a synchronous SRAM).
2. **SYNC** (only if `sync_edge != none` and this engine is **not** the timing owner): wait for the edge on `sync_lane`. If the watchdog is on and the row isn't `nowdt`, a wait longer than `wdt` cycles raises `TIMEOUT`.
3. **EXEC**, lasting D cycles:
   * cycle 0: apply drives. Owner lanes drive; lanes owned by the other party are released. Open-drain lanes drive 0 or release, never drive 1.
   * **Polarity (N15).** A push-pull lane with its polarity bit set is inverted at the pin in both directions, readback included: the program sees and drives logical levels, the pin carries the opposite. Open-drain lanes ignore it. So SPI CPOL is a lane setting, not a program: modes 0-3 run from `spi_mode0` and `spi_mode1` (CPHA) plus the SCK polarity bit; the same bit gives inverted UART or an active-high select from unchanged programs.
   * sample instant: observed lanes (other party's `0`/`1`/`D`) are checked. Constants are compared; D lanes capture into the owner party's shift register when `shift` is set.
   * at the end of the last cycle: shift, FIFO, frame count, counters, branch.

| Engine is... | D (duration) | Sample instant |
|---|---|---|
| timing owner | P | P/2 |
| observer, omode=full | P | P/2 (after the sync edge, if any) |
| observer, omode=half | P/2 + 1 | P/2, then ends at once (ready for the next edge) |
| observer, omode=edge, row has sync | 1 | right after the edge |
| observer, omode=edge, no sync | 1 | no sampling at all |

The last line matters: a listener only checks at a defined instant. Rows that are "the other side is setting up" (I2C data changing while SCL is low) are passed through without checks.

**Errors.** A hard mismatch, a watchdog timeout or an RX overflow increments `err_count`, latches (code, pc, tick, lane) if nothing is latched yet, aborts the row with no side effects, and jumps to the engine's `errvec`. The error vector is per engine: the I2C controller aborts with a clean STOP, while listeners resync by waiting for the next real STOP.

**FIFO stalls.** `ld.X` in role X with an empty TX FIFO holds the row end (outputs keep their values) until the host writes. `st.X` in any role other than X pushes SR_X to RX.

## 5. Assembler syntax (`asm/pasm.py`)

```
label: lane=op@party ... [shift] [sync=lane:edge] [by=A|B] [t=P0|P1|P2|1]
       [obs=edge|full|half] [ld.A|ld.B|st.A|st.B] [soft] [frame] [nowdt]
       [jmp L | jnz c0,L | ldc c0,N | jf L | jnf L | halt]
.lanes cs sck mosi miso     .opendrain scl sda     .bitorder lsb|msb
.period P0 520              .errvec L              .errvec.A L
```

Example, the whole UART (4 rows; TX, RX and checker are the same 4 rows):

```
idle:  line=1@A ld.A ldc c0,8
start: line=0@A sync=line:fall nowdt t=P0 obs=full
bit:   line=D@A shift t=P0 obs=full jnz c0,bit
stop:  line=1@A t=P0 obs=half st.A frame jmp idle
```

Example sizes: UART 4 rows, SPI mode 0 full duplex 8 rows, I2C write with ACK 21 rows (15 for the transaction, 6 for error recovery). All three together use 33 of 256 rows.

## 5b. lab-c specifics

* Each engine has a private program memory: one IHP `RM_IHPSG13_1P_256x48` SRAM (256 rows), single port, synchronous read: fetch latency 2, the same as the earlier flip-flop memory, cycle for cycle. Rows are written with command 0x01 only while that engine is stopped; register 0x7B holds row bits 7:5.
* Assembler: `rb` on a row turns on readback; `.lanes` takes up to 6 names.
* Readback uses the same sample instant as observing, so the same minimum period holds (P >= 4).
* `run` low holds an engine in its reset state and loads `entry`; the FIFOs keep their contents, so the host can preload TX. Register 0x7E starts several engines on the same cycle.
* **Bridge (N17).** Register 0x7C, bit e: every byte engine e stores in its RX FIFO moves, one per cycle, into the TX FIFO of engine (e+1) mod NENG, while the source has a byte and the sink has room. A host access to either FIFO takes that cycle and the bridge waits, so no byte is lost or doubled; when the sink is slower, both FIFOs fill and the source engine then stalls or reports an RX overflow like any listener. This composes the both-ways programs: engine 0 runs a protocol as listener, engine 1 runs another (or the same at another speed) as talker, and the chip is a protocol translator with no host in the loop: listen(P1) into talk(P2). The interposer (idea 3) is this plus one edit rule, below.
* **Edit rule (idea 3).** Registers 0x78 (m), 0x79 (k), 0x7A (r); bit 7 of 0x7C turns it on. A bridged byte `d` with `(d & k) == (m & k)` goes into the sink's TX FIFO as `r`; any other byte goes through unchanged. k = 0xFF matches one byte value, k = 0xF0 a whole range. 0xFB reads how many bytes were edited (it saturates at 255); a write to 0x7C clears it. The rule costs no cycle: it sits on the wire between the two FIFOs.
* **Edge probe (idea 2).** Register 0x77 picks one of the 32 pads (0-7 uio, 8-15 ui_in, 16-23 uo_out, 24-31 internal nets); a write also clears the probe. After a 3-flop synchronizer it counts edges (0xF8, saturates at 255) and keeps the shortest gap between two edges in clock cycles (0xF9 low, 0xFA high, 0xFFFF before the second edge). For a UART that gap is one bit time, so the host learns the baud rate without being told; the listeners at their guesses confirm it.
* **N14 and N16 in lab-c (idea 1).** `obs=track` (omode 3) and the NRZI lane mask (register 15) work as in lab-b; see lab-b's ISA for the exact rules.
* Four engines: register addresses 0x00-0x7F give 32 addresses per engine (bits 6:5 pick the engine); bytes 0-21 exist, bytes 22-31 ignore writes and read 0; FIFO commands take the engine in address bits 1:0.

## 6. Multiple engines: pins and SRAM (sketch for phase 2)

* **Pins.** Each engine's 4 lanes go through a pin map (5 bits per lane, to any of the 24 pads). Inputs are shared freely: any number of MON engines can watch the same pins. Outputs: each output pad has a small owner register naming the engine that may drive it, so two engines can never fight. On TT, only the 8 `uio` pads are bidirectional, so open-drain lanes (I2C) must map to `uio`; `ui_in` pads are good for sniff-only lanes and `uo_out` for push-pull outputs.
* **SRAM.** One program image, shared. Each engine fetches only at row boundaries (one read per row, and rows last many cycles), so a single-port SRAM can serve several engines. **OPEN:** fixed time slots (fetch takes N cycles for every engine: deterministic) versus first-come arbitration (faster, but row timing then depends on what other engines do, which breaks cycle-exact round trips). I recommend fixed slots.
* **Loopback.** An internal mux that ties engine A's outputs to engine B's inputs gives the on-silicon round-trip self-test (strategy #12).

## 7. Host interface sketch

The host (RP2350) talks SPI target on 4 `ui_in`/`uo_out` pins. Proposed register map (byte address, 16-bit space):

| Address | Contents |
|---|---|
| 0x0000-0x04FF | program rows (row n at 5n..5n+4, little-endian 40-bit) |
| 0x1000 + 0x40*e | engine e config: role, P0-P2, od, lsb_first, errvec, entry, wdt, pin map, run/stop |
| 0x1010 + 0x40*e | engine e TX FIFO (write), RX FIFO (read), FIFO levels |
| 0x1020 + 0x40*e | engine e status: pc, err_count, valid_count, error latch, halted |
| 0x2000 | output pad owners, loopback mux, edge-timing probe results |

Writing a program after fabrication is just writing rows: this is the post-fab programmability the rules ask for.

## 8. Sizing

* **One engine** (RTL as is, 4-deep FIFOs, no pin map or host logic): yosys maps it to **1,769 IHP SG13G2 cells, 265 flip-flops, about 28,500 µm²** of standard-cell area (typical corner, before placement and buffering).
* **Program memory** must be an SRAM macro. 256 x 40 bits as flip-flops would be 10,240 flops, about 500,000 µm² for the flops alone, which is far more than the area budget. **OPEN:** which IHP SRAM macro (depth x width) is allowed in the TT IHP template, and its area. Checking that list decides whether rows stay at 40 bits or grow to 48 or 64.
* Rough budget, if the "about 1K cells per tile" figure holds (32K cells for 8x4): 4 engines is about 7K cells, plus host SPI, register file, pin map and probe, maybe 4K more. That leaves room, so the macro size is the real constraint, not the engines. Treat these as estimates until a hardened TT run.

## 9. Constraints found while testing

* A row that samples with no edge to sync on needs P >= 4 (output register plus the 2-flop synchronizer is 2 cycles, and the sample point is P/2). The exhaustive single-row lemma test checks this boundary.
* UART back-to-back frames need the listener's rows after the mid-stop sample to be few (they are: 1 row). At realistic periods (520 cycles per bit) the margin is huge; at tiny test periods it was not, which is how this was found.
* An I2C "setup" row where the other party's value isn't valid yet uses `soft`, so the early sample can't raise a false NACK. **OPEN:** a dedicated "drive, don't check" op would be cleaner, but costs an op encoding (there are only 4).
* With 4-deep RX FIFOs a sniffer storing both SPI directions needs the host to read every 2 frames.

## 10. Open decisions for Ansh

1. Row width 40 vs 48 (decided by the SRAM macro list).
2. FIFO depth (4 per direction now).
3. Fixed-slot vs arbitrated SRAM fetch for several engines.
4. Clock stretching for I2C (needs the timing owner to also wait for the line to really go high: a `readback`-style bit).
5. `readback` bit for drivers (bus-fight detection, I2C arbitration).
6. Number of engines (2 to 4 looks affordable).
7. Whether MON should compare data against expected bytes in hardware, or leave data checking to the host.
8. The "either" party tag from strategy #1 (see STRATEGIES.md: I propose dropping it).
