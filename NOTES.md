# lab-c notes: walkthrough

Plan steps are the ones in protoemu's `plan.mmd` (same as the 3D model); see the README for the full mapping.

1. **Write a program (B4, B6).** `asm/programs/arb.pasm`: every lane action names its owner, and `rb` on a row makes the owner read its own lane back. `python3 asm/gen_mem.py` turns it into `test/programs/arb.mem`.
2. **Load it (B5).** The host writes rows over SPI (command 0x01) into one engine's private memory, or into all of them at once with the broadcast bit.
3. **Map the pins (C1).** Each lane picks a pad: a uio pin, an input, an output, or one of 8 internal nets for on-chip loopback.
4. **Give each engine a role (B2).** Two engines as A contend for one open-drain line; one as B listens.
5. **Run a row (B2).** The owner drives at cycle 0 and, with `rb`, checks its own pin at P/2. A controller that released a 1 but reads a 0 has lost: `soft` sets the flag and `jf lost` lets go. The same mechanism waits out a target that stretches SCL.
6. **Check (B7, B8).** `make selfcheck` runs the round trips, broken waveforms, detector, arbitration, clock stretching, the lemmas (also with every lane inverted) and the N15 SPI-mode tests against an independent pin sniffer and reference controller, and stops at the first wrong byte. `make` runs the template's cocotb tests through the pins; CI runs them on the gate-level netlist.
7. **Measure (D1).** `sh synth/synth.sh` gives the yosys area; the gds workflow hardens it at 8x4.
