"""(1) Single-row lemma, exhaustive in the model: a row driven by its owner
and checked by the other party (same row, same image) never mismatches, and
captured data equals driven data. This is the model-level version of the
formal lemma planned for SymbiYosys (STRATEGIES.md #13). It also pins down the
minimum period for rows that sample without an edge to sync on.

(2) Checkers as detectors: one shared program image, several listener engines
with different per-engine periods on the same wire; only the right guess scores
zero errors and full valid frames (STRATEGIES.md #6, #7)."""
import itertools

import pytest

import protoemu as pe
import refwave as rw
from harness import prog, run


def two_row_image(ops, own, shift, P_tsel=0, omode=pe.O_FULL, rb=0):
    ops = list(ops) + [pe.NOP] * (pe.NLANES - len(ops))
    own = list(own) + [pe.A] * (pe.NLANES - len(own))
    pre = pe.Row()
    for i in range(4):
        if ops[i] in (pe.C0, pe.C1):     # start from the opposite level
            pre.ops[i] = pe.C1 if ops[i] == pe.C0 else pe.C0
            pre.own[i] = own[i]
    pre.tsel = P_tsel
    pre.omode = omode
    row = pe.Row(ops=list(ops), own=list(own), shift=shift, tsel=P_tsel, omode=omode, rb=rb)
    halt = pe.Row(ctl=pe.K_HALT)
    return [pre.encode(), row.encode(), halt.encode()]


def lemma_failures(P, od=(False, True, False, True, False, False), rb=0):
    """Lanes 0-3 exhaustive (lanes 4-5 idle). rb=1: the drivers also read back."""
    fails = 0
    nets = [f"n{i}" for i in range(pe.NLANES)]
    for ops in itertools.product(range(4), repeat=4):
        for own in itertools.product((pe.A, pe.B), repeat=4):
            shift = int(pe.DAT in ops)
            img = two_row_image(ops, own, shift, rb=rb)
            engs = [pe.Engine(img, r, nets, [P, 1, 1], opendrain=od) for r in ("A", "B", "M")]
            engs[0].sr = [0b10110100, 0]
            engs[1].sr = [0, 0b01001011]
            bus = pe.Bus(nets)
            run(bus, engs, 3 * (P + 2) + 6)
            ok = all(e.err_count == 0 for e in engs) and not bus.contention
            # DAT lanes: whoever observed party p captured p's driven bit
            for p, drv in ((pe.A, engs[0]), (pe.B, engs[1])):
                if any(ops[i] == pe.DAT and own[i] == p for i in range(4)):
                    bit = (0b10110100 if p == pe.A else 0b01001011) >> 7
                    for obs in engs:
                        if obs is not drv:
                            ok &= (obs.sr[p] & 1) == bit
            fails += not ok
    return fails


def test_single_row_lemma_exhaustive_P6():
    assert lemma_failures(6) == 0


def test_lemma_documents_min_period():
    """Without a sync edge, a timed observer samples at P//2. Output register +
    2-flop synchronizer = 2 cycles, so P//2 >= 2 is required (P >= 4)."""
    assert lemma_failures(4) == 0
    assert lemma_failures(3) > 0


def test_readback_lemma():
    """lab-c: with rb set, the owner also checks its own lanes. A clean drive
    must never read back wrong. The owner sees its own pin with the same
    latency as an observer does, so the same minimum period holds (P >= 4)."""
    assert lemma_failures(4, rb=1) == 0
    assert lemma_failures(3, rb=1) > 0


@pytest.mark.parametrize("true_L", [12, 24, 48])
def test_shared_image_baud_detector(true_L):
    uart = prog("uart.pasm")
    data = [0x55, 0x0F, 0xC3, 0x81, 0x3C]
    wave = rw.uart_encode(data, true_L, gap=true_L)
    guesses = [12, 24, 48]
    image = uart.rows                                 # ONE copy of the program
    engs = [pe.Engine(image, "MON", uart.lanes, [L - 1, 1, 1], lsb_first=True,
                      errvec=uart.errvec, wdt=60 * L, fifo_depth=16, name=f"L{L}")
            for L in guesses]
    bus = pe.Bus(["line"])
    run(bus, [pe.ScriptAgent({"line": wave})] + engs, len(wave) + 10)
    scores = {e.name: (e.valid_count, e.err_count) for e in engs}
    winners = [n for n, (v, err) in scores.items() if err == 0 and v == len(data)]
    assert winners == [f"L{true_L}"], scores
    win = engs[guesses.index(true_L)]
    assert win.pop_rx_all() == data
