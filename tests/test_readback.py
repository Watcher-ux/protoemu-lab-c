"""lab-c readback bit (rb): clock stretching and multi-controller arbitration,
both written as ordinary programs."""
import protoemu as pe
from harness import prog, run

STRETCH = prog("i2c_stretch.pasm")
ARB = prog("arb.pasm")


def test_clock_stretching_waits_for_scl():
    hold_from, hold_to = 60, 400
    ctrl = STRETCH.engine("A", fetch_latency=2)
    scl = [None] * hold_from + [0] * (hold_to - hold_from) + [None] * 400
    target = pe.ScriptAgent({"scl": scl}, opendrain=["scl"])
    bus = pe.Bus(STRETCH.lanes)
    counts = []
    for t in range(800):
        lv = bus.resolve([ctrl, target], t)
        ctrl.tick(lv)
        target.tick(lv)
        counts.append(ctrl.valid_count)
    assert ctrl.err_count == 0
    before = counts[hold_from + 30]
    # no clock completes while the target holds SCL low (allow the one in flight)
    assert counts[hold_to - 1] - before <= 1
    assert counts[-1] - counts[hold_to + 30] >= 10       # and it runs again after


def test_clock_without_readback_ignores_stretch():
    src = open(STRETCH_PATH).read().replace(" rb soft", "")
    import pasm
    p = pasm.assemble(src)
    ctrl = p.engine("A", fetch_latency=2)
    scl = [None] * 60 + [0] * 340 + [None] * 400
    target = pe.ScriptAgent({"scl": scl}, opendrain=["scl"])
    bus = pe.Bus(p.lanes)
    run(bus, [ctrl, target], 400)
    assert ctrl.valid_count >= 14                          # it counted clocks right through the hold


def test_arbitration_loser_backs_off():
    a1 = ARB.engine("A", fetch_latency=2, name="a1")
    a2 = ARB.engine("A", fetch_latency=2, name="a2")
    lis = ARB.engine("B", fetch_latency=2, name="b")
    a1.push_tx(0x5A)        # 0101 1010
    a2.push_tx(0x59)        # 0101 1001: wins at bit 1 (drives 0 where a1 releases)
    bus = pe.Bus(ARB.lanes)
    run(bus, [a1, a2, lis], 400)
    assert list(lis.rx) == [0x59]
    assert a2.valid_count == 1 and a1.valid_count == 0
    assert a1.halted and a1.pc == ARB.labels["lost"]
    assert a1.err_count == a2.err_count == lis.err_count == 0
    assert not bus.contention


import os  # noqa: E402
STRETCH_PATH = os.path.join(os.path.dirname(__file__), "..", "asm", "programs", "i2c_stretch.pasm")
