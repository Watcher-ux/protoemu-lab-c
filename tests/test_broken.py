"""Deliberately broken waveforms must be flagged, with the error location
latched (code, program counter, tick, lane). Engines must recover via errvec."""
import random

from hypothesis import given, settings, strategies as st

import protoemu as pe
import refwave as rw
from harness import prog, run, wire

UART, SPI, I2C = prog("uart.pasm"), prog("spi_mode0.pasm"), prog("i2c_write.pasm")
SET = settings(max_examples=40, deadline=None)
P = 15
L = P + 1


def listen_uart(wave, roles="BM"):
    bus = pe.Bus(["line"])
    src = pe.ScriptAgent({"line": wave})
    engs = [UART.engine(r, periods={"P0": P}, wdt=40 * P) for r in roles]
    run(bus, [src] + engs, len(wave) + 10)
    return engs


# ---------------- UART ----------------
def test_uart_bad_stop_bit_flagged_at_stop_row_and_recovers():
    bad = rw.uart_encode([0x41], L, corrupt=lambda f, k, v: 0 if k == 9 else v)
    good = rw.uart_encode([0x42, 0x43], L, idle=3 * L)
    b, m = listen_uart(bad + good)
    for e in (b, m):
        assert e.first_err.code == pe.ERR_MISMATCH
        assert e.first_err.pc == UART.labels["stop"]
        assert e.first_err.lane == 0
        assert e.err_count == 1
        assert e.pop_rx_all() == [0x42, 0x43]   # recovered via errvec
        assert e.valid_count == 2


def test_uart_start_glitch_rejected():
    glitch = [1] * 30 + [0] * (L // 4) + [1] * (3 * L)
    good = rw.uart_encode([0x99], L)
    b, = listen_uart(glitch + good, roles="B")
    assert b.first_err.code == pe.ERR_MISMATCH
    assert b.first_err.pc == UART.labels["start"]
    assert b.pop_rx_all() == [0x99]


@SET
@given(data=st.lists(st.integers(0, 255), min_size=1, max_size=3),
       which=st.integers(0, 2))
def test_uart_bad_stop_always_flagged(data, which):
    which %= len(data)
    wave = rw.uart_encode(data, L, corrupt=lambda f, k, v: 0 if (f == which and k == 9) else v)
    b, m = listen_uart(wave)
    assert b.err_count >= 1 and m.err_count >= 1


@SET
@given(data=st.lists(st.integers(0, 255), min_size=1, max_size=3),
       which=st.integers(0, 2), bit=st.integers(0, 9))
def test_uart_any_bit_flip_never_silently_disagrees(data, which, bit):
    """Flip any one bit (start, data or stop). Either the engine flags an error,
    or what it decoded equals what an independent decoder gets from the same
    damaged wave. (A flipped start bit can legally re-frame, as on any UART.)"""
    which %= len(data)
    wave = rw.uart_encode(data, L, corrupt=lambda f, k, v: 1 - v if (f == which and k == bit) else v)
    b, m = listen_uart(wave)
    ref, ref_ferr = rw.uart_decode(wave, L)
    for e in (b, m):
        got = e.pop_rx_all()
        assert e.err_count >= 1 or (got == ref and ref_ferr == 0)


# ---------------- SPI ----------------
def _spi_with(script_edit):
    script = rw.spi_controller_script([0xB7], 8)
    script_edit(script)
    bus = pe.Bus(SPI.lanes)
    b = SPI.engine("B", periods={"P0": 7}, wdt=100)
    b.push_tx(0)
    run(bus, [pe.ScriptAgent(script), b], len(script["cs"]) + 300)
    return b


def test_spi_cs_released_mid_byte():
    def edit(s):  # pull CS high during bit 4, keep clocking
        t0 = 20 + 4 * 16
        for t in range(t0 - 4, t0 + 6):
            s["cs"][t] = 1
    b = _spi_with(edit)
    assert b.first_err.code == pe.ERR_MISMATCH
    assert b.first_err.lane == SPI.lanes.index("cs")
    assert b.pop_rx_all() == []


def test_spi_clock_stops_mid_byte_times_out():
    def edit(s):  # SCK frozen low after bit 3, CS stays low forever
        t0 = 20 + 3 * 16
        for k in ("sck", "cs"):
            s[k][t0:] = [0] * (len(s[k]) - t0)
    b = _spi_with(edit)
    assert b.first_err.code == pe.ERR_TIMEOUT
    assert b.first_err.lane == SPI.lanes.index("sck")


# ---------------- I2C ----------------
def test_i2c_no_target_is_a_nack():
    """No target: every byte is NACKed. The controller aborts with a STOP and
    retries with the next FIFO byte; the sniffer resyncs on that STOP. Exactly
    one error per NACK, no spurious extras."""
    bus, (a, m) = wire(I2C, "AM", periods={"P0": 9}, wdt=300)
    a.push_tx(0x50 << 1, 0x12)
    tr = run(bus, [a, m], 4000, trace=True)
    for e in (a, m):
        assert e.first_err.code == pe.ERR_MISMATCH
        assert e.first_err.lane == I2C.lanes.index("sda")
        assert e.first_err.pc == I2C.labels["ack0"] + 1
        assert e.err_count == 2 and e.valid_count == 0
    assert m.pop_rx_all() == [0xA0, 0x12]
    # the bus shows two well-formed START..STOP transactions with NACK bits
    assert rw.i2c_decode(tr["scl"], tr["sda"]) == [[(0xA0, 1)], [(0x12, 1)]]


def test_i2c_fake_start_with_scl_low_flagged():
    """SDA falls while SCL is low: not a START. Target and sniffer must flag it."""
    n = 400
    scl = [1] * 20 + [0] * (n - 20)
    sda = [1] * 40 + [0] * (n - 40)
    bus = pe.Bus(I2C.lanes)
    src = pe.ScriptAgent({"scl": scl, "sda": sda}, opendrain=("scl", "sda"))
    b = I2C.engine("B", periods={"P0": 9}, wdt=100)
    m = I2C.engine("MON", periods={"P0": 9}, wdt=100)
    run(bus, [src, b, m], n)
    for e in (b, m):
        assert e.first_err.code == pe.ERR_MISMATCH
        assert e.first_err.lane == I2C.lanes.index("scl")
        assert e.first_err.pc == I2C.labels["start"]


@SET
@given(cut=st.integers(30, 600), P=st.integers(7, 12))
def test_i2c_truncated_transaction_flagged_or_ignored(cut, P):
    """Controller vanishes at a random cycle (both lines released). A sniffer
    must never report a completed frame for a truncated transaction."""
    bus, (a, m) = wire(I2C, "AB", periods={"P0": P}, wdt=30 * P)
    m = I2C.engine("MON", periods={"P0": P}, wdt=30 * P)
    a.push_tx(0x20, 0x77)
    agents = [a, m, I2C.engine("B", periods={"P0": P}, wdt=30 * P)]
    for t in range(cut):
        lv = bus.resolve(agents, t)
        for e in agents:
            e.tick(lv)
    agents[0] = pe.ScriptAgent({})        # controller disappears
    full = 40 * 3 * (P + 2)
    run(bus, agents, full)
    total = 2 * 9 * 2 * (P + 1) + 6 * (P + 1)
    if cut < total - 4 * (P + 1):
        assert m.valid_count == 0
