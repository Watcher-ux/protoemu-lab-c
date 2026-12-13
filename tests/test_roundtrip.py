"""Round-trip property: listen(P, talk(P, d)) == d, for the same program image
run in each role, plus cross-checks against independent reference waveforms."""
from hypothesis import given, settings, strategies as st

import protoemu as pe
import refwave as rw
from harness import prog, run, wire

UART, SPI, I2C = prog("uart.pasm"), prog("spi_mode0.pasm"), prog("i2c_write.pasm")
byte_lists = st.lists(st.integers(0, 255), min_size=1, max_size=4)
SET = settings(max_examples=40, deadline=None)


def no_errors(*engs):
    return all(e.err_count == 0 for e in engs)


# ---------------- UART ----------------
@SET
@given(data=byte_lists, P=st.integers(7, 40))
def test_uart_roundtrip_all_roles(data, P):
    bus, (a, b, m) = wire(UART, "ABM", periods={"P0": P}, wdt=40 * P)
    a.push_tx(*data)
    tr = run(bus, [a, b, m], (len(data) + 1) * 11 * (P + 2) + 100, trace=True)
    assert b.pop_rx_all() == data
    assert m.pop_rx_all() == data
    assert no_errors(a, b, m) and not bus.contention
    assert a.valid_count == b.valid_count == m.valid_count == len(data)
    # independent decoder on the wire agrees with the engines
    assert rw.uart_decode(tr["line"], P + 1) == (data, 0)


@SET
@given(data=byte_lists, P=st.integers(9, 40),
       frac=st.floats(0.975, 1.025), gap=st.integers(0, 30))
def test_uart_reference_talker_to_engine_listener(data, P, frac, gap):
    """Reference transmitter with +-2.5% baud error and random idle gaps: the
    start-edge re-centre keeps the listener from drifting."""
    wave = rw.uart_encode(data, P + 1, frac=frac, gap=gap)
    bus = pe.Bus(["line"])
    src = pe.ScriptAgent({"line": wave})
    b = UART.engine("B", periods={"P0": P}, wdt=40 * P)
    m = UART.engine("MON", periods={"P0": P}, wdt=40 * P)
    run(bus, [src, b, m], len(wave) + 10)
    assert b.pop_rx_all() == data and m.pop_rx_all() == data
    assert no_errors(b, m)


# ---------------- SPI ----------------
@SET
@given(d_out=byte_lists, P=st.integers(7, 20), seed=st.integers(0, 2**16))
def test_spi_full_duplex_roundtrip(d_out, P, seed):
    d_back = [(x * 37 + seed) & 0xFF for x in d_out]
    bus, (a, b, m) = wire(SPI, "ABM", periods={"P0": P}, wdt=20 * P, fifo_depth=16)
    a.push_tx(*d_out)
    b.push_tx(*d_back)
    tr = run(bus, [a, b, m], len(d_out) * 22 * (P + 2) + 200, trace=True)
    assert b.pop_rx_all() == d_out          # controller -> peripheral
    assert a.pop_rx_all() == d_back         # peripheral -> controller
    # MON stores A's byte then B's byte for every frame
    exp = [x for pair in zip(d_out, d_back) for x in pair]
    assert m.pop_rx_all() == exp
    assert no_errors(a, b, m) and not bus.contention
    frames = rw.spi_decode(tr["cs"], tr["sck"], tr["mosi"], tr["miso"])
    assert frames == [(o, i, 8) for o, i in zip(d_out, d_back)]


@SET
@given(data=byte_lists, half=st.integers(8, 20))
def test_spi_reference_controller_to_engine(data, half):
    script = rw.spi_controller_script(data, half)
    bus = pe.Bus(SPI.lanes, pull={"miso": 1})
    src = pe.ScriptAgent(script)
    b = SPI.engine("B", periods={"P0": half - 1}, wdt=40 * half)
    b.push_tx(*[0xA5] * len(data))
    run(bus, [src, b], len(script["cs"]) + 10)
    assert b.pop_rx_all() == data and b.err_count == 0


# ---------------- I2C ----------------
@SET
@given(addr=st.integers(0, 127), byte=st.integers(0, 255), P=st.integers(7, 20))
def test_i2c_write_with_ack_roundtrip(addr, byte, P):
    data = [addr << 1, byte]
    bus, (a, b, m) = wire(I2C, "ABM", periods={"P0": P}, wdt=20 * P)
    a.push_tx(*data)
    tr = run(bus, [a, b, m], 40 * 3 * (P + 2) + 200, trace=True)
    assert b.pop_rx_all() == data and m.pop_rx_all() == data
    assert no_errors(a, b, m)
    assert a.valid_count == b.valid_count == m.valid_count == 1
    assert rw.i2c_decode(tr["scl"], tr["sda"]) == [[(data[0], 0), (data[1], 0)]]


def test_mon_never_drives():
    """MON must leave every lane released in every protocol."""
    for p, tx in ((UART, [1, 2]), (SPI, [3]), (I2C, [0x20, 9])):
        bus, (a, b, m) = wire(p, "ABM", periods={"P0": 9}, wdt=500)
        a.push_tx(*tx)
        b.push_tx(*tx)
        for _ in range(3000):
            lv = bus.resolve([a, b, m], 0)
            for e in (a, b, m):
                e.tick(lv)
            assert not any(m.out_oe)
