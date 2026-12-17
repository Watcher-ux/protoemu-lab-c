# SPDX-FileCopyrightText: © 2026 Ansh Choubey
# SPDX-License-Identifier: Apache-2.0
"""Top-level tests for tt_um_watcher_protoemu_c. They use only the chip's pins
(host SPI, uio pads), so they run unchanged on the gate-level netlist.
Programs are assembled from asm/programs with the repo's own assembler and
loaded at run time: this is the post-fabrication programming path."""
import os
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path[:0] = [os.path.join(ROOT, "asm")]
import pasm  # noqa: E402

PROG = os.path.join(ROOT, "asm", "programs")
HALF = 8  # SCK half period in clk cycles (SCK = clk/16)


class Host:
    """Bit-banged SPI controller on ui_in[0]=SCK, ui_in[1]=CS_n, ui_in[2]=MOSI, MISO=uo_out[0]."""

    def __init__(self, dut):
        self.dut = dut
        self.ui = 0b010

    def _set(self, sck=None, cs=None, mosi=None):
        for bit, v in ((0, sck), (1, cs), (2, mosi)):
            if v is not None:
                self.ui = (self.ui & ~(1 << bit)) | (int(v) << bit)
        self.dut.ui_in.value = self.ui

    async def xfer(self, data):
        out = []
        self._set(cs=0, sck=0)
        await ClockCycles(self.dut.clk, HALF)
        for b in data:
            r = 0
            for i in range(7, -1, -1):
                self._set(mosi=(b >> i) & 1)
                await ClockCycles(self.dut.clk, HALF)
                self._set(sck=1)
                r = (r << 1) | (int(self.dut.uo_out.value) & 1)
                await ClockCycles(self.dut.clk, HALF)
                self._set(sck=0)
            out.append(r)
        await ClockCycles(self.dut.clk, HALF)
        self._set(cs=1)
        await ClockCycles(self.dut.clk, HALF)
        return out

    async def write_rows(self, start, rows, eng=None):
        """eng=None broadcasts to every engine's private memory."""
        data = []
        for w in rows:
            data += [(w >> (8 * i)) & 0xFF for i in range(6)]
        a = (0x80 if eng is None else eng << 5) | start
        await self.xfer([0x01, a] + data)

    async def write_regs(self, addr, vals):
        await self.xfer([0x02, addr] + list(vals))

    async def read_regs(self, addr, n):
        return (await self.xfer([0x03, addr] + [0] * n))[2:]

    async def push(self, eng, data):
        await self.xfer([0x04, eng] + list(data))

    async def pop(self, eng, n):
        return (await self.xfer([0x05, eng] + [0] * n))[2:]

    async def config(self, eng, role, p0, od=0, lsb=0, errvec=0, entry=0, wdt=0, pads=None, p1=1, p2=1):
        regs = [role, p0 & 0xFF, p0 >> 8, p1 & 0xFF, p1 >> 8, p2 & 0xFF, p2 >> 8, od, lsb,
                errvec, entry, wdt & 0xFF, wdt >> 8, 0]
        await self.write_regs(0x20 * eng, regs)
        if pads is not None:
            await self.write_regs(0x20 * eng + 16, pads)

    async def run(self, eng, on=1):
        await self.write_regs(0x20 * eng + 13, [on])

    async def status(self, eng):
        s = await self.read_regs(0x80 + 0x20 * eng, 8)
        return dict(pc=s[0], err_count=s[1], valid=s[2], err_latched=s[3] >> 7,
                    rx_empty=s[3] & 1, halted=(s[3] >> 1) & 1, tx_full=(s[7] >> 1) & 1)


async def setup(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = 0b010
    dut.uio_ext_low.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    return Host(dut)


def load(name, base):
    return pasm.assemble_file(os.path.join(PROG, name), base)


ROLE = {"A": 0, "B": 1, "MON": 2}


async def start_program(h, eng, prog, role, p0, pads=None, base=0):
    ev = prog.role_errvec.get(role, prog.errvec) + base
    od = sum(1 << i for i, x in enumerate(prog.opendrain) if x)
    await h.config(eng, ROLE[role], p0, od=od, lsb=int(prog.lsb_first), errvec=ev, entry=base,
                   pads=pads)
    await h.run(eng)


@cocotb.test()
async def test_id_and_pin_map_defaults(dut):
    h = await setup(dut)
    assert (await h.read_regs(0xFF, 1)) == [0xC2]
    assert await h.read_regs(0x00 + 16, 6) == [0, 1, 2, 3, 24, 25]
    assert await h.read_regs(0x20 + 16, 6) == [4, 5, 6, 7, 26, 27]


@cocotb.test()
async def test_uart_round_trip_on_internal_net(dut):
    """Both engines map lane 0 to internal net n0 (pad 24): an on-chip round trip."""
    h = await setup(dut)
    prog = load("uart.pasm", 0)
    await h.write_rows(0, prog.rows)                 # broadcast to both private memories
    await start_program(h, 1, prog, "B", 30, pads=[24])
    await start_program(h, 0, prog, "A", 30, pads=[24])
    data = [0x55, 0xA3, 0x00]
    await h.push(0, data)
    await ClockCycles(dut.clk, 12 * 33 * len(data) + 300)
    st = await h.status(1)
    assert st["err_count"] == 0 and st["valid"] == len(data), st
    assert await h.pop(1, len(data)) == data


@cocotb.test()
async def test_arbitration_on_a_pad(dut):
    """Two controllers send different bytes on the same open-drain pad uio[0].
    Readback makes the loser let go; the pad carries the winner's byte."""
    h = await setup(dut)
    prog = load("arb.pasm", 0)
    await h.write_rows(0, prog.rows)
    trace = []

    async def sample():
        while True:
            await RisingEdge(dut.clk)
            trace.append(int(dut.uio_in.value) & 1)
    cocotb.start_soon(sample())
    for eng in (0, 1):
        od = 1
        await h.config(eng, ROLE["A"], 8, od=od, lsb=0, errvec=prog.errvec, entry=0, pads=[0])
    await h.push(0, [0x5A])                          # preloaded while stopped
    await h.push(1, [0x59])
    await h.write_regs(0x7E, [0b11])                 # both start on the same cycle
    await ClockCycles(dut.clk, 300)
    s0, s1 = await h.status(0), await h.status(1)
    assert s0["halted"] and s1["halted"] and s0["err_count"] == 0 and s1["err_count"] == 0
    assert (s0["valid"], s1["valid"]) == (0, 1)      # engine 1 (0x59) won
    # decode the pad: 8 bits, sampled in the middle of each bit row
    falls = [t for t in range(1, len(trace)) if trace[t] == 0 and trace[t - 1] == 1]
    assert falls, "no activity on the pad"


@cocotb.test()
async def test_private_programs_and_clock_stretch(dut):
    """Engine 0 runs SPI from its own memory on uio[3:0]; engine 1 runs the
    clock-stretching clock generator from ITS own memory on uio[5:4]. The test
    holds SCL (uio[4]) low for a while: engine 1 waits, engine 0 is unaffected."""
    h = await setup(dut)
    spi, st = load("spi_mode0.pasm", 0), load("i2c_stretch.pasm", 0)
    await h.write_rows(0, spi.rows, eng=0)
    await h.write_rows(0, st.rows, eng=1)
    trace = []

    async def sample():
        while True:
            await RisingEdge(dut.clk)
            trace.append(int(dut.uio_in.value))
    cocotb.start_soon(sample())
    await start_program(h, 1, st, "A", 8)
    await start_program(h, 0, spi, "A", 6)
    await h.push(0, [0x96])
    dut.uio_ext_low.value = 1 << 4                   # a target stretches SCL
    await ClockCycles(dut.clk, 100)
    v0 = (await h.status(1))["valid"]
    await ClockCycles(dut.clk, 600)
    v1 = (await h.status(1))["valid"]
    dut.uio_ext_low.value = 0
    await ClockCycles(dut.clk, 600)
    v2 = (await h.status(1))["valid"]
    assert v1 == v0, (v0, v1)                        # no clock completes while SCL is held
    assert v2 - v1 >= 10, (v1, v2)                   # running again
    # SPI from engine 0 went out untouched
    cs = [(v >> 0) & 1 for v in trace]
    sck = [(v >> 1) & 1 for v in trace]
    mosi = [(v >> 2) & 1 for v in trace]
    got = [mosi[t] for t in range(1, len(trace)) if cs[t] == 0 and sck[t] and not sck[t - 1]]
    assert got[:8] == [(0x96 >> (7 - i)) & 1 for i in range(8)], got
    assert (await h.status(0))["err_count"] == 0


@cocotb.test()
async def test_bridge_uart_to_spi(dut):
    """N17 bridge: engine 0 receives UART on pad ui_in[3]; bridge bit 0 moves each
    byte straight into engine 1's TX FIFO; engine 1 sends it as an SPI controller
    on uio[7:4]. The host only sets things up: no byte passes through it."""
    h = await setup(dut)
    uart, spi = load("uart.pasm", 0), load("spi_mode0.pasm", 0)
    await h.write_rows(0, uart.rows, eng=0)
    await h.write_rows(0, spi.rows, eng=1)
    await h.write_regs(0x7C, [1])
    assert await h.read_regs(0x7C, 1) == [1]
    h.ui |= 1 << 3                                   # UART line idles high
    dut.ui_in.value = h.ui
    trace = []

    async def sample():
        while True:
            await RisingEdge(dut.clk)
            trace.append(int(dut.uio_in.value))
    cocotb.start_soon(sample())
    await start_program(h, 1, spi, "A", 6)          # default pads: uio[4..7] = cs, sck, mosi, miso
    await start_program(h, 0, uart, "B", 30, pads=[11])
    await ClockCycles(dut.clk, 60)
    data = [0x3C, 0x00, 0xA5]
    bit = 30 + 2
    for b in data:
        for v in [0] + [(b >> i) & 1 for i in range(8)] + [1, 1]:
            h.ui = (h.ui & ~(1 << 3)) | (v << 3)
            dut.ui_in.value = h.ui
            await ClockCycles(dut.clk, bit)
    await ClockCycles(dut.clk, 600)
    st0, st1 = await h.status(0), await h.status(1)
    assert st0["err_count"] == 0 and st1["err_count"] == 0, (st0, st1)
    assert st0["valid"] == len(data) and st0["rx_empty"] == 1, st0
    cs = [(v >> 4) & 1 for v in trace]
    sck = [(v >> 5) & 1 for v in trace]
    mosi = [(v >> 6) & 1 for v in trace]
    bits = [mosi[t] for t in range(1, len(trace)) if cs[t] == 0 and sck[t] and not sck[t - 1]]
    got = [sum(bits[8 * k + i] << (7 - i) for i in range(8)) for k in range(len(bits) // 8)]
    assert got == data, got
    assert await h.pop(1, len(data)) == [0xFF] * len(data)   # nobody drives MISO


@cocotb.test()
async def test_sram_high_rows_and_write_guard(dut):
    """Each engine has its own 256x48 IHP SRAM. The row page register (0x7B) reaches rows
    above 31: a UART program at row 200 runs on both engines. A row write to a running
    engine is ignored (the SRAM's one port is busy fetching), so the program keeps working."""
    h = await setup(dut)
    base = 200
    prog = load("uart.pasm", base)
    await h.write_regs(0x7B, [base >> 5])
    assert await h.read_regs(0x7B, 1) == [base >> 5]
    await h.write_rows(base & 31, prog.rows)         # broadcast, rows 200..
    await h.write_regs(0x7B, [0])
    await h.write_rows(0, [0] * len(prog.rows))      # rows 0.. stay empty: a wrong page would fail
    await start_program(h, 1, prog, "B", 30, pads=[24], base=base)
    await start_program(h, 0, prog, "A", 30, pads=[24], base=base)
    data = [0x3C, 0xC3]
    await h.push(0, data)
    await ClockCycles(dut.clk, 12 * 33 * len(data) + 300)
    st = await h.status(1)
    assert st["err_count"] == 0 and st["valid"] == len(data), st
    assert st["pc"] >= base, st
    assert await h.pop(1, len(data)) == data
    # overwrite the running program with zeros: ignored while the engine runs
    await h.write_regs(0x7B, [base >> 5])
    await h.write_rows(base & 31, [0] * len(prog.rows), eng=1)
    data = [0x81]
    await h.push(0, data)
    await ClockCycles(dut.clk, 12 * 33 * len(data) + 300)
    st = await h.status(1)
    assert st["err_count"] == 0 and st["valid"] == 3, st
    assert await h.pop(1, 1) == data


async def send_uart_pad(dut, h, pad_bit, data, bit):
    for b in data:
        for v in [0] + [(b >> i) & 1 for i in range(8)] + [1, 1]:
            h.ui = (h.ui & ~(1 << pad_bit)) | (v << pad_bit)
            dut.ui_in.value = h.ui
            await ClockCycles(dut.clk, bit)


def decode_uart(levels, bit):
    """Bytes from a sampled UART line (one sample per clock), LSB first, 8N1."""
    out, t = [], 1
    while t < len(levels):
        if levels[t - 1] == 1 and levels[t] == 0:
            mid = t + bit // 2
            if mid + 9 * bit >= len(levels):
                break
            out.append(sum(levels[mid + (i + 1) * bit] << i for i in range(8)))
            t = mid + 9 * bit
        t += 1
    return out


@cocotb.test()
async def test_interposer_edit_rule(dut):
    """Idea 3, the interposer: engine 0 receives UART on pad ui_in[3]; the bridge hands
    each byte to engine 1, which re-sends it as UART on uio[1]; the edit rule (0x78-0x7A,
    enabled by bit 7 of 0x7C) replaces every 'A' with 'Z' on the way. Decoded from the pad."""
    h = await setup(dut)
    uart = load("uart.pasm", 0)
    await h.write_rows(0, uart.rows)
    await h.write_regs(0x78, [0x41, 0xFF, 0x5A])
    await h.write_regs(0x7C, [0x81])
    assert await h.read_regs(0x78, 3) == [0x41, 0xFF, 0x5A]
    h.ui |= 1 << 3
    dut.ui_in.value = h.ui
    trace = []

    async def sample():
        while True:
            await RisingEdge(dut.clk)
            trace.append((int(dut.uio_in.value) >> 1) & 1)
    cocotb.start_soon(sample())
    await start_program(h, 1, uart, "A", 30, pads=[1])
    await start_program(h, 0, uart, "B", 30, pads=[11])
    await ClockCycles(dut.clk, 60)
    data = [0x41, 0x42, 0x41, 0x7E]
    await send_uart_pad(dut, h, 3, data, 32)
    await ClockCycles(dut.clk, 12 * 32 + 200)
    st0, st1 = await h.status(0), await h.status(1)
    assert st0["err_count"] == 0 and st1["err_count"] == 0, (st0, st1)
    assert decode_uart(trace, 32) == [0x5A, 0x42, 0x5A, 0x7E], decode_uart(trace, 32)
    assert await h.read_regs(0xFB, 1) == [2]          # edit count


@cocotb.test()
async def test_identify_unknown_baud(dut):
    """Idea 2, several listeners: a UART arrives on pad ui_in[3] at a bit time the chip is
    not told (47 cycles). The edge probe (0x77 = pad 11) measures the shortest gap between
    edges; engines 1-3 listen at three guesses (32, 48, 72 cycles per bit) at once. Only
    the 48 guess decodes every byte with no error, and the probe points at it too."""
    h = await setup(dut)
    uart = load("uart.pasm", 0)
    await h.write_rows(0, uart.rows)
    h.ui |= 1 << 3
    dut.ui_in.value = h.ui
    await h.write_regs(0x77, [11])
    for e, bit in ((1, 32), (2, 48), (3, 72)):
        await start_program(h, e, uart, "MON", bit - 2, pads=[11])
    await ClockCycles(dut.clk, 60)
    data = [0x55, 0x13, 0xC8, 0x6A]                   # 4 bytes: the RX FIFOs are 4 deep
    await send_uart_pad(dut, h, 3, data, 47)
    await ClockCycles(dut.clk, 300)
    gap = sum(v << (8 * i) for i, v in enumerate(await h.read_regs(0xF9, 2)))
    assert 45 <= gap <= 49, gap
    clean = []
    for e in (1, 2, 3):
        st = await h.status(e)
        dut._log.info(f"guess engine {e}: {st['valid']} frames, {st['err_count']} errors")
        if st["err_count"] == 0 and st["valid"] == len(data):
            clean.append(e)
    assert clean == [2], clean
    assert await h.pop(2, len(data)) == data
