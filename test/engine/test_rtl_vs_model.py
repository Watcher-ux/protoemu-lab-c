"""Differential test: the lab-c cluster RTL (3 engines, private program
memories, 48-bit rows, 6 lanes, readback, FL=2) vs the Python model, cycle by cycle. Compares pc,
lane drives, counters and the error latch of all three engines every cycle,
then the RX FIFO contents."""
import os
import random
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, RisingEdge, ReadOnly

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path[:0] = [os.path.join(ROOT, "model"), os.path.join(ROOT, "asm")]
FL = 2  # private synchronous memories

import protoemu as pe  # noqa: E402
import pasm  # noqa: E402

NETS = [f"n{i}" for i in range(6)]


async def run_case(dut, image, roles, periods, od, lsb, errvecs, wdt, tx, cycles, entry=0):
    await FallingEdge(dut.clk)
    dut.rst_n.value = 0
    dut.run.value = 0
    for k, r in enumerate(roles):
        getattr(dut, f"role{k}").value = r
        getattr(dut, f"errvec{k}").value = errvecs[k]
        getattr(dut, f"tx_wr{k}").value = 0
        getattr(dut, f"rx_rd{k}").value = 0
    dut.p0.value, dut.p1.value, dut.p2.value = periods
    dut.od.value = sum(1 << i for i in range(6) if od[i])
    dut.lsb_first.value = int(lsb)
    dut.wdt.value = wdt
    dut.entry.value = entry
    dut.ext_drive0.value = 0
    dut.tx_data.value = 0
    image = list(image) + [0] * (256 - len(image))
    # load the shared image through the host write port
    dut.mem_we.value = 1
    for i in range(256):
        dut.mem_waddr.value = i
        dut.mem_wdata.value = image[i]
        await FallingEdge(dut.clk)
    dut.mem_we.value = 0
    dut.rst_n.value = 1
    await FallingEdge(dut.clk)      # one cycle with run=0 loads entry
    models = [pe.Engine(image, r, NETS, list(periods), opendrain=od, lsb_first=lsb,
                        errvec=errvecs[k], entry=entry, wdt=wdt, fetch_latency=FL,
                        fifo_depth=16) for k, r in enumerate(roles)]
    bus = pe.Bus(NETS)
    dut.run.value = 1
    pending = [list(t) for t in tx]
    for cyc in range(cycles):
        if cyc:
            await FallingEdge(dut.clk)
        wrote = next((k for k in range(3) if pending[k]), None)
        for k in range(3):
            getattr(dut, f"tx_wr{k}").value = int(k == wrote)
        if wrote is not None:
            dut.tx_data.value = pending[wrote][0]
        await RisingEdge(dut.clk)
        lv = bus.resolve(models, cyc)
        for m in models:
            m.tick(lv)
        if wrote is not None:
            models[wrote].push_tx(pending[wrote].pop(0))
        await ReadOnly()
        for k, m in enumerate(models):
            oe = sum(m.out_oe[i] << i for i in range(6))
            val = sum(m.out_val[i] << i for i in range(6))
            f8 = lambda sig: (int(sig.value) >> (8 * k)) & 0xFF
            got = (f8(dut.pc), (int(dut.lane_oe.value) >> (6 * k)) & 0x3F,
                   (int(dut.lane_val.value) >> (6 * k)) & oe, f8(dut.err_count), f8(dut.valid_count))
            exp = (m.pc, oe, val & oe, m.err_count, m.valid_count)
            assert got == exp, f"cycle {cyc} engine {k} role {roles[k]}: rtl {got} model {exp}"
            if m.first_err:
                fe = m.first_err
                lane = 7 if fe.lane < 0 else fe.lane
                rtl_err = ((int(dut.err_code.value) >> (2 * k)) & 3, f8(dut.err_pc),
                           (int(dut.err_tick.value) >> (16 * k)) & 0xFFFF, (int(dut.err_lane.value) >> (3 * k)) & 7)
                assert rtl_err == (fe.code, fe.pc, fe.tick & 0xFFFF, lane), f"cycle {cyc} err latch engine {k}"
    # drain RX
    result = []
    for k, m in enumerate(models):
        rx_rtl = []
        rd = getattr(dut, f"rx_rd{k}")
        await FallingEdge(dut.clk)
        while (int(dut.rx_empty.value) >> k) & 1 == 0:
            bits = str(dut.rx_data.value)[::-1][8 * k: 8 * k + 8][::-1]
            rx_rtl.append(int(bits, 2))
            rd.value = 1
            await FallingEdge(dut.clk)
            rd.value = 0
        result.append((rx_rtl, list(m.rx)))
    return result


async def protocol_case(dut, name, roles, tx, cycles, periods=(9, 1, 1), wdt=400):
    prog = pasm.assemble_file(os.path.join(ROOT, "asm", "programs", name))
    ev = [prog.role_errvec.get({0: "A", 1: "B", 2: "MON"}[r], prog.errvec) for r in roles]
    res = await run_case(dut, prog.rows, roles, periods, prog.opendrain, prog.lsb_first, ev,
                         wdt, tx, cycles)
    for rtl, model in res:
        assert rtl == model, (rtl, model)
    return res


@cocotb.test()
async def uart_three_roles(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    res = await protocol_case(dut, "uart.pasm", [0, 1, 2], [[0x55, 0xA3, 0x00], [], []], 1300)
    assert res[1][0] == [0x55, 0xA3, 0x00]


@cocotb.test()
async def spi_three_roles(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    res = await protocol_case(dut, "spi_mode0.pasm", [0, 1, 2], [[0x5A, 0xC3], [0x11, 0xEE], []], 1200)
    assert res[1][0] == [0x5A, 0xC3] and res[0][0] == [0x11, 0xEE]


@cocotb.test()
async def i2c_three_roles(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    res = await protocol_case(dut, "i2c_write.pasm", [0, 1, 2], [[0xA0, 0x3C], [], []], 1500)
    assert res[1][0] == [0xA0, 0x3C]


@cocotb.test()
async def i2c_nack_no_target(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    await protocol_case(dut, "i2c_write.pasm", [0, 2, 2], [[0xA0, 0x12], [], []], 1500)


@cocotb.test()
async def arbitration_readback(dut):
    """Two role-A engines contend on one open-drain line; readback makes the
    loser back off; a role-B engine receives the winner's byte."""
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    res = await protocol_case(dut, "arb.pasm", [0, 0, 1], [[0x5A], [0x59], []], 400, periods=(8, 1, 1))
    assert res[2][0] == [0x59]


@cocotb.test()
async def random_programs(dut):
    """Random 48-bit rows (any bits at all), random roles and periods: the RTL
    and the model must agree cycle for cycle, including errors and stalls."""
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    rng = random.Random(int(os.environ.get("SEED", "1")))
    for trial in range(int(os.environ.get("TRIALS", "30"))):
        n = rng.randint(2, 24)
        image = []
        for _ in range(n):
            w = rng.getrandbits(48)
            # keep branch targets inside the program, clear HALT most of the time
            tgt = rng.randrange(n)
            w = (w & ~(0xFF << 38)) | (tgt << 38)
            ctl = (w >> 34) & 0xF
            if ctl >= 9 or (ctl == 8 and rng.random() < 0.8):
                w &= ~(0xF << 34)
            image.append(w)
        roles = [rng.randrange(3) for _ in range(3)]
        periods = tuple(rng.randint(1, 8) for _ in range(3))
        od = [rng.random() < 0.5 for _ in range(6)]
        tx = [[rng.getrandbits(8) for _ in range(rng.randint(0, 4))] for _ in range(3)]
        dut._log.info(f"trial {trial}: {n} rows roles {roles} periods {periods}")
        await run_case(dut, image, roles, periods, od, rng.random() < 0.5,
                       [rng.randrange(n) for _ in range(3)], rng.choice([0, 20, 60]), tx, 600)
