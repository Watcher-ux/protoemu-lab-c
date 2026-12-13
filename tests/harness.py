"""Shared test harness: assemble the example programs and wire engines on a bus."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "model"))
sys.path.insert(0, os.path.join(ROOT, "asm"))

import protoemu as pe  # noqa: E402
import pasm  # noqa: E402

PROG_DIR = os.path.join(ROOT, "asm", "programs")


def prog(name):
    return pasm.assemble_file(os.path.join(PROG_DIR, name))


def run(bus, agents, cycles, stop=None, trace=False):
    return pe.simulate(bus, agents, cycles, trace=trace, until=stop)


def uart_cycles(nbytes, P):
    return (nbytes + 1) * 12 * (P + 1) + 200


def wire(program, roles, periods=None, wdt=0, pull=None, **kw):
    """One engine per role on a shared bus named by the program's lanes."""
    nets = [n for n in program.lanes if not n.startswith("L")] or program.lanes
    bus = pe.Bus(program.lanes, pull=pull)
    engs = [program.engine(r, periods=periods, wdt=wdt, name=r, **kw) for r in roles]
    return bus, engs
