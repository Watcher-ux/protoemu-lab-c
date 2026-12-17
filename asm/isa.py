"""protoemu instruction set: row fields and encoding, used by the assembler.
The hardware itself is defined by src/protoemu_engine.v; this file only packs rows."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field

ROW_BITS = 48
NLANES = 6

# lane ops
NOP, C0, C1, DAT = 0, 1, 2, 3
# parties / roles
A, B, MON = 0, 1, 2
ROLE_NAMES = {"A": A, "B": B, "M": MON, "MON": MON}
# sync edges
E_NONE, E_RISE, E_FALL, E_ANY = 0, 1, 2, 3
# observer timing modes
O_EDGE, O_FULL, O_HALF, O_TRACK = 0, 1, 2, 3
# O_TRACK (strategy N14, ported from lab-b): like O_FULL, but the observer never waits for
# sync_edge; instead every matching edge on sync_lane during EXEC re-centres
# the row: before the sample instant it restarts the row count, after it the
# row ends at once. One bit = one row, so this tracks the talker's bit clock.
# fifo ops
F_NONE, F_LD_A, F_LD_B, F_ST_A, F_ST_B = 0, 1, 2, 3, 4
# control ops
K_NEXT, K_JMP, K_JNZ0, K_JNZ1, K_LDC0, K_LDC1, K_JF, K_JNF, K_HALT = range(9)

# error codes (latched with pc, tick, lane)
ERR_MISMATCH = 1   # observed constant differs from the program
ERR_TIMEOUT = 2    # SYNC wait exceeded the watchdog
ERR_OVERFLOW = 3   # RX FIFO full when a frame wanted to store

FIELDS = [  # name, lsb, width
    ("lanes", 0, 18),      # 6 x (op[1:0], own)
    ("shift", 18, 1),
    ("sync_lane", 19, 3),  # 6 and 7: no lane (never an edge)
    ("sync_edge", 22, 2),
    ("towner", 24, 1),
    ("tsel", 25, 2),
    ("omode", 27, 2),
    ("fifo", 29, 3),
    ("soft", 32, 1),
    ("frame", 33, 1),
    ("ctl", 34, 4),
    ("target", 38, 8),
    ("nowdt", 46, 1),     # SYNC wait in this row never times out (frame start)
    ("rb", 47, 1),        # readback: also check the lanes this engine drives
]


@dataclass
class Row:
    ops: list = field(default_factory=lambda: [NOP] * NLANES)
    own: list = field(default_factory=lambda: [A] * NLANES)
    shift: int = 0
    sync_lane: int = 0
    sync_edge: int = E_NONE
    towner: int = A
    tsel: int = 3
    omode: int = O_EDGE
    fifo: int = F_NONE
    soft: int = 0
    frame: int = 0
    ctl: int = K_NEXT
    target: int = 0
    nowdt: int = 0
    rb: int = 0

    def encode(self) -> int:
        lanes = 0
        for i in range(NLANES):
            lanes |= ((self.ops[i] & 3) | ((self.own[i] & 1) << 2)) << (3 * i)
        vals = dict(lanes=lanes, shift=self.shift, sync_lane=self.sync_lane,
                    sync_edge=self.sync_edge, towner=self.towner, tsel=self.tsel,
                    omode=self.omode, fifo=self.fifo, soft=self.soft,
                    frame=self.frame, ctl=self.ctl, target=self.target, nowdt=self.nowdt,
                    rb=self.rb)
        w = 0
        for name, lsb, width in FIELDS:
            v = vals[name]
            assert 0 <= v < (1 << width), (name, v)
            w |= v << lsb
        return w

    @staticmethod
    def decode(w: int) -> "Row":
        f = {name: (w >> lsb) & ((1 << width) - 1) for name, lsb, width in FIELDS}
        r = Row()
        for i in range(NLANES):
            x = (f["lanes"] >> (3 * i)) & 7
            r.ops[i] = x & 3
            r.own[i] = (x >> 2) & 1
        for k in ("shift", "sync_lane", "sync_edge", "towner", "tsel", "omode",
                  "fifo", "soft", "frame", "ctl", "target", "nowdt", "rb"):
            setattr(r, k, f[k])
        return r
