"""protoemu cycle-accurate reference model, lab-c variant (ISA v0.1-W48).

lab-c rows are 48 bits: 6 lanes, a 3-bit sync lane, and a readback bit (rb):
at the sample instant the engine also checks the lanes it drives itself
(constants and data), which gives bus-fight detection, multi-controller
arbitration and, with `soft` + `jf`, clock stretching.

One Engine executes 40-bit rows. Every lane action in a row is tagged with the
party that drives it (A or B). The engine's role register says which party it
plays (A, B) or MON (plays neither: never drives, checks everything). The same
program therefore talks, listens or checks depending only on the role.

Cycle model (the RTL must match this exactly):
  * Each cycle every agent sees the resolved bus value from the previous cycle.
  * Inputs pass a 2-flop synchronizer: a pin change is visible in `s2` two
    cycles after it appears on the bus. Edge = s2 differs from last cycle's s2.
  * Outputs are registered: drives set in cycle t appear on the bus in t+1.
  * Row = FETCH (fetch_latency cycles) -> [SYNC wait] -> EXEC (D cycles).
    END actions (shift, fifo, counters, branch) happen at the end of the last
    EXEC cycle. A FIFO stall (empty TX on LD, full RX on ST) holds END.
See ../ISA_DRAFT.md for the field definitions.
"""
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
O_EDGE, O_FULL, O_HALF = 0, 1, 2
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


@dataclass
class ErrRecord:
    code: int
    pc: int
    tick: int
    lane: int


def sat_inc(x, bits=8):
    return min(x + 1, (1 << bits) - 1)


class Engine:
    """One protoemu engine. Call tick(bus_levels) once per clock."""

    def __init__(self, image, role, nets, periods, *, opendrain=(False,) * NLANES,
                 lsb_first=False, errvec=0, entry=0, wdt=0, fetch_latency=1,
                 fifo_depth=4, name="eng"):
        self.image = list(image)          # list of 40-bit ints (shared program)
        self.role = ROLE_NAMES[role] if isinstance(role, str) else role
        self.nets = list(nets)            # lane -> physical net name (pin map)
        assert len(self.nets) == NLANES
        self.P = [max(1, int(p)) for p in periods[:3]] + [1]  # P3 hardwired to 1
        self.od = list(opendrain)
        self.lsb_first = lsb_first
        self.errvec = errvec
        self.wdt = wdt
        self.fl = fetch_latency
        self.name = name
        self.tx = deque()
        self.rx = deque()
        self.fifo_depth = fifo_depth
        self.reset(entry)

    # ---------------- host-side helpers -----------------
    def push_tx(self, *bs):
        self.tx.extend(b & 0xFF for b in bs)

    def pop_rx_all(self):
        out = list(self.rx)
        self.rx.clear()
        return out

    # ---------------- state -----------------
    def reset(self, entry=0):
        self.pc = entry
        self.phase = "FETCH"
        self.cnt = 0
        self.row = None
        self.out_val = [1] * NLANES
        self.out_oe = [0] * NLANES
        self.s1 = [1] * NLANES
        self.s2 = [1] * NLANES
        self.sr = [0, 0]                  # SR_A, SR_B
        self.inbit = [0, 0]
        self.c = [0, 0]
        self.flag = 0
        self.err_count = 0
        self.valid_count = 0
        self.first_err = None             # ErrRecord, latched until host clears
        self.errors = []                  # full log (model only; RTL keeps first)
        self.tick_no = 0
        self.halted = False

    # ---------------- per-cycle -----------------
    def tick(self, bus):
        """bus: dict net -> level (0/1) as resolved last cycle."""
        prev_s2 = self.s2[:]
        self.s2 = self.s1[:]
        self.s1 = [bus.get(n, 1) for n in self.nets]  # unmapped lane reads 1
        edge_r = [int(prev_s2[i] == 0 and self.s2[i] == 1) for i in range(NLANES)]
        edge_f = [int(prev_s2[i] == 1 and self.s2[i] == 0) for i in range(NLANES)]
        self._step(edge_r, edge_f)
        self.tick_no += 1

    def outputs(self):
        """lane drives as {net: (val, oe)}"""
        return {self.nets[i]: (self.out_val[i], self.out_oe[i]) for i in range(NLANES)}

    # -- helpers
    def _me(self, party):
        return self.role == party

    def _out_bit(self, p):
        return (self.sr[p] & 1) if self.lsb_first else (self.sr[p] >> 7) & 1

    def _shift(self, p, b):
        if self.lsb_first:
            self.sr[p] = (self.sr[p] >> 1) | (b << 7)
        else:
            self.sr[p] = ((self.sr[p] << 1) | b) & 0xFF

    def _error(self, code, lane=-1):
        rec = ErrRecord(code, self.pc, self.tick_no, lane)
        self.errors.append(rec)
        if self.first_err is None:
            self.first_err = rec
        self.err_count = sat_inc(self.err_count)
        self.pc = self.errvec
        self.phase = "FETCH"
        self.cnt = 0

    def _needs_sync(self, r):
        return r.sync_edge != E_NONE and not self._me(r.towner)

    def _duration(self, r):
        P = self.P[r.tsel]
        if self._me(r.towner) or r.omode == O_FULL:
            return P
        if r.omode == O_HALF:
            return P // 2 + 1
        return 1

    def _sample_at(self, r):
        """EXEC cycle index at which observed lanes are sampled, or None."""
        if self._me(r.towner) or r.omode in (O_FULL, O_HALF):
            return self.P[r.tsel] // 2
        return 0 if self._needs_sync(r) else None

    def _drive(self, r):
        for i in range(NLANES):
            op = r.ops[i]
            if op == NOP:
                continue
            if self._me(r.own[i]):
                v = 0 if op == C0 else 1 if op == C1 else self._out_bit(r.own[i])
                if self.od[i]:
                    self.out_val[i], self.out_oe[i] = 0, int(v == 0)
                else:
                    self.out_val[i], self.out_oe[i] = v, 1
            else:
                self.out_oe[i] = 0          # other party's lane: let go

    def _sample(self, r):
        """Compare constants and capture data on the other party's lanes.
        Returns False if a hard mismatch aborted the row (nothing captured)."""
        soft_mm = 0
        for i in range(NLANES):
            op, p = r.ops[i], r.own[i]
            if op in (C0, C1) and not self._me(p):
                expect = 1 if op == C1 else 0
            elif r.rb and self._me(p) and op != NOP:     # readback of our own drive
                expect = 1 if op == C1 else 0 if op == C0 else self._out_bit(p)
            else:
                continue
            if self.s2[i] != expect:
                if r.soft:
                    soft_mm = 1
                else:
                    self._error(ERR_MISMATCH, i)   # lowest lane index wins
                    return False
        for i in range(NLANES):
            op, p = r.ops[i], r.own[i]
            if op == DAT and r.shift and not self._me(p):
                self.inbit[p] = self.s2[i]
        if r.soft:
            self.flag = soft_mm
        return True

    def _end(self, r):
        # FIFO first check (may stall)
        if r.fifo in (F_LD_A, F_LD_B):
            p = A if r.fifo == F_LD_A else B
            if self._me(p) and not self.tx:
                return False                 # stall: wait for host data
        if r.fifo in (F_ST_A, F_ST_B):
            p = A if r.fifo == F_ST_A else B
            if not self._me(p) and len(self.rx) >= self.fifo_depth:
                self._error(ERR_OVERFLOW)            # no side effects on error
                return True
        if r.shift:
            for p in (A, B):
                if any(r.ops[i] == DAT and r.own[i] == p for i in range(NLANES)):
                    self._shift(p, 0 if self._me(p) else self.inbit[p])
        if r.fifo in (F_LD_A, F_LD_B):
            p = A if r.fifo == F_LD_A else B
            if self._me(p):
                self.sr[p] = self.tx.popleft()
        elif r.fifo in (F_ST_A, F_ST_B):
            p = A if r.fifo == F_ST_A else B
            if not self._me(p):
                self.rx.append(self.sr[p])
        if r.frame:
            self.valid_count = sat_inc(self.valid_count)
        nxt = (self.pc + 1) & 0xFF
        k = r.ctl
        if k == K_JMP:
            nxt = r.target
        elif k in (K_JNZ0, K_JNZ1):
            j = k - K_JNZ0
            self.c[j] = (self.c[j] - 1) & 0xFF
            if self.c[j] != 0:
                nxt = r.target
        elif k in (K_LDC0, K_LDC1):
            self.c[k - K_LDC0] = r.target
        elif k == K_JF and self.flag:
            nxt = r.target
        elif k == K_JNF and not self.flag:
            nxt = r.target
        elif k == K_HALT:
            self.halted = True
            self.phase = "HALT"
            return True
        self.pc = nxt
        self.phase = "FETCH"
        self.cnt = 0
        return True

    def _step(self, er, ef):
        if self.phase == "HALT":
            return
        if self.phase == "FETCH":
            self.cnt += 1
            if self.cnt >= self.fl:
                self.row = Row.decode(self.image[self.pc])
                self.cnt = 0
                self.phase = "SYNC" if self._needs_sync(self.row) else "EXEC"
            return
        r = self.row
        if self.phase == "SYNC":
            L = r.sync_lane
            hit = L < NLANES and ((r.sync_edge in (E_RISE, E_ANY) and er[L]) or
                                  (r.sync_edge in (E_FALL, E_ANY) and ef[L]))
            if hit:
                self.phase = "EXEC"
                self.cnt = 0
                # fall through: EXEC cycle 0 is this same cycle
            else:
                self.cnt += 1
                if self.wdt and not r.nowdt and self.cnt >= self.wdt:
                    self._error(ERR_TIMEOUT, L)
                return
        if self.phase == "EXEC":
            if self.cnt == 0:
                self._drive(r)
            if self.cnt == self._sample_at(r):
                if not self._sample(r):
                    return
            if self.cnt + 1 >= self._duration(r):
                self.phase = "END"
            else:
                self.cnt += 1
                return
        if self.phase == "END":
            self._end(r)


class ScriptAgent:
    """Drives nets from per-cycle scripts. script[net] = list of 0/1/None
    (None = release). After the script ends the last value is held."""

    def __init__(self, scripts, opendrain=()):
        self.scripts = scripts
        self.od = set(opendrain)
        self.t = 0

    def tick(self, bus):
        self.t += 1

    def outputs(self):
        out = {}
        for n, s in self.scripts.items():
            v = s[min(self.t, len(s) - 1)] if s else None
            if v is None:
                out[n] = (1, 0)
            elif n in self.od:
                out[n] = (0, int(v == 0))
            else:
                out[n] = (v, 1)
        return out


class Bus:
    """Wired bus: any driven 0 wins over pull-ups; push-pull 0 vs 1 is logged
    as contention (0 wins). Undriven nets take their pull value (default 1)."""

    def __init__(self, nets, pull=None):
        self.nets = list(nets)
        self.pull = {n: 1 for n in self.nets}
        if pull:
            self.pull.update(pull)
        self.level = dict(self.pull)
        self.contention = []

    def resolve(self, agents, t):
        lv = {}
        outs = [a.outputs() for a in agents]
        for n in self.nets:
            drv = []
            for o in outs:
                o = o.get(n)
                if o and o[1]:
                    drv.append(o[0])
            if not drv:
                lv[n] = self.pull[n]
            else:
                if 0 in drv and 1 in drv:
                    self.contention.append((t, n))
                lv[n] = 0 if 0 in drv else 1
        self.level = lv
        return lv


def simulate(bus, agents, cycles, trace=False, until=None):
    tr = {n: [] for n in bus.nets} if trace else None
    for t in range(cycles):
        lv = bus.resolve(agents, t)
        if trace:
            for n in bus.nets:
                tr[n].append(lv[n])
        for a in agents:
            a.tick(lv)
        if until and until():
            break
    return tr
