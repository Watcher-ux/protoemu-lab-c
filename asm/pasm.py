"""pasm: protoemu assembler, lab-c (48-bit rows, up to 6 lanes, rb).

One row per line:   [label:] item item ... [; comment]
Lane items:   <lane>=<op>@<party>   op: 0 1 D -   party: A B
               e.g.  line=0@A   sda=D@A   miso=D@B   cs=-
Row items:    shift | soft | frame | nowdt (frame-start wait, no watchdog)
              rb   readback: also check the lanes this engine drives itself
              sync=<lane>:rise|fall|any      edge non-timing parties wait for
              by=A|B                         timing owner (default A)
              t=P0|P1|P2|1                   period select (default 1)
              obs=edge|full|half             observer timing (default edge)
              ld.A ld.B st.A st.B            FIFO
Control:      jmp L | jnz c0,L | jnz c1,L | ldc c0,N | ldc c1,N | jf L | jnf L | halt
Directives:   .lanes n0 .. n5   .opendrain n...   .bitorder lsb|msb
              .period P0 <cycles>  (suggested host value)   .errvec L
              .errvec.A L  (per-role error vector; the host may override per engine)
"""
from __future__ import annotations

import os
import re
import sys
from dataclasses import dataclass, field

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "model"))
import protoemu as pe  # noqa: E402

OPS = {"-": pe.NOP, "0": pe.C0, "1": pe.C1, "D": pe.DAT}
PARTY = {"A": pe.A, "B": pe.B}
EDGES = {"rise": pe.E_RISE, "fall": pe.E_FALL, "any": pe.E_ANY}
OMODE = {"edge": pe.O_EDGE, "full": pe.O_FULL, "half": pe.O_HALF}
TSEL = {"P0": 0, "P1": 1, "P2": 2, "1": 3}
FIFO = {"ld.A": pe.F_LD_A, "ld.B": pe.F_LD_B, "st.A": pe.F_ST_A, "st.B": pe.F_ST_B}


class AsmError(Exception):
    pass


@dataclass
class Program:
    rows: list
    lanes: list
    opendrain: list
    lsb_first: bool
    periods: dict
    errvec: int
    labels: dict
    source: list = field(default_factory=list)
    role_errvec: dict = field(default_factory=dict)   # e.g. {"A": row}

    def engine(self, role, periods=None, nets=None, base=0, **kw):
        """Instantiate an engine running this program. `base` relocates the
        program inside a shared image (labels are absolute after relocation)."""
        p = dict(self.periods)
        if periods:
            p.update(periods)
        per = [p.get("P0", 1), p.get("P1", 1), p.get("P2", 1)]
        rname = {pe.A: "A", pe.B: "B", pe.MON: "MON"}.get(role, role)
        kw.setdefault("errvec", self.role_errvec.get(rname, self.errvec) + base)
        kw.setdefault("entry", base)
        image = kw.pop("image", None) or ([0] * base + self.rows)
        return pe.Engine(image, role, nets or self.lanes, per,
                         opendrain=self.opendrain, lsb_first=self.lsb_first, **kw)

    def hex(self):
        return "\n".join(f"{i:02x}: {w:012x}  ; {s}" for i, (w, s) in
                         enumerate(zip(self.rows, self.source)))


def assemble(text: str, base: int = 0) -> Program:
    N = pe.NLANES
    lanes = [f"L{i}" for i in range(N)]
    od = [False] * N
    lsb = False
    periods = {}
    errvec_label = None
    role_errvec = {}
    parsed = []  # (lineno, label, items, src)
    labels = {}
    for ln, raw in enumerate(text.splitlines(), 1):
        line = raw.split(";", 1)[0].strip()
        if not line:
            continue
        if line.startswith("."):
            t = line.split()
            d = t[0]
            if d == ".lanes":
                names = t[1:]
                if len(names) > N:
                    raise AsmError(f"line {ln}: at most {N} lanes")
                lanes = names + [f"L{i}" for i in range(len(names), N)]
            elif d == ".opendrain":
                for n in t[1:]:
                    od[lanes.index(n)] = True
            elif d == ".bitorder":
                lsb = t[1] == "lsb"
            elif d == ".period":
                periods[t[1]] = int(t[2])
            elif d == ".errvec":
                errvec_label = t[1]
            elif d.startswith(".errvec."):
                role_errvec[d.split(".")[2]] = t[1]
            else:
                raise AsmError(f"line {ln}: unknown directive {d}")
            continue
        label = None
        m = re.match(r"^([A-Za-z_]\w*):\s*(.*)$", line)
        if m:
            label, line = m.group(1), m.group(2)
            if label in labels:
                raise AsmError(f"line {ln}: duplicate label {label}")
            labels[label] = base + len(parsed)
        if not line:
            raise AsmError(f"line {ln}: label without a row")
        parsed.append((ln, label, line.replace(", ", ",").split(), raw.strip()))
    if len(parsed) + base > 256:
        raise AsmError("program exceeds 256 rows")

    def target(ln, s):
        if s in labels:
            return labels[s]
        try:
            v = int(s, 0)
        except ValueError:
            raise AsmError(f"line {ln}: unknown label {s}")
        if not 0 <= v < 256:
            raise AsmError(f"line {ln}: value out of range {s}")
        return v

    rows, src = [], []
    for ln, _label, items, raw in parsed:
        r = pe.Row()
        ctl_seen = False
        i = 0
        while i < len(items):
            it = items[i]
            m = re.match(r"^(\w+)=([-01D])@([AB])$", it)
            m2 = re.match(r"^(\w+)=-$", it)
            if m or m2:
                name = (m or m2).group(1)
                if name not in lanes:
                    raise AsmError(f"line {ln}: unknown lane {name}")
                k = lanes.index(name)
                if m:
                    r.ops[k] = OPS[m.group(2)]
                    r.own[k] = PARTY[m.group(3)]
            elif it in ("shift", "soft", "frame", "nowdt", "rb"):
                setattr(r, it, 1)
            elif it.startswith("sync="):
                lane, _, e = it[5:].partition(":")
                if lane not in lanes or e not in EDGES:
                    raise AsmError(f"line {ln}: bad sync {it}")
                r.sync_lane, r.sync_edge = lanes.index(lane), EDGES[e]
            elif it.startswith("by="):
                r.towner = PARTY[it[3:]]
            elif it.startswith("t="):
                if it[2:] not in TSEL:
                    raise AsmError(f"line {ln}: bad period {it}")
                r.tsel = TSEL[it[2:]]
            elif it.startswith("obs="):
                r.omode = OMODE[it[4:]]
            elif it in FIFO:
                if r.fifo:
                    raise AsmError(f"line {ln}: one FIFO op per row")
                r.fifo = FIFO[it]
            elif it in ("jmp", "jnz", "ldc", "jf", "jnf", "halt"):
                if ctl_seen:
                    raise AsmError(f"line {ln}: one control op per row")
                ctl_seen = True
                if it == "halt":
                    r.ctl = pe.K_HALT
                else:
                    i += 1
                    arg = items[i]
                    if it in ("jnz", "ldc"):
                        c, _, rest = arg.partition(",")
                        if c not in ("c0", "c1"):
                            raise AsmError(f"line {ln}: counter must be c0/c1")
                        base_k = pe.K_JNZ0 if it == "jnz" else pe.K_LDC0
                        r.ctl = base_k + int(c[1])
                        r.target = target(ln, rest)
                    else:
                        r.ctl = {"jmp": pe.K_JMP, "jf": pe.K_JF, "jnf": pe.K_JNF}[it]
                        r.target = target(ln, arg)
            else:
                raise AsmError(f"line {ln}: cannot parse '{it}'")
            i += 1
        if r.shift and not any(o == pe.DAT for o in r.ops):
            raise AsmError(f"line {ln}: shift without a D lane")
        rows.append(r.encode())
        src.append(raw)
    ev = labels[errvec_label] - base if errvec_label else 0
    rev = {r: labels[l] - base for r, l in role_errvec.items()}
    return Program(rows, lanes, od, lsb, periods, ev, labels, src, rev)


def assemble_file(path, base=0):
    with open(path) as f:
        return assemble(f.read(), base)


if __name__ == "__main__":
    for p in sys.argv[1:]:
        prog = assemble_file(p)
        print(f"; {p}: {len(prog.rows)} rows")
        print(prog.hex())
