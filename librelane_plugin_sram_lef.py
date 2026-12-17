"""
LibreLane plugin: the "SramClassic" flow, which is LibreLane's Classic flow
with the IHP SRAM macro LEFs' obstruction band trimmed (see trim_sram_lef.py
for the why).

Source: Ken Pettit's librelane_plugin_prism_pdn.py (class SramClassic) from
https://github.com/kdp1965/ihp-um-janestreet-prism (Apache-2.0, (c) Ken Pettit).

The IHP SRAM LEFs carry a Metal4 obstruction across the gap between the
VDD! and VDDARRAY! segments of every bit-cell array column; the macro GDS has
no metal there. OpenROAD's IR-drop check (LibreLane 3.1 and later) reports
every power stripe that crosses it as a short (PSM-0043, then PSM-0069) and the
flow stops, as the Dec 17 runs of this repo did. This flow gives each macro a
trimmed copy of its LEF in <run dir>/trimmed_lef/ (PIN sections unchanged)
before the first step reads it. Select it with "flow": "SramClassic" in the
meta object of src/config.json; LibreLane imports this module automatically
because its name starts with librelane_plugin_.
"""
import dataclasses
import importlib.util
import os

from librelane.flows import Flow
from librelane.flows.classic import Classic
from librelane.logging import info

HERE = os.path.dirname(os.path.abspath(__file__))

_spec = importlib.util.spec_from_file_location("trim_sram_lef", os.path.join(HERE, "trim_sram_lef.py"))
trim_sram_lef = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(trim_sram_lef)


@Flow.factory.register()
class SramClassic(Classic):
    """LibreLane's Classic flow, with every macro LEF that has an obstruction
    standing in for a gap between two segments of a power pin column (the IHP
    SRAMs' Metal4 band between VDD! and VDDARRAY!) replaced by a trimmed copy in
    <run dir>/trimmed_lef/.  Select it with "flow": "SramClassic" in the config's
    meta object; everything else is Classic, including meta.substituting_steps."""

    def run(self, initial_state, **kwargs):
        from librelane.common import Path

        layer = self.config.get("EXTEND_STRIPES_LAYER") or "Metal4"
        out_dir = os.path.join(self.run_dir, "trimmed_lef")
        macros = dict(self.config.get("MACROS") or {})
        changed = False
        for name, macro in list(macros.items()):
            lefs = []
            for lef in macro.lef:
                with open(lef) as f:
                    text = f.read()
                trimmed, report = trim_sram_lef.trim(text, layer)
                if trimmed == text:
                    lefs.append(lef)
                    continue
                os.makedirs(out_dir, exist_ok=True)
                out = os.path.join(out_dir, os.path.basename(str(lef)))
                with open(out, "w") as f:
                    f.write(trimmed)
                info(f"[SramClassic] {name}: {report[0].split(': ', 1)[1]}; using {out}")
                for line in report[1:]:
                    info(f"[SramClassic]     {line}")
                lefs.append(Path(out))
                changed = True
            if changed:
                macros[name] = dataclasses.replace(macro, lef=lefs)
        if changed:
            self.config = self.config.copy(MACROS=macros)
            if getattr(self, "config_resolved_path", None):
                with open(self.config_resolved_path, "w") as f:
                    f.write(self.config.dumps())
        return super().run(initial_state, **kwargs)
