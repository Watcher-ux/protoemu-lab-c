#!/bin/sh
# Needs yosys (or yowasp-yosys) and downloads the IHP SG13G2 liberty once.
set -e
cd "$(dirname "$0")"
[ -f ihp.lib ] || curl -sSfL -o ihp.lib https://raw.githubusercontent.com/IHP-GmbH/IHP-Open-PDK/main/ihp-sg13g2/libs.ref/sg13g2_stdcell/lib/sg13g2_stdcell_typ_1p20V_25C.lib
YOSYS=$(command -v yosys || command -v yowasp-yosys)
$YOSYS -q -l synth.log synth.ys
grep -E "cells$|Chip area" area_top.txt area_engine.txt
