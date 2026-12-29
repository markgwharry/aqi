#!/bin/sh
# Rebuilds the schematic and board, then fails on any ERC or DRC finding.
set -e
cd "$(dirname "$0")"; N=aqi-carrier-rev-a; T=$(mktemp -d)
python3 make_kicad.py; python3 make_pcb.py
kicad-cli sch erc --severity-all --exit-code-violations -o "$T/erc.txt" $N.kicad_sch || { cat "$T/erc.txt"; exit 1; }
kicad-cli pcb drc --schematic-parity --severity-all --exit-code-violations -o "$T/drc.txt" $N.kicad_pcb || { cat "$T/drc.txt"; exit 1; }
