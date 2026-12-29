#!/bin/sh
# Writes the factory files, the case model and the pictures. Run check.sh first.
set -e
cd "$(dirname "$0")"; N=aqi-carrier-rev-a; F=fab/draft; rm -rf $F; mkdir -p $F/gerbers docs
kicad-cli pcb export gerbers --subtract-soldermask -l F.Cu,B.Cu,F.Mask,B.Mask,F.Paste,B.Paste,F.SilkS,B.SilkS,Edge.Cuts -o $F/gerbers/ $N.kicad_pcb
kicad-cli pcb export drill --excellon-separate-th -o $F/gerbers/ $N.kicad_pcb
(cd $F/gerbers && zip -qX ../$N-gerbers.zip *)
kicad-cli pcb export pos --format csv --units mm --side both -o $F/$N-positions.csv $N.kicad_pcb
kicad-cli sch export bom --exclude-dnp --fields 'Reference,Value,Footprint,MPN,${QUANTITY}' --labels 'Ref,Value,Footprint,MPN,Qty' --group-by Value,Footprint -o $F/$N-bom.csv $N.kicad_sch
kicad-cli pcb export step --force --subst-models --no-dnp -o docs/$N.step $N.kicad_pcb
kicad-cli sch export pdf -o docs/$N-schematic.pdf $N.kicad_sch
