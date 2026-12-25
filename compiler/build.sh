#!/bin/bash
# Compile the three sample products, check them in the simulator and slice them. Run from anywhere; PY selects the Python.
# Needs the packages in requirements.txt and prusa-slicer. Takes about 10 minutes on four cores.
cd "$(dirname "$0")"; P=${PY:-python3}
for n in ${@:-air_node macro_pad glow_tile}; do mkdir -p jobs out; $P -u -W ignore make_job.py $n > mj_$n.log 2>&1; tail -n1 mj_$n.log
$P twin/twin.py jobs/$n.gcode jobs/$n.placed.json jobs/$n.pegs.json > jobs/$n.twin.txt 2>&1; echo "   twin exit $?: $(grep -c FAIL jobs/$n.twin.txt) fails; $(grep '^time' jobs/$n.twin.txt)"; done
$P layout.py air_node macro_pad glow_tile > /dev/null
for n in air_node macro_pad glow_tile; do prusa-slicer --load slice.ini --dont-arrange --export-gcode -o out/${n}_print.gcode out/${n}_plate.stl > out/$n.slice.log 2>&1; echo "$n $(grep -E 'estimated printing time \(normal|total filament used \[g\]' out/${n}_print.gcode | sed 's/;//' | tr '\n' ' ') $(grep -E 'Floating|Low bed|Long br' out/$n.slice.log)"; done
