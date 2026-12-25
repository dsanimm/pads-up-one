#!/bin/bash
# Validate the config with klippy in file-output mode. No hardware.
#   run_batch.sh KLIPPER_SRC WORKDIR [PYTHON] [NUMPY_PYTHON] [JOB_FOLDER ...]
# KLIPPER_SRC: a klipper checkout; it is copied, never changed. Needs arm-none-eabi-gcc and a Python with
# cffi greenlet jinja2 pyserial python-can. NUMPY_PYTHON reads the results.
# Jobs: the hand-written ones in test/jobs, and every *.gcode with COMB_CHECK (revision C) in the JOB_FOLDERs.
set -e
HERE=$(cd "$(dirname "$0")" && pwd); SRC=$(realpath "$1"); mkdir -p "$2"; W=$(realpath "$2"); PY=${3:-python3}; NP=${4:-python3}
shift $(($# < 4 ? $# : 4))
rm -rf "$W/jobs"; mkdir -p "$W/jobs"; for d in "$HERE/jobs" "$@"; do for f in "$d"/*.gcode; do [ -f "$f" ] && grep -q "^COMB_CHECK" "$f" && cp "$f" "$W/jobs/"; done; done || true
exec > >(tee "$W/report.txt") 2>&1
[ -d "$W/klipper" ] || cp -r "$SRC" "$W/klipper"
K=$W/klipper
for t in rp2040 stm32f103-serial; do
  [ -f "$W/$t.dict" ] && continue
  (cd "$K"; make clean >/dev/null 2>&1; cp test/configs/$t.config .config; make olddefconfig >/dev/null 2>&1; make -j2 >"$W/$t.log" 2>&1; cp out/klipper.dict "$W/$t.dict")
done
cp "$HERE/../padsup_link.py" "$K/klippy/extras/"
# Pico M's 12 MHz clock is sent as 32 bits and wraps every 358 s, and the commands of idle outputs are written minutes out of
# order, so times cannot be recovered from it. Every motion check therefore reads a second, "trace" run. Its dictionary differs
# only in CLOCK_FREQ (2 MHz, wraps after 2147 s). klippy never runs firmware here, it only does the arithmetic.
sed 's/"CLOCK_FREQ": *12000000/"CLOCK_FREQ": 2000000/' "$W/rp2040.dict" >"$W/trace.dict"
cmp -s "$W/rp2040.dict" "$W/trace.dict" && { echo "FAIL no 12 MHz CLOCK_FREQ in rp2040.dict"; exit 1; }
ASM=rp2040
klippy() { # cfg gcode tag
  "$PY" "$K/klippy/klippy.py" "$1" -i "$2" -o "$W/$3.serial" -l "$W/$3.log" -d "$W/stm32f103-serial.dict" -d asm="$W/$ASM.dict" >/dev/null 2>&1
}
clean() { rm -f "$W"/$1.serial* "$W/$1.log"; }
dump() { for m in "stm32f103-serial.dict $1.serial" "rp2040.dict $1.serial-asm"; do set -- $m; "$PY" "$K/klippy/parsedump.py" "$W/$1" "$W/$2" >"$W/$2.txt" 2>/dev/null; done; }
sed "s#@WORK@#$W#; s#\.\./padsup.cfg#$HERE/../padsup.cfg#" "$HERE/test.cfg" >"$W/test.cfg"
rm -f "$W"/vars*.cfg
"$NP" "$HERE/check.py" static "$HERE/.." || true
clean all; clean trace_all
klippy "$W/test.cfg" "$HERE/all_macros.gcode" all && echo "PASS every macro: klippy exit 0" || { echo "FAIL klippy, see $W/all.log"; grep -a -B2 -A3 "WARNING\|Error\|error" "$W/all.log" | tail -20; exit 1; }
rm -f "$W/vars.cfg"; ASM=trace; klippy "$W/test.cfg" "$HERE/all_macros.gcode" trace_all && mv "$W/all.log" "$W/real_all.log" || echo "FAIL trace run of the macro test"; ASM=rp2040
for f in "$W"/trace_all*; do mv "$f" "${f/trace_all/all}"; done
dump all
clean mesh; { cat "$W/test.cfg"; printf '[gcode_macro _PU_CFG]\nvariable_b_dx: 0.5\nvariable_b_dy: -0.25\nvariable_b_dz: 0.1\n'; } >"$W/mesh.cfg"
klippy "$W/mesh.cfg" "$HERE/mesh.gcode" mesh && "$NP" "$HERE/check.py" mesh "$HERE/.." "$W" || echo "FAIL mesh run, see $W/mesh.log"
"$NP" "$HERE/check.py" output "$HERE/.." "$W" all || true
"$PY" -B "$HERE/pause_test.py" "$W" "$PY" || true
"$NP" "$HERE/again_test.py" || true
"$PY" -B "$HERE/scrap_test.py" "$W" "$PY" || true
# a product given up early: wires uncut, lid still stuck to the bed
clean early; printf 'TABLE_IS_LOW\nG28\nG90\nASSEMBLY_BEGIN PRODUCT=glow_tile W=100 D=90 H=17\nCOMB_CHECK\nEJECT BIN=reject\nASSEMBLY_END\nEJECT BIN=pass\nGET_POSITION\n' >"$W/early.gcode"
klippy "$W/test.cfg" "$W/early.gcode" early && echo "PASS early reject: cut, lid freed, two pushes, klippy exit 0" || { echo "FAIL early reject, see $W/early.log"; grep -a "CommandError: \|Error" "$W/early.log" | tail -3 | cut -c1-200; }
# things that must be refused, one klippy run each
"$NP" "$HERE/check.py" bad "$W" | while IFS='|' read -r n want; do
  clean bad
  if klippy "$W/bad$n.cfg" "$W/bad$n.gcode" bad; then echo "FAIL not refused: $want"
  elif grep -aqF -- "$want" "$W/bad.log"; then echo "PASS refused: $want"
  else echo "FAIL wrong reason, wanted: $want"; tail -3 "$W/bad.log"; fi
done
# the planner's jobs, untouched: homing comes through the console, then SDCARD_PRINT_FILE reads the file itself
sdjob() { # tag: homing through the console, then the job as a file, then the result
  rm -f "$W/in" "$W/vars.cfg"; clean $1; mkfifo "$W/in"; klippy "$W/test.cfg" "$W/in" $1 & local p=$!
  ( printf 'TABLE_IS_LOW\nG28\nBED_MESH_PROFILE LOAD=default\nCOMB_CHECK\nG90\nG0 X-122 Y0 Z20 F6000\nSDCARD_PRINT_FILE FILENAME=%s.gcode\n' "$n"
    while kill -0 $p 2>/dev/null && ! grep -aq "^Exiting SD card print" "$W/$1.log" 2>/dev/null; do sleep .2; done
    printf 'TEST_SD\nG0 Z70\nM400\nGET_POSITION\n' ) >"$W/in" 2>/dev/null || true      # klippy closes the pipe when it refuses the job
  wait $p
}
for j in "$W/jobs"/*.gcode; do
  [ -f "$j" ] || continue; n=$(basename "$j" .gcode)
  if sdjob real_$n; then echo "PASS job $n: klippy exit 0"; else echo "FAIL job $n: refused: $(grep -a "CommandError: " "$W/real_$n.log" | tail -1 | cut -c1-160), see $W/real_$n.log"; continue; fi
  ASM=trace; sdjob job_$n || echo "FAIL job $n: trace run stopped, see $W/job_$n.log"; ASM=rp2040
  dump job_$n; "$NP" "$HERE/check.py" output "$HERE/.." "$W" job_$n test.cfg || true
done
rm -f "$W/in"; sleep .5; echo "batch test: $(grep -c '^PASS' "$W/report.txt") passed, $(grep -c '^FAIL' "$W/report.txt") failed"
! grep -q '^FAIL' "$W/report.txt"        # exit 1 if anything failed
