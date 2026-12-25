#!/bin/bash
# Real-time test: klippy + two Linux-process MCUs (no GPIO) + Pico J's own code on simulated hardware. About 5 minutes.
#   run_live.sh KLIPPER_SRC WORKDIR [KLIPPY_PYTHON] [NUMPY_PYTHON] [KATAPULT_SRC]     (run run_batch.sh first, it makes WORKDIR/klipper)
set -e
HERE=$(cd "$(dirname "$0")" && pwd); W=$(realpath "$2")/live; K=$(realpath "$2")/klipper; PY=${3:-python3}; mkdir -p "$W"
if [ ! -f "$W/klipper.elf" ]; then
  rm -rf "$W/src"; cp -r "$(realpath "$1")" "$W/src"
  cp "$HERE/live/gpio_sim.c" "$W/src/src/linux/gpio.c"; echo '' >"$W/src/src/linux/analog.c"
  (cd "$W/src"; make clean >/dev/null 2>&1; cp test/configs/linuxprocess.config .config; make olddefconfig >/dev/null 2>&1; make -j2 >"$W/build.out" 2>&1; cp out/klipper.elf "$W/")
fi
cp "$HERE/../padsup_link.py" "$K/klippy/extras/"
exec "$PY" "$HERE/live/live.py" "$HERE/live" "$W" "$K" "$(realpath "$HERE/../../joint_controller")" "${4:-python3}" "${5:+$(realpath "$5")/scripts/flashtool.py}"
