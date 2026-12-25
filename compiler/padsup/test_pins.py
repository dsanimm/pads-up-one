"""Does each part's pin order match a published one? Run: python3 padsup/test_pins.py (from compiler/). Exit code 1 on a mismatch.
The rest of the project shares parts.py, so a wrong pin order there passes every other check. That happened: until this test existed, the ESP32-C3
board and the display were drawn as seen from the component side, not pads-up.
REF: pads as seen from the COMPONENT side, as makers draw them, in rough steps (x right, y up). Seen pads-up, x is mirrored; the part may also be turned.
Clones differ. Before a batch, hold one module in front of you and compare its printed names with the table."""
import os, sys; sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from padsup.parts import LIB
def col(names, x): return {n: (x, -i) for i, n in enumerate(names.split())}
REF = {     # name: (source, pads)
 "ESP32C3_MINI": ("KiCad footprints gtsuid/ESP32-C3-SuperMini-KiCad (HW-466AB) and SurrealityLabs/esp32c3-wled; USB up", {**col("IO5 IO6 IO7 IO8 IO9 IO10 IO20 IO21", -3), **col("5V GND 3V3 IO4 IO3 IO2 IO1 IO0", 3)}),
 "RP2040_ZERO": ("KiCad footprint bobu01/RP2040-Zero-Kicad-Footprint-1mm; USB up", {**col("5V GND 3V3 IO29 IO28 IO27 IO26 IO15 IO14", -3), **col("IO0 IO1 IO2 IO3 IO4 IO5 IO6 IO7 IO8", 3)}),
 "OLED096": ("KiCad footprint V01Ddev/kicad-ssd1306-oled-library; screen side, header on top", {"GND": (-1.5, 5), "VCC": (-.5, 5), "SCL": (.5, 5), "SDA": (1.5, 5)}),
 "WS2812B": ("maker's drawing, from memory: 1 VDD, 2 DOUT, 3 GND, 4 DIN, counter-clockwise from top left", {"VDD": (-1, 1), "DOUT": (-1, -1), "GND": (1, -1), "DIN": (1, 1)}),
}
OPEN = {"SHT31_BRK": "breakout boards differ and no source was found: compare the printed pin names before use"}
def side_of(pads, order):
    """Signed area of the pad outline order: +1 or -1 tells a drawing from its mirror image, whatever way it is turned or scaled."""
    n = order; cx = sum(p[0] for p in pads.values())/len(n); cy = sum(p[1] for p in pads.values())/len(n)
    return {(a, b): (pads[a][0]-cx)*(pads[b][1]-cy)-(pads[a][1]-cy)*(pads[b][0]-cx) for i, a in enumerate(n) for b in n[i+1:]}
def check(t):
    lib = {q[0]: (q[1], q[2]) for q in LIB[t].pads}; ref = {k: (-x, y) for k, (x, y) in REF[t][1].items()}
    if set(lib) != set(ref): return f"pads differ: {sorted(set(lib) ^ set(ref))}"
    if len({p[0] for p in lib.values()}) == 1 or len({p[1] for p in ref.values()}) == 1:      # one row: its direction, with the body on a known side
        (a, b) = [k for k, _ in sorted(ref.items(), key=lambda q: q[1][0])][::len(ref)-1]
        ra, rb, la, lb = ref[a], ref[b], lib[a], lib[b]; cross = lambda p, q: p[0]*q[1]-p[1]*q[0]
        return None if (cross(ra, rb) > 0) == (cross(la, lb) > 0) else "the row runs the wrong way (mirror image)"
    o = sorted(ref); A, B = side_of(ref, o), side_of(lib, o); big = max(map(abs, A.values()))*.2
    bad = [k for k in A if abs(A[k]) > big and A[k]*B[k] <= 0]
    return f"mirror image or wrong order, for example {bad[0]}" if bad else None
def main():
    bad = 0
    for t in LIB:
        if LIB[t].kind != "ic": continue
        if t in REF: e = check(t); bad += bool(e); print("FAIL" if e else "ok  ", t, e or "", "|", REF[t][0])
        else: e = OPEN.get(t); bad += e is None; print("OPEN" if e else "FAIL", t, "|", e or "no reference pin order: add one")
    return 1 if bad else 0
if __name__ == "__main__": sys.exit(main())
