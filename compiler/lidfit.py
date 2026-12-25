"""Does the lid touch anything inside? Reads only finished files: tray and lid STL, the placed product and the wire paths the simulator worked out. Usage: lidfit.py NAME ..."""
import sys, json, os, subprocess, tempfile; HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import trimesh
from shapely.geometry import LineString, Point, box
from shapely.ops import unary_union
from padsup import rules as R; from padsup.parts import LIB; from padsup.printcheck import slices
GAP = .2                       # least sideways gap to a wire, part, peg or gate, mm
def check(n):
    lid, tray = (trimesh.load(f"{HERE}/out/{n}_{k}.stl") for k in ("lid", "tray")); p = json.load(open(f"{HERE}/jobs/{n}.placed.json")); g = json.load(open(f"{HERE}/jobs/{n}.pegs.json")); f = tempfile.mktemp()
    subprocess.run([sys.executable, HERE+"/twin/twin.py", *[f"{HERE}/jobs/{n}.{e}" for e in ("gcode", "placed.json", "pegs.json")], "--json", f], capture_output=True); t = json.load(open(f)); os.remove(f)
    W, D = p["size"][:2]; inside = box(R.WALL_T, R.WALL_T, W-R.WALL_T, D-R.WALL_T); dk = R.DECK_Z; tv = tray.bounds[0]; off = (-tv[0], -tv[1]) ; bad = []; least = 9
    wires = unary_union([LineString(w["path"]).intersection(inside).buffer(.12) for w in t["wires"]]); top = dk+t["heights"]["highest_wire"]+.12
    things = [("a wire", wires, top)]+[("a peg", Point(a[0], a[1]).buffer(R.PEG_CAP/2), dk+R.PEG_H) for a in g["pegs"]]+[("a gate", box(a["x"]-R.GATE_T/2, a["y"]-R.GATE_HALF, a["x"]+R.GATE_T/2, a["y"]+R.GATE_HALF), dk+R.GATE_H) for a in g["gates"]]
    for r, q in p["parts"].items():
        L = LIB[q["type"]]; x, y = q["at"]; things.append((r, box(x-L.w/2, y-L.d/2, x+L.w/2, y+L.d/2), dk+max(L.proud, 0)))
    z = lid.bounds[0][2]+.05
    while z < lid.bounds[1][2]:
        s = unary_union(slices(lid, z))
        if z < tray.bounds[1][2]:
            a = s.intersection(unary_union(slices(tray, z))).area
            if a > .01: bad.append(f"the tray, {a:.2f} mm2 at height {z:.1f}")
        for k, o, h in things:
            if z < h-.02:
                d = s.distance(o); least = min(least, d)
                if d < GAP: bad.append(f"{k} at height {z:.1f}, {d:.2f} mm, near {[round(v) for v in s.buffer(GAP).intersection(o).centroid.coords[0]]}")
        z += .25
    return round(least, 2), sorted(set(bad))
def main(n):
    least, bad = check(n); print(n, "lid is clear, least sideways gap %.2f mm" % least if not bad else f"LID TOUCHES: {len(bad)}", *bad[:12], sep="\n   " if bad else " "); return bool(bad)
if __name__ == "__main__": sys.exit(max(main(n) for n in sys.argv[1:]))
