import json
from dataclasses import dataclass
from .parts import LIB
from . import rules as R
@dataclass
class Pad:
    ref: str; name: str; x: float; y: float; w: float; h: float; exits: str; net: str = ""
    @property
    def key(s): return f"{s.ref}.{s.name}"
class Product:
    """X,Y as seen from above with the product lying face-down; origin = tray's front-left corner."""
    def __init__(s, spec):
        s.spec = spec; s.name = spec["name"]; s.W, s.D, s.H = spec["size"]; s.parts = {}; s.pads = {}
        flip = {"L": "R", "R": "L", "LR": "LR", "*": "*"}
        for ref, p in spec["parts"].items():
            t = LIB[p["type"]]; r = p.get("rot", 0); assert r in (0, 180), f"{ref}: only 0 or 180 keeps pads facing X"
            k = -1 if r else 1; s.parts[ref] = (t, *p["at"], r)
            for (n, x, y, w, h, e) in t.pads: s.pads[f"{ref}.{n}"] = Pad(ref, n, p["at"][0]+k*x, p["at"][1]+k*y, w, h, flip[e] if r else e)
        s.nets = {}
        for n in spec["nets"]:
            for k in n["pins"]:
                assert k in s.pads, f"net {n['name']}: no pad {k}"; assert not s.pads[k].net, f"{k} is on two nets"
                s.pads[k].net = n["name"]
            s.nets[n["name"]] = n
    @classmethod
    def load(cls, path): return cls(json.load(open(path)))
    def gates(s):
        """{(pad key, 'L'|'R'): (x, y)} for every wired pad. Isolated '*' pads need none."""
        out = {}
        for q in s.pads.values():
            if q.net and q.exits != "*":
                for e in q.exits: out[(q.key, e)] = (q.x+(1 if e == "R" else -1)*max(R.GATE_OFF, q.w/2+R.WELL_WIRE+R.GATE_T/2), q.y)
        return out
    def check(s):
        """Design-rule check that needs no routing. Returns a list of plain-language problems."""
        e = []
        if s.W > R.MAX_FOOT[0] or s.D > R.MAX_FOOT[1] or s.H > R.MAX_H: e.append(f"size {s.W}x{s.D}x{s.H} is over the limit")
        if s.H < R.DECK_Z+R.WALL_ABOVE+R.LID_TOP+.3: e.append(f"height {s.H} leaves no room for the lid over the walls: at least {R.DECK_Z+R.WALL_ABOVE+R.LID_TOP+.4:.0f}")
        if len(s.nets) > R.COMB_N: e.append("more nets than comb posts")
        if s.spec.get("volts", 5) > R.MAX_V: e.append("over 24 V")
        elif s.spec.get("volts", 5) != R.TEST_V: e.append(f"volts must be {R.TEST_V}: the tester has no other supply")
        P = [q for q in s.pads.values() if q.net]
        for q in P:
            if q.y-R.WALL_T < R.FRONT_CLEAR: e.append(f"{q.key}: {q.y-R.WALL_T:.1f} mm from the front wall, iron needs {R.FRONT_CLEAR}")
        for i, (r, (t, x, y, a)) in enumerate(s.parts.items()):
            if x-t.w/2 < R.WALL_T or x+t.w/2 > s.W-R.WALL_T or y-t.d/2 < R.WALL_T-.01 or y+t.d/2 > s.D-R.WALL_T+.01: e.append(f"{r} overlaps a wall")
            for r2, (u, x2, y2, _) in list(s.parts.items())[:i]:
                if abs(x-x2) < (t.w+u.w)/2+.8 and abs(y-y2) < (t.d+u.d)/2+.8 and {t.kind, u.kind} != {'cell', 'clip'}: e.append(f"{r} and {r2} pockets overlap")
            if t.h > R.DECK_Z-R.DIFFUSER_T and not t.last: e.append(f"{r} is too deep for the deck")
        F = []                                            # what the front face is cut for: a button's flexing panel, light windows, screen openings, and pockets that go nearly through
        for r, (t, x, y, a) in s.parts.items():
            k = -1 if a else 1
            if t.key: F.append((r, "button panel", x-5.5, x+5.5, y-5.0, y+10.5))
            elif t.h > R.DECK_Z-2.9: F.append((r, "pocket", x-t.w/2, x+t.w/2, y-t.d/2, y+t.d/2))
            if t.window: wx, wy, ww, wh, _ = t.window; F.append((r, "window", x+k*wx-ww/2, x+k*wx+ww/2, y+k*wy-wh/2, y+k*wy+wh/2))
        for i, (r, n, x0, x1, y0, y1) in enumerate(F):
            if n == "button panel" and (x0 < 4 or x1 > s.W-4 or y0 < 4 or y1 > s.D-4): e.append(f"{r}'s button panel runs into the edge of the front face")
            for q, m, u0, u1, v0, v1 in F[:i]:
                if q != r and "button panel" in (n, m) and x0-1 < u1 and u0 < x1+1 and y0-1 < v1 and v0 < y1+1: e.append(f"{r}'s {n} and {q}'s {m} touch in the front face, move the parts")
        G = [(k[0], *v) for k, v in s.gates().items()]
        for i, (a, x, y) in enumerate(G):
            for b, u, v in G[:i]:
                if a.split(".")[0] != b.split(".")[0] and abs(x-u) < 2.0 and abs(y-v) < 2.5: e.append(f"{a} and {b}: gates {abs(x-u):.1f} x {abs(y-v):.1f} mm apart, move the parts")
        for q in P:                                       # a foreign gate where this pad's needle lands or its wire swings
            for a, x, y in G:
                if q.exits != "*" and a.split(".")[0] != q.ref and abs(x-q.x) < R.GATE_OFF+1.2 and abs(y-q.y) < 2.4: e.append(f"{a}'s gate stands in the landing zone of {q.key}, move the parts")
        for q in P:                                       # the iron leans forward over what stands in front of the joint
            for a, x, y in G:
                if a.split(".")[0] != q.ref and abs(x-q.x) < 2.4 and 0 < q.y-y < R.GATE_HALF+2.9: e.append(f"{a}'s gate stands under the leaning iron at {q.key}, move the parts")
        return e
