"""What the camera should see: product, printed features, wire paths and camera positions, read from the job files. Only reads padsup/ (parts.py, rules.py)."""
import json, math, os, re, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE))
from padsup import rules as R                                # noqa: E402
from padsup.parts import LIB as _LIB, Part                   # noqa: E402
LIB = dict(_LIB)
LIB.setdefault("R0805", Part("R0805", 1.25, 2.0, .6, [("1", 0, .875, 1.25, .45, "LR"), ("2", 0, -.875, 1.25, .45, "LR")], kind="r", proud=0))   # only in jobs made before revision C
RW = R.PEG_D/2+R.WIRE_D/2+.03                                # wire centre to peg centre
FOV = (1920/2100*70, 1080/2100*70)                           # 64 x 36 mm at 70 mm

def shorten(P, pegs, r=RW, k=20):
    """Pull a line tight round round pegs without lifting it over any (windings are kept). P: rough line, ends fixed."""
    P = np.asarray(P, float); C = np.asarray(pegs, float).reshape(-1, 2)
    if len(C): C = C[(C[:, 0] > P[:, 0].min()-4) & (C[:, 0] < P[:, 0].max()+4) & (C[:, 1] > P[:, 1].min()-4) & (C[:, 1] < P[:, 1].max()+4)]
    if len(C): a = np.arange(k)*2*math.pi/k; O = (C[:, None]+r/math.cos(math.pi/k)*np.stack([np.cos(a), np.sin(a)], -1)[None]).reshape(-1, 2)
    else: O = np.zeros((0, 2))
    P = [tuple(q) for q in P]
    def cross(a, b, c): return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
    for _ in range(4000):
        moved = False; i = 1
        while i < len(P)-1:
            a, b, c = P[i-1], P[i], P[i+1]; s = cross(a, b, c)
            if abs(s) < 1e-9: del P[i]; moved = True; continue
            if len(O):
                A, B, D = np.array(a), np.array(b), np.array(c); sg = 1 if s > 0 else -1
                f = lambda p, q: sg*((q[0]-p[0])*(O[:, 1]-p[1])-(q[1]-p[1])*(O[:, 0]-p[0]))
                inn = (f(A, B) > 1e-7) & (f(B, D) > 1e-7) & (f(D, A) > 1e-7) | (np.abs(O-B).sum(1) < 1e-7); I = O[inn]          # b itself counts when it is a peg point
            else: I = O
            if not len(I): del P[i]; moved = True; i = max(1, i-1); continue
            # hull chain of the peg points inside the triangle, seen from b
            u = (np.array(c)-a)/math.dist(a, c); I = I[np.argsort((I-a) @ u)]; H = [a]
            for q in [tuple(q) for q in I]+[c]:
                while len(H) > 1 and sg*cross(H[-2], H[-1], q) <= 1e-12: H.pop()
                H.append(q)
            new = H[1:-1]
            if len(new) == 1 and math.dist(new[0], b) < 1e-6: i += 1; continue
            P[i:i+1] = new; moved = True; i += len(new)
        if not moved: break
    return P

def wires_from_gcode(text, W, D, pegs):
    """The path every wire should take, from the needle's own moves: {wire: dict(path=[(x, y, kind, label)], post=n)}; kind: post, slot, gate, bend, joint."""
    ox, oy = R.TRAY_X1-W, 108.5-D/2; out, order = {}, []; w = None; side = "L"; pos = [0.0, 0.0]; G = [(g["x"], g["y"]) for g in pegs["gates"]]
    for ln in text.splitlines():
        ln = ln.strip(); t = ln.split()
        if not t: continue
        m = re.match(r"; wire (\S+) from post (\d+)", ln)
        if m: w = m[1]; out[w] = dict(post=int(m[2]), ev=[]); order.append(w); continue
        if t[0] == "NEEDLE_SIDE": side = t[1][-1]
        elif t[0] in ("G0", "G1"):
            for q in t[1:]:
                if q[0] in "XY": pos["XY".index(q[0])] = float(q[1:])
            if w: out[w]["ev"].append(("m", pos[0]+R.TOOL_DX["needle_"+side]-ox, pos[1]-oy))
        elif t[0] == "JOINT" and w: i = t[1][3:]; out[w]["ev"].append(("j", pos[0]-ox, pos[1]-oy, i, side))
        elif t[0] == "WIRE_SNIP": w = None
    for w, d in out.items():
        ev = d.pop("ev"); J = [i for i, e in enumerate(ev) if e[0] == "j"]; y0 = ev[J[0]][2]; path = [(R.COMB_X-ox, y0, "post", w), (W-1.0, y0, "slot", None)]; cur = (W-1.0, y0); gate_of = lambda x, y, sg: next((g for g in G if abs(g[1]-y) < .6 and 3.5 < sg*(g[0]-x) < 6.5), None)
        for a, b in zip(J, J[1:]):
            _, x, y, label, sd = ev[b]; mv = [(q[1], q[2]) for q in ev[a+1:b] if q[0] == "m"]
            if a == J[0]: mv = [q for q in mv if q[0] < W-2.5]                                  # inside the wall
            else:
                px, py = ev[a][1:3]; first = next((q for q in mv if abs(q[0]-px) > 3.2), None); sg = 1 if first and first[0] > px else -1; go = gate_of(px, py, sg)
                if go: path.append((*go, "gate", None)); cur = go; mv = mv[next((i for i, q in enumerate(mv) if sg*(q[0]-go[0]) > .5), 0):]
            sg = 1 if sd == "L" else -1; gi = gate_of(x, y, sg); end = gi or (x, y)
            if gi:
                n = len(mv)
                while n and sg*(mv[n-1][0]-gi[0]) < .5: n -= 1
                mv = mv[:n]
            q = shorten([cur]+mv+[end], pegs["pegs"]); path += [(*c, "bend", None) for c in q[1:-1]]
            if gi: path.append((*gi, "gate", None))
            path.append((x, y, "joint", label)); cur = (x, y)
        sg = -1 if ev[J[-1]][4] == "L" else 1; path.append((cur[0]+sg*2.6, cur[1], "tail", None)); d["path"] = path
    return out, order

class Job:
    """Everything look() needs to know about one product. W, D, H, parts {ref: (Part, x, y, rot)}, pads, pegs, wires."""
    def __init__(s, spec, pegs, gcode=""):
        s.spec, s.pg = spec, pegs; s.name = spec["name"]; s.W, s.D, s.H = spec["size"]; s.ox, s.oy = R.TRAY_X1-s.W, 108.5-s.D/2
        s.parts = {r: (LIB[p["type"]], *p["at"], p.get("rot", 0)) for r, p in spec["parts"].items()}; s.used = sorted({k for n in spec["nets"] for k in n["pins"]})
        s.wires, s.order = wires_from_gcode(gcode, s.W, s.D, pegs) if gcode else ({}, [])
    @classmethod
    def load(cls, folder, name):
        t = []
        for e in (".placed.json", ".pegs.json", ".gcode"):
            with open(os.path.join(folder, name+e)) as f: t.append(f.read())
        return cls(json.loads(t[0]), json.loads(t[1]), t[2])
    def bed(s, x, y): return x+s.ox, y+s.oy
    def pad(s, ref, n):
        t, x, y, a = s.parts[ref]; k = -1 if a else 1; q = next(q for q in t.pads if q[0] == n); return x+k*q[1], y+k*q[2], q[3], q[4]
    def lid_nominal(s, where):
        """centre of the lid in the bed frame and its outside size"""
        g = R.LID_GAP+R.LID_T; w, d = s.W+2*g, s.D+2*g
        return ((s.ox+s.W/2) if where == "lid" else R.LID_X0+g+s.W/2, 108.5, w, d)
    def lid_top(s, where): return s.H if where == "lid" else s.H-R.LID_RIM_Z

def tile(x0, x1, y0, y1, w, h, overlap=4.0):
    nx = max(1, math.ceil((x1-x0-overlap)/(w-overlap))); ny = max(1, math.ceil((y1-y0-overlap)/(h-overlap)))
    f = lambda a, b, n, s: [(a+b)/2] if n == 1 else [a+s/2+(b-a-s)*i/(n-1) for i in range(n)]
    return [(x, y) for y in f(y0, y1, ny, h) for x in f(x0, x1, nx, w)]

def views(what, job, cam, ref=None, wire=None, dist=70.0):
    """Datum poses (X, Y, Z) from which look() wants its pictures. The planner must emit these moves: a wide view would lose the detail."""
    fw, fh = cam.w/cam.f*dist, cam.h/cam.f*dist
    if what == "part":
        t, x, y, a = job.parts[ref]
        if t.kind == "cell": return [cam.pose_over(*job.bed(x+sx*22, y), R.DECK_Z, dist) for sx in (-1, 1)]
        return [cam.pose_over(*job.bed(x, y), R.DECK_Z, dist)]
    if what == "tray": return [cam.pose_over(*job.bed(x, y), R.DECK_Z, dist) for x, y in tile(1, job.W-1, 1, job.D-1, fw-2, fh-2)]
    if what == "wire":
        P = job.wires[wire]["path"]; out = [q[:2] for q in P if q[2] == "joint"]; far = lambda x, y: not any(abs(x-a) < fw/2-4 and abs(y-b) < fh/2-4 for a, b in out)
        for a, b in zip(P[1:], P[2:]):                                                   # extra views where a leg is not covered by a joint's own picture
            n = max(1, int(math.dist(a[:2], b[:2])/3))
            for i in range(n+1):
                x, y = a[0]+(b[0]-a[0])*i/n, a[1]+(b[1]-a[1])*i/n
                if far(x, y): out.append((min(max(x, fw/2-3), job.W-fw/2+3), min(max(y, fh/2-3), job.D-fh/2+3)) if abs(x-min(max(x, fw/2-3), job.W-fw/2+3)) < fw/2-4 and abs(y-min(max(y, fh/2-3), job.D-fh/2+3)) < fh/2-4 else (x, y))
        return [cam.pose_over(*job.bed(x, y), R.DECK_Z, dist) for x, y in out]
    if what in ("lid", "lid_bed"):
        x, y, w, d = job.lid_nominal(what); z = job.lid_top(what); ix, iy = fw/2-7, fh/2-7                  # corners 7 mm inside the picture: far off axis, so height shows too
        return [cam.pose_over(x+sx*(w/2-ix), y+sy*(d/2-iy), z, dist) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    if what == "comb":
        y0 = R.COMB_Y0-4; y1 = R.COMB_Y0+(R.COMB_N-1)*R.COMB_PITCH+4; return [cam.pose_over(R.COMB_X, y, R.COMB_TOP, dist) for _, y in tile(0, 1, y0, y1, 10, fh-3)]
    if what == "bed_clear":
        d = 180.0; return [cam.pose_over(x, y, 0.0, d) for x, y in tile(2, 218, 2, 218, cam.w/cam.f*d-6, cam.h/cam.f*d-6, 6)]
    raise ValueError(what)
