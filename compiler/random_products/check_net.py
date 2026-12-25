"""Independent check of a finished job against the ORIGINAL product file. Shares no code with padsup or the twin except the part table (pad positions).
Reads only the G-code: where parts were released, where the iron made joints, where the wire was cut."""
import sys, os, json, math, re; HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE))
from padsup.parts import LIB
class U(dict):
    def f(s, a):
        s.setdefault(a, a)
        while s[a] != a: a = s[a]
        return a
    def j(s, a, b): s[s.f(a)] = s.f(b)
def check(orig, gcode):
    W, D, H = orig["size"]; ox, oy = 213-W, 108.5-D/2; X = Y = 0; e = []; slot = {}; put = {}; held = None; rotA = 0; cur = None; wires = []; table = None; order = []; flash = {}; cut = None
    for ln in gcode.splitlines():
        m = re.match(r";SLOT (\d+) (.*)", ln)
        if m: slot[int(m[1])] = dict(q.split("=") for q in m[2].split()); continue
        q = ln.split(";")[0].split()
        if not q: continue
        c = q[0]; a = dict(x.split("=", 1) for x in q[1:] if "=" in x)
        if c in ("G0", "G1"):
            for w in q[1:]:
                if w[0] == "X": X = float(w[1:])
                if w[0] == "Y": Y = float(w[1:])
            if cur is not None: cur["track"].append((X-ox, Y-oy))
        elif c == "TABLE": table = int(a["SLOT"])
        elif c == "ROTATE": rotA = float(a["A"])
        elif c == "VACUUM":
            if a["S"] == "1": held = (table, rotA) if X-30 > 300 else ("lid", rotA)
            elif held and held[0] != "lid":
                s = slot[held[0]]; put[s["REF"]] = (X-30-ox, Y-oy, (rotA-held[1]+float(s["ANGLE"])) % 360, s["TYPE"]); order.append(s["REF"]); held = None
        elif c == "JOINT":
            if cur is None: cur = dict(j=[], track=[], name=a["WIRE"]); wires.append(cur)
            cur["j"].append((X, Y, a["ID"], len(cur["track"])))
        elif c == "WIRE_SNIP": cur = None
        elif c in ("COMB_FLASH", "COMB_POWER"): flash.update(a)
        elif c == "KNIFE_CUT": cut = float(a["X"])-ox
    pads = {}
    for r, p in orig["parts"].items():
        if r not in put: e.append(f"{r} is never placed"); continue
        x, y, ang, typ = put[r]
        if typ != p["type"]: e.append(f"{r}: {typ} placed, {p['type']} asked")
        if math.dist((x, y), p["at"]) > p.get("slack", 0)+.01: e.append(f"{r} sits {math.dist((x, y), p['at']):.1f} mm from its drawn place, slack {p.get('slack', 0)}")
        if not p.get("slack") and round(ang) % 360 != p.get("rot", 0): e.append(f"{r} turned to {ang}")
        k = -1 if round(ang) % 360 == 180 else 1
        if round(ang) % 180: e.append(f"{r} at angle {ang}")
        for n, px, py, w, h, _ in LIB[typ].pads: pads[f"{r}.{n}"] = (x+k*px, y+k*py, w/2, h/2)
    if set(put)-set(orig["parts"]): e.append("extra parts placed")
    R = [(r, *put[r][:2], LIB[put[r][3]]) for r in put]
    for i, (r, x, y, t) in enumerate(R):
        if x-t.w/2 < 1.99 or x+t.w/2 > W-1.99 or y-t.d/2 < 1.98 or y+t.d/2 > D-1.98: e.append(f"{r} is in a wall")
        for r2, x2, y2, u in R[:i]:
            if abs(x-x2) < (t.w+u.w)/2-1e-6 and abs(y-y2) < (t.d+u.d)/2-1e-6 and not (t.last or u.last): e.append(f"{r} and {r2} overlap")
    u = U(); uc = U(); used = set(); post_of = {}
    for v in (u, uc):
        for r, p in orig["parts"].items():
            for g in LIB[p["type"]].joined:
                for b in g[1:]: v.j(f"{r}.{g[0]}", f"{r}.{b}")
    for i, w in enumerate(wires):
        prev = None
        for k, (x, y, idn, tk) in enumerate(w["j"]):
            if k == 0:
                n = (y-62)/3
                if abs(x-230) > .8 or abs(n-round(n)) > .2: e.append(f"wire {w['name']} does not start on a post"); continue
                node = f"post{round(n)}"; post_of[w["name"]] = node
            else:
                lx, ly = x-ox, y-oy; hit = [n for n, (a, b, hw, hh) in pads.items() if abs(lx-a) <= hw+.05 and abs(ly-b) <= hh+.05]
                if len(hit) != 1: e.append(f"joint {idn} touches {hit or 'nothing'}"); continue
                node = hit[0]; used.add(node)
                if node != idn: e.append(f"joint labelled {idn} is on {node}")
            u.j(node, ("w", i))
            if prev is not None and k >= 2:
                uc.j(node, prev)
            if k: prev = node
            if k >= 2 and cut is not None and max(q[0] for q in w["track"][w["j"][k-1][3]:tk]) > cut+3: e.append(f"note: wire {w['name']} passes the cut line between {w['j'][k-1][2]} and {idn}")
    net_of = {k: n["name"] for n in orig["nets"] for k in n["pins"]}; multi = lambda n: len(n["pins"]) > 1
    for v, st in ((u, "with comb"), (uc, "tails cut")):
        for n in orig["nets"]:
            if len({v.f(k) for k in n["pins"]}) > 1: e.append(f"open {st}: {n['name']}")
        g = {}
        for k, n in net_of.items(): g.setdefault(v.f(k), set()).add(n)
        for s in g.values():
            if len(s) > 1: e.append(f"short {st}: {sorted(s)}")
    for k in used:
        if k not in net_of and not any(u.f(k) == u.f(q) for q in net_of): e.append(f"wire on {k}, which is in no net")
    for n in orig["nets"]:
        for k in n["pins"]:
            tw = [f"{k.split('.')[0]}.{b}" for g in LIB[orig['parts'][k.split('.')[0]]['type']].joined for b in g if k.split('.')[1] in g]
            if k not in used and not any(t in used for t in tw): e.append(f"{k} has no joint")
    f = orig["flash"]
    for key, net in (("TX", "tx"), ("RX", "rx"), ("BOOT", "boot"), ("V", "pwr"), ("GND", "gnd"), ("PWR", "pwr")):
        if f.get(net) is None: continue
        pin = next(n["pins"][0] for n in orig["nets"] if n["name"] == f[net])
        if u.f(f"post{flash[key]}") != u.f(pin): e.append(f"{key} post is not on {f[net]}")
    cells = [r for r in order if LIB[put[r][3]].last]
    if cells and order[-len(cells):] != cells: e.append("a part is placed after a cell")
    return e
if __name__ == "__main__":
    for n in sys.argv[2:]: print(n, check(json.load(open(f"{HERE}/products/{n}.json")), open(f"{sys.argv[1]}/jobs/{n}.gcode").read()))
