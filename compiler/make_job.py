"""Compile a product: checks -> places -> routes -> tray/lid CAD -> assembly job. Usage: make_job.py air_node [--nocad]"""
import sys, json, os, time, glob; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from padsup.model import Product; from padsup import place; from padsup.place import place_and_route; from padsup.plan import plan, faults; from padsup import rules as R
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "twin")); import twin as TW
from padsup.parts import LIB; from padsup.erc import erc; from padsup.cad import lid_plan, key_feet
def files(p, r):
    return r.job, dict(pegs=r.site, anvil_x=p.W-R.KNIFE_IN, gates=[dict(x=r.gate[g][0], y=r.gate[g][1]) for g in r.gates_used], slots=[dict(x=p.W-R.WALL_T/2, y=r.post[w][1], mouth=R.SLOT_MOUTH) for w in r.wires], posts={w: r.post[w][0] for w in r.wires})
def same_product(a, b):
    """The placer may move parts inside their slack and use a button's twin leg. Nothing else may differ from what was asked for."""
    e = []; j = lambda s, k: (lambda r, n: f"{r}.{min([n]+[x for g in LIB[s['parts'][r]['type']].joined if n in g for x in g])}")(*k.split("."))
    if set(a["parts"]) != set(b["parts"]): e.append("parts differ")
    for r, q in a["parts"].items():
        w = b["parts"][r]; d = ((q["at"][0]-w["at"][0])**2+(q["at"][1]-w["at"][1])**2)**.5
        if q["type"] != w["type"] or d > q.get("slack", 0)+1e-6 or (not q.get("slack") and q.get("rot", 0) != w.get("rot", 0)): e.append(f"{r} was changed beyond its slack")
    if [(n["name"], sorted(j(a, k) for k in n["pins"])) for n in a["nets"]] != [(n["name"], sorted(j(b, k) for k in n["pins"])) for n in b["nets"]]: e.append("nets differ")
    return e
def posts(p, r): return [f"wires leave no room for the lid's post on {q}" for q, (t, x, y, a) in p.parts.items() if t.key and not key_feet(x, y, r, p.H)]
def settle(p, r, rounds=8):
    """The planner's and the twin's wire heights differ by a few tenths. Where the twin finds the needle too low over a wire, plan again with the needle lifted there. The twin still has the last word."""
    r.lift = {}
    e = posts(p, r)
    if e: return e
    for _ in range(rounds):
        g, pg = files(p, r); c, s = TW.parse(g); t = TW.simulate(c, s, p.spec, json.loads(json.dumps(pg))); e = [f"{v['code']}: {v['msg']} (line {v['line']}, x{v['count']})" for v in t.fail.values()]
        if not e or not t.low or any(not q.startswith("wire_hit") for q in e): return e
        for w, x, y, h in t.low: r.lift.setdefault(w, []).append((x, y, h))
        r.job = plan(p, r); own = faults(r)
        if own: return own
    return e
def drop(n):
    """A refused product must not leave files that look finished."""
    for f in glob.glob(f"jobs/{n}.*")+glob.glob(f"out/{n}_*")+glob.glob(f"out/{n}.json"): os.remove(f)
    return 1
SEEDS = 3
def build(n, p, r, docad):
    """Writes the job and the case. Returns (summary, "") or (None, why the case is no good)."""
    os.makedirs("jobs", exist_ok=True); os.makedirs("out", exist_ok=True); g, pg = files(p, r); json.dump(p.spec, open(f"jobs/{n}.placed.json", "w"), indent=1); open(f"jobs/{n}.gcode", "w").write(g); json.dump(pg, open(f"jobs/{n}.pegs.json", "w"))
    s = dict(name=n, parts=len(p.parts), nets=len(p.nets), wires=len(r.wires), joints=sum(1 for w in r.wires.values() for q in w if q[2] in ("joint", "post")), wire_m=round(sum(r.length(w) for w in r.wires)/1000, 2), pegs=len(r.site), pegs_used=len(r.used))
    if docad:
        import cadquery as cq; from padsup import cad
        L, ribs = cad.lid(p, r); T = cad.tray(p, r)
        for k, q in (("tray", T), ("lid", L)):
            v = q.val(); assert v.isValid() and len(v.Solids()) == 1, f"{k} is not one valid solid"; s[k+"_cm3"] = round(v.Volume()/1000, 1); cq.exporters.export(q, f"out/{n}_{k}.step"); cq.exporters.export(q, f"out/{n}_{k}.stl", tolerance=.03, angularTolerance=.2)
        s["lid_rib_gaps_mm"] = [g for _, _, g in ribs]
        from padsup import printcheck
        s["weakest_foot"] = {}
        for k in ("tray", "lid"):
            air, weak = printcheck.check(f"out/{n}_{k}.stl"); s["weakest_foot"][k] = weak[0][0] if weak else None; bad = air+[f"WEAK: {q} at {h} mm, foot {f}" for q, h, f in weak if q < printcheck.LIMIT]
            if bad: return None, f"the {k} will not print: "+"; ".join(bad)
        import lidfit
        s["lid_gap_mm"], bad = lidfit.check(n)
        if bad: return None, "the lid touches "+"; ".join(bad[:6])
    return s, ""
def main(n, docad=True):
    drop(n)
    try: spec = json.load(open(f"products/{n}.json")); e = erc(spec)
    except (KeyError, ValueError, TypeError, OSError) as x: print("REFUSED: the product file is not complete:", repr(x)); return 1
    if e: print("REFUSED:", "; ".join(e)); return 1
    spec0 = json.loads(json.dumps(spec)); place.SETTLE = settle
    def accept(p, r):
        g_ = max([q[2] for q in lid_plan(p, r)] or [0])
        if g_ > R.RIB_SPAN: return [f"lid rib would bridge {g_} mm"]
        if posts(p, r): return posts(p, r)
        g, pg = files(p, r); c, s = TW.parse(g); t = TW.simulate(c, s, p.spec, json.loads(json.dumps(pg))); return same_product(spec0, p.spec)+[f"{v['code']}: {v['msg']} (line {v['line']}, x{v['count']})" for v in t.fail.values()]
    for seed in range(1, SEEDS+1):                     # a layout can pass everything and still give a case that will not print: then start afresh
        try: p, r = place_and_route(spec, accept, seed=seed)
        except (AssertionError, RuntimeError, KeyError, ValueError) as e: print("REFUSED:", e); return 1
        if os.environ.get("KEEP"): import pickle; r.__dict__.pop("shoe", None); pickle.dump((p, r), open(os.environ["KEEP"], "wb"))
        s, bad = build(n, p, r, docad)
        if s: json.dump(s, open(f"out/{n}.json", "w"), indent=1); print(s); return 0
        drop(n); print(f"  layout {seed} given up: {bad}")
    print("REFUSED:", bad); return 1
if __name__ == "__main__": sys.exit(max(main(a, "--nocad" not in sys.argv) for a in sys.argv[1:] if not a.startswith("--")))
