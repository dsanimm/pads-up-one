"""Automatic placement. A part marked {"slack": mm} may move that far from its drawn spot; small parts usually get a large slack.
Anneal on wire length, spacing and design rules, then really route. A wire with no path makes its parts keep more distance, and we try again."""
import copy, math, random
from . import rules as R
from .model import Product
from .route import Router
from .parts import LIB
from .plan import tune, faults
from .repair import mend
def cost(p, want, slack, room, avoid=()):
    c = 60*len(p.check())+sum(40*max(0, 1-math.dist(p.parts[r][1:3], q)/6) for r, q in avoid)
    for n in p.nets.values():
        q = [p.pads[k] for k in n["pins"]]; c += (max(a.x for a in q)-min(a.x for a in q)+max(a.y for a in q)-min(a.y for a in q))*(1 if len(q) < 5 else .3)
        c += .15*(p.W-max(a.x for a in q))
    L = list(p.parts.items())
    for r, (t, x, y, a) in L:
        if r not in slack: continue
        c += .15*math.dist((x, y), want[r])
        for r2, (u, x2, y2, _) in L:
            if r2 == r: continue
            gx, gy = abs(x-x2)-(t.w+u.w)/2, abs(y-y2)-(t.d+u.d)/2; need = room.get(r, 9.0) if gy < 0 else 5.0 if gx < 0 else 0
            g = gx if gy < 0 else gy if gx < 0 else 99
            if g < need: c += .6*(need-g)**2
        edge = min(x-t.w/2, p.W-x-t.w/2)
        if edge < 10: c += .5*(10-edge)**2
    return c+sum(1.5*d*d+(20 if d > 1 else 0) for d in deficits(p).values())
def anneal(spec, slack, room, rnd, n=2500, avoid=()):
    want = {r: tuple(spec["parts"][r]["at"]) for r in slack}; cur = copy.deepcopy(spec); c = cost(Product(cur), want, slack, room, avoid); best = (c, copy.deepcopy(cur)); names = list(slack)
    for i in range(n):
        T = 25*(1-i/n)**2+.05; r = rnd.choice(names); old = cur["parts"][r]["at"], cur["parts"][r].get("rot", 0); s = max(1.0, slack[r]*(1-i/n)*.6)
        q = [round(2*(old[0][k]+rnd.uniform(-s, s)))/2 for k in (0, 1)]
        if math.dist(q, want[r]) > slack[r]: continue
        cur["parts"][r]["at"] = q
        if rnd.random() < .15: cur["parts"][r]["rot"] = 180-old[1]
        v = cost(Product(cur), want, slack, room, avoid)
        if v < c or rnd.random() < math.exp((c-v)/T): c = v
        else: cur["parts"][r]["at"], cur["parts"][r]["rot"] = old
        if c < best[0]: best = (c, copy.deepcopy(cur))
    return best
WALL, BODY, FACE = 12.0, 8.0, 8.0
def deficits(p):
    """A pad's gate needs free deck beyond it so that a wire can turn there: 12 mm to a side wall, 8 mm to a part or a facing gate (from the fuzz runs)."""
    G = p.gates(); by = {}; B = [(r, x-t.w/2, x+t.w/2, y-t.d/2, y+t.d/2) for r, (t, x, y, a) in p.parts.items()]; L = [(k[0].split(".")[0], k[1], x, y) for k, (x, y) in G.items()]
    for (k, e), (x, y) in G.items():
        me = k.split(".")[0]; s = 1 if e == "R" else -1; d = max(0, WALL-(p.W-x if s > 0 else x))
        for r, x0, x1, y0, y1 in B:
            if r != me and y0-1.5 < y < y1+1.5:
                f = x0-x if s > 0 else x-x1
                if f > -6: d = max(d, BODY-f)
        for r, e2, u, v in L:
            if r != me and e2 != e and abs(v-y) < 3.0 and (u-x)*s > -6: d = max(d, FACE-(u-x)*s)
        by.setdefault(k, []).append(d)
    return {k: min(v) for k, v in by.items()}              # a pad open to both sides needs one good side
SETTLE = None                                        # set by make_job: lets the twin ask for more needle height; returns the twin's faults
def attempt(a):
    spec, slack, room, seed = a; rnd = random.Random(seed); avoid = []
    for t in range(4):
        s = anneal(spec, slack, room, rnd, avoid=avoid)[1] if slack else spec; p = Product(s); e = p.check()
        if e: return None, e, set(), None
        r = Router(p, yoff=108.5-p.D/2); dead = r.unreachable()          # a pad with no way in or out: move what stands there before spending time on routing
        G = [g for (k, _), g in p.gates().items() if k in dead]; blame = [q for q in slack if any(k.split(".")[0] == q for k in dead) or any(math.hypot(max(0, abs(p.parts[q][1]-x)-p.parts[q][0].w/2), max(0, abs(p.parts[q][2]-y)-p.parts[q][0].d/2)) < 9 for x, y in G)]
        if not blame: break
        avoid += [(q, tuple(p.parts[q][1:3])) for q in blame]
    r.run(); r, e = mend(p, r, SETTLE)
    ref = {k.split(".")[0] for j in r.failed for k in j[2]} | {h[1].split(".")[0] for h in r.hot} | {k.split(".")[0] for _, k, _ in getattr(r, "high", [])+getattr(r, "block", [])}
    return (sum(r.length(w) for w in r.wires)+5*len(r.near) if not e else None), e, ref, (p, r)
def place_and_route(spec, accept=lambda p, r: [], rounds=8, seed=1, want=2, log=print):
    """Several layouts at once. accept(p, r) is the independent check: it returns a list of faults, and only layouts with none count."""
    import multiprocessing as mp; why = []
    fixed = [q for q in Product(spec).check() if not any(r in q for r in spec["parts"] if spec["parts"][r].get("slack"))]
    if fixed: raise RuntimeError("; ".join(fixed[:4]))
    slack = {r: q["slack"] for r, q in spec["parts"].items() if q.get("slack")}; nw = min(8, mp.cpu_count()) if slack else 1; hopeless = 0; rnd = random.Random(seed); good = []; var = [(copy.deepcopy(spec), {}) for _ in range(nw)]
    with mp.get_context("fork").Pool(nw) as pool:
        for t in range(rounds if slack else 1):
            res = pool.map(attempt, [(s, slack, room, seed*1000+t*50+i) for i, (s, room) in enumerate(var)]); fresh = [(v, len(good)+i, x) for i, (v, e, ref, x) in enumerate(res) if not e]; bad = [accept(*q[2]) for q in fresh]; good += [q for q, b in zip(fresh, bad) if not b]
            why += [str(b[0]) for b in bad if b]
            if any(bad): log("  refused by the twin: "+" | ".join(f"{len(b)}: "+", ".join(q[:100] for q in b[:4]) for b in bad if b))
            log(f"  round {t+1}: {sum(not q[1] for q in res)} of {nw} layouts route"+"".join(f"; {'; '.join(e)[:60]}" for v, e, ref, x in res if e)[:300])
            if len(good) >= want: break
            hopeless = hopeless+1 if all(any("not even on an empty tray" in q for q in e) for v, e, ref, x in res) else 0
            if hopeless == 3 and not good: break                 # a dozen layouts, and in each a pin nobody could reach: the product needs a change, not more tries
            for (s, room), (v, e, ref, x) in zip(var, res):
                for k in ref & set(slack): room[k] = min(room.get(k, 9.0)+2.0, 16.0)
                for n in s["nets"]:                        # parts with twin legs (push-buttons): try the leg on the other side
                    for i, k in enumerate(n["pins"]):
                        r, a = k.split("."); alt = {u: w for g in LIB[s["parts"][r]["type"]].joined for u, w in (g, g[::-1])}.get(a)
                        if alt and r in ref and rnd.random() < .5: n["pins"][i] = f"{r}.{alt}"
    if not good: raise RuntimeError("no layout works: "+"; ".join(dict.fromkeys(why+e))[:600])
    return min(good, key=lambda q: q[:2])[2]
