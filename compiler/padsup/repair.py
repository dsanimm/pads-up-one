"""Mends a routed layout instead of throwing it away. When a finished wiring fails a check (a wire sits too high in its gate, the needle cannot clear an
earlier wire, no place for a lid rib, a pad with no path), only the wires that cause it are taken up and laid again with that spot made expensive.
Nothing is judged here: every mended layout goes through the same checks as a fresh one."""
import copy, math, re
import numpy as np
from . import rules as R
from .plan import tune, faults
from .cad import lid_plan, RIB
TRIES = 8                               # rounds of mending per layout; one takes about a fifth of the time of a fresh layout
HEAVY = ("C", "N", "own", "A", "B", "eid", "line", "L", "short", "pd", "ld", "pp", "eo", "eB", "eA", "fix", "mine", "extra", "up", "ban")      # the router's working tables, not needed once the wires are laid
def dline(r, x, y):
    """Distance of every line of the graph to a point."""
    A = r.N[r.A]; V = r.N[r.B]-A; t = np.clip(((x-A[:, 0])*V[:, 0]+(y-A[:, 1])*V[:, 1])/np.maximum((V**2).sum(1), 1e-12), 0, 1); return np.hypot(A[:, 0]+t*V[:, 0]-x, A[:, 1]+t*V[:, 1]-y)
def dwire(r, w, x, y):
    from .route import seg_dist
    return min(seg_dist((x, y), a, b) for a, b in zip(r.wires[w][1:], r.wires[w][2:]))
def dear(r, w, m, c):
    if w not in r.extra: r.extra[w] = np.zeros(len(r.A))
    r.extra[w][m] += c
def redo(r, ws):
    """Take these wires up and lay them again; all or nothing."""
    jobs = {j[0]: j for j in r.jobs}; old = dict(r.wires), dict(r.mine), r.failed
    for o in (ws, ws[::-1]) if len(ws) > 1 else (ws,):
        r.wires, r.mine = {w: q for w, q in old[0].items() if w not in ws}, {w: q for w, q in old[1].items() if w not in ws}; z = np.zeros(len(r.site), bool); r.up, r.ban = z.copy(), z.copy(); ok = True
        for a, b in r.mine.values(): r.up |= a; r.ban |= b
        for w in o:
            q = r.route(jobs[w])
            if not q: ok = False; break
            r.wires[w] = q
        if ok: r.failed = [j for j in r.failed if j[0] not in r.wires]; return True
    r.wires, r.mine, r.failed = old; return False
def unblock(r):
    """A pad with no path: take up one other wire, lay the failed one first."""
    for j in list(r.failed):
        q = [r.pose[k] for k in j[2]]; near = sorted(r.wires, key=lambda u: min(dwire(r, u, *c) for c in q))
        if not any(redo(r, [j[0]]+([u] if u else [])) for u in [None]+near): return False
    r.finish(); return True
def into(r, w, key):
    """Lines that enter the gate of this pad the way wire w does now, and the stretch they belong to."""
    P = r.wires[w]; k = next(i for i, q in enumerate(P) if q[2] == "joint" and q[3] == key); g, a = P[k-1], P[k-2]
    if g[2] != "gate": return None, None
    G = [r.g_in[q] for q in r.g_in if q[0] == key and abs(r.gate[q][0]-g[0]) < .01][0]; m = r.B == G
    return m & (r.own[r.A] == a[3] if a[2] == "bend" else np.hypot(*(r.N[r.A]-np.array(a[:2], float)).T) < .02), (a[:2], g[:2])
def rib_gap(p, q):
    """Longest stretch of lid roof without a foot, as the lid builder would lay the ribs out; 999 if it finds no place at all."""
    try: g = max([v[2] for v in lid_plan(p, q)] or [0])
    except AssertionError: g = 999
    for k in ("blocked", "shoe"): q.__dict__.pop(k, None)          # lid_plan leaves local functions behind, which cannot be sent between processes
    return g
def rib_feet(p, q, tried):
    """Which wires to move so that the lid ribs find feet: for every rib position the cheapest set of feet that leaves no span over RIB_SPAN, then the
    cheapest row of positions not more than the pitch apart. Returns the feet to clear as (x0, y0, x1, y1, room each side), or None.
    tried: places asked for before; the wires did not give way there, so they count as dearer."""
    L6 = 6; cells = sorted((y, x, t) for t, x, y, _ in p.parts.values() if t.kind == "cell"); names = list(q.wires); best = None
    S = np.array([(*a[:2], *b[:2], i) for i, w in enumerate(names) for a, b in zip(q.wires[w][1:], q.wires[w][2:])], float); peg = {i: {names.index(w) for w in names if any(v[2] == "bend" and v[3] == i for v in q.wires[w])} for i in range(len(q.site))}
    for turn in (False,) if cells else (False, True):
        W, D = (p.D, p.W) if turn else (p.W, p.D); o = [1, 0] if turn else [0, 1]; Y = np.arange(2, int(D-2))+.5; A, B = S[:, :2][:, o], S[:, 2:4][:, o]; V = B-A; Q = np.maximum((V**2).sum(1), 1e-9); end = W-R.WALL_T; plan_at = {}
        BX = [((px, py, t.w/2, t.d/2) if not turn else (py, px, t.d/2, t.w/2)) for t, px, py, _ in p.parts.values()]; G = [tuple(np.array(p.gates()[g])[o]) for g in q.gates_used]; P = np.array(q.site, float).reshape(-1, 2)[:, o]; gx, gy = (R.GATE_HALF+.4, R.GATE_T/2+.9) if turn else (R.GATE_T/2+.4, R.GATE_HALF+.9)          # the margins of cad.lid_plan
        def near(x, y, rad, prad):
            w = np.array([x, y])-A; u = np.clip((w*V).sum(1)/Q, 0, 1); return {int(k) for k in S[np.hypot(*(w-u[:, None]*V).T) < rad, 4]} | {k for i in np.flatnonzero(np.hypot(*(P-(x, y)).T) < prad) for k in peg[int(i)]}
        for x in range(int(R.WALL_T+9), int(end-9)+1, 2):
            hard = [any(abs(x-a) < hw+.7+RIB and abs(y-b) < hd+1.3 for a, b, hw, hd in BX) or any(abs(x-a) < RIB+gx and abs(y-b) < gy for a, b in G) for y in Y]; hit = [set() if h else near(x, y, RIB+.6, R.PEG_CAP/2+RIB+.6) for h, y in zip(hard, Y)]
            F = [(i, i+L6, hit[i:i+L6], (x, Y[i], x, Y[i+L6-1], RIB+.75)) for i in range(len(Y)-L6+1) if not any(hard[i:i+L6])]
            for (y1, x1, t1), (y2, x2, t2) in zip(cells, cells[1:]):                 # a wall between two cells carries the rib as well
                f = (y2-t2.d/2)-(y1+t1.d/2); a, b = max(x1-t1.w/2, x2-t2.w/2)+1, min(x1+t1.w/2, x2+t2.w/2)-1; y = (y1+t1.d/2+y2-t2.d/2)/2
                if 2.4 <= f < 8 and b-a > 12 and a < x < b: x0 = min(max(a, x-6), b-12); i = int(np.argmin(abs(Y-y))); F.append((i, i+1, [near(x0+k, y, 1.75, R.PEG_CAP/2+1.55) for k in range(13)], (x0, y, x0+12, y, 1.9)))
            C = [(0, 0.0, ())]; F.sort(key=lambda f: f[1])                          # (end of the last foot, cost, feet)
            for i, j, h, seg in F:
                h = set().union(*h); k_ = 2*sum(math.dist(seg[:2], u[:2]) < 5 for u in tried) if h and not turn else 2*sum(math.dist((seg[1], seg[0]), u[:2]) < 5 for u in tried) if h else 0; c = min(((v+len(h)+k_+.01, fs) for e, v, fs in C if 0 <= i-e <= R.RIB_SPAN), default=None, key=lambda q_: q_[0])
                if c: C.append((j, c[0], c[1]+((seg, h),)))
            c = min(((v, fs) for e, v, fs in C if len(Y)-e <= R.RIB_SPAN), default=None, key=lambda q_: q_[0])
            if c: plan_at[x] = c
        row = [(R.WALL_T, 0.0, ())]
        for x in sorted(plan_at):
            c = min(((v+plan_at[x][0], xs+(x,)) for a, v, xs in row if a+9 <= x <= a+R.LID_RIB_PITCH), default=None, key=lambda q_: q_[0])
            if c: row.append((x, *c))
        c = min(((v, xs) for a, v, xs in row if end-a <= R.LID_RIB_PITCH), default=None, key=lambda q_: q_[0])
        if c and (best is None or c[0] < best[0]): best = c[0], [((s_[1], s_[0], s_[3], s_[2], s_[4]) if turn else s_) for x in c[1] for s_, h in plan_at[x][1]]
    return best and best[1]
def hints(p, r, q, e, seen):
    """What to make expensive, for which wire. Returns the wires to lay again. A complaint that comes back also moves the wires underneath."""
    out = []; stuck = [0]
    def again(k): seen[k] = seen.get(k, 0)+1; stuck[0] = max(stuck[0], seen[k]); return seen[k]
    def crowd(x, y, rad=9.0): out.extend(u for u in list(r.wires) if any(v[2] == "bend" and math.dist(v[:2], (x, y)) < rad for v in r.wires[u]))      # everything that uses a peg near here
    def spot(w, x, y, rad, c=25): dear(r, w, dline(r, x, y) < rad, c); out.append(w)
    def under(w, x, y, rad): [spot(u, x, y, rad+.4) for u in list(r.wires) if u != w and dwire(r, u, x, y) < rad]
    def gate(w, key):
        if w not in r.wires or not any(v[2] == "joint" and v[3] == key for v in r.wires[w]): return
        m, s = into(r, w, key)
        if m is None: return
        dear(r, w, m, 30); out.append(w)
        c = again(("gate", w, key))
        if c == 3: crowd(*s[1])
        if c > 1:
            for f in (.25, .5, .75, 1.0): under(w, s[0][0]+f*(s[1][0]-s[0][0]), s[0][1]+f*(s[1][1]-s[0][1]), .8)
    def leave(key, to):
        """The way out of pad `key` towards pad `to`: another peg after the gate."""
        for w, P in r.wires.items():
            J = [v[3] for v in P if v[2] == "joint"]
            if key not in J or to not in J: continue
            k = next(i for i, v in enumerate(P) if v[2] == "joint" and v[3] == key)
            if P[k+1][2] != "gate" or P[k+2][2] != "bend": continue
            G = [r.g_out[q] for q in r.g_out if q[0] == key and abs(r.gate[q][0]-P[k+1][0]) < .01][0]; dear(r, w, (r.A == G) & (r.own[r.B] == P[k+2][3]), 30); out.append(w)
    for w, k, d in r.hot: spot(w, *r.pose[k], 2.0)
    for b in r.bad:
        if b[0] == "wire on foreign joint": spot(b[1], *r.pose[b[2]], 1.6)
        else: spot(b[1], *r.site[b[2]], 1.2)
    if r.hot or r.bad: return list(dict.fromkeys(out))
    for w, k, h in getattr(q, "high", []): h > R.GATE_STRAIGHT and gate(w, k)
    for w, k, h in getattr(q, "block", []):
        P = r.wires[w]; i = next(i for i, v in enumerate(P) if v[2] == "joint" and v[3] == k); far = P[i][0]+(-R.NEEDLE_OFF if P[i-1][0] > P[i][0] else R.NEEDLE_OFF); under(w, far, P[i][1], 1.2)
        if dwire(r, w, far, P[i][1]) < 1.0 or again(("block", w, k)) > 1: dear(r, w, (r.B == r.B) & (dline(r, far, P[i][1]) < 1.4), 25); out.append(w)
    for w, (z, (x, y)) in zip(getattr(q, "over_w", []), getattr(q, "over", [])):
        spot(w, x, y, 1.5)
        c = again(("over", w, round(x/4), round(y/4)))
        if c > 1: under(w, x, y, 1.0)
        if c == 3: crowd(x, y)
    if not out:                                                # complaints of the twin
        for t in e:
            post = re.match(r"wires leave no room for the lid's post on (\S+)", t)
            if post: x, y = p.parts[post[1]][1:3]; [spot(w, x, y, 3.2) for w in list(r.wires) if dwire(r, w, x, y) < 3.4]; continue
            m = re.search(r"joint labelled (\S+) at local .*?wire (\S+)", t); n = re.match(r"wire_hit: needle laying (\S+) goes over", t); h = re.search(r"joint (\S+) made .* from wire (\S+) already|wire (\S+) laid .* from foreign joint (\S+)", t); d = re.search(r"no_dip: joint labelled (\S+) at", t); a = re.search(r"after leaving ([^\s,]+)", t); fin = re.search(r"finished wire (\S+) lies .*? in the gate at local \(([\d.]+),([\d.]+)\)", t)
            lean = re.search(r"hot_wire: joint labelled (\S+) at .*? the leaning iron touches wire (\S+)", t)
            if lean and lean[1] in r.pose and lean[2] in r.wires: x, y = r.pose[lean[1]]; [spot(lean[2], x, y-d_, 2.2) for d_ in (0, 1.8, 3.6)]
            elif h: w, k = (h[2], h[1]) if h[1] else (h[3], h[4]); w in r.wires and k in r.pose and spot(w, *r.pose[k], 2.0)
            elif n and n[1] in r.wires:
                for x, y, z in q.lift.get(n[1], [])[-3:]: spot(n[1], x, y, 1.2)
            elif a and d: leave(a[1], d[1])
            elif fin and fin[1] in r.wires:                        # a gate further back on the same wire: find it by its place
                for (k, side), g in r.gate.items():
                    if math.dist(g, (float(fin[2]), float(fin[3]))) < .3: gate(fin[1], k); leave(k, m[1])
            elif d: [gate(w, d[1]) for w in list(r.wires)]
            elif m and m[2].strip(":,") in r.wires: gate(m[2].strip(":,"), m[1])
        if not out:                                            # nothing more exact known: another way for every wire that is named
            for w in [w for w in r.wires if any(w in t for t in e)]:
                P = r.wires[w]; S = {v[3] for v in P if v[2] == "bend"}; dear(r, w, np.isin(r.own[r.B], list(S)), 12); out.append(w)
    return list(dict.fromkeys(out)) if stuck[0] < 5 else []              # the same complaint for the fifth time: a fresh layout is the better bet
def view(r):
    """A light copy with only the pegs in use: this is what gets planned, checked and handed on."""
    q = copy.copy(r); q.wires = dict(r.wires); q.high, q.block, q.over, q.over_w = [], [], [], []
    for k in HEAVY: q.__dict__.pop(k, None)
    q.tracks = {}; q.table = None
    return q.prune()
def mend(p, r, settle, tries=None):
    """Returns (router copy, faults)."""
    seen = {}; tried = []; ribs = 0; order = None; tries = TRIES if tries is None else tries; r.trace = []
    if r.failed and (r.dead or not (tries and unblock(r))): return view(r), [f"no path {j[0]}"+(f", not even on an empty tray: give {' '.join(j[2][:4])} more free deck" if j[0] == r.dead else "") for j in r.failed]
    for t in range(tries+1):
        q = view(r); e = [str(b) for b in r.bad]+[f"hot {h}" for h in r.hot]; foot = None
        if not e:
            if order and q.order_ok(order): q.order = list(order)
            q.table = r.__dict__.get("table"); q.job = tune(p, q, 24 if t == 0 else 10); r.table = q.table; order = list(q.order); e = faults(q)
            if not e:
                g = rib_gap(p, q)
                if g > R.RIB_SPAN: e = [f"lid rib would bridge {g} mm" if g < 999 else "no place for the lid ribs"]; foot = rib_feet(p, q, tried); ribs += 1; ribs == 5 and (foot := None)
                elif settle: e = settle(p, q)
        r.trace.append(e[0][:70] if e else "ok"); q.trace = r.trace
        if not e or t == tries: return q, e
        if foot:
            m = np.zeros(len(r.A), bool); near = set(); ws = set()
            tried += foot
            for x0, y0, x1, y1, rad in foot:
                for f in np.linspace(0, 1, max(2, int(math.dist((x0, y0), (x1, y1))/.6)+1)):
                    x, y = x0+f*(x1-x0), y0+f*(y1-y0); m |= dline(r, x, y) < rad; near |= {i for i, c in enumerate(r.site) if math.dist(c, (x, y)) < R.PEG_CAP/2+rad}; ws |= {w for w in r.wires if dwire(r, w, x, y) < rad}
            m |= np.isin(r.own[r.B], list(near)); dear(r, None, m, 60); ws = [w for w in r.wires if w in ws or any(v[2] == "bend" and v[3] in near for v in r.wires[w])]
        elif e[0].startswith(("lid rib", "no place")): return q, e
        else: ws = hints(p, r, q, e, seen)
        if not ws or not redo(r, ws):
            ws = ws and next(([w] for w in ws if redo(r, [w])), None)          # not all at once: one of them
            if not ws: return q, e
        r.finish()
