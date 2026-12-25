"""Wire router. Pegs may stand at many candidate places; only those that a wire touches are printed.
Wires cross freely and several can share a peg. A peg that is in use blocks the wires and needle paths that would run through it, and the other way round,
so wires are routed one after another; one that finds no path moves to the front and the lot is tried again.
Hard rules: never through a peg, a cell trough or within JOINT_HARD of a foreign joint; bends only round pegs, wall slots or own joints."""
import math
import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra as spd
from . import rules as R
LAST_PEG = 7.0                          # a wire on a peg this far before a gate is inside the slot even if it sits right under the peg's cap: .4+(2.69-.4)*7.5/(7.5+7) = 1.58
NEAR_PEG = 6.0                          # cost per mm for standing closer
SHARE = 4.0                             # mm of detour worth taking to keep off a peg that already carries a wire: a second wire sits higher
DEPTH = 40                              # how often a wire may be led round pegs of its own that stand in its way, before it counts as having no path (was 10)
K = 16                                  # tangent points per peg
RW = R.PEG_D/2+R.WIRE_D/2+.03           # wire centre radius round a peg
def dist(a, b): return math.hypot(a[0]-b[0], a[1]-b[1])
def seg_dist(p, a, b):
    vx, vy = b[0]-a[0], b[1]-a[1]; L = vx*vx+vy*vy; t = 0 if L == 0 else max(0, min(1, ((p[0]-a[0])*vx+(p[1]-a[1])*vy)/L))
    return math.hypot(a[0]+t*vx-p[0], a[1]+t*vy-p[1])
def order(start, pts):
    n = len(pts)
    if n > 11:
        o, left, c = [], set(range(n)), start
        while left: k = min(left, key=lambda k: dist(c, pts[k])); o.append(k); left.remove(k); c = pts[k]
        return o
    D = [[dist(a, b) for b in pts] for a in pts]; best = {(1 << i, i): (dist(start, pts[i]), None) for i in range(n)}
    for m in range(1, 1 << n):
        for j in range(n):
            if (m, j) in best:
                c = best[(m, j)][0]
                for k in range(n):
                    if not m >> k & 1:
                        q = (m | 1 << k, k); v = c+D[j][k]
                        if q not in best or v < best[q][0]: best[q] = (v, j)
    m = (1 << n)-1; j = min(range(n), key=lambda j: best[(m, j)][0]); out = []
    while j is not None: out.append(j); p = best[(m, j)][1]; m ^= 1 << j; j = p
    return out[::-1]
def site_ok(p):
    """Test for a peg position: clear of parts, pads, gates, walls and the leaning iron."""
    gt = [((x+d, y), lim) for (k, e), (x, y) in p.gates().items() for d, lim in ((0, R.PEG_D/2+R.GATE_HALF+.6), (2.0 if e == "R" else -2.0, R.NEEDLE_PEG+.05))]+[((p.pads[k].x+(-R.NEEDLE_OFF if e == 'R' else R.NEEDLE_OFF), y), R.NEEDLE_PEG+.05) for (k, e), (x, y) in p.gates().items()]; J = [q for q in p.pads.values() if q.net]
    def ok(x, y):
        if not (R.WALL_T+3 <= x < p.W-R.WALL_T-3.85 and R.WALL_T+3 <= y < p.D-R.WALL_T-3.05): return False
        if any(abs(x-px) <= t.w/2+R.PEG_D/2+.4 and abs(y-py) <= t.d/2+R.PEG_D/2+.4 for (t, px, py, a) in p.parts.values()): return False
        if any(dist((x, y), (q.x, q.y)) <= R.PEG_D/2+R.WELL_WIRE-.2 for q in p.pads.values()) or any(dist((x, y), g) <= lim for g, lim in gt): return False
        return not any(abs(x-q.x) < R.LEAN_X and -R.LEAN_Y < y-q.y <= 0 for q in J)
    return ok
def peg_sites(p, pitch=6.0):
    """Hex field of pegs over all the free deck."""
    out = []; j = 0; y = R.WALL_T+3.0; ok = site_ok(p)
    while y < p.D-R.WALL_T-3.05:
        x = R.WALL_T+3.0+(pitch/2 if j % 2 else 0)
        while x < p.W: out += [(round(x, 3), round(y, 3))] if ok(x, y) else []; x += pitch
        y += pitch*math.sqrt(3)/2; j += 1
    return out
def candidates(p):
    """The hex field, plus two places just outside every gate, where a peg helps a wire turn in."""
    out = peg_sites(p); ok = site_ok(p)
    for (k, e), (x, y) in p.gates().items():
        for dx, dy in ((LAST_PEG+.2, RW), (LAST_PEG+.2, -RW), (4.4, RW), (4.4, -RW)):
            q = (round(x+(dx if e == "R" else -dx), 3), round(y+dy, 3))
            if ok(*q) and not any(dist(q, c) < .8 for c in out): out.append(q)
    return out
class Router:
    def __init__(s, prod, pose=None, yoff=0.0, pegs=None, broken=()):
        s.p = prod; s.pose = pose or {k: (q.x, q.y) for k, q in prod.pads.items()}; s.yoff = yoff; s.site = list(pegs or candidates(prod)); s.wires = {}; s.near = []; s.mine = {}; s.extra = {}; s.dead = None      # mine: pegs each wire uses and pegs it keeps out; extra: added cost per line for one wire (or None = all), set by repair.py
        s.pk = list(prod.pads); s.slotx = prod.W-R.WALL_T/2
        s.posts = [(i, R.COMB_Y0+i*R.COMB_PITCH-yoff) for i in range(R.COMB_N)]; s.posts = [q for q in s.posts if R.WALL_T+R.KNIFE_END+.5 < q[1] < prod.D-R.WALL_T-R.KNIFE_END-.5]
        s.build()
    def build(s):
        """Directed graph of exact tangent lines. A peg is wrapped anticlockwise (+1) or clockwise (-1); lines touch and leave it along its tangent only.
        A gate is two nodes, one for wires going in to its pad and one for wires coming out, so no wire can hairpin inside a gate."""
        s.gate = {g: (s.pose[g[0]][0]+q[0]-s.p.pads[g[0]].x, q[1]) for g, q in s.p.gates().items()}
        C, r, kind = [], [], []                            # sites: pads, slots, gates in, gates out, pegs x 2 senses
        def add(q, rr, k): C.append(q); r.append(rr); kind.append(k); return len(C)-1
        s.i_pad = {k: add(s.pose[k], 0, 0) for k in s.pk}; s.i_slot = {i: add((s.slotx, y), 0, 1) for i, y in s.posts}
        s.g_in = {k: add(q, 0, 2) for k, q in s.gate.items()}; s.g_out = {k: add(q, 0, 3) for k, q in s.gate.items()}; np0 = len(C)
        for q in s.site: add(q, 1, 4); add(q, -1, 4)
        C, r, kind = np.array(C, float), np.array(r, float), np.array(kind); n = len(C); peg = np.where(kind == 4, (np.arange(n)-np0)//2, -1)
        free = np.array([s.p.pads[k].exits == "*" for k in s.pk]+[False]*(n-len(s.pk)))       # pads open to every side need no gate
        src = (kind == 1) | (kind == 3) | (kind == 4) | free; dst = (kind == 2) | (kind == 4) | free
        I, J = np.where(src[:, None] & dst[None]); D = C[J]-C[I]; L = np.hypot(D[:, 0], D[:, 1]); h = (r[J]-r[I])*RW
        m = (L > np.abs(h)+.05) & (L < 70) & ((peg[I] != peg[J]) | (peg[I] < 0)); I, J, D, L, h = I[m], J[m], D[m], L[m], h[m]
        th = np.arctan2(D[:, 1], D[:, 0])-np.arcsin(h/L); lx, ly = -np.sin(th), np.cos(th)
        PA = C[I]-(r[I]*RW)[:, None]*np.c_[lx, ly]; V = C[J]-(r[J]*RW)[:, None]*np.c_[lx, ly]-PA; ok = np.ones(len(I), bool)
        ok &= (kind[I] != 1) | (np.abs(V[:, 1]) <= 1.6*np.abs(V[:, 0]))
        yk = PA[:, 1]+V[:, 1]*(R.KNIFE_IN-R.WALL_T/2)/np.maximum(np.abs(V[:, 0]), 1e-6); ok &= (kind[I] != 1) | ((yk > R.WALL_T+R.KNIFE_END+.5) & (yk < s.p.D-R.WALL_T-R.KNIFE_END-.5))      # every tail must cross the cut line where the blade reaches
        for (k, e), g in s.g_in.items():
            sg = 1 if e == "R" else -1; q = s.g_out[(k, e)]; m = J == g; dx, dy = -V[m, 0]*sg, np.abs(V[m, 1]); ok[m] &= (dx > .4) & (dy <= R.GATE_SLOPE*dx)
            px = s.pose[k][0]; gx, gy = C[g]; far = px-sg*R.NEEDLE_OFF; fg = np.array([q[1] for (kk, _), q in s.gate.items() if kk.split(".")[0] != k.split(".")[0] and min(far-1.7, gx-.5) < q[0] < max(far+1.7, gx+.5)])
            ii = np.where(m)[0]; aim = gy+V[ii, 1]/np.where(abs(V[ii, 0]) < 1e-6, 1e-6, V[ii, 0])*(far-gx); bad = (aim <= R.WALL_T+1.3) | (aim >= s.p.D-R.WALL_T-1.3)      # the needle's own moves: over the gate to the aim point, then level with the pad
            if len(fg): bad |= ((np.minimum(aim, gy)[:, None]-2.4 < fg) & (fg < np.maximum(aim, gy)[:, None]+2.4)).any(1)
            ok[ii[bad]] = False
            m = I == q; dx, dy = V[m, 0]*sg, np.abs(V[m, 1]); ok[m] &= (dx > .4) & (dy <= 1.7*dx)
        def cut(): nonlocal I, J, PA, V, th, ok; I, J, PA, V, th = I[ok], J[ok], PA[ok], V[ok], th[ok]; ok = np.ones(len(I), bool)
        def sd(c): w = np.array(c)-PA; u = np.clip((w*V).sum(1)/np.maximum((V**2).sum(1), 1e-12), 0, 1); return np.hypot(*(w-u[:, None]*V).T)
        cut()
        for (t, x, y, a) in s.p.parts.values():
            if t.last:
                for f in np.linspace(0, 1, 60): ok &= ~((abs(PA[:, 0]+f*V[:, 0]-x) < t.w/2+.3) & (abs(PA[:, 1]+f*V[:, 1]-y) < t.d/2+.3))
        for k, g in s.g_in.items(): ok &= (sd(C[g]) >= R.GATE_HALF+.1) | (J == g) | (I == s.g_out[k])
        cut()
        P = np.array(s.site).reshape(-1, 2); s.C = np.zeros((len(I), len(P)), bool, order='F'); rows = np.arange(len(I))      # C[line, peg]: this line cannot be used while that peg stands
        def near_col(A0, A1, lim, out, rows_):
            """out[row, peg] |= the line A0-A1 passes nearer than lim to that peg. Looks only at lines whose bounding box is near enough."""
            D_ = A1-A0; q_ = np.maximum((D_**2).sum(1), 1e-9); x0, x1, y0, y1 = np.minimum(A0[:, 0], A1[:, 0])-lim, np.maximum(A0[:, 0], A1[:, 0])+lim, np.minimum(A0[:, 1], A1[:, 1])-lim, np.maximum(A0[:, 1], A1[:, 1])+lim
            for j, (px, py) in enumerate(P):
                z = np.flatnonzero((x0 <= px) & (x1 >= px) & (y0 <= py) & (y1 >= py)); wx, wy, dx_, dy_ = px-A0[z, 0], py-A0[z, 1], D_[z, 0], D_[z, 1]; u = np.clip((wx*dx_+wy*dy_)/q_[z], 0, 1); h_ = z[np.hypot(wx-u*dx_, wy-u*dy_) < lim]; out[rows_[h_] if rows_ is not None else h_, j] = True
        near_col(PA, PA+V, R.PEG_D/2+.2, s.C, None)
        for q in (I, J): m = peg[q] >= 0; s.C[rows[m], peg[q][m]] = False
        for (k, e), g in s.g_in.items():
            ii = np.where(J == g)[0]; sg = 1 if e == "R" else -1; gx, gy = C[g]; far = s.pose[k][0]-sg*R.NEEDLE_OFF
            if len(ii): sl = V[ii, 1]/V[ii, 0]; aim = gy+sl*(far-gx); e1 = np.c_[np.full(len(ii), far), aim]; near_col(np.c_[np.full(len(ii), gx+sg*2), gy+sl*sg*2], e1, R.NEEDLE_PEG, s.C, ii); near_col(e1, np.c_[np.full(len(ii), far), np.full(len(ii), gy)], R.NEEDLE_PEG, s.C, ii)
        m = peg[I] >= 0; ok &= ~(m & s.C[rows, np.maximum(peg[I], 0)]); s.C = np.asfortranarray(s.C[ok]); cut(); s.pp = np.hypot(*(P[:, None]-P[None]).transpose(2, 0, 1)) < 2*R.NEEDLE_PEG+.05; np.fill_diagonal(s.pp, False)
        # nodes: the point sites, then every contact point on every peg, joined round the peg in its own sense
        N = [C[:np0]]; own = [np.full(np0, -1)]; A, B = np.empty(len(I), int), np.empty(len(I), int); RA, RB = [], []; nn = np0; A[r[I] == 0] = I[r[I] == 0]; B[r[J] == 0] = J[r[J] == 0]
        for c in range(np0, n):
            ea, eb = np.where(I == c)[0], np.where(J == c)[0]; an = np.r_[th[ea], th[eb], 2*math.pi*np.arange(K)/K]; an[:len(ea)+len(eb)] -= r[c]*math.pi/2
            q = np.round(np.mod(an, 2*math.pi)*r[c], 4); uq, inv = np.unique(q, return_inverse=True); ang = uq*r[c]; id0 = nn; nn += len(uq)
            N.append(C[c]+RW*np.c_[np.cos(ang), np.sin(ang)]); own.append(np.full(len(uq), peg[c])); A[ea] = id0+inv[:len(ea)]; B[eb] = id0+inv[len(ea):len(ea)+len(eb)]
            RA.append(id0+np.arange(len(uq))); RB.append(id0+np.r_[np.arange(1, len(uq)), 0])
        for k, g in s.g_in.items(): RA.append([g, s.i_pad[k[0]]]); RB.append([s.i_pad[k[0]], s.g_out[k]])
        s.N = np.vstack(N); s.own = np.concatenate(own); s.own[list(s.g_in.values())+list(s.g_out.values())] = -3
        s.A, s.B = np.r_[A, np.concatenate(RA)].astype(int), np.r_[B, np.concatenate(RB)].astype(int); s.n = nn; s.nt = len(A); s.eid = {(int(a), int(b)): i for i, (a, b) in enumerate(zip(A, B))}; s.line = np.r_[np.ones(len(A)), np.zeros(len(s.B)-len(A))]
        PA, V = s.N[s.A], s.N[s.B]-s.N[s.A]; s.L = np.hypot(V[:, 0], V[:, 1]); s.pd = [(z, d[z]) for k in s.pk for d in [sd(s.pose[k])] for z in [np.flatnonzero(d < R.JOINT_KEEP)]]      # only the lines that come near the pad: a full table took gigabytes on a large tray
        gi = np.zeros(s.n, bool); gi[list(s.g_in.values())] = True; s.short = np.where(gi[s.B] & (s.line > 0) & (s.own[s.A] >= 0), NEAR_PEG*np.maximum(0, LAST_PEG-s.L), 0)
        s.ld = [np.unique(np.concatenate([np.flatnonzero(sd((s.pose[k][0]+(-R.NEEDLE_OFF if e == "R" else R.NEEDLE_OFF), s.pose[k][1])) < .9) for e in s.p.pads[k].exits if e in "LR"] or [np.zeros(0, int)])) for k in s.pk]      # lines that pass where the needle comes down beside each pad
        s.eo = np.lexsort((s.B, s.A)); s.eB = s.B[s.eo].astype(np.int32); s.eA = np.searchsorted(s.A[s.eo], np.arange(s.n+1)); s.fix = {}      # the edges once in row order, so a graph for one wire is only a mask
    def assign(s):
        s.jobs = []; rank = {"gnd": 0, "supply": 1, "bus": 2, "signal": 3}
        for n in sorted(s.p.nets, key=lambda n: (rank[s.p.nets[n].get("kind", "signal")], -len(s.p.nets[n]["pins"]))):
            pins = s.p.nets[n]["pins"]; strands = max(1, math.ceil(s.p.nets[n].get("amps", .1)/R.WIRE_MAX_A-1e-9))
            o = [pins[i] for i in order((s.p.W, s.p.D/2), [s.pose[k] for k in pins])]; m = R.MAX_JOINTS_PER_WIRE
            gs = [o] if len(o) <= m else []
            if not gs:
                i = 0
                while i < len(o)-1: gs.append(o[i:i+m]); i += m-1        # neighbours share one landing, so the net is whole without the comb
            for i, q in enumerate(gs*strands): s.jobs.append((f"{n}#{i}", n, q))
        if len(s.posts) < len(s.jobs): raise RuntimeError(f"{len(s.jobs)} wires but only {len(s.posts)} comb posts beside this tray")
        C = [[min(abs(y-s.pose[k][1])+.25*(s.p.W-s.pose[k][0]) for k in q) for i, y in s.posts] for _, _, q in s.jobs]
        a, b = linear_sum_assignment(C); s.post = {s.jobs[i][0]: s.posts[j] for i, j in zip(a, b)}
    def fixed_costs(s, net):
        """The part of the cost that depends only on the net, not on the wires laid so far."""
        if net in s.fix: return s.fix[net]
        c = s.L+1.2*s.line+1e-6+s.short; ok = np.ones(len(c), bool); node = np.ones(s.n, bool)
        for j, k in enumerate(s.pk):
            q = s.p.pads[k]
            if q.net: c[s.ld[j]] += 5
            if q.net == net: continue
            node[s.i_pad[k]] = False; z, d = s.pd[j]; ok[z[d < (R.JOINT_HARD if q.net else .7)]] = False
            if q.net: c[z] += (R.JOINT_KEEP-d)*8+2; c[z[d < R.HOT_CLEAR]] += 30
        for k, i in s.g_in.items():
            if s.p.pads[k[0]].net != net: node[i] = node[s.g_out[k]] = False
        s.fix[net] = c, ok & node[s.A] & node[s.B]; return s.fix[net]
    def unreachable(s):
        """Pads that no wire can enter even on an empty tray, and pads of longer nets that none can leave (one per net may be the end of its wire)."""
        out = []
        for n, q in s.p.nets.items():
            ok = s.fixed_costs(n)[1]; gi, go = np.bincount(s.B[ok], minlength=s.n), np.bincount(s.A[ok], minlength=s.n); end = []
            for k in q["pins"]:
                g = [x for x in s.g_in if x[0] == k]
                if g and not sum(gi[s.g_in[x]] for x in g): out.append(k)
                elif g and len(q["pins"]) > 1 and not sum(go[s.g_out[x]] for x in g): end.append(k)
            out += end[1:]
        return out
    def costs(s, net, wid=None):
        c, ok = s.fixed_costs(net); o = s.own[s.B[:s.nt]]; c = c.copy()
        for k in {None, wid} & set(s.extra): c += s.extra[k]
        c[:s.nt] += SHARE*(s.up[np.maximum(o, 0)] & (o >= 0))
        ban = s.ban | s.pp[s.up].any(0); node = ~np.where(s.own >= 0, ban[np.maximum(s.own, 0)], False); ok = ok & node[s.A] & node[s.B]; ok[:s.nt] &= ~s.C[:, s.up].any(1); return c, ok
    def stubbed(s, k):
        """Would a wire that ends on this pad leave its cut end where the needle must land for another pad?"""
        q = s.p.pads[k]
        for e in q.exits.replace("*", ""):
            x = q.x+(-R.NEEDLE_OFF if e == "R" else R.NEEDLE_OFF)
            for o in s.p.pads.values():
                if o.net and o.key != k and any(seg_dist((o.x+(-R.NEEDLE_OFF if f == "R" else R.NEEDLE_OFF), o.y), (q.x, q.y), (x, q.y)) < .9 for f in o.exits.replace("*", "")): return True
        return False
    def route(s, job, depth=0, no=()):
        """Try the short visiting orders and keep the cheapest that really routes."""
        wid, net, pins = job; c, ok = s.costs(net, wid)
        for k, i in no:
            if k == "e": ok[i] = False
            else: ok &= (s.own[s.A] != i) & (s.own[s.B] != i)
        pid, yp = s.post[wid]; n = len(pins); PI = [s.i_pad[k] for k in pins]; src = [s.i_slot[pid]]+PI
        z = np.flatnonzero(ok[s.eo]); ip = np.searchsorted(z, s.eA).astype(np.int32); w = c[s.eo[z]]; keep = w.copy(); G = csr_matrix((w, s.eB[z], ip), (s.n, s.n)); D, pr = np.zeros((n+1, n)), []                      # one shortest-path run from the slot and from each pad; other pads of the net are not walked through
        for a in PI: G.data[ip[a]:ip[a+1]] = np.inf
        for i, a in enumerate(src):
            G.data[ip[a]:ip[a+1]] = keep[ip[a]:ip[a+1]]; d, q = spd(G, indices=a, return_predecessors=True); D[i] = d[PI]; pr.append(q)
            if a in PI: G.data[ip[a]:ip[a+1]] = np.inf
        end = np.array([40.0 if s.stubbed(k) and s.p.nets[net].get("kind") in ("gnd", "supply") else 0.0 for k in pins]); T = {(1 << j, j): (D[0][j], None) for j in range(n) if np.isfinite(D[0][j])}
        for m in range(1, 1 << n):                                                                   # best visiting order, exactly
            for j in range(n):
                v = T.get((m, j))
                if v is None: continue
                for k in range(n):
                    if not m >> k & 1 and v[0]+D[j+1][k] < T.get((m | 1 << k, k), (np.inf,))[0]: T[(m | 1 << k, k)] = (v[0]+D[j+1][k], j)
        F = [(T[((1 << n)-1, j)][0]+end[j], j) for j in range(n) if ((1 << n)-1, j) in T]; best = None
        if F:
            j = min(F)[1]; m = (1 << n)-1; o = []
            while j is not None: o.append(j); j, m = T[(m, j)][1], m ^ 1 << j
            segs = []
            for i, j in zip([-1]+o[::-1], o[::-1]):
                q = [PI[j]]
                while q[-1] != src[i+1]: q.append(int(pr[i+1][q[-1]]))
                segs.append((pins[j], q[::-1]))
            best = (min(F)[0], segs)
        if best is None: return None
        N_ = [i for _, q in best[1] for i in q]; ed = [s.eid[q] for q in zip(N_, N_[1:]) if q in s.eid]; up = np.zeros(len(s.site), bool); up[[s.own[i] for i in N_ if s.own[i] >= 0]] = True
        bad = [e for e in ed if (s.C[e] & up).any()]; two = [i for i in np.where(up)[0] if (s.pp[i] & up).any()]
        if (bad or two) and depth < DEPTH:                    # this wire's own pegs stand in its way: forbid the worst and look again
            no = set(no); no |= {("e", e) for e in bad} if bad else {("p", two[-1])}; return s.route(job, depth+1, no)
        if bad or two: return None
        s.mine[wid] = up, s.C[ed].any(0) if ed else np.zeros(len(up), bool); s.up |= up; s.ban |= s.mine[wid][1]
        path = [(R.COMB_X-(R.TRAY_X1-s.p.W), yp, "post", wid), (s.slotx, yp, "slot", None)]
        for k, q in best[1]: path += [(*s.N[i], "gate" if s.own[i] == -3 else "bend", int(s.own[i])) for i in q[1:-1]]+[(*s.pose[k], "joint", k)]
        return path
    def run(s):
        s.assign(); s.failed = []; todo = list(s.jobs); hist = []; dead = False
        for tr in range(8):
            s.up, s.ban, s.wires, fail = np.zeros(len(s.site), bool), np.zeros(len(s.site), bool), {}, []
            for j in todo:
                alone = not s.wires; w = s.route(j)
                if w: s.wires[j[0]] = w
                else:
                    fail.append(j)
                    if alone: dead = True; s.dead = j[0]
            hist.append((len(fail), s.wires, fail, {w: s.mine[w] for w in s.wires}))
            if not fail or dead: break             # dead: a wire found no path even with nothing else laid, so another order cannot help
            todo = fail+[j for j in todo if j not in fail]
        _, s.wires, s.failed, s.mine = min(hist, key=lambda q: q[0]); return s.finish()
    def finish(s):
        """Everything that follows from the wire paths."""
        s.used = sorted({q[3] for w in s.wires.values() for q in w if q[2] == "bend"}); s.bad = s.audit(); s.sequence()
        rev = {(round(g[0], 3), round(g[1], 3)): k for k, g in s.gate.items()}; s.gates_used = sorted({rev[(round(q[0], 3), round(q[1], 3))] for w in s.wires.values() for q in w if q[2] == "gate"}); return s
    def prune(s):
        """Leave out every peg that no wire touches."""
        new = {i: n for n, i in enumerate(s.used)}; s.site = [s.site[i] for i in s.used]
        for w in s.wires: s.wires[w] = [(*q[:3], new[q[3]]) if q[2] == "bend" else q for q in s.wires[w]]
        s.used = list(range(len(s.used))); return s
    def sequence(s):
        """Wiring order. A wire that passes close to a foreign joint is safe if that joint is already soldered when the wire is laid,
        because the iron never comes back there. So lay it later. GND goes first anyway (it makes the diode check possible)."""
        J = {}
        for w, p in s.wires.items():
            for q in p:
                if q[2] == "joint": J.setdefault(q[3], []).append(w)
        s.haz = {}                                        # haz[(w,u)] = heat risk if w is laid before u
        for w, k, d in s.near:
            for u in J.get(k, []): s.haz[(w, u)] = s.haz.get((w, u), 0)+(R.JOINT_KEEP-d)+(20 if d < R.HOT_CLEAR else 0)
        pr = {"gnd": 0, "supply": 1, "bus": 2, "signal": 2}; o = [w for w, n, q in s.jobs if w in s.wires]
        cls = {w: pr[s.p.nets[n].get("kind", "signal")] for w, n, q in s.jobs}
        def cost(o):
            pos = {w: i for i, w in enumerate(o)}; return sum(h for (a, b), h in s.haz.items() if pos[a] < pos[b])+sum(50 for i in range(len(o)) for j in range(i) if cls[o[j]] > cls[o[i]] and cls[o[i]] == 0)
        c = cost(o); go = True
        while go:
            go = False
            for i in range(len(o)):
                for j in range(len(o)):
                    if i == j: continue
                    q = o[:i]+o[i+1:]; q.insert(j, o[i]); v = cost(q)
                    if v < c-1e-9: o, c, go = q, v, True
        s.order = o; pos = {w: i for i, w in enumerate(o)}
        s.hot = [(w, k, d) for w, k, d in s.near if d < R.HOT_CLEAR and any(pos[w] < pos[u] for u in J.get(k, []))]
    def order_ok(s, o):
        """No wire that passes within HOT_CLEAR of a joint may be there before that joint is soldered; GND first."""
        pos = {w: i for i, w in enumerate(o)}; k = [s.p.nets[w.split("#")[0]].get("kind") == "gnd" for w in o]
        return k == sorted(k, reverse=True) and not any(h >= 20 and pos[a] < pos[b] for (a, b), h in s.haz.items())
    def audit(s):
        bad = []; s.near = []
        K_ = list(s.p.pads); T_ = np.array([s.pose[k] for k in K_]+[s.site[i] for i in s.used], float).reshape(-1, 2)
        for w, p in s.wires.items():
            net = w.split("#")[0]; S = np.array([(*a[:2], *b[:2]) for a, b in zip(p[1:], p[2:])], float); V = S[:, 2:]-S[:, :2]; W_ = T_[:, None]-S[None, :, :2]; t = np.clip((W_*V).sum(2)/np.maximum((V**2).sum(1), 1e-12), 0, 1); D = np.hypot(*np.moveaxis(W_-t[..., None]*V, 2, 0)).min(1)
            bad += [("wire through peg", w, i) for i, d in zip(s.used, D[len(K_):]) if d < R.PEG_D/2]
            for k, d in zip(K_, D):
                if s.p.pads[k].net and s.p.pads[k].net != net:
                    if d < R.JOINT_HARD-.02: bad.append(("wire on foreign joint", w, k, round(float(d), 2)))
                    elif d < R.JOINT_KEEP: s.near.append((w, k, round(float(d), 2)))
        return bad
    def length(s, w): return sum(dist(a, b) for a, b in zip(s.wires[w], s.wires[w][1:]))
