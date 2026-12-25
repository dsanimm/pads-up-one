#!/usr/bin/env python3
"""Independent digital twin for Pads-Up assembly jobs, revision C. Design check only: no machine exists yet.
Usage: twin.py job.gcode product.json pegs.json [--json out.json] [--fault NAME|all|list] [--pose poses.json] [--scatter N]
Exit: 0 job proven / fault caught, 1 job disproved, 2 fault missed, 3 fault not applicable.
Only DATA is taken from padsup/ (parts.py, rules.py); every transform here is the twin's own. IDs in the job are never trusted.

PHYSICAL MODEL OF THE WIRE (quasi-static, simulated only, never measured)
 Plan view.  The wire is a taut, weightless, perfectly flexible string from the last frozen joint, round every peg, gate cheek and
   wall slot it was led about (radius r = feature radius + wire radius), to the needle mouth. Turn w (rad) at each contact is tracked, so it can unwind.
 Height.  Unroll the string: x = length along it, h(x) = height. Between contacts h is a straight line of slope s.
   Round a contact, tension T presses with T dw per angle dw, so friction can hold a change of slope of at most mu dw:
       wire sticks while |s_out - s_in| <= mu * dw ;  otherwise it slides until |s_out - s_in| = mu * dw
   (small slopes). Each contact is cut in nodes of 0.35 rad with their own dw, so new wrap is laid at the height it is laid, as a helix.
   The needle is the only thing that moves, so the nodes that slide are always the last ones, j..n, all in one direction e = +-1:
       s = (z_mouth - h[j-1] - e * sum_k mu dw_k (X - x_k)) / (X - x[j-1])   slope before node j;  s grows by e mu dw_k at each node k
   with j the largest index for which node j-1 stays put. That is exact for the small-slope problem; mu = 0 is a straight line from the anchor.
   Solved after every 0.15 mm of needle travel for mu = 0, MU/2 and MU at the same time. A check fails if ANY of the three fails.
 Ends.  A joint holds the wire at pad height + wire radius; the wall slot carries it at deck height; the free end is AT the mouth height.
 Gate.  Straight slot to +GATE_STRAIGHT, V to +GATE_H. Held = height at the gate <= +GATE_STRAIGHT when the needle has crossed the gate and
   sunk behind it (= starts its swing) and the wire lies in the slot. A wire above the top enters only if it comes down inside the V mouth.
 Laid wires keep the highest of the three heights, as a polyline. The mouth must pass at least OVER_WIRE above them (needle radius + wire wide).
 Wire on wire.  A new wire always lies on top of the older ones it crosses. Both are strings with the same tension, so where the model above puts the new one
   too low they meet in between, each weighted with 1/a + 1/b (a, b = lengths to its supports on both sides). The old wire keeps its stored height.
 Not modelled: bending stiffness and springback, sag, wires pushed sideways or down by later ones, peg bending, tension waves, wire play in the bore,
   slopes above about 0.5, the change of plan view when the wire sits in the V above the slot (up to 0.55 mm aside for a moment)."""
import argparse, bisect, copy, importlib.util, json, math, re, sys
from collections import OrderedDict
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
def _load(name):
    sp = importlib.util.spec_from_file_location("twin_data_" + name, ROOT / "padsup" / (name + ".py"))
    m = importlib.util.module_from_spec(sp); sys.modules[sp.name] = m; sp.loader.exec_module(m); return m
R = _load("rules"); LIB = _load("parts").LIB

# ---------- limits. A = twin assumption, not in the contract
DECK, WALL_TOP = R.DECK_Z, R.DECK_Z + R.WALL_ABOVE
STOW, PLATE_Z, PLATE = 12.0, 18.0, (-48, 52, -20, 50)
STOW_PICK = 16.0                                # contract item 20: the pick tool lifts further than the others
WR = R.WIRE_D / 2; R_CONTACT = R.PEG_D / 2 + WR  # wire centreline to peg centre when touching
MUS = (0.0, R.MU/2, R.MU); DELTA = 0.35         # frictions tried together; wrap per node, rad
CAP_LOW = R.DECK_Z + R.PEG_H - 0.4 - WR         # highest wire centre under a cap; caps are 0.4 thick
OVER_WIRE, GATE_AIR, CAP_AIR = 0.25, 0.10, 0.25 # least gaps: mouth over a laid wire, needle to gate, needle to cap
NEEDLE_R, IRON_R = R.NEEDLE_R, 1.0              # last one A: bevel tip radius
BARREL_R, BARREL_Z = 0.8, 6.0                   # the needle is 1.6 thick from 6 above its mouth (contract item 1)
PEG_TOP, LOW = DECK + R.PEG_H, R.IRON_BELOW     # LOW: deployed iron tip is this far below the needle mouth
GATE_R = (R.GATE_HALF - R.GATE_GAP/2)/2         # gate cheek modelled as a disc each side of the gap
STOW_R = {"iron": 2.75, "needle": 2.0}          # A
BIT_R = {"n08": (0.6, 2.0), "cup10": (5, 5), "cup20": (10, 10), "knife": (1, 4)}  # A: (deployed, stowed) radius
POST_HALF = 0.8                                 # A: solderable half width of a comb post
WIRE_ON_PAD, PAST_MIN, TIP_WIRE, MELT = 0.35, 2.0, 0.5, 0.75   # last two A
LEAN = math.tan(math.radians(35))
UPRIGHTS, UPRIGHT_DY = ((-80, -40), (270, 310)), 52.0          # A: upright front face 52 behind the tool line
JOINT_Z_TOL = 0.2                               # A: iron tip above or below the pad, taken up by its spring
COMB_BOX = (R.COMB_X - 8, R.COMB_X + 8, 58.5, 158.5, R.COMB_TOP)
COMB_MOUTH = 1.0                                # half width of the notch guide at a comb post
WALL_ZONE = 6.0                                 # A: a needle that has crossed the wall must sink within this distance from it
BLADE = 4.0; MAX_STUB = 10.0; EPS = 0.05; SAFE_BED = 28.0
AXES = {"X": (200, 2000), "Y": (150, 1000), "Z": (12, 150)}    # mm/s, mm/s2. Only Y accel is from the spec
AMBIENT, BED_TAU, TIP_T, TIP_TAU = 22.0, 720.0, 380.0, 90.0   # A: C and s
LID_OVER = R.LID_GAP + R.LID_T                  # the lid is a cap round the tray walls

DUR = OrderedDict([   # command: (seconds, why). All EST until coupons are run
 ("JOINT post", (6.0, "0.3 drop + 0.7 feed + 3.0 fixed dwell (no meter yet) + 0.5 lift + 1.5 freeze")),
 ("JOINT pad", (4.5, "0.3 drop + 0.5 feed + 1.7 enamel break + 0.5 wet + 0.3 lift + 1.2 freeze")),
 ("JOINT hole", (6.6, "0.3 drop + up to 4.5 contact (3 mm, then 6 mm of solder) + 0.3 lift + 1.5 freeze")),
 ("JOINT small", (4.0, "as pad, less copper to heat: 1.4 break, 1.0 freeze")),
 ("JOINT big", (6.5, "as pad, spring contact sinks heat: 3.0 break, 1.9 freeze")),
 ("COMB_CHECK", (2.0, "32-way matrix twice, one photo")), ("ALIGN", (0.0, "an offset, no motion")),
 ("VERIFY", (0.3, "mux settle + 10 averaged readings")),
 ("TUG", (1.2, "lock 0.2, 0.3 mm out and back, 0.5 recording")),
 ("WIRE_FEED", (0.4, "idler servo 0.2 + settle; plus length at 10 mm/s")),
 ("WIRE_FREE", (0.2, "servo stroke")), ("WIRE_LOCK", (0.2, "servo stroke")),
 ("WIRE_SNIP", (0.8, "blade servo out and back")),
 ("NEEDLE_SIDE", (0.4, "12 deg rock between stops")),
 ("TOOL_DOWN", (0.4, "9 g servo, 12 mm")), ("TOOL_UP", (0.3, "spring return")),
 ("TIP_CLEAN", (3.0, "two dabs in brass wool; plus travel out and back")),
 ("TABLE", (5.0, "28BYJ-48 at 15 rpm through 4:1 = 22 deg/s, 90 deg typical, backlash approach")),
 ("BIT", (8.0, "park, pull off, pick up, check; plus travel out and back")),
 ("VACUUM", (0.4, "valve + pressure settle")), ("ROTATE", (0.4, "90 deg typical")),
 ("LOOK", (1.5, "settle 0.5, exposure, vision on the host")),
 ("COMB_SHORTS", (0.6, "32 rows x 32 columns at 0.5 ms")),
 ("COMB_POWER", (1.0, "ramp and current check")),
 ("COMB_FLASH", (6.0, "reset, sync, erase, verify; plus image at 40 kB/s (460800 baud)")),
 ("SELFTEST", (2.0, "one i2c read or current step; Wi-Fi 6, press 4")),
 ("PRESS", (1.5, "press, dwell, release")),
 ("KNIFE_CUT", (4.0, "approach and retract; plus length at 10 mm/s")),
 ("LID_FREE", (8.0, "carriage A bumper out and back")),
 ("ATTENDED", (0.0, "person: not counted")),
 ("EJECT", (24.5, "22 mm drop, ram stroke, gate held 3 s")),
 ("COOL_BED", (0.0, "newton cooling, tau 12 min, ambient 22 C; listed apart")),
])
G4 = {"G4"}; IGNORE = {"M117", "M118", "M400", "G90", "G21", "M82", "M83", "M106", "M107", "RESPOND", "M140", "M190", "M204", "SET_VELOCITY_LIMIT"}

# ---------- parsing
class Cmd:
    __slots__ = ("line", "name", "a")
    def __init__(s, name, a=None, line=0): s.name, s.a, s.line = name, a or {}, line
    def f(s, k, d=None):
        try: return float(s.a[k])
        except (KeyError, ValueError): return d
    def __repr__(s): return s.name + "".join(f" {k}={v}" for k, v in s.a.items())

def parse(text):
    cmds, slots = [], {}
    for n, raw in enumerate(text.splitlines(), 1):
        m = re.match(r"\s*;\s*SLOT\s+(\d+)\s+(.*)", raw)
        if m:
            d = dict(t.split("=", 1) for t in m[2].split() if "=" in t)
            slots[int(m[1])] = dict(X=float(d["X"]), Z=float(d["Z"]), BIT=d.get("BIT", "n08"), REF=d.get("REF", ""), TYPE=d.get("TYPE", ""), ANGLE=float(d.get("ANGLE", 0)))
            continue
        t = raw.split(";")[0].split()
        if not t: continue
        name = t[0].upper(); name = {"G00": "G0", "G01": "G1"}.get(name, name)
        a = {}
        for w in t[1:]:
            if "=" in w: k, v = w.split("=", 1); a[k.upper()] = v
            elif re.fullmatch(r"[A-Za-z][-+.\d]+", w): a[w[0].upper()] = w[1:]
            elif a: k = next(reversed(a)); a[k] += " " + w      # value containing spaces
        cmds.append(Cmd(name, a, n))
    return cmds, slots

# ---------- geometry
def rot(p, deg): c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg)); return (p[0]*c - p[1]*s, p[0]*s + p[1]*c)
def norm(a): return (a + math.pi) % (2*math.pi) - math.pi
def seg_near(p, a, b):
    """distance, clamped t, nearest point"""
    dx, dy = b[0]-a[0], b[1]-a[1]; L = dx*dx + dy*dy
    t = 0.0 if L < 1e-12 else max(0.0, min(1.0, ((p[0]-a[0])*dx + (p[1]-a[1])*dy)/L))
    q = (a[0]+t*dx, a[1]+t*dy); return math.dist(p[:2], q), t, q
def seg_segment(a, b, c, d):
    (ax, ay), (bx, by), (cx, cy), (dx, dy) = a[:2], b[:2], c[:2], d[:2]
    if max(ax, bx)+1 < min(cx, dx) or max(cx, dx)+1 < min(ax, bx) or max(ay, by)+1 < min(cy, dy) or max(cy, dy)+1 < min(ay, by): return 9.0
    o = lambda px, py, qx, qy, rx, ry: (qx-px)*(ry-py)-(qy-py)*(rx-px)
    if o(ax, ay, bx, by, cx, cy)*o(ax, ay, bx, by, dx, dy) < 0 and o(cx, cy, dx, dy, ax, ay)*o(cx, cy, dx, dy, bx, by) < 0: return 0.0
    return min(seg_near(a, c, d)[0], seg_near(b, c, d)[0], seg_near(c, a, b)[0], seg_near(d, a, b)[0])
def poly_len(P): return sum(math.dist(a, b) for a, b in zip(P, P[1:]))
def poly_near(p, P): return min((seg_near(p, a, b)[0] for a, b in zip(P, P[1:])), default=math.dist(p, P[0]) if P else 1e9)
def line_box(a, b, box):
    """length of segment a-b inside box (x0,x1,y0,y1)"""
    t0, t1 = 0.0, 1.0
    for i in (0, 1):
        d, lo, hi = b[i]-a[i], box[2*i], box[2*i+1]
        if abs(d) < 1e-12:
            if not lo < a[i] < hi: return 0.0
        else:
            u, v = sorted(((lo-a[i])/d, (hi-a[i])/d)); t0, t1 = max(t0, u), min(t1, v)
    return max(0.0, t1-t0)*math.dist(a, b)

PEG, GATE, SLOT = 0, 1, 2
def guide(x, y, r, top, gap=0, kind=PEG, catch=0.0): return (x, y, r, top, gap, kind, catch)
def slide(X, H, B, mu, Xn, zn):
    """let the last nodes of one string slide until friction holds them (equation at the top of this file). Node 0 is fixed"""
    n = len(X)-1
    if n == 0: return
    D = (zn-H[n])/max(Xn-X[n], 1e-6) - (H[n]-H[n-1])/max(X[n]-X[n-1], 1e-6)
    if abs(D) <= mu*B[n]: return
    e = 1 if D > 0 else -1; C = 0.0; j = n
    while True:
        C += mu*B[j]*(Xn-X[j]); j -= 1; sl = (zn-H[j]-e*C)/max(Xn-X[j], 1e-6)
        if j == 0 or e*(sl-(H[j]-H[j-1])/max(X[j]-X[j-1], 1e-6)) <= mu*B[j]: break
    z, x = H[j], X[j]
    for k in range(j+1, n+1): z += sl*(X[k]-x); x = X[k]; H[k] = z; sl += e*mu*B[k]
class String:
    """Taut wire from the last frozen joint to the needle mouth, round the pegs it was led about, with its height for every friction in MUS.
    guide = (x, y, contact radius, top, gap, kind, catch): gap 0 for a peg, +-1 for a gate or slot cheek whose opening lies towards +-Y.
    side +1: peg on the left of the wire direction. Turn round each peg is tracked, so it can unwind again.
    c: contacts (guide, side, turn). X, B, H: flat list of nodes, node 0 = anchor or wall slot; cnt = nodes per contact, xin = where each contact starts"""
    def __init__(s, anchor, z, needle, pegs, wall_x, zn=None):
        s.a, s.za, s.n, s.zn, s.pegs, s.wall_x = tuple(anchor), z, tuple(needle), z if zn is None else zn, pegs, wall_x
        s.c = []; s.cnt = []; s.xin = []; s.X = [0.0]; s.B = [0.0]; s.H = [[z] for _ in MUS[1:]]; s.over = set(); s.events = []; s.lay(); s._refresh()
        s.low = min((g[3] for g in pegs), default=1e9); s.near = range(len(pegs)); s.pegged = False
        for i in {i for i, p in enumerate(pegs) if seg_near(p, s.a, s.n)[0] < p[2]-1e-6}:
            if pegs[i][5] == PEG: s.events.append(("peg_over", i))
            s.over.add(i)
    def _ends(s): return [(s.a, 0.0)] + [(s.pegs[i][:2], sd*s.pegs[i][2]) for i, sd, _ in s.c] + [(s.n, 0.0)]
    @staticmethod
    def _tan(e, f):
        (p, r), (q, u) = e, f; d = math.dist(p, q)
        th = math.atan2(q[1]-p[1], q[0]-p[0]) - math.asin(max(-1, min(1, (u-r)/d))) if d > 1e-9 else 0.0
        nx, ny = -math.sin(th), math.cos(th)
        return (p[0]-r*nx, p[1]-r*ny), (q[0]-u*nx, q[1]-u*ny), th
    def lay(s): E = s._ends(); s.t = [s._tan(E[k], E[k+1]) for k in range(len(E)-1)]
    def relay(s):   # only the needle moved
        if not s.c: s.lay(); return
        i, sd, _ = s.c[-1]; g = s.pegs[i]; s.t[-1] = s._tan((g[:2], sd*g[2]), (s.n, 0.0))
    def poly(s):
        P = [s.a]
        for k, (p, q, _) in enumerate(s.t):
            if k:   # arc round contact k-1
                c = s.pegs[s.c[k-1][0]]; r = c[2]
                a0 = math.atan2(P[-1][1]-c[1], P[-1][0]-c[0]); w = s.c[k-1][2]*s.c[k-1][1]; m = max(1, int(abs(w)/0.2))
                P += [(c[0]+r*math.cos(a0+w*j/m), c[1]+r*math.sin(a0+w*j/m)) for j in range(1, m)]
                P.append(p)
            P.append(q)
        return P
    # ---- height
    def _base(s):
        """node 0: the anchor, or the slotted right wall, which carries the wire at deck height"""
        x, z = 0.0, s.za
        if s.a[0] > s.wall_x:
            p, q, _ = s.t[0]
            if s.c and s.pegs[s.c[0][0]][5] == SLOT: x = math.dist(p, q)+abs(s.c[0][2])*s.pegs[s.c[0][0]][2]/2
            elif q[0] < s.wall_x: x = math.dist(p, q)*(p[0]-s.wall_x)/(p[0]-q[0])
            else: s.X[0] = 0.0; s.walled = False; [h.__setitem__(0, z) for h in s.H]; return
            z = DECK+WR
            if len(s.X) == 1: L = math.dist(s.a, s.n); z = max(z, s.za+(s.zn-s.za)*x/max(L, 1e-6))
            s.walled = True
        else: s.walled = False
        s.X[0] = x
        for h in s.H: h[0] = z
    def _exit(s): return s.xin[-1]+max(s.c[-1][2], 0.0)*s.pegs[s.c[-1][0]][2] if s.c else 0.0
    def _refresh(s):
        """after a contact came or went: lay out all nodes again, keeping the heights they had"""
        s._base(); X, B, H, cnt, xin = s.X[:1], [0.0], [h[:1] for h in s.H], [], []; cum, j = 0.0, 1; last = len(s.c)-1; Ln = math.dist(*s.t[-1][:2])
        for k, (i, sd, w) in enumerate(s.c):
            g = s.pegs[i]; cum += math.dist(*s.t[k][:2]); xin.append(cum); n = s.cnt[k]; w = max(w, 0.0)
            if g[5] == SLOT: cnt.append(0); cum += w*g[2]; continue
            m = int(w/DELTA)+1
            for e in range(m):
                x = max(cum+g[2]*e*DELTA, X[-1]+1e-4)
                for h, o in zip(H, s.H):
                    if e < n: h.append(o[j+e])
                    elif k == last: h.append(h[-1]+(s.zn-h[-1])*(x-X[-1])/max(cum+g[2]*w+Ln-X[-1], 1e-6))
                    else: h.append(h[-1])
                X.append(x); B.append(DELTA)
            B[-1] = w-(m-1)*DELTA; j += n; cnt.append(m); cum += w*g[2]
        s.X, s.B, s.H, s.cnt, s.xin = X, B, H, cnt, xin; s._end()
        if s.c: s.pegged = s.pegged or any(s.pegs[c[0]][5] == PEG for c in s.c)
    def _end(s): s.Xn = s._exit()+math.dist(*s.t[-1][:2])
    def _grow(s):
        """the needle went on round the last contact, or back"""
        i, sd, w = s.c[-1]; g = s.pegs[i]
        if g[5] == SLOT: return
        w = max(w, 0.0); m = int(w/DELTA)+1; n = s.cnt[-1]
        while n > m: s.X.pop(); s.B.pop(); [h.pop() for h in s.H]; n -= 1
        while n < m:
            x = s.xin[-1]+g[2]*n*DELTA; s.B[-1] = DELTA
            for h in s.H: h.append(h[-1]+(s.zn-h[-1])*(x-s.X[-1])/max(s.Xn-s.X[-1], 1e-6))
            s.X.append(x); s.B.append(0.0); n += 1
        s.cnt[-1] = m; s.B[-1] = w-(m-1)*DELTA
    def settle(s, Xn=None, zn=None):
        Xn = s.Xn if Xn is None else Xn; zn = s.zn if zn is None else zn
        for h, mu in zip(s.H, MUS[1:]): slide(s.X, h, s.B, mu, Xn, zn)
    def z0(s, x): h = s.H[0][0]; return h+(s.zn-h)*(x-s.X[0])/max(s.Xn-s.X[0], 1e-6)
    def _zspan(s, g, t, L):
        """highest of the heights at fraction t of the free span"""
        xe = s._exit(); x, Xn = xe+t*L, xe+L
        if g[5] == SLOT: return max(DECK+WR, s.za+(s.zn-s.za)*x/max(Xn, 1e-6))
        h = s.H[0][0]; z = h+(s.zn-h)*(x-s.X[0])/max(Xn-s.X[0], 1e-6)
        for H in s.H: z = max(z, H[-1]+(s.zn-H[-1])*(x-s.X[-1])/max(Xn-s.X[-1], 1e-6))
        return z
    def points(s):
        """the wire in space: [(x, y, (height for each friction))]"""
        def at(x):
            k = bisect.bisect_right(s.X, x)-1
            if k < 0: f = x/max(s.X[0], 1e-9); return tuple(s.za+(s.H[0][0]-s.za)*f for _ in MUS)
            x1 = s.X[k+1] if k+1 < len(s.X) else s.Xn; f = max(0.0, min(1.0, (x-s.X[k])/max(x1-s.X[k], 1e-9)))
            return (s.z0(x), *(h[k]+((h[k+1] if k+1 < len(h) else s.zn)-h[k])*f for h in s.H))
        out = [(*s.a, (s.za,)*len(MUS))]
        if s.walled and not (s.c and s.pegs[s.c[0][0]][5] == SLOT): p, q, _ = s.t[0]; f = (p[0]-s.wall_x)/(p[0]-q[0]); out.append((s.wall_x, p[1]+f*(q[1]-p[1]), at(s.X[0])))
        for k, (i, sd, w) in enumerate(s.c):
            g = s.pegs[i]; q = s.t[k][1]; a0 = math.atan2(q[1]-g[1], q[0]-g[0]); w = max(w, 0.0); n = max(1, s.cnt[k])
            for a in [e*DELTA for e in range(n)]+[w]: out.append((g[0]+g[2]*math.cos(a0+sd*a), g[1]+g[2]*math.sin(a0+sd*a), at(s.xin[k]+g[2]*a)))
        return out+[(*s.n, (s.zn,)*len(MUS))]
    def press(s, pt, z):
        """the iron has pushed the wire onto the pad at pt: that point is now the end of the string"""
        s.n, s.zn = tuple(pt), z; s.t[-1] = (s.t[-1][0], s.n, s.t[-1][2]); s._end(); s.settle(); return s.points()
    # ---- motion
    def move(s, n, z):
        d = math.dist(s.n, n); m = max(1, int(math.ceil(d/0.15)), int(math.ceil(abs(z-s.zn)/0.4))); a, z0 = s.n, s.zn; s.to = n; s._cand()
        for k in range(1, m+1): s._step((a[0]+(n[0]-a[0])*k/m, a[1]+(n[1]-a[1])*k/m), z0+(z-z0)*k/m)
    def _cand(s):
        p = s.t[-1][0]; x0, x1 = min(p[0], s.n[0], s.to[0])-2.2, max(p[0], s.n[0], s.to[0])+2.2; y0, y1 = min(p[1], s.n[1], s.to[1])-2.2, max(p[1], s.n[1], s.to[1])+2.2
        s.near = [i for i, c in enumerate(s.pegs) if x0 < c[0] < x1 and y0 < c[1] < y1 or i in s.over]
    def _turn(s, k, old):   # contact k: add change of direction between legs
        i, sd, w = s.c[k]; new = s.t[k+1][2]-s.t[k][2]; s.c[k] = (i, sd, w + sd*norm(new-old))
    def _step(s, n, z):
        old = s.t[-1]; s.n, s.zn = n, z; turn = s.t[-1][2]-s.t[-2][2] if s.c else 0.0
        s.relay()
        if s.c: s._turn(len(s.c)-1, turn)
        new = False
        while s.c and s.c[-1][2] < -1e-9:              # wire has swung off the last peg
            s.c.pop(); k = s.cnt.pop(); prev = [t[2]-u[2] for u, t in zip(s.t, s.t[1:])]; s.lay(); new = True
            if k: del s.X[-k:], s.B[-k:]; [h.__delitem__(slice(-k, None)) for h in s.H]
            if s.c: s._turn(len(s.c)-1, prev[len(s.c)-1])
        if new: s._refresh(); s._cand()
        for _ in range(8):                             # newly touched pegs
            p, q, _t = s.t[-1]; best = None; held = s.c[-1][0] if s.c else -1; L = math.dist(p, q)
            for i in s.near:
                c = s.pegs[i]
                if i == held: continue
                dd, t, _q = seg_near(c, p, q)
                if dd >= c[2]-1e-6: s.over.discard(i); continue
                if s._zspan(c, t, L) > (CAP_LOW if c[5] == PEG else c[3]): s.over.add(i); continue
                if i in s.over and not c[4]: s.events.append(("peg_over", i)); continue
                if i in s.over and seg_near((c[0], c[1]+c[4]*(R.GATE_GAP/2+GATE_R)), p, q)[0] > c[6]: continue   # sinks outside the V mouth: stays on top
                if best is None or dd < best[0]: best = (dd, i)
            if not best: break
            i = best[1]; c = s.pegs[i]; u = old[2]
            sd = 1 if math.cos(u)*(c[1]-old[0][1]) - math.sin(u)*(c[0]-old[0][0]) > 0 else -1
            if i in s.over: s.over.discard(i); s.events.append(("gate", i)); sd = 1 if -c[4]*math.cos(u) > 0 else -1   # funnelled into the gap from above
            prev = [t[2]-v[2] for v, t in zip(s.t, s.t[1:])]
            s.c.append((i, sd, 0.0)); s.cnt.append(0); s.lay(); k = len(s.c)-1
            s.c[k] = (i, sd, sd*norm(s.t[k+1][2]-s.t[k][2]))
            if k: s._turn(k-1, prev[k-1])
            s._refresh(); s._cand()
        if len(s.X) == 1: s._base()
        s._end()
        if s.c: s._grow()
        s.settle()
        if z > s.low: s._lift()
    def _lift(s):
        """pulled up against a cap, or out of the top of a gate"""
        j = 1
        for k, (i, *_w) in enumerate(s.c):
            g, n = s.pegs[i], s.cnt[k]
            if g[5] == SLOT: continue
            z = max(s.z0(s.X[j]), s.z0(s.X[j+n-1]), *(max(h[j:j+n]) for h in s.H))
            if g[5] == GATE and z > g[3]: s._leave(k); return   # lifted out of a gate: allowed on the way out, it is only a guide
            if g[5] == PEG and z > CAP_LOW:
                if z > PEG_TOP+0.05: s.events.append(("peg_slip", i))
                for h in s.H: h[j:j+n] = [min(v, CAP_LOW) for v in h[j:j+n]]
            j += n
    def _leave(s, k):
        j = 1+sum(s.cnt[:k]); n = s.cnt.pop(k); del s.X[j:j+n], s.B[j:j+n]; [h.__delitem__(slice(j, j+n)) for h in s.H]
        s.over.add(s.c.pop(k)[0]); s.lay()
        for m in (k-1, k):                             # neighbours: turns beside a gate are small
            if 0 <= m < len(s.c): i, sd, w = s.c[m]; t = sd*norm(s.t[m+1][2]-s.t[m][2]); s.c[m] = (i, sd, t+2*math.pi*round((w-t)/(2*math.pi)))
        s._refresh(); s._cand()
class UF(dict):
    def find(s, a):
        s.setdefault(a, a)
        while s[a] != a: s[a] = s[s[a]]; a = s[a]
        return a
    def join(s, a, b): s[s.find(a)] = s.find(b)

# ---------- the machine
class Twin:
    def __init__(s, cmds, slots, prod, pegs, pose=None):
        s.cmds, s.slots, s.prod = cmds, slots, prod; s.pose = {r: tuple(v[k] for k in ("dx", "dy", "dtheta")) if isinstance(v, dict) else tuple(v) for r, v in (pose or {}).items()}
        s.W, s.D, s.H = prod["size"]
        s.ox, s.oy = R.TRAY_X1 - s.W, 108.5 - s.D/2
        s.pegs = [(s.ox+p[0], s.oy+p[1]) for p in pegs.get("pegs", [])]
        s.pegs_in = pegs; s.trace_ang = []
        s.gate_top = DECK+R.GATE_H
        at = lambda k: [(s.ox+(g["x"] if isinstance(g, dict) else g[0]), s.oy+(g["y"] if isinstance(g, dict) else g[1])) for g in pegs.get(k, [])]
        s.gates, s.slots_at = at("gates"), at("slots"); s.mouths = [g.get("mouth") if isinstance(g, dict) else None for g in pegs.get("slots", [])]
        s.guides = [guide(*p, R_CONTACT, CAP_LOW+WR) for p in s.pegs]; d = R.GATE_GAP/2+GATE_R
        for x, y in s.gates: s.guides += [guide(x, y+k*d, GATE_R+WR, s.gate_top, -k, GATE, R.GATE_MOUTH) for k in (1, -1)]
        for (x, y), m in zip(s.slots_at, s.mouths): s.guides += [guide(x, y+k*d, GATE_R+WR, WALL_TOP, -k, SLOT, (m or R.GATE_GAP)/2) for k in (1, -1)]   # they hold the wire sideways like a tall gate
        rows = lambda P: np.array([(*p, *p) for p in P], float).reshape(-1, 4)
        s.peg_rows, s.gate_rows = rows(s.pegs), rows(s.gates); s.laid = np.zeros((256, 7)); s.n_laid = 0; s.passes = []; s.hits = {}; s.gate_z = []; s.joints_geo = []; s.wall_geo = []; s.snap = []; s.leg = []
        s.align = None; s.shift = (0.0, 0.0); s.look = {}; s.combed = False; s.lid_seen = False
        s.anvil = s.ox + pegs["anvil_x"] if pegs.get("anvil_x") is not None else None
        s.lid_h = pegs.get("lid_h") or s.H-R.LID_RIM_Z   # rim seats at LID_RIM_Z
        s.off_at = 0.0; s.by_macro = False
        s.fail, s.warn = OrderedDict(), OrderedDict()
        s.X, s.Y, s.Z, s.F = 430.0, 108.5, 40.0, 6000.0
        s.down = {"iron": False, "needle": False, "pick": False}
        s.side, s.tail, s.str, s.locked = "L", BLADE, None, True    # A: the last snip or WIRE_PRIME left its 4 mm tail
        s.bit, s.ang, s.held, s.slot = "n08", 0.0, None, None
        s.degs = {}; s.placed = OrderedDict(); s.lid = "bed"; s.heat = True; s.power = False; s.bed = 48.0
        s.wires = []; s.joints = []; s.tested = {}; s.looked = set(); s.pressed = set(); s.knife = None
        s.time = 0.0; s.cool = 0.0; s.tsum = {}; s.trace = []; s.places = []; s.selftests = []; s.verified = set(); s.tugged = set()
        s.begun = s.ended = s.cooled = s.ejected = s.lid_free = False; s.i = 0
        s.net_of = {p: n["name"] for n in prod["nets"] for p in n["pins"]}
        s.want = {r: (s.ox+p["at"][0], s.oy+p["at"][1], p.get("rot", 0), p["type"]) for r, p in prod["parts"].items()}
        t = R.WALL_T; x0, x1, y0, y1 = s.ox, s.ox+s.W, s.oy, s.oy+s.D
        s.walls = [("left wall", x0, x0+t, y0, y1, WALL_TOP), ("right wall", x1-t, x1, y0, y1, WALL_TOP),
                   ("front wall", x0, x1, y0, y0+t, WALL_TOP), ("back wall", x0, x1, y1-t, y1, WALL_TOP)]
    # reporting
    def _put(s, d, code, msg):
        e = d.setdefault((code, msg), dict(code=code, msg=msg, line=s.cmds[s.i].line if s.i < len(s.cmds) else 0, count=0)); e["count"] += 1
    low = property(lambda s: s.__dict__.setdefault("_low", []))
    def bad(s, code, msg): s._put(s.fail, code, msg)
    def note(s, code, msg): s._put(s.warn, code, msg)
    # tools
    def nxy(s, X=None, Y=None): return ((s.X if X is None else X) + R.TOOL_DX["needle_"+s.side], s.Y if Y is None else Y)
    def boxes(s):
        out = [("head plate", *PLATE, PLATE_Z, "plate")]
        for t in ("iron", "needle", "pick"):
            dn = s.down[t]; dx = R.TOOL_DX["needle_"+s.side if t == "needle" else t]
            r = BIT_R[s.bit][0 if dn else 1] if t == "pick" else ((IRON_R if t == "iron" else NEEDLE_R) if dn else STOW_R[t])
            if t == "needle" and dn: out.append(("needle barrel", dx-BARREL_R, dx+BARREL_R, -BARREL_R, BARREL_R, BARREL_Z, "tip"))
            out.append((("" if dn else "stowed ")+t, dx-r, dx+r, -r, r, (0 if dn else STOW_PICK if t == "pick" else STOW)-(LOW if t == "iron" else 0), "tip" if dn else "stow"))
        if s.held:
            h = s.held; dx = R.TOOL_DX["pick"]; x0, x1, y0, y1 = h["box"]
            out.append(("held "+h["name"], dx+x0, dx+x1, y0, y1, (0 if s.down["pick"] else STOW_PICK)-h["h"], "load"))
        return out
    def obstacles(s):
        O = list(s.walls) + [("comb", *COMB_BOX), ("tray deck", s.ox, s.ox+s.W, s.oy, s.oy+s.D, DECK)]
        for r, p in s.placed.items(): O.append((r, *p["box"], DECK+p["part"].proud))
        if s.lid == "bed": O.append(("lid on bed", R.LID_X0, R.LID_X0+s.W+2*LID_OVER, s.oy-LID_OVER, s.oy+s.D+LID_OVER, s.lid_h))
        if s.lid == "on": O.append(("closed lid", s.ox-LID_OVER, s.ox+s.W+LID_OVER, s.oy-LID_OVER, s.oy+s.D+LID_OVER, s.H))
        return O
    def sweep(s, p, q):
        """moving boxes against standing columns, exact for straight moves. A column reaches from the bed to its top."""
        flat = math.dist(p[:2], q[:2]) < 1e-6
        obs = s.obstacles()
        for tn, tx0, tx1, ty0, ty1, tz, kind in s.boxes():
            for ob in obs:
                on, ox0, ox1, oy0, oy1, top = ob
                if on == "comb" and tn in ("needle", "needle barrel") and min(p[2], q[2]) < -EPS and all(1.0 < s.nxy(u[0])[0]-R.COMB_X < 4.0 for u in (p, q)): continue     # item 19: down in the notch between post and rail; its depth is checked by 'below bed level'
                if kind in ("tip", "load"):
                    if on == "tray deck" and kind == "tip": top -= 0.3
                    if on in s.placed and tn in ("needle", "needle barrel", "iron"):  # pads lie at the pad plane; only the body between them is proud
                        ox0, ox1, oy0, oy1 = s.placed[on]["core"]
                    if on in s.placed and tn == "pick": top -= 1.0       # sprung cup / press travel
                    if tn == "pick" and on == "closed lid": top -= 1.0
                    if kind == "load":
                        if s.at_target(p) and s.at_target(q) and (on == "tray deck" or s.held["name"] == "lid"): continue
                t0, t1 = 0.0, 1.0
                for a, d, lo, hi in ((p[0], q[0]-p[0], ox0-tx1, ox1-tx0), (p[1], q[1]-p[1], oy0-ty1, oy1-ty0), (p[2], q[2]-p[2], -1e9, top-tz-EPS)):
                    if abs(d) < 1e-9:
                        if not lo+1e-6 < a < hi-1e-6: t1 = -1; break
                    else: u, v = sorted(((lo-a)/d, (hi-a)/d)); t0, t1 = max(t0, u), min(t1, v)
                if t1-t0 <= 1e-9: continue
                pen = top - tz - min(p[2]+(q[2]-p[2])*t0, p[2]+(q[2]-p[2])*t1)
                if tn == "iron" and on in s.placed and pen <= 1.0+EPS: continue    # bevel beside a slightly proud body
                s.bad("collision", f"{tn} hits {on}")
            if kind == "load":
                for u in UPRIGHTS:
                    if ty1 > UPRIGHT_DY and min(p[0], q[0])+tx0 < u[1] and max(p[0], q[0])+tx1 > u[0]: s.bad("collision", f"{tn} hits upright")
        s.needle_sweep((*s.nxy(p[0], p[1]), p[2]), (*s.nxy(q[0], q[1]), q[2]))
        lo = min(p[2], q[2])-(LOW if s.down["iron"] else 0)
        dip = lo >= R.COMB_TOP+R.NOTCH_DIP-EPS and s.down["needle"] and not s.down["iron"] and all(1.0 < s.nxy(u[0])[0]-R.COMB_X < 4.0 for u in (p, q) if u[2] < -EPS)    # contract item 19: between the post and its right rail
        if lo < -EPS and not dip: s.bad("collision", "tool below bed level")
    # ---------- needle against things it must not rub, and the height of laid wires
    @staticmethod
    def seg_segs(a, b, S):
        """plan distance from segment a-b to each row (x0, y0, x1, y1, ...) of S"""
        p, d = np.array(a[:2]), np.array(b[:2])-np.array(a[:2]); q = S[:, :2]; e = S[:, 2:4]-q
        def pt(P, A, D): L = (D*D).sum(-1); t = np.clip(((P-A)*D).sum(-1)/np.maximum(L, 1e-12), 0, 1); v = P-A-t[..., None]*D; return np.hypot(v[..., 0], v[..., 1])
        D1, D2 = np.broadcast_to(d, e.shape), np.broadcast_to(p, q.shape)
        r = np.minimum(np.minimum(pt(q, D2, D1), pt(q+e, D2, D1)), np.minimum(pt(D2, q, e), pt(D2+d, q, e)))
        x = d[0]*e[:, 1]-d[1]*e[:, 0]; w = q-p; ok = np.abs(x) > 1e-12; x = np.where(ok, x, 1.0)
        t, u = (w[:, 0]*e[:, 1]-w[:, 1]*e[:, 0])/x, (w[:, 0]*d[1]-w[:, 1]*d[0])/x
        return np.where(ok & (t >= 0) & (t <= 1) & (u >= 0) & (u <= 1), 0.0, r)
    def needle_sweep(s, p, q, how=""):
        """p, q = (x, y, z) of the mouth. The barrel is a cylinder of radius NEEDLE_R from the mouth up"""
        if not s.down["needle"] or min(p[2], q[2]) >= PEG_TOP+1: return
        def under(top):                                # part of the move with the mouth below top
            a, b = (p, q) if p[2] <= q[2] else (q, p)
            if a[2] >= top-1e-6: return None
            if b[2] > top: f = (top-a[2])/(b[2]-a[2]); b = tuple(u+(v-u)*f for u, v in zip(a, b))
            return a, b
        m = under(PEG_TOP)
        if m and len(s.peg_rows):
            d = s.seg_segs(*m, s.peg_rows); k = int(d.argmin())
            if d[k] < R.PEG_CAP/2+NEEDLE_R+CAP_AIR-1e-6: s.bad("peg_cap", f"needle{how} passes {d[k]-R.PEG_CAP/2-NEEDLE_R:.2f} from the cap of the peg at local {s.loc(s.pegs[k])}, needs {CAP_AIR}")
        m = under(s.gate_top)
        if m and s.gates:
            for k in np.flatnonzero(s.seg_segs(*m, s.gate_rows) < NEEDLE_R+GATE_AIR+math.hypot(R.GATE_T/2, R.GATE_HALF)):
                g = s.gates[k]; bx = (g[0]-R.GATE_T/2, g[0]+R.GATE_T/2, g[1]-R.GATE_HALF, g[1]+R.GATE_HALF)
                gap = lambda P: math.hypot(max(bx[0]-P[0], P[0]-bx[1], 0), max(bx[2]-P[1], P[1]-bx[3], 0))
                d = 0.0 if line_box(*m, bx) > 0 else min(gap(m[0]), gap(m[1]), *(seg_near(c, *m)[0] for c in ((bx[0], bx[2]), (bx[0], bx[3]), (bx[1], bx[2]), (bx[1], bx[3]))))
                if d < NEEDLE_R+GATE_AIR-1e-6: s.bad("gate_hit", f"needle{how} passes {d-NEEDLE_R:.2f} from the gate at local {s.loc(g)} below its top, needs {GATE_AIR}")
        reach = NEEDLE_R+WR; rows = s.laid[:s.n_laid]
        if s.str and any(seg_segment(p, q, a, b) < reach for a, b, _ in s.str.t[:-1]):      # its own wire, up to the last thing it touches
            P = s.str.points()[:-1]; own = np.array([(*a[:2], *b[:2], max(a[2]), max(b[2]), len(s.wires)-1) for a, b in zip(P, P[1:])]).reshape(-1, 7); rows = np.vstack((rows, own))
        if not len(rows): return
        n = max(1, int(math.ceil(math.dist(p[:2], q[:2])/0.1)))
        for k in np.flatnonzero(s.seg_segs(p, q, rows) < reach):
            w = rows[k]; best = 9e9
            for i in range(n+1):
                f = i/n; c = tuple(u+(v-u)*f for u, v in zip(p, q)); d, t, _ = seg_near(c, w[:2], w[2:4])
                if d < reach:
                    z = c[2] if math.dist(p[:2], q[:2]) > 1e-9 else min(p[2], q[2]); L = math.hypot(w[2]-w[0], w[3]-w[1]); u = math.sqrt(reach*reach-d*d)/L if L > 1e-9 else 0
                    h = z-max(w[4]+(w[5]-w[4])*v for v in (max(0.0, t-u), min(1.0, t+u)))     # highest wire under the barrel
                    if h < best: best, zm = h, z
            if best > 9e8: continue
            s.passes.append((s.i, float(best), float(zm-best), int(w[6]), len(s.wires)-1))
            if best < OVER_WIRE-1e-6:
                if s.str: s.low.append((s.wires[-1]["name"], *(lambda u: (round(float(u[0]-s.ox), 2), round(float(u[1]-s.oy), 2)))(s.near_pt(p, q, w)), round(float(zm-best-DECK), 2)))      # where, and how high the wire below stands: lets the planner lift the needle and ask again
                k = (s.wires[-1]["name"] if s.str else "none", s.wires[int(w[6])]["name"]); h = s.hits.get(k, (9, 0, 0, 0))
                s.hits[k] = (best, s.loc(s.near_pt(p, q, w))+how, s.i, h[3]+1) if best < h[0] else (*h[:3], h[3]+1)
    @staticmethod
    def near_pt(p, q, w): return min((seg_near((p[0]+(q[0]-p[0])*i/20, p[1]+(q[1]-p[1])*i/20), w[:2], w[2:4]) for i in range(21)), key=lambda v: v[0])[2]
    def lay_down(s, P):
        """store a finished stretch of wire with its worst height"""
        new = [(*a[:2], *b[:2], max(a[2]), max(b[2]), len(s.wires)-1) for a, b in zip(P, P[1:]) if math.dist(a[:2], b[:2]) > 1e-6]
        while s.n_laid+len(new) > len(s.laid): s.laid = np.vstack((s.laid, np.zeros_like(s.laid)))
        s.laid[s.n_laid:s.n_laid+len(new)] = np.array(new).reshape(-1, 7); s.n_laid += len(new)
        s.wires[-1].setdefault("xyz", []).extend((a[0], a[1], max(a[2])) for a in P)
    def rest_on(s, P, rigid=False):
        """P = wire in space just pulled tight. Where it crosses an older wire lower than that wire lies, lift it onto it. rigid: the old wire does not give way"""
        if not s.n_laid: return P
        S = s.laid[:s.n_laid]; out = [P[0]]; todo = list(zip(P, P[1:]))[::-1]; n = 0
        while todo:
            a, b = todo.pop(); ex, ey = b[0]-a[0], b[1]-a[1]; L = math.hypot(ex, ey)
            if L > 0.6 and n < 400:
                fx, fy = S[:, 2]-S[:, 0], S[:, 3]-S[:, 1]; D = ex*fy-ey*fx; ok = np.abs(D) > 1e-9; D = np.where(ok, D, 1.0); ux, uy = S[:, 0]-a[0], S[:, 1]-a[1]
                f, g = (ux*fy-uy*fx)/D, (ux*ey-uy*ex)/D; k = np.flatnonzero(ok & (f*L > 0.3) & ((1-f)*L > 0.3) & (g >= 0) & (g <= 1))
                if len(k):
                    f, g = f[k], g[k]; zo = S[k, 4]+(S[k, 5]-S[k, 4])*g+R.WIRE_D; low = zo-np.max([u+(v-u)*f for u, v in zip(a[2], b[2])], axis=0); m = int(low.argmax())
                    if low[m] > 1e-3:
                        f, g, zo = float(f[m]), float(g[m]), float(zo[m]); l = math.hypot(*(S[k[m], 2:4]-S[k[m], :2])); ko = 1/max(g*l, .05)+1/max((1-g)*l, .05); kn = 1/(f*L)+1/((1-f)*L)
                        z = tuple(max(h, zo if rigid else (kn*h+ko*zo)/(kn+ko)) for h in (u+(v-u)*f for u, v in zip(a[2], b[2]))); c = (a[0]+ex*f, a[1]+ey*f, z); n += 1; todo += [(c, b), (a, c)]; continue
            out.append(b)
        return out
    @staticmethod
    def cross(P, x, y, half):
        """where the wire P passes the plane of a gate or slot: [(y, heights)] within half of y"""
        out = []
        for a, b in zip(P, P[1:]):
            if (a[0]-x)*(b[0]-x) <= 0 and a[0] != b[0]:
                f = (x-a[0])/(b[0]-a[0]); v = a[1]+f*(b[1]-a[1])
                if abs(v-y) <= half: out.append((v, tuple(u+(w-u)*f for u, w in zip(a[2], b[2]))))
        return out
    def held_by_gate(s, hit, pad, at):
        """contract items 4 to 6, checked at the joint with the state the wire had when the needle had crossed the gate and sunk for the first time"""
        r, n = hit.split(".", 1); P = s.placed.get(r); part = P["part"] if P else LIB[s.want[r][3]]
        w = next(v for v in part.pads if v[0] == n)
        if w[5] == "*": return
        x, y, a, _ = s.want[r]; c = rot((w[1], w[2]), a); px, py = x+c[0], y+c[1]      # gates are printed at the nominal pad
        Q = s.str.poly(); sg = 1 if Q[-2][0] > pad[0] else -1; J = s.joints_geo
        g = min((g for g in s.gates if abs(g[1]-py) < 0.3 and 3.0 < (g[0]-px)*sg < 8.0), key=lambda g: abs(g[0]-px), default=None)
        if not g: s.bad("no_gate", f"{at}: no gate printed on the side this wire arrives from"); return
        over = max((k for k, q in enumerate(s.leg) if (q[0]-g[0])*sg > 0), default=-1); snap = next((v for v in s.snap if v[0] > over and v[3]), None)     # first time it sank behind the gate
        if not snap: s.bad("gate_high", f"{at}: the needle did not sink behind the gate before this joint"); return
        early = s.align and s.align[3] < s.leg[snap[0]][3]
        while snap[0]+1 < len(s.leg) and math.dist(s.leg[snap[0]+1][:2], s.leg[snap[0]][:2]) < 1e-6: snap = s.snap[snap[0]+1]      # end of the sink = start of the swing
        nm = f"{at}: wire {s.wires[-1]['name']}"; pts = s.rest_on(snap[2]); X = s.cross(pts, *g, R.GATE_HALF); lift = max((max(z) for v in s.snap[snap[0]+1:] for _, z in s.cross(v[2], *g, R.GATE_HALF)), default=0)
        if not X: s.bad("gate_miss", nm+f" does not pass over its gate at local {s.loc(g)} when the needle sinks"); return
        v, z = min(X, key=lambda e: abs(e[0]-g[1])); k = max(range(len(MUS)), key=lambda k: z[k]); s.gate_z.append((hit, *(round(u-DECK, 3) for u in z)))
        if z[k] > s.gate_top: s.bad("gate_high", nm+f" is +{z[k]-DECK:.2f} high at its gate when the needle starts to swing: over the gate top (friction {MUS[k]:.2f})")
        elif z[k] > DECK+R.GATE_STRAIGHT+1e-6: s.bad("gate_high", nm+f" is +{z[k]-DECK:.2f} high at its gate when the needle starts to swing, limit +{R.GATE_STRAIGHT} (friction {MUS[k]:.2f})")
        elif lift > DECK+R.GATE_STRAIGHT+1e-6: s.bad("gate_high", nm+f" is pulled up to +{lift-DECK:.2f} at its gate while the needle swings, limit +{R.GATE_STRAIGHT}")
        elif max(max(q[1]) for q in s.cross(s.rest_on(snap[2], True), *g, R.GATE_HALF)) > DECK+R.GATE_STRAIGHT+1e-6: s.note("gate_near", nm+f" would be too high at its gate if the older wire under it did not give way at all")
        if abs(v-g[1]) > R.GATE_GAP/2+0.01: s.bad("gate_miss", nm+f" lies {abs(v-g[1]):.2f} beside the middle of its slot at local {s.loc(g)}")
        if early: s.note("align_early", f"{at}: ALIGN stands before the needle sank behind the gate; the contract puts it just before the swing")
        out = [(q[0]-g[0])*sg for q in s.leg]; low = [q for q, o in zip(s.leg, out) if 0.9 < o < 4.5 and abs(q[1]-g[1]) < 1.0+0.75*o]
        src = s.gate_source(pts, g, sg)
        if s.str.pegged and (src[0]-g[0])*sg > 2.2:    # contract item 4. Excused where the last peg stands too near, or a wire, gate, joint or part is in the way
            b = min(low, key=lambda q: q[2], default=None)
            if b is None: s.bad("no_dip", f"{at}: the needle does not come in along the line of its gate")
            elif b[2] > DECK+R.NEEDLE_Z+0.15 and not s.in_the_way((g[0]+2.0*sg, g[1]), g) and not s.in_the_way(b, g): s.bad("no_dip", f"{at}: no dip to +{R.NEEDLE_Z} outside the gate, lowest +{b[2]-DECK:.2f}")
        J.append(dict(hit=hit, ref=r, gate=g, src=src, sink=snap[1], end=s.nxy(), pad=(px, py, w[3]/2, w[4]/2), first=len(s.wires[-1]["joints"]) == 1, wire=len(s.wires)-1,
            needs=s.str.pegged and (src[0]-g[0])*sg > 2.2, dip=[q[3] for q in low], dipped=bool(low) and min(q[2] for q in low) <= DECK+R.NEEDLE_Z+0.15, pegged=s.str.pegged, leg0=next((q[3] for q in s.leg if q[2] < DECK+R.NEEDLE_HI-0.05 and q[2] > DECK+0.5), s.i)))
    def gates_low(s, P, at):
        """contract item 6 for every gate the finished stretch lies in, also the one it left its last pad by"""
        for g in s.gates:
            for v, z in s.cross(P, *g, R.GATE_GAP/2+0.02):
                if DECK+R.GATE_STRAIGHT+1e-6 < max(z): s.bad("gate_high", f"{at}: finished wire {s.wires[-1]['name']} lies +{max(z)-DECK:.2f} high in the gate at local {s.loc(g)}, limit +{R.GATE_STRAIGHT}")
    def exit_dip(s, P, at):
        """contract item 4, second half: after leaving a pad through a gate the mouth dips again outside it. Same excuses as in front of a gate"""
        J = s.joints[-1] if s.joints else None
        if not J or not J["hit"] or J["hit"].startswith("post"): return
        x, y = J["pt"]; c = [g for g in s.gates if 3.0 < abs(g[0]-x) < 8.0 and abs(g[1]-y) < 1.0 and s.cross(P, *g, R.GATE_GAP/2+0.02)]
        for g in sorted(c, key=lambda g: abs(g[0]-x))[:1]:
            sg = 1 if g[0] > x else -1; low = [q for q in s.leg if 0.9 < (q[0]-g[0])*sg < 4.5 and abs(q[1]-g[1]) < 1.0+0.75*(q[0]-g[0])*sg]; b = min(low, key=lambda q: q[2], default=None); p = (g[0]+2.0*sg, g[1])
            if (b is None or b[2] > DECK+R.NEEDLE_Z+0.15) and not s.in_the_way(p, g) and not (b and s.in_the_way(b, g)): s.bad("no_dip", f"{at}: no dip to +{R.NEEDLE_Z} outside the gate at local {s.loc(g)} after leaving {J['hit']}")
    def in_the_way(s, p, g):
        """something a careful planner would not lower the mouth onto"""
        if s.n_laid and s.seg_segs(p, p, s.laid[:s.n_laid]).min() < R.WIRE_NEAR+0.3: return True
        if any(q is not g and abs(q[0]-p[0]) < 1.4 and abs(q[1]-p[1]) < R.GATE_HALF+0.75 for q in s.gates): return True
        if any(j["hit"] and math.dist(j["xy"], p[:2]) < 1.6 for j in s.joints): return True
        return any(P["part"].proud > 0 and P["core"][0]-1 < p[0] < P["core"][1]+1 and P["core"][2]-1 < p[1] < P["core"][3]+1 for P in s.placed.values())
    @staticmethod
    def gate_source(pts, g, sg):
        """last point outside the gate that the wire leaves in a straight line"""
        o = [q for q in pts if (q[0]-g[0])*sg > R.GATE_T]; return (o[-1] if o else pts[0])[:2]
    def on_teeth(s, P, at):
        if s.gates:
            for a, b in zip(P, P[1:]):
                for g in s.gates:
                    if (a[0]-g[0])*(b[0]-g[0]) <= 0 and a[0] != b[0]:
                        v = a[1]+(g[0]-a[0])/(b[0]-a[0])*(b[1]-a[1])-g[1]
                        if R.GATE_GAP/2+0.02 < abs(v) < R.GATE_HALF and not any(q is not g and abs(q[0]-g[0]) < R.GATE_T and abs(v+g[1]-q[1]) <= R.GATE_GAP/2+0.02 for q in s.gates): s.bad("on_gate", f"{at}: wire {s.wires[-1]['name']} lies across a tooth of the gate at local {s.loc(g)}")
        if P[0][0] > R.TRAY_X1 and not s.slots_at: s.bad("slot_miss", f"wire {s.wires[-1]['name']} crosses the right wall but no wall slots are printed")
        if s.slots_at and P[0][0] > R.TRAY_X1:
            X = s.cross(P, s.slots_at[0][0], 0, 1e9)
            for v, z in X[:1]:
                d = min(abs(v-q[1]) for q in s.slots_at)
                if d > R.GATE_GAP/2+0.01: s.bad("slot_miss", f"wire {s.wires[-1]['name']} crosses the right wall {d:.2f} beside the nearest slot")
    def loc(s, p): return f"({p[0]-s.ox:.1f},{p[1]-s.oy:.1f})"
    def at_target(s, p):
        x, y = p[0]+R.TOOL_DX["pick"], p[1]
        if s.held["name"] == "lid": return math.dist((x, y), s.lid_goal()) < 0.6
        return any(math.dist((x, y), w[:2]) < 0.6 for w in s.want.values())
    def lid_goal(s): p = s.held["from"]; return (p[0] + s.ox - LID_OVER - R.LID_X0, p[1])   # contract x' read as the lid's own coordinate, from its left edge
    # time
    def spend(s, key, t): s.time += t; s.tsum[key] = s.tsum.get(key, 0)+t
    def move_time(s, p, q, F):
        d = [abs(b-a) for a, b in zip(p, q)]; L = math.hypot(*d)
        if L < 1e-9: return 0.0
        v, a = F/60, 1e9
        for k, ax in enumerate("XYZ"):
            if d[k] > 1e-9: v = min(v, AXES[ax][0]*L/d[k]); a = min(a, AXES[ax][1]*L/d[k])
        return L/v + v/a if L > v*v/a else 2*math.sqrt(L/a)
    # pads
    def add_pads(s, ref, typ, x, y, ang):
        P = LIB[typ]; swap = round(ang/90) % 2; hw, hd = (P.d/2, P.w/2) if swap else (P.w/2, P.d/2)
        cx0, cx1 = -P.w/2, P.w/2                       # proud body: between the pad rows
        for _n, px, _py, w, _h, _e in P.pads:
            if getattr(P, "hump", None): cx0, cx1 = -P.hump, P.hump; break
            if P.last or P.kind != "ic": break
            if px-w/2 > 0: cx1 = min(cx1, px-w/2)
            elif px+w/2 < 0: cx0 = max(cx0, px+w/2)
        c = [rot(q, ang) for q in ((cx0, -P.d/2), (cx1, P.d/2))]; xs, ys = sorted((c[0][0], c[1][0])), sorted((c[0][1], c[1][1]))
        pads = {}
        for n, px, py, w, h, _e in P.pads: c = rot((px, py), ang); pads[n] = (x+c[0], y+c[1], w/2, h/2, ang)
        return dict(part=P, box=(x-hw, x+hw, y-hd, y+hd), core=(x+xs[0], x+xs[1], y+ys[0], y+ys[1]), pads=pads, x=x, y=y, ang=ang)
    def all_pads(s):
        for r, p in s.placed.items():
            for n, v in p["pads"].items(): yield r+"."+n, v
        for r, (x, y, a, t) in s.want.items():         # spring contacts of a cell belong to the tray and exist before the cell
            if t in LIB and LIB[t].last and r not in s.placed:
                for n, v in s.add_pads(r, t, x, y, a)["pads"].items(): yield r+"."+n, v
    @staticmethod
    def pad_gap(pad, q):
        """0 inside the pad, else distance to its edge"""
        x, y, hw, hh, a = pad; u = rot((q[0]-x, q[1]-y), -a); return math.hypot(max(0, abs(u[0])-hw), max(0, abs(u[1])-hh))
    # ---------- commands
    def run(s):
        for s.i, c in enumerate(s.cmds):
            h = getattr(s, "do_"+c.name, None)
            if c.name in IGNORE: continue
            if not s.begun and c.name != "ASSEMBLY_BEGIN": s.bad("sequence", "command before ASSEMBLY_BEGIN")
            if s.ended and c.name not in ("COOL_BED", "EJECT", "LOOK"): s.bad("sequence", "command after ASSEMBLY_END")
            if c.name in ("G0", "G1"): s.do_move(c)
            elif h: h(c); s.spend(c.name, DUR.get(c.name, (0,))[0]) if c.name != "JOINT" else None
            elif c.name == "G4": s.spend("G4", (c.f("P", 0))/1000 + c.f("S", 0))
            elif s.heat_cmd(c): pass
            else: s.bad("unknown", f"unknown command {c.name}")
            if s.str:
                for ev, i in s.str.events:
                    if ev == "gate": s.note("gate", "a wire is guided into its gate or wall slot by the V mouth"); continue
                    s.bad(ev, f"wire {s.wires[-1]['name']} " + ("rides over the cap of" if ev == "peg_over" else "is pulled up over the cap of") + f" the peg at local {s.loc(s.pegs[i])}")
                s.str.events = []
            s.trace_ang.append(s.ang); s.trace.append((s.i, *s.nxy(), s.Z, s.str is not None and s.down["needle"], s.X, s.Y))
        s.finish(); return s
    def heat_cmd(s, c):
        """iron on or off. The hotend (M104) is parked far away and is off by ASSEMBLY_BEGIN; the bed is held at 48 on purpose"""
        n = c.name
        if n in ("M104", "M109"): return True
        if n == "SET_HEATER_TEMPERATURE":
            if "IRON" not in c.a.get("HEATER", "").upper(): return True
            v = c.f("TARGET", 0)
        elif n in ("TURN_OFF_HEATERS", "IRON_OFF", "HEAT_OFF", "HEATERS_OFF"): v = 0
        elif n == "IRON_ON": v = 1
        elif re.search("HEAT|IRON", n): v = next((c.f(k) for k in ("S", "T", "TARGET", "ON", "TEMP") if c.f(k) is not None), None)
        else: return False
        if v is None: s.bad("unknown", f"cannot read heat command {c}"); return True
        s.set_heat(v > 0)
        if v == 0 and c.f("WAIT"):                      # wait with the iron parked until its tip is below WAIT
            T = AMBIENT+(TIP_T-AMBIENT)*math.exp(-(s.time-s.off_at)/TIP_TAU); s.spend("HEAT_OFF", max(0.0, TIP_TAU*math.log((T-AMBIENT)/max(c.f("WAIT")-AMBIENT, 1.0))))
        return True
    def set_heat(s, on, macro=False):
        if s.heat and not on: s.off_at, s.by_macro = s.time, macro
        elif not on and not macro: s.by_macro = False
        s.heat = on
    def do_ASSEMBLY_BEGIN(s, c):
        s.begun = True
        if c.a.get("PRODUCT", s.prod["name"]) != s.prod["name"]: s.bad("sequence", "job is for product "+c.a["PRODUCT"])
        for k, v in zip("WDH", (s.W, s.D, s.H)):
            if c.f(k) is None or abs(c.f(k)-v) > 0.01: s.bad("sequence", f"ASSEMBLY_BEGIN {k}={c.a.get(k)} but the product is {v}")
        if s.i+1 >= len(s.cmds) or s.cmds[s.i+1].name != "COMB_CHECK": s.bad("comb_check", "COMB_CHECK does not follow ASSEMBLY_BEGIN: solder left on the comb would short this product")
        for x, y in s.slots_at:
            if not R.TRAY_X1-R.WALL_T <= x <= R.TRAY_X1: s.bad("slot_miss", f"wall slot at local {s.loc((x, y))} is not in the right wall")
        if s.slots_at and not all(m and m >= R.SLOT_MOUTH-1e-6 for m in s.mouths): s.bad("slot_mouth", f"wall slots without the {R.SLOT_MOUTH} mouth at the rim")
    def do_ASSEMBLY_END(s, c): s.ended = True
    def do_COMB_CHECK(s, c):
        if s.wires or s.str: s.bad("sequence", "COMB_CHECK after wires were soldered to the comb")
        s.idle("COMB_CHECK"); s.combed = True
    def do_ALIGN(s, c):
        """shift = offset of the part at that pad: (dx - dtheta DY, dy + dtheta DX). It acts on the axes of the moves that follow, as a G-code offset does"""
        r = c.a.get("REF", "")
        if r.upper() == "NONE":
            if not s.align: s.note("align_idle", "ALIGN REF=NONE with no ALIGN active")
            s.align = None; s.shift = (0.0, 0.0); return
        if s.align: s.bad("align_stuck", f"ALIGN REF={r} while the shift for {s.align[0]} is still active")
        u, v = c.f("DX"), c.f("DY")
        if u is None or v is None: s.bad("unknown", "ALIGN needs DX and DY"); return
        if not s.str or not s.down["needle"]: s.bad("sequence", "ALIGN without a wire on its way to a pad")
        if r not in s.look: s.bad("align_look", f"ALIGN REF={r} but no LOOK WHAT=part since {r} was placed")
        x, y, t = s.look.get(r, (0.0, 0.0, 0.0)); t = math.radians(t); s.shift = (x-t*v, y+t*u); s.align = (r, u, v, s.i)
        if math.hypot(*s.shift) > R.ALIGN_MAX+1e-9: s.bad("align_limit", f"{r} is {math.hypot(*s.shift):.2f} off, ALIGN stops the job at {R.ALIGN_MAX}")
    def idle(s, name):
        """JOB_FORMAT interlocks: the machine refuses these with a wire attached, a tool down or a shift active"""
        if s.str: s.bad("attached_tool", f"{name} with wire attached")
        if any(s.down.values()): s.bad("tool_down", f"{name} with a tool down: "+",".join(k for k, v in s.down.items() if v))
        if s.align: s.bad("align_stuck", f"{name} with the shift for {s.align[0]} still active")
    def do_move(s, c):
        p = (s.X, s.Y, s.Z); q = tuple(c.f(k)+d if c.f(k) is not None else v for k, d, v in (("X", s.shift[0], s.X), ("Y", s.shift[1], s.Y), ("Z", 0.0, s.Z))); s.F = c.f("F", s.F)
        if not R.B_RANGE[0]-1e-6 <= q[0] <= R.B_RANGE[1]+1e-6: s.bad("x_range", f"datum X {q[0]:.1f} outside {R.B_RANGE}")
        elif q[0] < R.A_RANGE[0]+R.AB_MIN: s.note("ab_spacing", "datum closer than 90 to carriage A parked at -122")
        if not 0 <= q[1] <= R.BED: s.bad("y_range", f"Y {q[1]:.1f} outside the bed travel")
        flat = math.dist(p[:2], q[:2])
        if s.str:
            if not s.down["needle"] and flat > 1e-6: s.bad("travel_attached", "travel with wire attached and needle up")
            if c.name == "G0": s.note("g0_attached", "G0 used with wire attached (contract: G1)")
            if s.locked and max(flat, abs(q[2]-p[2])) > 0.3+1e-6: s.bad("wire_snap", "wire clamped (no WIRE_FREE) while the needle moves away")
        if s.align and flat > 1e-6 and s.joints and s.joints[-1]["idx"] > s.align[3]: s.bad("align_stuck", f"needle leaves {s.joints[-1]['label']} with the shift for {s.align[0]} still active: ALIGN REF=NONE missing")
        s.sweep(p, q); s.X, s.Y, s.Z = q; s.spend("moves", s.move_time(p, q, s.F))
        if s.str:
            x0, x1 = sorted((s.nxy(p[0])[0], s.nxy()[0])); wall = R.TRAY_X1-R.WALL_T
            if s.down["needle"] and flat > 1e-6 and (x1 < wall or x0 < wall-WALL_ZONE) and max(p[2], q[2]) > DECK+R.NEEDLE_HI+0.05: s.bad("high_travel", f"wire {s.wires[-1]['name']} led inside the tray with the mouth at +{max(p[2], q[2])-DECK:.1f}, limit +{R.NEEDLE_HI}")
            if p[2] > WALL_TOP >= s.Z and s.str.a[0] > R.TRAY_X1 > s.nxy()[0] and s.slots_at:
                k = min(range(len(s.slots_at)), key=lambda k: abs(s.slots_at[k][1]-s.str.a[1])); s.wall_geo.append((s.str.a, s.nxy(), s.slots_at[k], (s.mouths[k] or R.GATE_GAP)/2))
            s.str.move(s.nxy(), s.Z); s.leg.append((*s.nxy(), s.Z, s.i))
            s.snap.append((len(s.leg)-1, s.nxy(), s.str.points(), s.Z < p[2]-1e-6 and s.Z <= DECK+R.NEEDLE_HI))      # one entry for each entry of leg; last: the needle sank
    def do_TOOL_DOWN(s, c):
        t = c.a.get("TOOL", "").lower()
        if t not in s.down: s.bad("unknown", "TOOL_DOWN "+t); return
        s.down[t] = True
        if s.down["pick"] and (s.down["iron"] or s.down["needle"]): s.bad("two_tools", "pick down together with iron or needle")
        if t == "pick" and s.str: s.bad("attached_tool", "pick lowered with wire attached")
        s.here()
    def do_TOOL_UP(s, c):
        t = c.a.get("TOOL", "ALL").lower()
        if t != "all" and t not in s.down: s.bad("unknown", "TOOL_UP "+t); return
        for k in s.down: s.down[k] = s.down[k] and t not in ("all", k)
    def here(s): p = (s.X, s.Y, s.Z); s.sweep(p, p)
    def do_NEEDLE_SIDE(s, c):
        v = c.a.get("SIDE", "?").upper()
        if v not in "LR": s.bad("unknown", "NEEDLE_SIDE "+v); return
        if v == s.side: return
        if s.down["needle"] and not (s.str and s.joints and math.dist((s.X, s.Y), s.joints[-1]["xy"]) < 0.3):
            s.bad("rock", "needle rocked while down and not at a frozen joint")
        a = s.nxy(); s.side = v; s.needle_sweep((*a, s.Z), (*s.nxy(), s.Z), " (rocking)")
        if s.str: s.str.move(s.nxy(), s.Z)
        if s.down["needle"]: s.here()
    def do_WIRE_FEED(s, c):
        n = c.f("LEN", 0); s.locked = True; s.spend("WIRE_FEED", abs(n)/10)
        if not s.str: s.tail += n
        elif n > 1: s.note("slack", "wire fed while attached: slack, path no longer taut")
    def do_WIRE_FREE(s, c): s.locked = False
    def do_WIRE_LOCK(s, c): s.locked = True
    def do_WIRE_SNIP(s, c):
        if not s.str: s.bad("snip", "snip without a finished joint before it"); s.tail = 4.0; return
        w = s.wires[-1]; P = s.str.poly(); L = math.hypot(poly_len(P), s.Z-s.str.za); stub = max(L-BLADE, 0.0)
        f = min(1.0, stub/max(L, 1e-6)); a, b = P[0], P[-1]
        if not s.str.c: s.lay_down([(*a, (s.str.za,)*3), (a[0]+(b[0]-a[0])*f, a[1]+(b[1]-a[1])*f, (s.str.za+(s.Z-s.str.za)*f,)*3)])      # the cut end stands up a little
        if not any(j["hit"] and not j["hit"].startswith("post") for j in w["joints"]): s.bad("snip", f"wire {w['name']} snipped before any product joint")
        if s.str.c or stub > MAX_STUB: s.bad("loose_end", f"wire {w['name']} snipped {stub:.0f} mm after its last joint: loose end")
        if s.Z-BLADE < DECK-EPS and s.nxy()[0] < R.TRAY_X1: s.note("snip_z", "blade swings 4 below the mouth, into the tray, unless WIRE_SNIP lifts the needle itself")
        a, b = P[0], P[-1]; d = math.dist(a, b); k = min(1.0, max(stub, PAST_MIN)/max(d, 1e-6)); e = (a[0]+(b[0]-a[0])*k, a[1]+(b[1]-a[1])*k)
        w["stub"] = e; w["end"] = s.i; w["open"] = False; s.str = None; s.tail = 4.0; s.locked = True
    def do_JOINT(s, c):
        cls = c.a.get("CLASS", "pad"); key = "JOINT "+cls
        s.spend(key if key in DUR else "JOINT pad", DUR.get(key, DUR["JOINT pad"])[0])
        q = (s.X, s.Y); n = s.nxy(); s.down["iron"] = True; s.here(); s.lean(q); s.down["iron"] = False
        J = dict(xy=q, idx=s.i, label=c.a.get("ID", "?"), hit=None, wire=None, line=c.line, melts=[])
        for t, ok in (("needle_up", s.down["needle"]), ("cold_iron", s.heat), ("live_joint", not s.power), ("two_tools", not s.down["pick"])):
            if not ok: s.bad(t, {"needle_up": "joint with the needle up", "cold_iron": "joint with the iron heater off", "live_joint": "joint made with product power on", "two_tools": "joint with the pick down"}[t])
        k = round((q[1]-R.COMB_Y0)/R.COMB_PITCH); hit, pad = None, None
        if 0 <= k < R.COMB_N and abs(q[0]-R.COMB_X) <= POST_HALF and abs(q[1]-R.COMB_Y0-k*R.COMB_PITCH) <= POST_HALF:
            hit, pad, ztop = f"post{k}", (R.COMB_X, R.COMB_Y0+k*R.COMB_PITCH, POST_HALF, POST_HALF, 0), R.COMB_TOP
        else:
            for name, v in s.all_pads():
                g = s.pad_gap(v, q)
                if g <= EPS: hit, pad, ztop = name, v, DECK
        at = f"joint labelled {J['label']} at local {s.loc(q)}"
        if hit is None: s.bad("miss", at+": tip is on no pad or post"); s.joints.append(J); return
        post = hit.startswith("post"); r, _, pn = hit.partition("."); hole = not post and getattr(LIB[s.want[r][3]], "hole", False)
        if (cls == "post") != post or (cls == "hole") != hole: s.bad("joint_class", f"{at}: CLASS={cls} on a {'comb post' if post else 'plated hole' if hole else 'flat pad'}")
        if not post:
            q_, w_ = LIB[s.want[r][3]], next(v for v in LIB[s.want[r][3]].pads if v[0] == pn); want = "big" if w_[3]*w_[4] > 8 else "small" if q_.kind in ("r", "c", "d", "led") else "hole" if hole else "pad"
            if cls != want and (cls == "hole") == hole and cls != "post": s.bad("joint_class", f"{at}: CLASS={cls} on {hit}, the heat of {want} is needed")
        if post and s.align: s.bad("align_stuck", f"{at}: joint at a comb post with the shift for {s.align[0]} active")
        if not post:                                   # the shift must belong to the pad really under the iron
            x, y, a, _ = s.want[r]; w = next(v for v in LIB[s.want[r][3]].pads if v[0] == pn); u = rot((w[1], w[2]), a)
            if not s.align: s.bad("align_missing", f"{at}: no ALIGN before the joint on {hit}")
            elif s.align[0] != r or math.dist(u, s.align[1:3]) > 0.05: s.bad("align_wrong", f"{at}: ALIGN REF={s.align[0]} DX={s.align[1]:g} DY={s.align[2]:g}, but the iron is at {hit} ({u[0]:.2f}, {u[1]:.2f} from the middle of {r})")
            tw = any(o["hit"] and o["hit"] != hit and s.joined_eq(o["hit"], hit) for o in s.joints)       # the meter then cannot see the enamel break
            if tw != (c.f("COMMONED", 0) > 0): s.bad("commoned", f"{at}: {hit} " + ("is joined inside the part to a pad soldered earlier, COMMONED=1 missing" if tw else "is not joined to any pad soldered earlier, COMMONED=1 is wrong"))
        if abs(s.Z-LOW-ztop) > JOINT_Z_TOL+1e-6: s.bad("joint_z", f"{at}: iron tip at {s.Z-LOW:.1f}, pad at {ztop:.1f}")
        if abs(s.Z-LOW-ztop) > 6: s.joints.append(J); return
        if s.str is None:                              # first joint of a wire: straight tail from the mouth over the joint
            if s.tail < math.dist(q, n)+0.5: s.bad("no_wire", f"{at}: tail of {s.tail:.1f} does not cover the joint"); s.joints.append(J); return
            if not hit.startswith("post"): s.bad("first_joint", f"{at}: wire does not start at a comb post")
            pt = q; w = dict(name=c.a.get("WIRE", f"w{len(s.wires)}"), poly=[pt], joints=[], start=s.i, end=None, open=True, stub=None); s.wires.append(w); arc = 0.0
        else:
            w = s.wires[-1]; P = s.str.poly(); a, b = P[-2], P[-1]; d, t, pt = seg_near(pad[:2], a, b); dt, tt, pj = seg_near(q, a, b)
            if d > WIRE_ON_PAD+1e-6 or dt > TIP_WIRE: s.bad("wire_off", f"{at}: taut wire is {max(d, dt):.2f} from {hit}"); s.joints.append(J); return
            past = math.dist(pj, b)
            if past < PAST_MIN-1e-6: s.bad("past", f"{at}: only {past:.1f} mm of wire past the joint")
            if c.a.get("WIRE", w["name"]) != w["name"]: s.bad("wire_label", f"job thinks this is wire {c.a['WIRE']} but {w['name']} was never cut")
            if not post: s.held_by_gate(hit, pad, at)
            P3 = s.rest_on(s.str.press(pj, ztop+WR)); s.on_teeth(P3, at); s.gates_low(P3, at); s.exit_dip(P3, at); s.lay_down(P3)
            w["poly"] += P[1:-1]+[pj]; pt = pj; arc = poly_len(w["poly"])
        for name, v in s.all_pads():
            if name != hit and s.pad_gap(v, q) < MELT and s.net_of.get(name, name) != s.net_of.get(hit, hit): J["melts"].append(("pad", name)); s.bad("bridge", f"{at}: tip also touches {name}")
        for k, h in getattr(s, "shaft", {}).items():     # touched above the tip, where the 1.6 rule at the pad does not look
            if k != len(s.wires)-1 and s.net_of.get(hit) not in {s.net_of.get(v["hit"]) for v in s.wires[k]["joints"]}: s.bad("hot_wire", f"{at}: the leaning iron touches wire {s.wires[k]['name']} {h:.1f} above the pad")
        J.update(hit=hit, wire=len(s.wires)-1, arc=arc, pt=pt); w["joints"].append(J); s.joints.append(J); w["end"] = s.i
        for k, o in enumerate(s.wires[:-1]):
            if poly_near(q, o["poly"]) < MELT: J["melts"].append(("wire", k))
        s.str = String(pt, ztop+WR, n, s.guides, R.TRAY_X1-1.0, s.Z); s.tail = 0.0; s.snap = []; s.leg = []
        if not hit.startswith("post"):
            if s.Y-s.oy-R.WALL_T < R.FRONT_CLEAR-EPS: s.bad("front_clear", f"{at}: closer than 10 to the front wall")
            r = hit.split(".")[0]
            if r in s.placed and r not in s.looked: s.note("not_measured", f"{r} wired without LOOK WHAT=part after placing")
    def lean(s, q):
        """iron leans 35 deg to the front: reach forward at height h above the tip"""
        reach = lambda h: h*LEAN + min(2.75, IRON_R+0.15*h)
        for on, x0, x1, y0, y1, top in s.obstacles():
            h = min(top-s.Z+LOW, 60)
            if on in s.placed and h <= 1.0+EPS: continue
            if on != "tray deck" and h > 0.1 and x0 < q[0]+2 and x1 > q[0]-2 and y1 <= q[1]-0.5 and q[1]-y1 < reach(h): s.bad("collision", f"leaning iron hits {on}")
        for c in s.pegs:
            d = q[1]-c[1]
            z = s.Z-LOW
            if DECK-1 < z < PEG_TOP and abs(c[0]-q[0]) < 1.0+IRON_R and -1.0-IRON_R < d < 1.0+reach(PEG_TOP-z) and (d > 0 or math.dist(c, q) < 1.0+IRON_R): s.bad("peg_hit", f"iron touches peg at local {s.loc(c)}")
        z = s.Z-LOW; H = np.arange(0.0, PEG_TOP-z+0.5, 0.1); Y = q[1]-H*LEAN; W = np.minimum(2.75, IRON_R+0.15*H)      # the leaning iron in slices
        if DECK-1 < z < PEG_TOP:
            for g in s.gates:
                d = np.hypot(max(abs(g[0]-q[0])-R.GATE_T/2, 0.0), np.maximum(np.abs(Y-g[1])-R.GATE_HALF, 0.0))-W
                if (d[z+H < s.gate_top] < 0).any(): s.bad("gate_hit", f"leaning iron hits the gate at local {s.loc(g)} while soldering at local {s.loc(q)}")
            S = s.laid[:s.n_laid]; S = S[(np.maximum(S[:, 1], S[:, 3]) > q[1]-6) & (np.minimum(S[:, 1], S[:, 3]) < q[1]) & (np.maximum(S[:, 0], S[:, 2]) > q[0]-3) & (np.minimum(S[:, 0], S[:, 2]) < q[0]+3)]; s.shaft = {}
            for k, h in enumerate(H if len(S) else []):
                e = S[:, 2:4]-S[:, :2]; u = np.clip(((q[0]-S[:, 0])*e[:, 0]+(Y[k]-S[:, 1])*e[:, 1])/np.maximum((e*e).sum(1), 1e-12), 0, 1); d = np.hypot(S[:, 0]+u*e[:, 0]-q[0], S[:, 1]+u*e[:, 1]-Y[k])-W[k]-WR
                for i in np.flatnonzero((d < 0) & (np.abs(S[:, 4]+(S[:, 5]-S[:, 4])*u-z-h) < 0.1)): s.shaft.setdefault(int(S[i, 6]), h)
    def do_VERIFY(s, c):
        if s.joints: s.verified.add(s.joints[-1]["idx"])
    def do_TUG(s, c):
        if not s.str: s.bad("tug", "tug without a wire attached")
        if abs(c.f("DX", 0)) > 0.3+1e-6: s.bad("tug", "tug longer than 0.3 mm")
        d = c.f("DX", 0); a = s.nxy()
        if s.str and d*(a[0]-s.X) <= 0: s.bad("tug", f"tug DX={d:g} goes towards the joint: it slackens the wire and tests nothing")
        if s.str and not (s.down["needle"] and s.joints and math.dist((s.X, s.Y), s.joints[-1]["xy"]) <= 0.3): s.bad("tug", "tug away from the joint just made: the wire's pegs take the pull")
        if s.str and 0 < abs(d) < 0.1: s.note("tug_short", f"tug of only {abs(d):g}: lost in the slack of the wire in the needle")
        s.needle_sweep((*a, s.Z), (a[0]+d, a[1], s.Z), " (tug)")
        for g in s.gates:                              # what ALIGN may still add towards a gate behind the needle
            room = (g[0]-a[0]-d)*(1 if d > 0 else -1)-R.GATE_T/2-NEEDLE_R-GATE_AIR
            if s.align and abs(g[1]-a[1]) < R.GATE_HALF+NEEDLE_R+GATE_AIR and s.Z < s.gate_top and -1e-6 <= room < R.POCKET_CLEAR-1e-6: s.note("align_room", f"tug at {s.joints[-1]['hit'] if s.joints else '?'}: the job only holds if the part lies less than {room:.2f} towards the gate at local {s.loc(g)}; the pocket lets it move {R.POCKET_CLEAR}")
        if s.joints and s.str: s.tugged.add(s.joints[-1]["idx"])
    def macro_travel(s, x): return 2*s.move_time((s.X, s.Y, s.Z), (x, s.Y, 25.0), 9000)
    def do_TIP_CLEAN(s, c):
        s.idle("TIP_CLEAN")
        s.spend("TIP_CLEAN", s.macro_travel(R.TABLE[0]))
    def do_TABLE(s, c):
        n = int(c.f("SLOT", -1)); s.slot = n; s.idle("TABLE"); d = c.f("DEG")
        if d is None or not 0 <= d <= 360: s.bad("slot", f"TABLE SLOT={n} without DEG=0..360: SLOT is only a label, the table would not turn")
        elif s.degs.setdefault(n, d) != d or any(k != n and v == d and abs(s.slots[k]["X"]-s.slots.get(n, {"X": 1e9})["X"]) < 1 for k, v in s.degs.items() if k in s.slots): s.bad("slot", f"TABLE SLOT={n} DEG={d:g} does not fit the other turns of the table")
        if n not in s.slots: s.bad("slot", f"slot {n} is not declared"); return
        x = s.slots[n]["X"]
        if abs(x-R.TABLE[0]) > R.TABLE[1]+1e-6 or not R.B_RANGE[0] <= x+30 <= R.B_RANGE[1]: s.bad("table_reach", f"slot {n} at X {x} cannot be reached by the pick tool")
    def do_BIT(s, c):
        b = c.a.get("BIT", "").lower()
        s.idle("BIT")
        if s.held: s.bad("sequence", "BIT change while holding "+s.held["name"])
        if b not in BIT_R: s.bad("unknown", "BIT "+b); return
        s.bit = b; s.spend("BIT", s.macro_travel(R.TABLE[0]-10))
    def do_ROTATE(s, c):
        """absolute pick angle. A part turns only by the change since it was gripped, starting from its stock ANGLE"""
        s.ang = c.f("A", 0.0)
        if s.held and s.held["name"] != "lid": s.turn_box()
    def turn_box(s):
        P = LIB[s.held["type"]]; a = math.radians(s.ang-s.held["ang"]); u, v = abs(math.cos(a)), abs(math.sin(a)); hw, hd = (P.w*u+P.d*v)/2, (P.w*v+P.d*u)/2; s.held["box"] = (-hw, hw, -hd, hd)
    def do_VACUUM(s, c):
        x, y = s.X+R.TOOL_DX["pick"], s.Y
        if c.f("S", 0) > 0:
            if s.str: s.bad("attached_tool", "pick with wire attached")
            if s.held: s.bad("pick", "already holding "+s.held["name"]); return
            if not s.down["pick"]: s.bad("pick", "vacuum on with the pick up"); return
            if s.lid == "bed" and R.LID_X0 <= x <= R.LID_X0+s.W+2*LID_OVER and s.oy <= y <= s.oy+s.D:
                r = BIT_R[s.bit][0]
                if s.bit not in ("cup10", "cup20"): s.bad("bit", "lid needs a cup")
                if min(x-r-R.LID_X0, R.LID_X0+s.W+2*LID_OVER-x-r, y-r-s.oy, s.oy+s.D-y-r) < 0: s.bad("pick", "cup hangs over the lid edge")
                if abs(s.Z-s.lid_h) > 0.5: s.bad("pick", f"lid top is at {s.lid_h:.1f}, tip at {s.Z:.1f}")
                if not s.lid_free: s.bad("lid_free", "lid picked without LID_FREE")
                if not s.lid_seen: s.bad("lid_look", "lid picked without LOOK WHAT=lid_bed after LID_FREE: nobody knows where the nudge left it")
                s.lid = "held"; s.held = dict(name="lid", h=s.lid_h, box=(R.LID_X0-x, R.LID_X0+s.W+2*LID_OVER-x, s.oy-LID_OVER-y, s.oy+s.D+LID_OVER-y), **{"from": (x, y)}, ang=s.ang, idx=s.i); return
            S = s.slots.get(s.slot)
            if not S or abs(x-S["X"]) > 0.5: s.bad("pick", f"nothing under the pick at X {x:.1f}"); return
            if abs(s.Z-S["Z"]) > 0.5: s.bad("pick", f"slot {s.slot}: tip Z {s.Z:.1f} but part top {S['Z']:.1f}"); return
            if S["BIT"].lower() != s.bit: s.bad("bit", f"slot {s.slot} needs {S['BIT']}, {s.bit} fitted")
            if S["TYPE"] not in LIB: s.bad("slot", f"slot {s.slot}: unknown type {S['TYPE']}"); return
            P = LIB[S["TYPE"]]; tall = max((v["Z"] for k, v in s.slots.items() if k != s.slot), default=0)
            if tall > s.Z+STOW: s.note("table_height", f"stock {tall:.0f} tall elsewhere on the table; stowed tips at {s.Z+STOW:.0f} during a pick. Slot table does not give positions to check")
            s.held = dict(name=S["REF"] or S["TYPE"], type=S["TYPE"], refs=[r for r in re.split("[,/]", S["REF"]) if r], h=P.h+P.proud, ang=s.ang-S["ANGLE"], idx=s.i); s.turn_box()
            return
        if not s.held: return
        h, s.held = s.held, None
        if h["name"] == "lid":
            s.held = h; g = s.lid_goal(); s.held = None; d = math.dist((x, y), g)
            if d > R.PLACE_LIMIT or abs(s.ang-h["ang"]) > 1: s.bad("lid_pose", f"lid released {d:.1f} mm and {s.ang-h['ang']:.0f} deg from its seat on the tray"); s.lid = "lost"; return
            if not -1 <= s.Z-s.H <= 5: s.note("lid_z", f"lid released with its top at {s.Z:.1f}, product height {s.H}")
            for r_, p in s.placed.items():
                if DECK+p["part"].proud > s.H-R.LID_TOP: s.bad("lid_clash", f"{r_} is taller than the inside of the lid")
            if WALL_TOP > s.H-R.LID_TOP: s.note("lid_walls", f"lid ceiling at {s.H-R.LID_TOP:.1f} but contract walls reach {WALL_TOP:.1f}: check the printed wall height")
            if s.str: s.bad("attached_tool", "lid closed with wire attached")
            miss = [r for r in s.want if r not in s.placed]
            if miss: s.bad("sequence", "lid closed before placing "+",".join(miss))
            if not s.knife: s.bad("sequence", "lid closed before the tails were cut")
            if s.power: s.bad("sequence", "lid closed with bench power on")
            s.lid = "on"; return
        a = (s.ang-h["ang"]) % 360
        near = min(s.want, key=lambda r: math.dist((x, y), s.want[r][:2])); wx, wy, wa, wt = s.want[near]; d = math.dist((x, y), (wx, wy)); P = LIB[h["type"]]
        s.places.append(dict(ref=near, frm=h["idx"], to=s.i, kind=P.kind))
        if d > R.PLACE_LIMIT: s.bad("pose", f"{h['name']} released {d:.1f} mm from the nearest pocket ({near})")
        if abs((a-wa+180) % 360-180) > 2: s.bad("pose", f"{near} rotated {a:.0f}, should be {wa} (pick angle was {(s.slots[s.slot]["ANGLE"]+h["ang"]) % 360:.0f} when it gripped the part)")
        if h["type"] != wt: s.bad("wrong_part", f"{h['type']} put in the pocket of {near} ({wt})")
        elif h["refs"] and near not in h["refs"]: (s.bad if P.kind != "ic" else s.note)("wrong_part", f"stock for {','.join(h['refs'])} put in the pocket of {near}")
        top = DECK+P.proud
        if not -0.5-EPS <= s.Z-top <= 1.5+EPS: s.bad("place_z", f"{near} released with its top at {s.Z:.1f}, seated height {top:.1f}")
        if near in s.placed: s.bad("wrong_part", f"second part put in the pocket of {near}")
        if s.lid == "on": s.bad("sequence", "part placed after the lid")
        if s.power: s.bad("sequence", f"{near} placed with product power on")
        if P.last:
            if s.heat: s.bad("cell_hot", f"cell {near} placed while the iron is on")
            else:
                T = AMBIENT+(TIP_T-AMBIENT)*math.exp(-(s.time-s.off_at)/TIP_TAU)
                if T > 60: s.note("tip_warm", f"iron off but still near {T:.0f} C when {near} arrives (est)")
                if s.by_macro: s.note("heat_macro", "no iron-off command in the job: relies on KNIFE_CUT/ATTENDED switching it off, which the contract does not say")
            if not s.knife: s.bad("cell_order", f"cell {near} placed before KNIFE_CUT")
            if not s.selftests: s.bad("cell_order", f"cell {near} placed before the self-test")
        dx, dy, dt = s.pose.get(near, (0.0, 0.0, 0.0)); s.placed[near] = s.add_pads(near, h["type"], x+dx, y+dy, a+dt); s.look.pop(near, None); s.looked.discard(near)
    def do_LOOK(s, c):
        """a perfect camera: LOOK WHAT=part gives the true offset of the part from its nominal place"""
        s.idle("LOOK")
        if c.a.get("WHAT") not in ("tray", "part", "wire", "lid", "lid_bed", "bed_clear"): s.bad("unknown", f"LOOK WHAT={c.a.get('WHAT')}")
        if c.a.get("WHAT") == "lid_bed": s.lid_seen = s.lid_free
        if c.a.get("WHAT") == "part":
            for r in c.a.get("REF", "").split(","):
                if r in s.placed: p, w = s.placed[r], s.want[r]; s.looked.add(r); s.look[r] = (p["x"]-w[0], p["y"]-w[1], (p["ang"]-w[2]+180) % 360-180)
    def do_PRESS(s, c):
        if not s.down["pick"]: s.bad("press", "PRESS with the pick up")
        x, y = s.X-30, s.Y
        for r, p in s.placed.items():
            b = p["box"]
            if b[0] <= x <= b[1] and b[2] <= y <= b[3]: s.pressed.add(r)
        if s.lid == "on": s.pressed.add("lid")
    # ---------- electrical
    def netlist(s, cut=False):
        u = UF()
        for r, p in s.placed.items():
            for a, b in p["part"].joined: u.join(f"{r}.{a}", f"{r}.{b}")
        pc = lambda k, arc: ("w", k, sum(arc > x for x in s.wires[k].get("cuts", ())) if cut else 0)
        for j in s.joints:
            if not j["hit"]: continue
            u.join(j["hit"], pc(j["wire"], j["arc"]))
            for t, v in j["melts"]:
                if t == "pad": u.join(j["hit"], v)
                else:
                    P = s.wires[v]["poly"]; i = min(range(len(P)-1), key=lambda i: seg_near(j["xy"], P[i], P[i+1])[0], default=0)
                    u.join(j["hit"], pc(v, poly_len(P[:i+1]) + (seg_near(j["xy"], P[i], P[i+1])[1]*math.dist(P[i], P[i+1]) if len(P) > 1 else 0)))
        return u
    def groups(s, u):
        g = {}
        for a in list(u): g.setdefault(u.find(a), []).append(a)
        return g
    def compare(s, cut):
        u = s.netlist(cut); st = "after the tail cut" if cut else "at the comb"; soldered = {j["hit"] for j in s.joints if j["hit"]}
        res = dict(missing=[], opens=[], shorts=[], extra=[])
        for n in s.prod["nets"]:
            comp = {}
            for p in n["pins"]: comp.setdefault(u.find(p), []).append(p)
            for r, ps in comp.items():
                if len(ps) == 1 and not any(s.joined_eq(ps[0], h) for h in soldered): res["missing"].append(f"{n['name']}:{ps[0]}")
            if len(comp) > 1: res["opens"].append(n["name"]+": "+" | ".join(",".join(v) for v in comp.values()))
            posts = {a for a in u if isinstance(a, str) and a.startswith("post")}
            roots = {u.find(a) for a in posts}
            if not cut and not any(r in roots for r in comp): res["opens"].append(n["name"]+": no comb post")
            if cut and any(r in roots for r in comp): s.bad("tail_uncut", f"net {n['name']} is still tied to the comb")
        for v in s.groups(u).values():
            pins = [a for a in v if isinstance(a, str) and not a.startswith("post")]; ns = sorted({s.net_of[p] for p in pins if p in s.net_of})
            if len(ns) > 1: res["shorts"].append("+".join(ns))
            if not ns or len(pins) > 1:
                for p in pins:
                    if p in soldered and not any(s.joined_eq(p, q) for q in s.net_of): res["extra"].append(p)
        for k, v in res.items():
            for m in v: s.bad(k if k != "opens" else "open", f"{k} {st}: {m}")
        return res
    def joined_eq(s, a, b):
        if a == b: return True
        r = a.split(".")[0]
        if r != b.split(".")[0] or r not in s.placed: return False
        x, y = a.split(".", 1)[1], b.split(".", 1)[1]; return any({x, y} <= set(g) for g in s.placed[r]["part"].joined)
    def do_COMB_SHORTS(s, c):
        L = [x for x in re.split("[,/ ]", c.a.get("WIRES", "")) if x]; names = {w["name"] for w in s.wires}
        if s.power: s.bad("sequence", "shorts test with product power on")
        for x in L:
            if x.upper() != "ALL" and x not in names: s.note("shorts_label", f"COMB_SHORTS lists {x}, no such wire laid")
        L += [w["name"] for w in s.wires if w["name"].split("#")[0] in L]
        for w in s.wires:
            if w["name"] in L or "ALL" in map(str.upper, L): s.tested[id(w)] = s.i
        # what the meter will really read: a soldered part of under 200 ohm between two nets looks like a leak or a solder bridge unless the job says what to expect
        got = {}; u = s.netlist(); ends = {u.find(k) for k in list(s.net_of)+[j["hit"] for j in s.joints if j["hit"]] if str(k).startswith("post") and k in u}
        for e in filter(None, c.a.get("EXPECT", "").split(",")):
            q = e.split(":")
            try: got[frozenset(q[:2])] = float(q[2])
            except (IndexError, ValueError): s.bad("shorts_expect", f"COMB_SHORTS: cannot read EXPECT={e}")
        for r, p in s.placed.items():
            if p["part"].kind != "r": continue
            v = s.prod["parts"].get(r, {}).get("value", p["part"].value); a, b = f"{r}.1", f"{r}.2"; na, nb = s.net_of.get(a), s.net_of.get(b)
            if v is None or na is None or nb is None or na == nb or not all(k in u and u.find(k) in ends for k in (a, b)): continue
            w = got.pop(frozenset((na, nb)), None)
            if w is None and v < 200: s.bad("shorts_expect", f"{r} ({v:g} ohm) joins {na} and {nb}: the shorts test will stop the job here")
            elif w is not None and abs(w-v) > .3*w+2: s.bad("shorts_expect", f"{r} is {v:g} ohm but COMB_SHORTS expects {w:g}")
        for k in got: s.bad("shorts_expect", f"COMB_SHORTS expects a part between {' and '.join(sorted(k))}, there is none")
    def post_check(s, c, key, net, what):
        v = c.a.get(key); m = re.fullmatch(r"(?:post)?(\d+)", v or "", re.I)
        if not m:                                      # a wire or net name: use the post its first joint really hit
            m = next((re.fullmatch(r"post(\d+)", w["joints"][0]["hit"]) for w in s.wires if v and v in (w["name"], w["name"].split("#")[0])), None)
        if net is None:
            if m and v not in ("0", "-1"): s.note("post_map", f"{what} {key}={v} but the product has no such net")
            return
        if not m: s.bad("post_map", f"{what}: {key} post missing"); return
        u = s.netlist(); p = f"post{int(m[1])}"
        pins = next((n["pins"] for n in s.prod["nets"] if n["name"] == net), [])
        got = sorted({s.net_of[a] for a in u if a in s.net_of and u.find(a) == u.find(p)}) if p in u else []
        if not any(p in u and u.find(p) == u.find(a) for a in pins): s.bad("post_map", f"{what}: {key}={p} reaches {'+'.join(got) or 'nothing'}, should be {net}")
    def do_COMB_POWER(s, c):
        on = c.f("ON", 0) > 0
        if on:
            late = [w["name"] for w in s.wires if s.tested.get(id(w), -1) < (w["end"] or 1e9)]
            if late or not s.wires: s.bad("power_untested", "power on before the shorts test of wires "+",".join(late))
            if s.str: s.bad("sequence", "power on with a wire attached to the needle")
            if s.knife: s.bad("sequence", "comb power after the tails were cut")
            fl = s.prod.get("flash") or {}
            if fl: s.post_check(c, "V", fl.get("pwr"), "COMB_POWER"); s.post_check(c, "GND", fl.get("gnd"), "COMB_POWER")
            if c.f("AMAX") is None: s.bad("post_map", "COMB_POWER without a current limit")
        s.power = on
    def do_COMB_FLASH(s, c):
        fl = s.prod.get("flash") or {}
        if not s.power: s.bad("sequence", "flash without product power")
        for k in ("TX", "RX", "BOOT", "GND", "PWR"):
            if k in ("GND", "PWR") and k not in c.a: s.note("post_map", f"COMB_FLASH has no {k}"); continue
            s.post_check(c, k, fl.get(k.lower()), "COMB_FLASH")
        s.flashed = True; s.spend("COMB_FLASH", fl.get("image_mb", 1)*25)
    flashed = False
    def do_SELFTEST(s, c):
        n = c.a.get("NAME", ""); s.selftests.append(n); l = n.lower()
        if not s.power and not s.knife: s.bad("sequence", "self-test without power")
        if any(LIB[t].last for r, (*_, t) in s.want.items() if r in s.placed): s.note("test_after_cell", "self-test after a cell was fitted")
        s.spend("SELFTEST", 4 if re.search("wi.?fi|radio|beacon", l) else 2 if "press" in l else 0)
    def do_KNIFE_CUT(s, c):
        x, y0, y1 = c.f("X", 1e9), *sorted((c.f("Y0", 0), c.f("Y1", 0)))
        if s.anvil is not None and abs(x-30-s.anvil) <= 1.0: x -= 30     # datum form, as every other X; blade form is accepted too
        if s.bit != "knife": s.bad("bit", f"KNIFE_CUT with {s.bit} fitted")
        s.idle("KNIFE_CUT")
        if s.power: s.bad("sequence", "tails cut with product power on")
        if s.held: s.bad("sequence", "KNIFE_CUT while holding a part")
        if y0 < s.oy+R.WALL_T+R.KNIFE_END-EPS or y1 > s.oy+s.D-R.WALL_T-R.KNIFE_END+EPS: s.bad("knife", f"the blade holder cannot come within {R.KNIFE_END:.0f} of the front or back wall (contract item 21)")
        if s.anvil is not None and abs(x-s.anvil) > 1.0: s.bad("knife", f"cut at X {x:.1f}, anvil bar at {s.anvil:.1f}")
        if not R.B_RANGE[0] <= x+30 <= R.B_RANGE[1]: s.bad("x_range", "knife cut out of reach")
        keep = s.X, s.Y, s.Z; s.X, s.Y, s.Z = x+30, y0, DECK; s.down["pick"] = True; s.sweep((s.X, y0, DECK), (s.X, y1, DECK)); s.down["pick"] = False; s.X, s.Y, s.Z = keep
        s.set_heat(False, True); s.knife = (x, y0, y1); s.spend("KNIFE_CUT", (y1-y0)/10)
        for w in s.wires:
            run = 0.0; cuts = w.setdefault("cuts", [])
            for a, b in zip(w["poly"], w["poly"][1:]):
                L = math.dist(a, b)
                if (a[0]-x)*(b[0]-x) < 0:
                    t = (a[0]-x)/(a[0]-b[0]); y = a[1]+t*(b[1]-a[1])
                    if y0 <= y <= y1: cuts.append(run+t*L)
                run += L
    def do_LID_FREE(s, c): s.idle("LID_FREE"); s.lid_free = True; s.lid_seen = False
    def do_ATTENDED(s, c): s.idle("ATTENDED"); s.set_heat(False, True)
    def do_COOL_BED(s, c):
        T = c.f("T", 27); s.cooled = T <= SAFE_BED
        if T < s.bed: s.cool += BED_TAU*math.log((s.bed-AMBIENT)/max(T-AMBIENT, 0.5)); s.bed = T
    def do_EJECT(s, c):
        s.ejected = True
        s.idle("EJECT")
        if not s.cooled: s.bad("sequence", "eject before COOL_BED to 28 C or less")
        if c.a.get("BIN") == "pass" and s.lid != "on": s.bad("sequence", "eject to PASS without a lid")
    # ---------- end checks
    def finish(s):
        last = s.i
        for (a, b), (d, where, s.i, n) in s.hits.items():
            s.bad("wire_hit", f"needle laying {a} goes over {'its own earlier part' if a == b else 'wire '+b} with less than {OVER_WIRE} to spare"); e = s.fail[("wire_hit", next(reversed(s.fail))[1])]; e["count"] = n; e["worst"] = f"mouth {d:+.2f} above the wire at local {where}"
        s.i = last
        if not s.ended: s.bad("sequence", "no ASSEMBLY_END")
        if s.str: s.bad("snip", f"wire {s.wires[-1]['name']} never cut from the needle")
        for r in s.want:
            if r not in s.placed: s.bad("part_missing", f"{r} never placed")
        for r in list(s.placed): 
            if r not in s.pressed: s.note("not_pressed", f"{r} not pressed")
        if s.lid != "on": s.bad("sequence", "product never closed with its lid")
        if not s.ejected: s.bad("sequence", "product never ejected")
        s.pre = s.compare(False)
        if s.knife: s.post = s.compare(True)
        else: s.post = None; s.bad("tail_uncut", "tails never cut")
        fl = s.prod.get("flash")
        if fl and not s.flashed: s.bad("sequence", "product never flashed")
        key = lambda t: re.sub(r"\W|_", "", t).lower(); done = {key(t) for t in s.selftests}
        for t in s.prod.get("tests", []):
            if key(t) not in done: s.note("test_missing", "no SELFTEST named "+t)
        clips = [(r, p) for r, p in s.placed.items() if p["part"].kind == "clip"]
        for r, p in s.placed.items():
            if p["part"].kind != "cell" or not clips: continue
            ends = []
            for k in (-1, 1):
                e = rot((k*p["part"].w/2, 0), p["ang"]); e = (p["x"]+e[0], p["y"]+e[1]); n = min(clips, key=lambda c: math.dist(e, (c[1]["x"], c[1]["y"])))
                if math.dist(e, (n[1]["x"], n[1]["y"])) > 5: s.bad("cell_contact", f"no clip at one end of {r}")
                ends.append(n[1]["part"].name)
            if sorted(set(ends)) != ["CLIP_N", "CLIP_P"]: s.bad("cell_contact", f"{r} does not sit between a + and a - clip")
        netw = [{s.net_of.get(j["hit"]) for j in w["joints"] if j["hit"]}-{None} for w in s.wires]
        for a, w in enumerate(s.wires):
            n = sum(not j["hit"].startswith("post") for j in w["joints"])
            if n > R.MAX_JOINTS_PER_WIRE: s.bad("too_many", f"wire {w['name']} has {n} product joints, limit {R.MAX_JOINTS_PER_WIRE}")
            for b, (x, y) in enumerate(zip(w["poly"], w["poly"][1:])):
                for q in (x, y):
                    if q[0] < s.ox+s.W and not (s.ox+2 < q[0] and s.oy+2 < q[1] < s.oy+s.D-2): s.bad("wire_out", f"wire {w['name']} runs into a tray wall at local {s.loc(q)}"); break
            for r, p in s.placed.items():
                if p["part"].last and sum(line_box(x, y, p["box"]) for x, y in zip(w["poly"], w["poly"][1:])) > 0.5: s.bad("cell_wire", f"cell {r} is pushed down onto wire {w['name']}")
            if w["stub"]:
                for name, v in s.all_pads():
                    if s.pad_gap(v, w["stub"]) < 0.3 and s.net_of.get(name) not in netw[a]: s.note("stub", f"cut end of {w['name']} lies on pad {name}")
            for j in s.joints:
                if not j["hit"] or j["wire"] == a or (netw[a] & netw[j["wire"]]): continue
                d = poly_near(j["xy"], w["poly"]); before = w["start"] < j["idx"]; lim = R.HOT_CLEAR if before else R.JOINT_HARD
                if d < lim-1e-6: s.bad("hot_wire" if before else "foreign_joint", (f"joint {j['hit']} made {d:.2f} mm from wire {w['name']} already laid" if before else f"wire {w['name']} laid {d:.2f} mm from foreign joint {j['hit']}"))
        for n in s.prod["nets"]:
            k = sum(n["name"] in x for x in netw)
            if k and n.get("amps", 0) > R.WIRE_MAX_A*k: s.bad("amps", f"net {n['name']} needs {n['amps']} A, {k} wire(s) of {R.WIRE_MAX_A} A")
        pj = [j for j in s.joints if j["hit"] and not j["hit"].startswith("post")]
        k = sum(j["idx"] not in s.verified for j in pj)
        if k: s.note("no_verify", f"{k} of {len(pj)} product joints without VERIFY")
        for what, S in (("post", [j for j in s.joints if j["hit"] and j not in pj]), ("product", pj)):
            k = [j["hit"] for j in S if j["idx"] not in s.tugged]
            if k: s.bad("tug_missing", f"{len(k)} of {len(S)} {what} joints without TUG: "+",".join(k[:4]))

    def height_stats(s):
        """worst friction, heights above the deck"""
        z = [max(g[1:]) for g in s.gate_z]; m = [p[1] for p in s.passes if p[1] < 8]
        return dict(frictions=list(MUS), gate_entries=len(z), highest_at_gate=max(z, default=None), median_at_gate=round(float(np.median(z)), 3) if z else None, over_straight=sum(v > R.GATE_STRAIGHT for v in z),
                    highest_wire=round(float(s.laid[:s.n_laid, 4:6].max())-DECK, 3) if s.n_laid else None, needle_over_wires=len(m), least_gap_over_wire=round(min(m), 3) if m else None)
    def result(s):
        nj = [j for j in s.joints if j["hit"]]
        return dict(product=s.prod["name"], ok=not s.fail, fails=list(s.fail.values()), warnings=list(s.warn.values()),
            stats=dict(wires=len(s.wires), post_joints=sum(j["hit"].startswith("post") for j in nj), product_joints=sum(not j["hit"].startswith("post") for j in nj), joints_planned=len(s.joints),
                       parts=len(s.placed), wire_m=round(sum(poly_len(w["poly"]) for w in s.wires)/1000, 3), pegs=len(s.pegs), lid_height_used=s.lid_h),
            wires=[dict(name=w["name"], hits=[j["hit"] for j in w["joints"]], length=round(poly_len(w["poly"]), 1), ohm=round(poly_len(w["poly"])*R.WIRE_OHM_M/1000, 4),
                        path=[[round(p[0]-s.ox, 3), round(p[1]-s.oy, 3)] for p in w["poly"]], path3=[[round(p[0]-s.ox, 3), round(p[1]-s.oy, 3), round(p[2]-DECK, 3)] for p in w.get("xyz", [])]) for w in s.wires],
            heights=s.height_stats(),
            netlist_at_comb=s.pre, netlist_final=s.post,
            time=dict(assembly_s=round(s.time, 1), cooling_s=round(s.cool, 1), by_command={k: round(v, 1) for k, v in sorted(s.tsum.items(), key=lambda x: -x[1]) if v}))

def simulate(cmds, slots, prod, pegs, pose=None): return Twin(cmds, slots, prod, pegs, pose).run()

# ---------- yield
def monte_carlo(nj, np_, ps, d=0.97, r=0.8, s=0.9, pick=0.02, pick_d=0.98, n=200000, seed=1):
    """joint fails first pass with p; seen with probability d; up to 3 reworks, each works with r (and is seen if not).
    Pick/place fails with pick, seen with pick_d, up to 3 retries. Unseen faults: final self-test catches fraction s."""
    rng = np.random.default_rng(seed); rows = []
    def stage(k, p, det, fix):
        bad = rng.binomial(k, p, n); seen = rng.binomial(bad, det)
        lost = rng.binomial(seen, (1-fix)**3); return bad, bad-seen, lost, seen
    for p in ps:
        b, hid, lost, seen = stage(nj, p, d, r); b2, hid2, lost2, _ = stage(np_, pick, pick_d, 1-pick)
        rej = (lost+lost2) > 0; h = (hid+hid2) > 0; caught = h & (rng.random(n) < s)
        good = ~rej & ~h
        exact = (1-p*(1-d)-p*d*(1-r)**3)**nj * (1-pick*(1-pick_d)-pick*pick_d*pick**3)**np_
        rows.append(dict(p=p, first_pass=float(np.mean((b+b2) == 0)), good=float(good.mean()), exact=exact, reject=float((rej | caught).mean()), escape=float((~rej & h & ~caught).mean()), reworks=float(seen.mean())))
    return rows

# ---------- position errors
SCATTER = dict(needle=0.09, gate=0.06, tray=0.07, bore=(0.51-R.WIRE_D)/2, module=0.20, align=0.05)   # A, all from a desk budget: one sigma for the first three (0.13 together), half range for the rest
def scatter(b, N=2000, seed=1, S=SCATTER):
    """ESTIMATE from assumed inputs. Every trial draws one tray offset, one offset for each module and one error for each gate, needle and iron position.
    The wire is a straight line from its last support to the needle, moved sideways into the slot by the V mouth. Heights and turns round pegs stay as planned."""
    rng = np.random.default_rng(seed); J = b.joints_geo; W = b.wall_geo; g = lambda s, *n: rng.normal(0, s, n); u = lambda s, *n: rng.uniform(-s, s, n); n = len(J)
    refs = sorted({j["ref"] for j in J}); col = lambda f: np.array([f(j) for j in J], float); play = R.GATE_GAP/2-WR; out = dict(trials=N, inputs=dict(S), gated_joints=n, wall_slots=len(W), posts=sum(w["joints"][0]["hit"].startswith("post") for w in b.wires if w["joints"]))
    if not n: return out
    tr = g(S["tray"], N, 1); mod = [m[:, [refs.index(j["ref"]) for j in J]] for m in (u(S["module"], N, len(refs)), u(S["module"], N, len(refs)))]
    gx, gy, sx, sy, kx, ky, ex, px, py, hw, hh = (col(f) for f in (lambda j: j["gate"][0], lambda j: j["gate"][1], lambda j: j["src"][0], lambda j: j["src"][1], lambda j: j["sink"][0], lambda j: j["sink"][1], lambda j: j["end"][0],
        lambda j: j["pad"][0], lambda j: j["pad"][1], lambda j: j["pad"][2], lambda j: j["pad"][3]))
    en, bore, eg = g(S["needle"], N, n), u(S["bore"], N, n), g(S["gate"], N, n); ix, iy = g(S["needle"], N, n), g(S["needle"], N, n); rx, ry = u(S["align"], N, n), u(S["align"], N, n)
    G_ = gy+tr+eg; src = sy+tr; off = src+(ky+en+bore-src)*(gx-sx)/(kx-sx)-G_                      # wire beside the middle of its gate when the needle comes down
    def run(mouth, aligned):
        caught = np.abs(off) <= mouth; true = py+tr+mod[1]; end = (true+ry if aligned else py)+en+bore
        d = src+(end-src)*(gx-sx)/(ex-sx)-G_; at = G_+np.clip(d, -play, play); wire = at+(end-at)*(gx-px)/(gx-ex)-true                       # wire beside the middle of the real pad
        tx, ty = (rx if aligned else -mod[0])+ix, (ry if aligned else py-true)+iy
        ok = caught & (np.abs(tx) <= hw) & (np.abs(ty) <= hh) & (np.abs(wire) <= WIRE_ON_PAD) & (np.abs(wire-ty) <= TIP_WIRE)
        w = ok.mean(0); return dict(gates_caught=float(caught.mean()), joints_land=float(ok.mean()), all_joints_of_a_product=float(ok.all(1).mean()), worst_joint=J[int(w.argmin())]["hit"], worst_share=float(w.min()))
    out["as planned: V mouths and ALIGN"] = run(R.GATE_MOUTH, True); out["without ALIGN"] = run(R.GATE_MOUTH, False); out["without V mouths"] = run(play, True)
    if W:
        a, q, s, m = (np.array([w[k] for w in W], float) for k in range(4)); o = a[:, 1]+g(S["needle"], N, len(W)); e = q[:, 1]+g(S["needle"], N, len(W))+u(S["bore"], N, len(W))
        o = o+(e-o)*(s[:, 0]-a[:, 0])/(q[:, 0]-a[:, 0])-s[:, 1]-g(S["tray"], N, 1)-g(S["gate"], N, len(W))
        out["slots"] = {k: dict(caught=float((np.abs(o) <= v).mean()), all_of_a_product=float((np.abs(o) <= v).all(1).mean())) for k, v in (("with the mouth at the rim", m), ("without", play))}
    k = max(out["posts"], 1); y = g(S["tray"], N, 1)+g(S["needle"], N, k); t = y+u(S["bore"], N, k)
    out["comb"] = dict(iron_on_post=float((np.abs(y) <= POST_HALF).mean()), wire_in_notch=float((np.abs(t) <= COMB_MOUTH).mean()))
    return out
def show_scatter(r):
    i = r["inputs"]; pc = lambda v: f"{v*100:.2f}%"
    print(f"POSITION SCATTER, {r['trials']} trials: an ESTIMATE from assumed inputs, not a measurement. One sigma mm: needle {i['needle']}, gate {i['gate']}, tray {i['tray']} (together {math.hypot(i['needle'], i['gate'], i['tray']):.2f}); half ranges: wire in bore {i['bore']:.2f}, module {i['module']}, left after ALIGN {i['align']}")
    for k, v in r.items():
        if isinstance(v, dict) and "joints_land" in v: print(f"  {k}: gates catch the wire {pc(v['gates_caught'])}, joints land {pc(v['joints_land'])}, all {r['gated_joints']} joints of one product {pc(v['all_joints_of_a_product'])}, worst {v['worst_joint']} {pc(v['worst_share'])}")
    for k, v in r.get("slots", {}).items(): print(f"  wall slots {k}: catch {pc(v['caught'])}, all {r['wall_slots']} of one product {pc(v['all_of_a_product'])}")
    if "comb" in r: print(f"  comb: iron on the post {pc(r['comb']['iron_on_post'])}, wire tail inside the notch mouth {pc(r['comb']['wire_in_notch'])}")

# ---------- fault injection. Each returns a list of (description, cmds, slots) variants
def G(name, **a): return Cmd(name, {k: (f"{v:.4f}" if isinstance(v, float) else str(v)) for k, v in a.items()})
def ins(cmds, i, new): return cmds[:i]+new+cmds[i:]
def edit(cmds, i, **a): c = copy.deepcopy(cmds); c[i].a.update({k: str(v) for k, v in a.items()}); return c
def rm(cmds, idx): idx = set(idx); return [c for i, c in enumerate(cmds) if i not in idx]
def pos_at(b, i): return b.trace[i][5], b.trace[i][6], b.trace[i][3]
def named(cmds, *n): return [i for i, c in enumerate(cmds) if c.name in n]
def good_joints(b): return [j for j in b.joints if j["hit"]]
def pad_joints(b): return [j for j in good_joints(b) if not j["hit"].startswith("post")]

def f_shift_joint(C, S, b, d=2.0):
    out = []
    for j in good_joints(b):
        i = j["idx"]; x, y, z = pos_at(b, i)
        for ax, v in (("Y", y+d), ("Y", y-d)): out.append((f"{j['hit']} moved to {ax}{v:.2f}", ins(ins(C, i+1, [G("G1", Y=y)]), i, [G("G1", **{ax: v})]), S))
    return out
def f_drop_joint(C, S, b): return [(f"no joint at {j['hit']}", rm(C, [j["idx"]]), S) for j in good_joints(b)]
def f_swap_side(C, S, b):
    out = []
    for j in pad_joints(b):
        i = j["idx"]; sd = "L" if b.trace[i][1] > b.trace[i][5] else "R"
        out.append((f"needle on side {sd} at {j['hit']}", ins(C, i, [G("TOOL_UP", TOOL="needle"), G("NEEDLE_SIDE", SIDE=sd), G("TOOL_DOWN", TOOL="needle")]), S))
    return out
def f_skip_snip(C, S, b): return [(f"snip {k+1} missing", rm(C, [i]), S) for k, i in enumerate(named(C, "WIRE_SNIP"))]
def f_through_peg(C, S, b):
    out = []
    for a, c in zip(b.trace, b.trace[1:]):
        if not (a[4] and c[4] and DECK <= a[3] < PEG_TOP and DECK <= c[3] < PEG_TOP) or C[c[0]].name not in ("G0", "G1") or math.dist(a[1:3], c[1:3]) < 5: continue
        if not b.pegs: break
        p = min(b.pegs, key=lambda p: seg_near(p, a[1:3], c[1:3])[0]); off = a[1]-a[5]
        out.append((f"needle led across the peg at {b.loc(p)} (command {c[0]})", ins(C, c[0], [G("G1", X=p[0]-off, Y=p[1])]), S))
    return out
def f_through_joint(C, S, b):
    """lead a wire the wrong way round a peg so that, pulled tight, it lies across a foreign joint made earlier.
    Kept only if shapely agrees that the laid wire really is within 1.0 mm of that joint; whether the twin objects is not looked at"""
    from shapely.geometry import LineString, Point
    out = []
    for wi, w in enumerate(b.wires):
        nets = {b.net_of.get(j["hit"]) for j in w["joints"]}
        for j0, j1 in zip(w["joints"], w["joints"][1:]):
            A, i0, i1 = j0["pt"], j0["idx"], j1["idx"]; mv = [i for i in range(i0+1, i1) if C[i].name in ("G0", "G1") and math.dist(b.trace[i][1:3], b.trace[i-1][1:3]) > 1]
            if not mv or j0["hit"].startswith("post"): continue
            n = b.trace[mv[0]][1:3]; off = b.trace[mv[0]][1]-b.trace[mv[0]][5]
            for F in good_joints(b):
                if F["idx"] >= i0 or b.net_of.get(F["hit"]) in nets or F["hit"].startswith("post"): continue
                for p in b.pegs:
                    for sd in (1, -1):
                        t1 = String._tan((A, 0.0), (p, sd*R_CONTACT)); t2 = String._tan((p, sd*R_CONTACT), (n, 0.0)); turn = sd*norm(t2[2]-t1[2]); turn += 2*math.pi if turn < -2.8 else 0      # a little over half a turn
                        if turn < 0.05 or min(seg_near(F["xy"], t[0], t[1])[0] for t in (t1, t2)) > 0.6: continue
                        k = max(1, int(turn/0.6)); wp = [(p[0]+sd*2.7*math.sin(h), p[1]-sd*2.7*math.cos(h)) for h in (t1[2]+sd*turn*m/k for m in range(k+1))]
                        out.append((f"wire {w['name']} pulled round peg {b.loc(p)} across {F['hit']}", ins(C, mv[0], [G("G1", X=q[0]-off, Y=q[1]) for q in wp]), S, wi, F["xy"]))
    ok = []; step = max(1, len(out)//40)               # a spread of candidates; keep at most six
    for d, c, S, wi, xy in out[::step]:
        t = Twin(c, S, b.prod, b.pegs_in).run()
        if len(t.wires) > wi and len(t.wires[wi]["poly"]) > 1 and LineString(t.wires[wi]["poly"]).distance(Point(xy)) < 0.99: ok.append((d, c, S))
        if len(ok) == 6: break
    return ok
def f_wrong_post(C, S, b):
    out = []
    for w in b.wires:
        net = {b.net_of.get(j["hit"]) for j in w["joints"]}; i = w["joints"][0]["idx"]; y = w["joints"][0]["xy"][1]
        o = [v["joints"][0]["xy"][1] for v in b.wires if v is not w and not net & {b.net_of.get(j["hit"]) for j in v["joints"]} - {None}]
        if not o: continue
        y2 = min(o, key=lambda v: abs(v-y)); k = max(k for k in range(i) if C[k].name in ("G0", "G1") and C[k].f("Y") is not None)
        out.append((f"wire {w['name']} started at the post of another net", edit(C, k, Y=y2), S))
    return out
def f_swap_parts(C, S, b):
    out = []; P = b.places
    for a, c in zip(P, P[1:]):
        if b.want[a["ref"]][3] == b.want[c["ref"]][3] and LIB[b.want[a["ref"]][3]].kind == "ic": continue
        n = copy.deepcopy(C)
        for u, v in ((a, c), (c, a)):
            dx, dy = (b.want[v["ref"]][k]-b.want[u["ref"]][k] for k in (0, 1))
            for i in range(u["frm"]+1, len(C)):
                if i > u["to"] and (C[i].name not in ("PRESS", "G0", "G1") or b.trace[i][5] > 300): break
                if C[i].name in ("G0", "G1") and b.trace[i][5] < 300:
                    if C[i].f("X") is not None: n[i].a["X"] = str(C[i].f("X")+dx)
                    if C[i].f("Y") is not None: n[i].a["Y"] = str(C[i].f("Y")+dy)
        out.append((f"{a['ref']} and {c['ref']} swapped", n, S))
    return out
def f_power_early(C, S, b):
    on = [i for i in named(C, "COMB_POWER") if C[i].f("ON", 0) > 0]; sh = [i for i in named(C, "COMB_SHORTS") if on and i < on[0]]
    return [("power on moved before the last shorts test", ins(rm(C, [on[0]]), sh[-1], [C[on[0]]]), S), ("no shorts tests", rm(C, sh), S)] if sh else []
def f_no_expect(C, S, b): return [("COMB_SHORTS without its wanted values", [G(c.name, **{k: v for k, v in c.a.items() if k != "EXPECT"}) if c.name == "COMB_SHORTS" else c for c in C], S)] if any("EXPECT" in C[i].a for i in named(C, "COMB_SHORTS")) else []
def f_pick_attached(C, S, b): return [(f"pick used while attached at {j['hit']}", ins(C, j["idx"]+1, [G("TOOL_UP", TOOL="ALL"), G("TOOL_DOWN", TOOL="pick"), G("VACUUM", S=1)]), S) for j in good_joints(b)]
def f_clean_attached(C, S, b): return [(f"TIP_CLEAN while attached at {j['hit']}", ins(C, j["idx"]+1, [G("TIP_CLEAN")]), S) for j in good_joints(b)]
def f_cell_hot(C, S, b):
    cells = [p for p in b.places if LIB[b.want[p["ref"]][3]].last]
    return [("iron switched on again before the first cell", ins(C, cells[0]["frm"], [G("_JC_IRON", ON=1)]), S)] if cells else []
def f_cell_early(C, S, b):
    cells = [p for p in b.places if LIB[b.want[p["ref"]][3]].last]; k = named(C, "KNIFE_CUT")
    return [("tails cut only at the end", ins(rm(C, k), len(C)-1-len(k), [C[k[0]]]), S)] if cells and k else []
def f_no_vacuum(C, S, b): return [(f"no vacuum for {p['ref']}", rm(C, [p["frm"]]), S) for p in b.places]
def f_rotated_part(C, S, b): return [(f"{p['ref']} turned 90 more", ins(C, p["to"], [G("ROTATE", A=b.trace_ang[p["to"]]+90)]), S) for p in b.places]
def f_low_travel(C, S, b):
    out = []
    for i, c in enumerate(C):
        if c.name == "G0" and c.f("X") is not None and i and b.trace[i-1][4] is False and abs(b.trace[i-1][5]-c.f("X")) > 60 and b.trace[i][5] < 300: out.append((f"travel at Z 1 in command {i}", ins(C, i, [G("G0", Z=1.0)]), S))
    return out
def f_flash_swap(C, S, b): return [("TX and RX posts swapped", edit(C, i, TX=C[i].a["RX"], RX=C[i].a["TX"]), S) for i in named(C, "COMB_FLASH")]
def f_power_swap(C, S, b): return [("V and GND posts swapped", edit(C, i, V=C[i].a["GND"], GND=C[i].a["V"]), S) for i in named(C, "COMB_POWER") if C[i].f("ON", 0) > 0]
def f_short_knife(C, S, b):
    out = []
    for i in named(C, "KNIFE_CUT"):
        ys = sorted(w["poly"][0][1] for w in b.wires); out.append(("knife stops before the last tail", edit(C, i, Y0=min(C[i].f("Y0", 0), C[i].f("Y1", 0)), Y1=(ys[-1]+ys[-2])/2), S))
    return out
def f_wrong_bit(C, S, b):
    out, cur = [], "n08"
    for i in named(C, "BIT"):                          # only where the old bit could not do the next job
        new = C[i].a["BIT"]; k = next((k for k in range(i+1, len(C)) if C[k].name == "KNIFE_CUT" or C[k].name == "VACUUM" and C[k].f("S", 0) > 0), None)
        lid = k and C[k].name == "VACUUM" and b.trace[k][5]-30 < R.LID_X0+b.W
        if new != cur and not (lid and cur.startswith("cup")): out.append((f"BIT {new} missing", rm(C, [i]), S))
        cur = new
    return out
def f_wrong_pad(C, S, b):
    out = []
    for j in pad_joints(b):
        r = j["hit"].split(".")[0]; own = b.placed[r]["pads"]; me = own[j["hit"].split(".", 1)[1]]; i = j["idx"]; x, y, z = pos_at(b, i)
        o = sorted((v for v in own.values() if v is not me and abs(v[0]-me[0]) < 0.1), key=lambda v: abs(v[1]-me[1]))
        if o: out.append((f"{j['hit']} missed by one pad", ins(ins(C, i+1, [G("G1", Y=y)]), i, [G("G1", Y=y+o[0][1]-me[1])]), S))
    return out
def f_out_of_range(C, S, b): i = next(i for i in named(C, "G0") if C[i].f("X") is not None); return [("X 445", edit(C, i, X=445), S)]
def f_wire_locked(C, S, b):
    out, lock = [], True
    for i, c in enumerate(C):
        if c.name in ("WIRE_FEED", "WIRE_LOCK", "WIRE_SNIP"): lock = True
        if c.name == "WIRE_FREE":
            if lock: out.append(("WIRE_FREE missing", rm(C, [i]), S))
            lock = False
    return out
def f_lid_offset(C, S, b):
    v = [i for i in named(C, "VACUUM") if C[i].f("S", 0) == 0]
    return [("lid dropped 2 mm off", ins(C, v[-1], [G("G1", X=pos_at(b, v[-1])[0]+2)]), S)] if v and b.lid == "on" else []
def f_missing_part(C, S, b): return [(f"{p['ref']} never placed", rm(C, range(p["frm"], p["to"]+1)), S) for p in b.places]
def f_live_joint(C, S, b):
    on = [i for i in named(C, "COMB_POWER") if C[i].f("ON", 0) > 0]; j = good_joints(b)
    return [("power on during the last wire", ins(C, j[-1]["idx"], [C[on[0]]]), S)] if on and j else []
# rev C faults
def f_no_dip(C, S, b):
    """the needle keeps to +2.8 where it should dip in front of a gate, and, second variant, on the whole way from the last joint"""
    out = []
    for j in b.joints_geo:
        i = [k for k in j["dip"] if C[k].name in ("G0", "G1")]
        if not i or not j["dipped"] or not j["needs"]: continue
        def high(lo, hi): n = [Cmd(c.name, {k: v for k, v in c.a.items() if k != "Z"} if lo <= k_ <= hi and c.name in ("G0", "G1") else c.a, c.line) for k_, c in enumerate(C)]; return ins(n, lo, [G("G1", Z=DECK+R.NEEDLE_HI)])
        out.append((f"no dip before the gate of {j['hit']}", high(min(i), max(i)), S))
        if j["pegged"] and not j["first"]: out.append((f"all the way to {j['hit']} at +{R.NEEDLE_HI}", high(j["leg0"], max(i)), S))
    return out
def f_high_needle(C, S, b): return [(f"mouth at +1.3 instead of +{R.NEEDLE_Z} at {j['hit']}", ins(C, j["idx"], [G("G1", Z=pos_at(b, j["idx"])[2]+0.9)]), S) for j in good_joints(b)]
def f_low_over_wire(C, S, b):
    """mouth only 0.1 above a wire laid earlier, once for each pair of wires that cross"""
    out, seen = [], set()
    for i, gap, zw, wi, cur in sorted(b.passes, key=lambda p: p[1]):
        if C[i].name not in ("G0", "G1") or (cur, wi) in seen or gap < OVER_WIRE or math.dist(b.trace[i][1:3], b.trace[i-1][1:3]) < 0.5: continue
        seen.add((cur, wi)); c = Cmd(C[i].name, {k: v for k, v in C[i].a.items() if k != "Z"}, C[i].line)
        out.append((f"needle at +{zw+0.1-DECK:.2f} over wire {b.wires[wi]['name']} while laying {b.wires[cur]['name']}", C[:i]+[G("G1", Z=zw+0.1), c, G("G1", Z=b.trace[i][3])]+C[i+1:], S))
    return out
def f_no_align_none(C, S, b): return [(f"ALIGN REF=NONE missing in command {i}", rm(C, [i]), S) for i in named(C, "ALIGN") if C[i].a.get("REF", "").upper() == "NONE"]
def f_no_align(C, S, b): return [(f"ALIGN REF={C[i].a['REF']} missing in command {i}", rm(C, [i]), S) for i in named(C, "ALIGN") if C[i].a.get("REF", "").upper() != "NONE"]
def f_wrong_align(C, S, b): return [(f"ALIGN for the wrong pad of {C[i].a['REF']}", edit(C, i, DY=C[i].f("DY")+2.54), S) for i in named(C, "ALIGN") if C[i].a.get("REF", "").upper() != "NONE"]
def f_wrong_class(C, S, b):
    out = []
    for j in pad_joints(b): c = C[j["idx"]].a.get("CLASS", "pad"); n = "pad" if c == "hole" else "hole"; out.append((f"{j['hit']} soldered as {n}, is {c}", edit(C, j["idx"], CLASS=n), S))
    return [v for v in out if "as pad" in v[0]] or out      # a hole soldered with the pad program matters most
def f_no_comb_check(C, S, b): return [("COMB_CHECK missing", rm(C, named(C, "COMB_CHECK")), S)] if named(C, "COMB_CHECK") else []
def f_no_post_tug(C, S, b):
    out = []
    for j in good_joints(b):
        if j["hit"].startswith("post"):
            i = next((i for i in range(j["idx"]+1, min(j["idx"]+4, len(C))) if C[i].name == "TUG"), None)
            if i: out.append((f"no TUG at {j['hit']}", rm(C, [i]), S))
    return out
def f_no_lid_look(C, S, b): i = [i for i in named(C, "LOOK") if C[i].a.get("WHAT") == "lid_bed"]; return [("lid not looked at after LID_FREE", rm(C, i), S)] if i else []
FAULTS = {k[2:]: v for k, v in list(globals().items()) if k.startswith("f_") and callable(v)}

def try_fault(name, cmds, slots, prod, pegs, base, limit=None, pose=None):
    """-> list of (description, new failures). New = not already in the unmutated job"""
    V = FAULTS[name](cmds, slots, base); out = []
    if limit and len(V) > limit: V = [V[int((k+0.5)*len(V)/limit)] for k in range(limit)]
    for d, c, sl in V:
        t = simulate(c, sl, prod, pegs, pose); out.append((d, [e for k, e in t.fail.items() if k not in base.fail]))
    return out

def show(t, res, rows, a):
    st, tm = res["stats"], res["time"]
    print(f"{res['product']}: {'JOB PROVEN (simulation only)' if res['ok'] else 'JOB DISPROVED'}   {st}")
    if res["heights"]["gate_entries"]: print("wire heights above the deck, worst of friction "+"/".join(f"{m:g}" for m in MUS)+f": {res['heights']}")
    for w in res["wires"]: print(f"  wire {w['name']}: {' -> '.join(w['hits'])}  {w['length']} mm {w['ohm']} ohm")
    for h, L in (("FAIL", res["fails"]), ("warn", res["warnings"])):
        for e in L: print(f"  {h} [{e['code']}] line {e['line']}: {e['msg']}" + (f"; {e['worst']}" if "worst" in e else "") + (f" (x{e['count']})" if e["count"] > 1 else ""))
    print(f"time: assembly {tm['assembly_s']/60:.1f} min + bed cooling {tm['cooling_s']/60:.1f} min, attended waits not counted")
    print("  moves: trapezoids, full stop between moves; limits mm/s, mm/s2 " + ", ".join(f"{k} {v[0]}/{v[1]}" for k, v in AXES.items()))
    for k, v in tm["by_command"].items(): print(f"  {k:12s} {v:7.1f} s  {DUR.get(k, ('', ''))[1]}")
    print(f"yield, Monte Carlo {a.mc_n} products, {st["joints_planned"]} joints, {st['parts']} parts (d={a.d} r={a.r} final test {a.s} pick fail {a.pick}); all inputs are guesses until coupons are run")
    print("  p      first pass  good    (exact)  reject  escape  reworks/unit")
    for r in rows: print(f"  {r['p']*100:4.1f}%  {r['first_pass']*100:7.1f}%  {r['good']*100:5.1f}%  {r['exact']*100:5.1f}%  {r['reject']*100:5.1f}%  {r['escape']*100:5.2f}%  {r['reworks']:.2f}")

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("job", nargs="?"); ap.add_argument("product", nargs="?"); ap.add_argument("pegs", nargs="?"); ap.add_argument("--json"); ap.add_argument("--fault"); ap.add_argument("--every", action="store_true", help="try every variant of the fault")
    ap.add_argument("--pose", help='JSON {"REF": {"dx": mm, "dy": mm, "dtheta": deg}}: where the parts really lie. ALIGN has to bring every joint home')
    ap.add_argument("--scatter", type=int, metavar="N", help="also estimate how many joints land and wires are caught with random position errors, N trials")
    ap.add_argument("--p", type=float, nargs="+", default=[.01, .02, .03, .05]); ap.add_argument("--d", type=float, default=.97); ap.add_argument("--r", type=float, default=.8)
    ap.add_argument("--s", type=float, default=.9); ap.add_argument("--pick", type=float, default=.02); ap.add_argument("--mc-n", type=int, default=200000)
    a = ap.parse_args()
    if a.fault == "list": print("\n".join(FAULTS)); return 0
    if not a.pegs: ap.error("job, product and pegs are needed")
    cmds, slots = parse(Path(a.job).read_text()); prod = json.loads(Path(a.product).read_text()); pegs = json.loads(Path(a.pegs).read_text())
    pose = json.loads(Path(a.pose).read_text()) if a.pose else None
    if pose: print(f"WHAT IF: {len(pose)} parts lie away from their nominal place, as in {a.pose}")
    base = simulate(cmds, slots, prod, pegs, pose)
    if a.fault:
        names = list(FAULTS) if a.fault == "all" else [a.fault]
        if names[0] not in FAULTS: ap.error("fault must be one of: "+", ".join(FAULTS))
        if base.fail: print(f"note: the job already has {len(base.fail)} failure(s); only new ones count")
        missed = applied = 0; rec = []
        for n in names:
            V = try_fault(n, cmds, slots, prod, pegs, base, None if a.every else 1, pose)
            if not V: print(f"n/a    {n}")
            for d, e in V:
                applied += 1; missed += not e; rec.append(dict(fault=n, what=d, caught=bool(e), by=e)); print(f"{'CAUGHT' if e else 'MISSED'} {n}: {d}" + "".join(f"\n         [{x['code']}] {x['msg']}" for x in e[:3]))
        if a.json: Path(a.json).write_text(json.dumps(rec, indent=1))
        return 2 if missed else 0 if applied else 3
    res = base.result(); st = res["stats"]; rows = monte_carlo(st["joints_planned"], st["parts"], a.p, a.d, a.r, a.s, a.pick, n=a.mc_n)
    res["yield"] = rows; res["durations"] = {k: dict(s=v[0], why=v[1]) for k, v in DUR.items()}
    if a.scatter: res["scatter"] = scatter(base, a.scatter)
    if a.json: Path(a.json).write_text(json.dumps(res, indent=1))
    show(base, res, rows, a)
    if a.scatter: show_scatter(res["scatter"])
    return 0 if res["ok"] else 1

if __name__ == "__main__": sys.exit(main())
