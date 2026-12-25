"""How high the needle flies and how high the wire ends up. All heights are above the deck.
A taut wire on a round peg slides up or down until the change of slope across the peg is within friction * wrap angle. Friction is not known, so every
answer is worked out for a slippery and a grippy peg and the worse one is used. (The twin has its own model of this; the two are written separately.)"""
import math
import numpy as np
from . import rules as R
REST = R.WIRE_D/2; TOP = R.PEG_H-.7-REST            # lowest and highest place of a wire on a peg
class Chain:
    """Wire from the last joint, over the pegs passed so far, to the needle."""
    def __init__(s, x, y, mu, h=REST): s.mu = mu; s.p = [(x, y)]; s.h = [h]; s.phi = [None]; s.d = [0.0]
    def add(s, x, y, phi, dist, z, rest):
        """New peg contact, dist along the wire from the previous support, rest = wire length on to the needle."""
        s.p.append((x, y)); s.d.append(max(dist, .05)); s.phi.append(phi); s.h.append(min(TOP, max(REST, s.h[-1]+(z-s.h[-1])*dist/max(dist+rest, .05))))
    def needle(s, rest, z):
        rest = max(rest, .05)
        for _ in range(8):
            for i in range(len(s.h)-1, 0, -1):
                n, dn = (s.h[i+1], s.d[i+1]) if i+1 < len(s.h) else (z, rest); a, b = 1/s.d[i], 1/dn; e = (n-s.h[i])*b-(s.h[i]-s.h[i-1])*a; lim = s.mu*s.phi[i]
                if abs(e) > lim: s.h[i] = min(TOP, max(REST, (n*b+s.h[i-1]*a-math.copysign(lim, e))/(a+b)))
class Field:
    """Everything the needle must fly over."""
    def __init__(s, p, rt):
        s.p = p; s.seg = np.zeros((0, 6)); s.gates = np.array([rt.gate[g] for g in rt.gates_used] or [(-99, -99)], float); s.made = []; s.over = []; s.wire = None; s.lift = getattr(rt, "lift", {})
        s.hump = [(x, y, (t.hump if t.hump is not None else max([abs(q[1])-q[3]/2 for q in t.pads] or [t.w/2]))+.75, t.d/2+.75, t.proud) for t, x, y, a in p.parts.values() if t.proud > .01 and not t.last]
    def lay(s, pts):
        s.seg = np.vstack([s.seg]+[np.array([[*a, *b]], float) for a, b in zip(pts, pts[1:])])
    def rest(s, a, b, own=None):
        """Lift the span a -> b (points x, y, h) where it lies on earlier wires: both give, the new one a little more than half. Returns points along the span."""
        S = s.seg if own is None or not len(own) else np.vstack([s.seg, own]); out = [tuple(a)]; L = math.dist(a[:2], b[:2])
        if len(S) and L > .5:
            d = np.array([b[0]-a[0], b[1]-a[1]]); V = S[:, 3:5]-S[:, :2]; W = S[:, :2]-np.array(a[:2]); X = d[0]*V[:, 1]-d[1]*V[:, 0]; X = np.where(abs(X) < 1e-9, 1e-9, X)
            t = (W[:, 0]*V[:, 1]-W[:, 1]*V[:, 0])/X; u = (W[:, 0]*d[1]-W[:, 1]*d[0])/X; m = (t*L > .3) & (t*L < L-.3) & (u >= 0) & (u <= 1)
            for ti, zi in sorted(zip(t[m], (S[:, 2]+u*(S[:, 5]-S[:, 2]))[m]+R.WIRE_D)):
                z = a[2]+ti*(b[2]-a[2])
                if zi > z+.01: out.append((a[0]+ti*d[0], a[1]+ti*d[1], z+.6*(zi-z)))
        out.append(tuple(b)); go = True
        while go:                                         # a taut wire has no sag: keep the upper hull
            go = False
            for i in range(1, len(out)-1):
                p, q, r = out[i-1:i+2]; f = math.dist(p[:2], q[:2])/max(math.dist(p[:2], r[:2]), 1e-9)
                if q[2] < p[2]+f*(r[2]-p[2])-1e-9: out.pop(i); go = True; break
        return out
    def need(s, x, y, low, own=None, near=R.WIRE_NEAR):
        """Lowest safe mouth height here."""
        z = low; S = s.seg if own is None or not len(own) else np.vstack([s.seg, own])
        if np.any((abs(s.gates[:, 0]-x) < 1.4) & (abs(s.gates[:, 1]-y) < R.GATE_HALF+R.NEEDLE_R+.22)): return R.NEEDLE_HI
        if len(S):
            V = S[:, 3:5]-S[:, :2]; W = np.array([x, y])-S[:, :2]; t = np.clip((W*V).sum(1)/np.maximum((V**2).sum(1), 1e-9), 0, 1); d = np.hypot(*(W-t[:, None]*V).T); m = d < near
            if m.any(): z = max(z, float((S[:, 2]+t*(S[:, 5]-S[:, 2]))[m].max())+REST+R.WIRE_OVER)
        for a, b, h in s.lift.get(s.wire, ()):             # asked for by the twin
            if math.hypot(a-x, b-y) < min(near, .75): z = max(z, h+.4)
        for a, b in s.made:
            if math.hypot(a-x, b-y) < 1.5: z = max(z, 1.5)
        for a, b, w, d, h in s.hump:
            if abs(a-x) < w and abs(b-y) < d: z = max(z, h+.2)
        return z
    def needs(s, P, lows, own=None, near=R.WIRE_NEAR):
        """need() for many points at once, same sums."""
        P = np.array(P, float); S = s.seg if own is None or not len(own) else np.vstack([s.seg, own]); z = np.array(lows, float); X, Y = P[:, :1], P[:, 1:]
        if len(S): S = S[(np.minimum(S[:, 0], S[:, 3]) < X.max()+near) & (np.maximum(S[:, 0], S[:, 3]) > X.min()-near) & (np.minimum(S[:, 1], S[:, 4]) < Y.max()+near) & (np.maximum(S[:, 1], S[:, 4]) > Y.min()-near)]
        if len(S):
            V = S[:, 3:5]-S[:, :2]; q = np.maximum((V**2).sum(1), 1e-9); a, b = X-S[:, 0], Y-S[:, 1]; t = np.clip((a*V[:, 0]+b*V[:, 1])/q, 0, 1); m = np.hypot(a-t*V[:, 0], b-t*V[:, 1]) < near
            z = np.maximum(z, np.where(m, S[:, 2]+t*(S[:, 5]-S[:, 2]), -99.0).max(1)+REST+R.WIRE_OVER)
        for a, b, h in s.lift.get(s.wire, ()): z = np.where(np.hypot(a-X[:, 0], b-Y[:, 0]) < min(near, .75), np.maximum(z, h+.4), z)
        for a, b in s.made: z = np.where(np.hypot(a-X[:, 0], b-Y[:, 0]) < 1.5, np.maximum(z, 1.5), z)
        for a, b, w, d, h in s.hump: z = np.where((abs(a-X[:, 0]) < w) & (abs(b-Y[:, 0]) < d), np.maximum(z, h+.2), z)
        return np.where(((abs(s.gates[:, 0]-X) < 1.4) & (abs(s.gates[:, 1]-Y) < R.GATE_HALF+R.NEEDLE_R+.22)).any(1), R.NEEDLE_HI, z).tolist()
    def profile(s, xy, low, z0, end=None, own=None, step=.4):
        """Heights along a flat track. Climbs before it has to; slopes stay below 45 degrees. end = (length, floor): fly lower over the last stretch, so the last peg gets the wire low."""
        P = [xy[0]]
        for a, b in zip(xy, xy[1:]):
            n = max(1, math.ceil(math.dist(a, b)/step)); P += [(a[0]+(b[0]-a[0])*i/n, a[1]+(b[1]-a[1])*i/n) for i in range(1, n+1)]
        left = [0.0]
        for a, b in zip(P[::-1], P[::-1][1:]): left.append(left[-1]+math.dist(a, b))
        Z = s.needs(P, [min(low, end[1]) if end and l < end[0] else low for l in left[::-1]], own)
        if max(Z) > R.NEEDLE_HI+.2: s.over.append((s.wire, round(max(Z), 2), P[Z.index(max(Z))]))
        Z = [min(z, R.NEEDLE_HI) for z in Z]
        for i in range(1, len(P)): Z[i] = max(Z[i], Z[i-1]-math.dist(P[i], P[i-1]))
        for i in range(len(P)-2, -1, -1): Z[i] = max(Z[i], Z[i+1]-math.dist(P[i], P[i+1]))
        out = [(*P[0], Z[0])]
        for i in range(1, len(P)-1):                    # drop points on straight runs
            a, b, c = out[-1], (*P[i], Z[i]), (*P[i+1], Z[i+1]); L = math.dist(a, c)
            t = math.dist(a, b)/max(L, 1e-9)
            if math.dist(b, tuple(u+(v-u)*t for u, v in zip(a, c))) > .03: out.append(b)
        return out+[(*P[-1], Z[-1])]
