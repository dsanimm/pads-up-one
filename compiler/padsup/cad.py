"""Tray and lid solids (CadQuery). Tray local frame, z=0 is the cosmetic front face lying on the bed."""
import math
import cadquery as cq
from . import rules as R, printcheck
def bx(x0, x1, y0, y1, z0, z1): return cq.Workplane("XY").box(x1-x0, y1-y0, z1-z0, centered=False).translate((x0, y0, z0))
def cyl(x, y, r, z0, z1): return cq.Workplane("XY").circle(r).extrude(z1-z0).translate((x, y, z0))
def fuse(L):
    c = L[0].val().fuse(*[q.val() for q in L[1:]]) if len(L) > 1 else L[0].val(); return cq.Workplane(obj=c)
def port_boxes(p, z_extra=0, grow=0.0):
    out = []
    for r, (t, x, y, a) in p.parts.items():
        if t.port:
            s, off, w, h = t.port; zc = R.DECK_Z-t.h+h/2+.2
            if s == "+y": out.append((x+off-w/2-grow, x+off+w/2+grow, zc-h/2-grow, zc+h/2+grow))
    return out
def tray(p, rt):
    W, D, top = p.W, p.D, R.DECK_Z+R.WALL_ABOVE; b = cq.Workplane("XY").rect(W, D, centered=False).extrude(top).edges("|Z").fillet(4).faces("<Z").edges().chamfer(.6)
    cut = [bx(R.WALL_T, W-R.WALL_T, R.WALL_T, D-R.WALL_T, R.DECK_Z, top+1)]; add = []; c = R.POCKET_CLEAR; Z = R.DECK_Z
    for r, (t, x, y, a) in p.parts.items():
        f = Z-t.h-(.3 if t.pcb else 0); w, d = t.w/2+c, t.d/2+c; k = -1 if a else 1
        if t.key:
            body = 3.5; f = Z-body-.4; cut += [bx(x-w, x+w, y-d, y+d, f, Z+1), cyl(x, y, 2.1, 1.25, f+.1), bx(x-5.5, x+5.5, y-4.5, y+10.5, 1.25, 2.0)]
            cut += [bx(x-5.5, x+5.5, y-2.1, y+2.1, 1.9, 2.25), bx(x-2.1, x+2.1, y-2.1, y+2.1, 2.2, 2.5)]          # stepped roof: every bridge strand has an anchor at both ends
            cut += [bx(x-5.5, x-5.0, y-4.5, y+9.5, -1, 1.3), bx(x+5.0, x+5.5, y-4.5, y+9.5, -1, 1.3), bx(x-5.5, x+5.5, y-5.0, y-4.5, -1, 1.9)]; add.append(cyl(x, y, 1.7, 1.0, 1.9))
            for sx in (-1, 1): cut.append(bx(x+sx*4.0-1.4, x+sx*4.0+1.4, y-3.6, y+3.6, Z-1.2, Z+1))          # legs
        else:
            cut.append(bx(x-w, x+w, y-d, y+d, max(f, R.FACE_T if not t.window else f), Z+1))
            if t.d > 5 and not t.last: cut.append(cq.Workplane("XY").rect(2*w+1, 2*d+1).workplane(offset=-.5).rect(2*w, 2*d).loft().translate((x, y, Z)))
            if t.window:
                wx, wy, ww, wh, kind = t.window; wx, wy = x+k*wx, y+k*wy
                if kind == "open": cut += [bx(wx-ww/2, wx+ww/2, wy-wh/2, wy+wh/2, -1, f+.1), cq.Workplane("XY").rect(ww+2, wh+2).workplane(offset=1.0).rect(ww, wh).loft().translate((wx, wy, -.001))]
                else: cut.append(cq.Workplane("XY").rect(ww, wh).workplane(offset=max(.5, f-R.DIFFUSER_T)).rect(min(ww, t.w-.6), min(wh, t.d-1.6)).loft().translate((wx, wy, R.DIFFUSER_T)))
            if t.d >= 9 and not t.last:                                                                          # crush ribs
                P = [q[2] for q in t.pads]; best = max((yy/10 for yy in range(int(d*3), int(d*8))), key=lambda v: (round(min([min(abs(v-q), abs(-v-q)) for q in P]+[1.2]), 1), v)) if t.kind != "clip" else 0
                for sx in (-1, 1):
                    for sy in (-1, 1): add.append(cyl(x+sx*(w+.33), y+sy*best, .6, f, Z-.1) if t.kind != "clip" else cyl(x+sx*w*.2, y+sy*(d+.33), .6, f, Z-.8))
            if t.pcb:                                                                                            # the board rests on ledges, so its pads end up flush and the parts under it hang free
                for sx in (-1, 1):
                    add.append(bx(min(x+sx*(w+.1), x+sx*(w-c-R.LEDGE)), max(x+sx*(w+.1), x+sx*(w-c-R.LEDGE)), y-d-.1, y+d+.1, f-.1, Z-t.pcb))
                    add.append(bx(min(x+sx*(w+.1), x+sx*(w-3)), max(x+sx*(w+.1), x+sx*(w-3)), y-d-.1, y-d+c+R.LEDGE, f-.1, Z-t.pcb))
        if t.kind == "cell": cut.append(bx(x-w-2.2, x+w+2.2, y-4, y+4, Z-5.0, Z+1))
    for q in p.pads.values():
        if not q.net: continue
        t = p.parts[q.ref][0]; L = R.WELL_WIRE if q.exits in ("L", "LR", "*") else .2; Rr = R.WELL_WIRE if q.exits in ("R", "LR", "*") else .2
        y0, y1 = q.y-q.h/2-R.WELL_W, q.y+q.h/2+R.WELL_W; cy = p.parts[q.ref][2]
        if t.kind in ("r", "c", "d", "led"):               # chip part: full floor under the body, wells beside it, a narrow one at the end so the end walls still stop it
            hw, hd = t.w/2+c, t.d/2+c; up = q.y > cy; y0, y1 = (q.y-q.h/2, cy+hd) if up else (cy-hd, q.y+q.h/2)
            cut += [bx(q.x-hw-L, q.x-hw+.01, y0, y1, Z-R.WELL_DEPTH, Z+1), bx(q.x+hw-.01, q.x+hw+Rr, y0, y1, Z-R.WELL_DEPTH, Z+1), bx(q.x-.4, q.x+.4, cy+hd-.01 if up else cy-hd-R.WELL_W, cy+hd+R.WELL_W if up else cy-hd+.01, Z-R.WELL_DEPTH, Z+1)]
        else: cut.append(bx(q.x-q.w/2-L, q.x+q.w/2+Rr, y0, y1, Z-R.WELL_DEPTH, Z+1))
    for x0, x1, z0, z1 in port_boxes(p): cut.append(bx(x0, x1, D-R.WALL_T-.6, D+1, z0, top+1))                 # open to the rim: board drops straight in
    for w in rt.post.values(): cut.append(cq.Workplane("YZ").polyline([(-.3, Z), (.3, Z), (.3, top-4), (R.SLOT_MOUTH/2, top+.01), (-R.SLOT_MOUTH/2, top+.01), (-.3, top-4)]).close().extrude(R.WALL_T+1.5).translate((W-R.WALL_T-.5, w[1], 0)))
    b = b.cut(fuse(cut)) if False else b
    for i in range(0, len(cut), 24): b = b.cut(fuse(cut[i:i+24]))
    for x, y in rt.site: add += [cyl(x, y, R.PEG_D/2, Z-.2, Z+R.PEG_H-.1), cq.Workplane(obj=cq.Solid.makeCone(R.PEG_D/2, R.PEG_CAP/2, .3, cq.Vector(x, y, Z+R.PEG_H-.7))), cyl(x, y, R.PEG_CAP/2, Z+R.PEG_H-.4, Z+R.PEG_H)]
    teeth, slots = [], []
    for (k, e), (x, y) in p.gates().items():
        if (k, e) in rt.gates_used:
            teeth.append(bx(x-R.GATE_T/2, x+R.GATE_T/2, y-R.GATE_HALF, y+R.GATE_HALF, Z-.2, Z+R.GATE_H)); g = R.GATE_GAP/2
            slots.append(cq.Workplane("YZ").polyline([(-g, Z), (g, Z), (g, Z+R.GATE_STRAIGHT), (R.GATE_MOUTH, Z+R.GATE_H+.01), (-R.GATE_MOUTH, Z+R.GATE_H+.01), (-g, Z+R.GATE_STRAIGHT)]).close().extrude(R.GATE_T+.4).translate((x-R.GATE_T/2-.2, y, 0)))
    if teeth: add.append(fuse(teeth).cut(fuse(slots)))
    for x0 in (W*.2, W*.7):                                                                                      # snap ridges outside the front/back walls
        for y0, s in ((0, -1), (D, 1)):
            if s > 0 and any(a-3 < x0+6 and b_+3 > x0-6 for a, b_, _, _ in port_boxes(p)): continue
            add.append(cq.Workplane("YZ").polyline([(0, 0), (s*.45, .9), (s*.45, 1.3), (0, 2.2)]).close().extrude(12).translate((x0-6, y0, 11.0)))
    for i in range(0, len(add), 60): b = b.union(fuse(add[i:i+60]))
    return b
RIB = .85               # half thickness of a lid rib: four lines of a 0.4 nozzle. Three lines (1.2 mm) made the slicer warn of loose feet
FOOT = 17.0            # width squared x length a rib foot must have, mm3: about twice the grip it needs until the rib joins the feet (printcheck.py)
EVEN = 34              # spans up to this many mm are taken as equally good
OVER = .4              # gap between the tray walls and the ribs above them
LEG = 4                # shortest foot a lid rib may stand on, mm: shorter ones snap off while printing
def lid_plan(p, rt):
    """Where internal ribs stand: feet of at least LEG mm on deck free of wires, gates, parts and pegs in use."""
    import numpy as np
    from .route import seg_dist
    gp = [p.gates()[g] for g in rt.gates_used]; segs = [(a, b) for w in rt.wires.values() for a, b in zip(w[1:], w[2:])]; keep = rt.site; ys = 0
    cells = sorted((y, x, t) for (t, x, y, a) in p.parts.values() if t.kind == "cell"); rt.dividers = []
    for (y1, x1, t1), (y2, x2, t2) in zip(cells, cells[1:]):                # walls between neighbouring cells: they carry the lid roof and keep the cells apart
        x0, x3, y = max(x1-t1.w/2, x2-t2.w/2)+1, min(x1+t1.w/2, x2+t2.w/2)-1, (y1+t1.d/2+y2-t2.d/2)/2; free = (y2-t2.d/2)-(y1+t1.d/2)
        if not 2.4 <= free < 8: continue
        ym, best = y, []
        for y in sorted((ym+i*.2 for i in range(-20, 21) if abs(i*.2) <= free/2-1.5), key=lambda v: abs(v-ym)):  # the wall may stand to one side of a wire in the gap
            runs = []
            n = int(x3-x0); clear = [not any(seg_dist((x0+k, y), a, b) < 1.7 for a, b in segs) and not any(math.hypot(x0+k-a, y-b) < R.PEG_CAP/2+1.5 for a, b in keep) and not any(abs(x0+k-a) < 1.8 and abs(y-b) < R.GATE_HALF+1.5 for a, b in gp) for k in range(n+1)]; k = 0
            while k <= n:                                                       # keep every clear stretch of 10 mm or more; a wire may cross in between
                j = k
                while j <= n and clear[j]: j += 1
                if j-1-k >= 10: runs.append((x0+k, x0+j-1, y))
                k = max(j, k+1)
            if sum(r[1]-r[0] for r in runs) > sum(r[1]-r[0] for r in best)+3: best = runs
        rt.dividers += best
    def way(turn):
        """Ribs front to back, or with turn side to side: then x and y change places in here."""
        Wp, Dp = (p.D, p.W) if turn else (p.W, p.D); ribs = []
        Y = np.array([y+.5 for y in range(2, int(Dp-2))]); A = np.array([[*a[:2], *b[:2]] for a, b in segs] or [[-99]*4], float)[:, [1, 0, 3, 2] if turn else [0, 1, 2, 3]]; V = A[:, 2:]-A[:, :2]; LL = np.maximum((V**2).sum(1), 1e-9)
        s2 = [1, 0] if turn else [0, 1]; BX = np.array([(py, px, t.d/2, t.w/2) if turn else (px, py, t.w/2, t.d/2) for (t, px, py, a) in p.parts.values()], float); PG = np.array(keep or [(-99, -99)], float)[:, s2]; GT = np.array(gp or [(-99, -99)], float)[:, s2]; memo = {}
        gx, gy = (R.GATE_HALF+.4, R.GATE_T/2+.9) if turn else (R.GATE_T/2+.4, R.GATE_HALF+.9)          # a gate is wide across the wire and thin along it
        def bad(x):
            """For every y along a rib at x: is something in the way of a foot RIB wide to each side?"""
            k = round(x, 2)
            if k not in memo:
                z = (np.minimum(A[:, 0], A[:, 2]) < x+2) & (np.maximum(A[:, 0], A[:, 2]) > x-2); z[0] = True          # only wires that come near this column
                W = np.stack([np.full(len(Y), x), Y], 1)[:, None, :]-A[None, z, :2]; u = np.clip((W*V[z]).sum(2)/LL[z], 0, 1); d = np.hypot(*np.moveaxis(W-u[..., None]*V[z], 2, 0)).min(1)
                memo[k] = (d < RIB+.55) | ((abs(x-BX[:, 0]) < BX[:, 2]+.7+RIB)[None] & (abs(Y[:, None]-BX[:, 1]) < BX[:, 3]+1.3)).any(1) | (np.hypot(x-PG[:, 0], Y[:, None]-PG[:, 1]) < R.PEG_CAP/2+RIB+.55).any(1) | ((abs(x-GT[:, 0]) < RIB+gx)[None] & (abs(Y[:, None]-GT[:, 1]) < gy)).any(1)
            return memo[k]
        def shoe(x, i, j): return next((h for h in (2.0, 1.6, 1.2, RIB) if not any(bad(x+sx*(h-RIB))[i:j].any() for sx in (-1, 1))), 0)      # half width of the widest shoe that fits
        def feet(x):
            f = [not v for v in bad(x)]; i = 0
            while i < len(f):
                j = i
                while j < len(f) and f[j] == f[i]: j += 1
                if f[i] and (j-i < LEG or (2*shoe(x, i, j))**2*(j-i) < FOOT): f[i:j] = [False]*(j-i)
                i = j
            for x0, x1, yd in ([] if turn else rt.dividers):
                if x0 <= x <= x1: f[min(range(len(Y)), key=lambda i: abs(Y[i]-yd))] = True
            return f
        def grip(x, f):
            """Width squared x length of the weakest foot of this rib."""
            g = [99]; i = 0
            while i < len(f):
                j = i
                while j < len(f) and f[j] == f[i]: j += 1
                if f[i] and j-i >= LEG: g.append((2*shoe(x, i, j))**2*(j-i))
                i = j
            return min(g)
        def gap(f):
            g = m = 0
            for v in f: g = 0 if v else g+1; m = max(m, g)
            return m
        end = Wp-R.WALL_T
        def chain(xs):
            """Fewest ribs from this list that leave no strip of roof wider than the pitch, or None. Ribs stand at least 9 apart."""
            c, at = [], R.WALL_T
            while end-at > R.LID_RIB_PITCH:
                at = max((x for x in xs if at+9 <= x <= at+R.LID_RIB_PITCH), default=None)
                if at is None: return None
                c.append(at)
            return c
        cand = {x/2: feet(x/2) for x in range(2*int(R.WALL_T+9), 2*int(end-9)+1)}; G = {x: max(gap(f), EVEN) for x, f in cand.items()}; P = {x: min(grip(x, f), 65) for x, f in cand.items()}
        span = next((g for g in sorted(set(G.values())) if chain([x for x in cand if G[x] <= g]) is not None), None)                                  # shortest worst span for the whole lid
        if end-R.WALL_T > R.LID_RIB_PITCH:
            assert span is not None, 'no place for the lid ribs'
            ok = [x for x in cand if G[x] <= span]; hold = next(q for q in sorted({P[x] for x in ok}, reverse=True) if chain([x for x in ok if P[x] >= q]) is not None)      # then the strongest feet
            ribs = [(x, cand[x], gap(cand[x])) for x in chain([x for x in ok if P[x] >= hold])]
        return ribs, shoe
    ribs, rt.shoe = way(False); rt.turned = False
    if not cells and max([q[2] for q in ribs] or [0]) > EVEN:                    # without battery cells the ribs may also run side to side
        r2, s2 = way(True)
        if max([q[2] for q in r2] or [0]) < max(q[2] for q in ribs): ribs, rt.shoe, rt.turned = r2, s2, True
    return ribs
def key_feet(x, y, rt, H, h=R.PEG_H+.3):
    """Outlines of the feet a switch post can stand on beside the wires that cross the switch. Feet that a passing nozzle could push over
    are left out, and if the finished post, which stands alone up to the roof of a lid for height H, could be pushed over on them, there are none."""
    from shapely.geometry import LineString, box
    from shapely.ops import unary_union
    near = lambda a, b: min(a[0], b[0]) < x+4 and max(a[0], b[0]) > x-4 and min(a[1], b[1]) < y+4 and max(a[1], b[1]) > y-4          # only wires at this switch: widening all of them at once can take for ever
    w = unary_union([LineString([a[:2], b[:2]]).buffer(.6) for q in rt.wires.values() for a, b in zip(q[1:], q[2:]) if math.dist(a[:2], b[:2]) > .001 and near(a, b)])
    f = box(x-2.8, y-2.8, x+2.8, y+2.8).difference(w).buffer(-.6, join_style=2).buffer(.6, join_style=2); out = []
    for g in getattr(f, "geoms", [f]):
        if g.area > 3:
            a, sx, sy, xx, yy = printcheck.integrals(g); b = g.bounds; cx, cy = sx/a, sy/a
            if min((xx-a*cx*cx)/max(cx-b[0], b[2]-cx), (yy-a*cy*cy)/max(cy-b[1], b[3]-cy))*printcheck.GRIP/(printcheck.PUSH*h) > printcheck.LIMIT+.1: out.append(g)
    if not out: return []
    a, sx, sy, xx, yy = sum(printcheck.integrals(g) for g in out); cx, cy = sx/a, sy/a; tall = H-R.LID_TOP-R.LID_RIM_Z
    m = min((xx-a*cx*cx)/max(cx-x+2.8, x+2.8-cx), (yy-a*cy*cy)/max(cy-y+2.8, y+2.8-cy)); return out if m*printcheck.GRIP/(printcheck.PUSH*tall) > printcheck.LIMIT+.1 else []
def key_post(x, y, rt, z0, z1, H):
    """Post that stops a switch body lifting when its key is pressed. Wires may cross the switch: the post stands beside them and closes above them."""
    zt = R.DECK_Z+R.PEG_H+.4; feet = key_feet(x, y, rt, H); assert feet, "no foot for a switch post"; out = [bx(x-2.8, x+2.8, y-2.8, y+2.8, zt, z1)]
    for g in feet: out.append(cq.Workplane("XY").polyline(list(g.exterior.coords)[:-1]).close().extrude(zt+.1-z0).translate((0, 0, z0)))
    return out
def lid(p, rt):
    """Cap that slides over the tray walls. Printed open side down, exactly as it will be fitted."""
    g = R.LID_GAP+R.LID_T; z0, z1 = R.LID_RIM_Z, p.H; b = cq.Workplane("XY").rect(p.W+2*g, p.D+2*g, centered=False).extrude(z1-z0).edges("|Z").fillet(4+g).faces(">Z").edges().chamfer(1.0).translate((-g, -g, z0))
    inner = cq.Workplane("XY").rect(p.W+2*R.LID_GAP, p.D+2*R.LID_GAP, centered=False).extrude(z1-z0-R.LID_TOP+1).edges("|Z").fillet(4+R.LID_GAP).translate((-R.LID_GAP, -R.LID_GAP, z0-1)); b = b.cut(inner)
    b = b.cut(cq.Workplane("XY").sketch().rect(p.W+2*R.LID_GAP+2, p.D+2*R.LID_GAP+2).vertices().fillet(5+R.LID_GAP).finalize().extrude(2.0, taper=math.degrees(math.atan(.5))).translate((p.W/2, p.D/2, z0-.001)))     # lead-in, rounded like the lid so the corners stay whole
    # Ribs are at most LID_RIB_PITCH apart, so at least one crosses every 51 mm AA cell and keeps it from rising more than 1.1.
    ribs = lid_plan(p, rt); top = R.DECK_Z+R.WALL_ABOVE; add, cut = [], []; ceil = z1-R.LID_TOP
    Dp = p.W if rt.turned else p.D; rb = (lambda a, b, c, d, e, f: bx(c, d, a, b, e, f)) if rt.turned else bx
    for x, free, gmax in ribs:
        add += [rb(x-RIB, x+RIB, R.WALL_T+.4, Dp-R.WALL_T-.4, z0, ceil+.2), rb(x-RIB, x+RIB, -R.LID_GAP-.2, Dp+R.LID_GAP+.2, top+OVER, ceil+.2)]; i = 0      # above the tray walls the rib joins the lid walls
        while i < len(free):
            if free[i]:                                                          # foot: as wide a shoe as the wires, pegs and gates around it allow
                j = i
                while j < len(free) and free[j]: j += 1
                hw = rt.shoe(x, i, j)
                if hw and j-i >= LEG: add.append(rb(x-hw, x+hw, max(2+i, R.WALL_T+.4), min(2+j, Dp-R.WALL_T-.4), z0, z0+3.2))
                i = j; continue
            j = i
            while j < len(free) and not free[j]: j += 1
            y0, y1 = 2+i, 2+j; h = R.DECK_Z+R.PEG_H+1.1
            for (t, px, py, a) in p.parts.values():
                u, v, hu, hv = (py, px, t.d/2, t.w/2) if rt.turned else (px, py, t.w/2, t.d/2)
                if abs(x-u) < hu+1.5 and v-hv-1.5 < y1 and v+hv+1.5 > y0: h = max(h, R.DECK_Z+t.proud+1.1)
            if not i or j == len(free): h = max(h, top+OVER)                      # the outer end has no foot: it may only start where the lid wall carries it
            cut.append(rb(x-RIB-.4, x+RIB+.4, y0 if i else 0, y1 if j < len(free) else Dp, z0-1, min(h, ceil-.8))); i = j
    if cut: add = [fuse(add).cut(fuse(cut))]
    for x0, x1, y in rt.dividers: add += [bx(x0, x1, y-.8, y+.8, z0, ceil+.2), bx(x0, x1, y-1.2, y+1.2, z0, z0+3.2)]
    for r, (t, x, y, a) in p.parts.items():
        if t.key: add += key_post(x, y, rt, z0, ceil+.2, p.H)
    for i in range(0, len(add), 40): b = b.union(fuse(add[i:i+40]))
    for x0, x1, zz0, zz1 in port_boxes(p, grow=1.8): b = b.cut(bx(x0, x1, p.D-R.WALL_T+.1, p.D+g+1, z0-1, zz1))
    for x0 in (p.W*.2, p.W*.7):
        for y0, s in ((-R.LID_GAP, -1), (p.D+R.LID_GAP, 1)): b = b.cut(cq.Workplane("YZ").polyline([(-s*.01, -.2), (s*.5, .8), (s*.5, 1.5), (-s*.01, 2.5)]).close().extrude(13).translate((x0-6.5, y0, 11.0)))
    return b, ribs
