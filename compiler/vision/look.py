"""The machine's eyes. look(what, image, job_info) -> dict(ok, dx, dy, dtheta, why, ...). numpy and opencv only, no learned model.
Tuned and measured on SYNTHETIC pictures only (render.py). No real photo has been through it. When unsure it refuses: ok = False stops the job, a wrong ok spoils the product.

job_info: dict(job=jobinfo.Job, cam=camera.Camera, pos=(X, Y, Z) of the head datum, or a list of them with a list of pictures; jobinfo.views() says where to stand)
  part: ref=, empty=[(picture, pose), ...] of the tray before parts went in (small parts)   wire: wire=, laid=[wires already laid], parts={ref: (dx, dy, dtheta)} from earlier looks
dx, dy, dtheta: shift of the part (or lid) from its nominal place, mm and radians, tray axes, counter-clockwise seen from above."""
import math
import numpy as np, cv2
from jobinfo import R, LIB, RW, Job, views        # noqa: F401  (views is part of the interface)
from camera import Camera, calibrate, rectify     # noqa: F401
DECK = R.DECK_Z
T = dict(                                          # every threshold in one place; tuned on the 'tune' pictures of evaluate.py
    part_conf=.50, part_frac=.60, pad_seen=.17, pad_off=.13, pad_off2=.20, turned=.12, tone=.05, size=.17, body=.27, changed=.45, strip=.15, shift_max=R.ALIGN_MAX, rms=.075, rms2=.16, pitch=.15, chip=(.12, .06, .25),
    cell_side=.12, cell_nub=.10,
    peg=.9, peg_rel=.25, peg_like=.32, peg_med=2.2, pocket_med=.30, pocket=.10, pocket_rel=.66, string=4.8, gap=6.0, pair=5.8, blob=11.0, blob_area=.05,
    leg=.5, wire_z=3.0, wire_tol=.25, wire_sigma=.12, moved=.30,
    lid_score=.16, lid_max=.6, lid_bed_max=1.0, lid_dz=1.0, lid_lift=1.0, lid_rms=.2,
    focus=.165, comb_off=.07, comb_used=.075, comb_lum=150, comb_dark=.62, comb_tone=.33, bed_blob=9.2, bed_floor=.022, bed_rough=.08, bed_area=3.0)

def answer(ok, why="", dx=0.0, dy=0.0, dtheta=0.0, **k): return dict(ok=bool(ok), dx=float(dx), dy=float(dy), dtheta=float(dtheta), why=why, **k)
def rotm(a): return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
def parab(a, b, c): d = a+c-2*b; return 0.0 if d > -1e-9 else float(np.clip(.5*(a-c)/d, -.5, .5))

def grads(im, sigma=1.0, signed=False):
    """Edge strength along x and along y, 0..1, the same for weak and strong contrast (so one glaring pad cannot outvote the others). signed: + where it gets brighter to the right / downwards."""
    f = cv2.GaussianBlur(im, (0, 0), sigma).astype(np.float32); gx, gy = cv2.Sobel(f, cv2.CV_32F, 1, 0, ksize=3), cv2.Sobel(f, cv2.CV_32F, 0, 1, ksize=3); m = gx*gx+gy*gy
    if m.ndim == 3: i = m.argmax(2)[..., None]; gx, gy, m = (np.take_along_axis(q, i, 2)[..., 0] for q in (gx, gy, m))
    m = np.sqrt(m); k = max(8.0, 2.5*float(np.median(m[::3, ::3]))); ex, ey = gx/(m+k), gy/(m+k); return (ex, ey) if signed else (np.abs(ex), np.abs(ey))

# ================================================================ part
def pad_list(t, a, turned=False): k = (-1 if a else 1)*(-1 if turned else 1); return np.array([(k*q[1], k*q[2], q[3], q[4]) for q in t.pads], float)
def coarse(Ex, Ey, pads, ppm, rng, angs):
    """Best places of a pad pattern: correlates drawn pad outlines with the edge pictures for all shifts within rng and all angles."""
    H, W = Ex.shape; r = int(round(rng*ppm)); hx = (np.abs(pads[:, 0])+pads[:, 2]/2).max()*1.03+.2; hy = (np.abs(pads[:, 1])+pads[:, 3]/2).max()*1.03+.2; ext = math.hypot(hx, hy)*0+max(hx, hy)*math.sin(max(abs(angs[0]), abs(angs[-1])))
    w, h = (min(int((q+ext)*ppm), (s_-1)//2-r) for q, s_ in ((hx, W), (hy, H))); cx, cy = (W-1)/2, (H-1)/2; x0, y0 = int(cx-w)-r, int(cy-h)-r; sub = np.s_[max(y0, 0):y0+2*(h+r)+2, max(x0, 0):x0+2*(w+r)+2]; A, B = Ex[sub], Ey[sub]; ox, oy = max(x0, 0), max(y0, 0); tw, th = A.shape[1]-2*r, A.shape[0]-2*r; out = []
    for a in angs:
        tx, ty = np.zeros((th, tw), np.float32), np.zeros((th, tw), np.float32); M = rotm(a); n = 0
        for x, y, pw, ph in pads:
            for sx, sy, hor in ((-1, 0, 0), (1, 0, 0), (0, -1, 1), (0, 1, 1)):
                c = np.array([x+sx*pw/2, y+sy*ph/2]); e = np.array([pw*.32, 0]) if hor else np.array([0, ph*.32]); L = np.array([c-e, c+e]) @ M.T; q = np.c_[cx+L[:, 0]*ppm, cy-L[:, 1]*ppm]-(ox+r, oy+r); l = 2*np.hypot(*e)*ppm
                cv2.line(ty if hor else tx, *[tuple(int(v) for v in np.round(p*16)) for p in q], 1.0/max(l, 1), 1, cv2.LINE_AA, 4); n += 1
        S = (cv2.matchTemplate(A, tx, cv2.TM_CCORR)+cv2.matchTemplate(B, ty, cv2.TM_CCORR))/n; _, v, _, (i, j) = cv2.minMaxLoc(S); out.append((v, (i-r)/ppm, -(j-r)/ppm, a, S))
    v, x, y, a, S = max(out, key=lambda q: q[0]); m = (S > v-.12*(v-np.median(S))).astype(np.uint8); _, lab = cv2.connectedComponents(m); i, j = int(round(x*ppm))+r, int(round(-y*ppm))+r; q = lab == lab[j, i]; w = (S-S[q].min()+1e-6)*q; Y, X = np.mgrid[0:S.shape[0], 0:S.shape[1]]
    return (v, ((w*X).sum()/w.sum()-r)/ppm, -((w*Y).sum()/w.sum()-r)/ppm, a, S), out         # middle of the top: frames printed round the pads make it flat, not sharp
def pad_fit(E, pads, pose, ppm, span=.24, board=(True, True), hole=False, nb=99, signed_body=True):
    """Each pad on its own: where is its outline near the given pose? Returns centres (part frame), scores 0..1. All pads share one size error (same batch, same board)."""
    Ex, Ey = E; dx, dy, a = pose; H, W = Ex.shape; st = .04; n = len(pads); M = rotm(a); half = pads[:, 2:].max()/2*1.15+span+.08; k = int(half/st); g = np.arange(-k, k+1)*st; X, Y = np.meshgrid(g, -g); P = pads[:, None, None, :2]+np.stack([X, Y], -1)[None]; Q = P @ M.T+(dx, dy); mx, my = ((W-1)/2+Q[..., 0]*ppm).astype(np.float32).reshape(n*(2*k+1), -1), ((H-1)/2-Q[..., 1]*ppm).astype(np.float32).reshape(n*(2*k+1), -1)
    ex, ey = (cv2.remap(e, mx, my, cv2.INTER_LINEAR).reshape(n, 2*k+1, 2*k+1) for e in (Ex, Ey)); cs = np.arange(-int(span/st), int(span/st)+1); sc = np.arange(.82, 1.19, .06)
    px = np.stack([ex[i][np.abs(g) <= pads[i, 3]*.33].mean(0) for i in range(n)]); py = np.stack([ey[i][:, np.abs(g) <= pads[i, 2]*.33].mean(1)[::-1] for i in range(n)])        # profiles over x and over y (up)
    def pairs(p, size, two):
        o = np.empty((len(sc), n, len(cs)), np.float32)
        for s, f in enumerate(sc):
            for i in range(n): h = size[i]*f/2/st; b = p[i]; at = np.arange(2*k+1); l, u = np.interp(k+cs-h, at, b), np.interp(k+cs+h, at, b); m = np.abs(l-u)/2 if two or (i >= nb and signed_body) else .7*np.maximum(np.abs(l), np.abs(u))+.3*np.minimum(np.abs(l), np.abs(u)); o[s, i] = m-.35*np.abs(b).mean()        # pads inside a board are brighter or darker than it on both sides
        return o
    hx = np.stack([ex[i][np.abs(g) <= .2].mean(0) for i in range(n)]); hy = -np.stack([ey[i][:, np.abs(g) <= .2].mean(1)[::-1] for i in range(n)]); r = []
    for p, sz, two, ho in ((px, pads[:, 2], board[0], hx), (py, pads[:, 3], board[1], hy)):
        S = pairs(p, sz, two)-.4*np.abs(sc-1)[:, None, None]
        if hole: S = S+.8*np.max([[(np.interp(k+cs+h/st, np.arange(2*k+1), b)-np.interp(k+cs-h/st, np.arange(2*k+1), b)).clip(0)/2 for b in ho] for h in (.4, .45, .5, .55)], 0)[None]        # the drilled hole is dark and in the middle
        tot = np.sort(S, 1)[:, n//4:].mean(1) if n > 2 else S.mean(1); G = tot-1.6*np.abs(cs*st)[None]; s, c0 = np.unravel_index(G.argmax(), G.shape)          # first the whole group, then each pad near it
        q = S[s]-1.2*np.abs(cs-cs[c0])[None]*st; j = np.clip(q.argmax(1), 1, len(cs)-2); r.append(([(cs[v]+parab(*q[i, v-1:v+2]))*st for i, v in enumerate(j)], q[np.arange(n), j], sc[s]))
    return pads[:, :2]+np.c_[r[0][0], r[1][0]], np.minimum(np.minimum(r[0][1], r[1][1])*1.6, (r[0][1]+r[1][1])/2), (r[0][2], r[1][2])
def rigid(A, B, w, amax):
    """weighted turn and shift that brings A onto B"""
    w = w/w.sum(); a, b = w @ A, w @ B; U, V = A-a, B-b; s = (w*(U[:, 0]*V[:, 1]-U[:, 1]*V[:, 0])).sum(); c = (w*(U*V).sum(1)).sum(); t = float(np.clip(math.atan2(s, c), -amax, amax)) if c > .3 else 0.0; return t, b-rotm(t) @ a
def refine(E, pads, pose, ppm, amax, board, hole, n0):
    """Robust rigid fit: pads that disagree with the others lose their vote."""
    dx, dy, a = pose; lim = T["pad_off"] if len(pads) > 2 else T["pad_off2"]                    # end caps of chips are longer or shorter than drawn
    for it in range(3):
        C, s, sz = pad_fit(E, pads, (dx, dy, a), ppm, .24 if it == 0 else .16, board, hole, n0, len(pads) != n0+1 or pads[-1, 2] != 5.0 or pads[-1, 3] != 9.0); tgt = C @ rotm(a).T+(dx, dy); w = np.maximum(s, .01)**2; ok = np.ones(len(pads), bool); best = None
        if len(pads) > 2:                                                                  # start from the pair of pads most others agree with
            I = np.argsort(-s)[:9]
            for i in range(len(I)):
                for j in range(i):
                    if math.dist(pads[I[i], :2], pads[I[j], :2]) < 2.4: continue
                    ij = [I[i], I[j]]; t, d = rigid(pads[ij, :2], tgt[ij], np.ones(2), amax); e = np.hypot(*(pads[:, :2] @ rotm(t).T+d-tgt).T); v = (w*np.maximum(0, 1-(e/.12)**2)).sum()
                    if best is None or v > best[0]: best = (v, e)
            ok = best[1] < lim if best else ok
        for _ in range(3): t, d = rigid(pads[ok, :2], tgt[ok], w[ok], amax) if ok.any() else (a, np.array([dx, dy])); e = np.hypot(*(pads[:, :2] @ rotm(t).T+d-tgt).T); ok = e < lim
        dx, dy, a = float(d[0]), float(d[1]), t
    good = (s > T["pad_seen"]) & (e < lim); body = bool(good[n0:].all()); s0 = s; good, s, e = good[:n0], s[:n0], e[:n0]; return dict(body=body, body_s=float(s0[n0:].mean()) if len(s0) > n0 else 1.0, pose=(dx, dy, a), good=good, s=s, e=e, sum=float((s*good).sum()), rms=float(np.sqrt((e[good]**2).mean())) if good.any() else 9.0, size=sz)
def match(E, e2, t, rot, turned, ppm, rng, reach, amax):
    pads = pad_list(t, rot, turned); n0 = len(pads); chip = t.kind in ("r", "c", "d", "led"); body = chip or t.name == "WS2812B" or t.kind == "clip"; pads = np.r_[pads, [(0, 0, t.w, t.d)]] if body else pads        # the outline of a small body is as good a mark as its pads
    board = (True, True) if t.hole or t.kind in ("clip", "hub") else (True, False) if chip else (False, True) if t.kind == "switch" else (False, False)
    st = min(.02, .10/reach); n = max(1, int(math.ceil(amax/st))); (v, x, y, a, S), al = coarse(*e2, pads, ppm/2, rng, np.arange(-n, n+1)*amax/n); f = refine(E, pads, (x, y, a), ppm, amax*1.15, board, t.hole, n0); f["coarse"] = v; return f

def box_fit(E, t, pose, ppm, amax, span=.45):
    """Pose of a bright body from its four edges alone. Along every side the place where it gets darker outwards is looked up at many points. One square, free to be a little
    larger or smaller than drawn, is laid through all of them, and points that do not fit it lose their vote. Returns (pose, least share of fitting points of a side, least strength of a side, size error), or None."""
    H, W = E[0].shape; dx, dy, a = pose; g = np.arange(-span, span+.01, .02); s = np.linspace(-.42, .42, 43)
    for it in range(4):
        M = rotm(a); rows = []; near = span if it == 0 else .22
        for ax, v in ((0, -1), (0, 1), (1, -1), (1, 1)):
            half, side = (t.w/2, t.d) if ax == 0 else (t.d/2, t.w); n = M @ (np.array([v, 0.]) if ax == 0 else np.array([0., v])); u = M @ (np.array([0., 1.]) if ax == 0 else np.array([1., 0.]))
            Q = np.array([dx, dy])+n*half+(s*side)[:, None, None]*u+g[None, :, None]*n; mx, my = ((W-1)/2+Q[..., 0]*ppm).astype(np.float32), ((H-1)/2-Q[..., 1]*ppm).astype(np.float32)
            out = -(cv2.remap(E[0], mx, my, cv2.INTER_LINEAR)*n[0]-cv2.remap(E[1], mx, my, cv2.INTER_LINEAR)*n[1])                    # row numbers grow downwards
            c = int((out.mean(0)-.25*np.abs(g)).argmax()) if it == 0 else len(g)//2; o = np.where(np.abs(g-g[c]) <= near, out, -9)-(1.0 if it == 0 else .5)*np.abs(g-g[c])[None]; j = np.clip(o.argmax(1), 1, len(g)-2)
            for k, y in enumerate(s*side): rows.append((v*(ax == 0), v*(ax == 1), -v*y if ax == 0 else v*y, ax == 0, ax == 1, g[j[k]], max(float(out[k, j[k]]), 0), 2*ax+(v > 0)))
        R_ = np.array(rows, float); A, e, q, sd = R_[:, :5], R_[:, 5], R_[:, 6], R_[:, 7]; w = q*(q > .12); keep = np.diag([0, 0, .02, .2, .2])*max(w.sum(), 1e-6)*.05; x = np.zeros(5)
        for lim in (.30, .15, .08, .06, .06):
            r = e-A @ x; ww = w*np.maximum(0, 1-(r/lim)**2)**2 if lim < .3 else w; x = np.linalg.solve((A*ww[:, None]).T @ A+keep+1e-6*np.eye(5), (A*ww[:, None]).T @ e)
        d = M @ x[:2]; dx += d[0]; dy += d[1]; a = float(np.clip(a+x[2], -amax, amax))
    ok = (np.abs(e-A @ x) < .05) & (q > .12); share = [ok[sd == k].mean() for k in range(4)]
    if min(share) < .2: return None
    return (float(dx), float(dy), a), float(min(share)), float(min(q[ok & (sd == k)].mean() for k in range(4))), float(2*np.abs(x[3:]).max())
def look_part(ims, info):
    job, cam, ref = info["job"], info["cam"], info["ref"]
    if ref not in job.parts: return answer(False, f"{ref} is not in this product")
    t, x, y, rot = job.parts[ref]
    if t.kind == "cell": return look_cell(ims, info)
    im = ims[0]; info["pos"] = info["pos"][0]
    ppm = 20.0; bx, by = job.bed(x, y); span = max(t.w, 2*max(abs(q[1])+q[3]/2 for q in t.pads))+4.2, max(t.d, 2*max(abs(q[2])+q[4]/2 for q in t.pads))+4.2; roi, seen = rectify(im, cam, info["pos"], bx-span[0]/2, by-span[1]/2, *span, ppm, DECK)
    if seen.mean() < .97: return answer(False, f"{ref} is not fully in the picture")
    E = grads(roi, 1.2, True); q = [np.abs(e)-.8*cv2.blur(np.abs(e), (41, 41)) for e in E]; e2 = [cv2.resize(cv2.GaussianBlur(e, (0, 0), 2.0), None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA) for e in q]; reach = max(1.0, max(math.hypot(a[1], a[2]) for a in t.pads)); amax = min(.14, .8/max(reach, t.d/2)) if len(t.pads) > 1 else .10
    P = pad_list(t, rot); f = match(E, e2, t, rot, False, ppm, 1.0, reach, amax); n = len(P); dx, dy, th = f["pose"]; good = int(f["good"].sum()); frac = good/n; mean = float(np.sort(f["s"])[n//4:].mean())
    edge = box_fit(E, t, f["pose"], ppm, amax) if t.name == "WS2812B" else None               # tin pads on a white body hardly show and may mislead: its four edges do not
    if edge and edge[1] >= .5 and edge[3] < .30: f["pose"] = edge[0]; dx, dy, th = edge[0]
    else: edge = None
    metal, dark = tone(roi, P, f["pose"], ppm, t); conf = float(np.clip(frac*min(1, mean/.38)*math.exp(-(f["rms"]/(.12 if n > 2 else .3))**2), 0, 1)); names = [q[0] for q in t.pads]; k = dict(ref=ref, _body=(f["body"], round(f["body_s"], 2)), _size=[round(float(v), 2) for v in f["size"]], confidence=round(conf, 3), pads_seen=good, pads=n, missing=[a for a, g in zip(names, f["good"]) if not g], rms=round(f["rms"], 3), tone=round(metal, 3))
    sym = np.abs(pad_list(t, rot, True)[:, None, :2]-P[None, :, :2]).sum(2).min(1).max() < .05; k["turn_checked"] = not sym; k["same_look"] = [m for m, u in LIB.items() if m != t.name and len(u.pads) == n and all(min(abs(a[1]-b[1])+abs(a[2]-b[2])+abs(a[3]-b[3])+abs(a[4]-b[4]) for b in t.pads) < .15 for a in u.pads)]
    if not sym:                                                                            # does the pattern fit better the other way round?
        Q = pad_list(t, rot, True); g = match(E, e2, t, rot, True, ppm, 1.0, reach, amax); a, b = (q[:, :2] @ rotm(h["pose"][2]).T+h["pose"][:2] for q, h in ((P, f), (Q, g))); d = np.hypot(*(a[:, None]-b[None]).transpose(2, 0, 1)); oa, ob = d.min(1) > .7, d.min(0) > .7      # pads that only one of the two ways explains
        lead = float((f["s"][oa].mean() if oa.any() else 0)-(g["s"][ob].mean() if ob.any() else 0)) if g["good"].mean() >= .6 else 1.0; k["way_round"] = round(lead, 3)
        if lead < -T["turned"]: return answer(False, f"{ref} looks turned by 180 degrees", **k)
        if lead < T["turned"]: return answer(False, f"cannot tell which way round {ref} lies", **k)
    if t.hole or t.kind == "clip":                                                         # rows of like pads also fit one pitch further on: is there a pad past the end of the row, and none at its start?
        for v in (-1, 1):
            c = v*(2.54 if t.hole else (t.d-t.pads[0][4])/2); ro = rectify(im, cam, info["pos"], bx-span[0]/2, by-span[1]/2+c, *span, ppm, DECK)[0]; Eo = grads(ro, 1.2, True); eo = [cv2.resize(cv2.GaussianBlur(np.abs(e)-.8*cv2.blur(np.abs(e), (41, 41)), (0, 0), 2.0), None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA) for e in Eo]
            g = match(Eo, eo, t, rot, False, ppm, .6, reach, amax); d = np.hypot(*(P[:, None, :2]-P[None, :, :2]-(0, c)).transpose(2, 0, 1)); lead = float(f["s"][d.min(1) > .7].mean()-g["s"][d.min(0) > .7].mean()) if t.hole else f["sum"]+f["body_s"]-g["sum"]-g["body_s"]*g["body"]; k["pitch_lead"] = round(min(lead, k.get("pitch_lead", 99.0)), 2)
            if lead < T["pitch"]: return answer(False, f"{ref} lies about {abs(c):.1f} mm off, one step of its pads", **k)
    if n > 4:                                                                              # another board of the library with a similar outline?
        for m, u in LIB.items():
            if m == t.name or len(u.pads) < 5 or abs(u.w-t.w) > 3 or abs(u.d-t.d) > 3: continue
            g = match(E, e2, u, rot, False, ppm, 1.0, reach, amax)
            if g["sum"] > 1.04*f["sum"] and g["good"].mean() > .7: return answer(False, f"{ref} looks like a {m}, not a {t.name}", **k)
    if t.kind in ("r", "c", "d", "led"):                                                    # chips differ in size only: does another size fit better?
        for m, u in LIB.items():
            if u.kind not in ("r", "c", "d", "led") or abs(u.d-t.d) < .5: continue
            g = match(E, e2, u, rot, False, ppm, 1.0, reach, amax); a, b = (h["body_s"]+h["s"].mean() for h in (f, g)); k["size_lead"] = round(a-b, 2)
            if g["body"] and b > a+T["size"]: return answer(False, f"{ref} has the size of a {m}, not a {t.name}", **k)
    strong = edge is not None and (f["body"] or edge[2] > .5 and edge[3] < .15); k["edge"] = edge and [round(v, 2) for v in edge[1:]]
    if strong: conf = k["confidence"] = max(conf, round(min(1.0, edge[1]+.1)*.95, 3))
    if not strong and frac < T["part_frac"] or (not strong and n <= 4 and good < min(n, 3) and n != 1) or (good < 1 and not strong) or conf < T["part_conf"]: return answer(False, f"{ref}: {t.name} not recognised ({good} of {n} pads fit, confidence {conf:.2f}): missing, wrong part or hidden", **k)
    if not strong and (not f["body"] or f["body_s"] < T["body"]): return answer(False, f"{ref}: outline does not fit a {t.name} (missing or wrong size)", **k)
    if t.hole:
        if metal < T["tone"]: return answer(False, f"{ref}: pad outlines but no pads", **k)
    else:                                                                                  # an empty pocket is a small dark-edged rectangle too: only the picture of the empty tray settles it
        if not info.get("empty"): return answer(False, f"{ref}: needs the tray picture taken before placing", **k)
        n0b = t.kind not in ("switch", "hub"); c = changed(im, info["pos"], info["empty"], cam, (bx, by), t, P, f["pose"]); k["changed"] = [round(v, 2) for v in c[:2]]; k["cap"] = [round(v, 3) for v in c[2]]
        if c[0] < T["changed"] and not (c[0] > .2 and f["body_s"] > .5 and n0b): return answer(False, f"{ref}: pocket looks as empty as before", **k)
        if t.kind in ("r", "c", "d", "led") and all(abs(v) < w for v, w in zip(c[2], T["chip"])): return answer(False, f"{ref}: pocket only looks lighter or darker than before, no chip in it", **k)
        if c[1] < T["strip"] and t.kind != "clip": return answer(False, f"{ref}: outline does not fit a {t.name} (wrong part)", **k)
    if not strong and f["rms"] > (T["rms"] if n > 2 else T["rms2"]): return answer(False, f"{ref}: pads do not line up with the drawing ({f['rms']:.2f} mm)", **k)
    sh = max(math.hypot(dx-th*b, dy+th*a) for a, b in P[:, :2])
    if sh > T["shift_max"]: return answer(False, f"{ref} lies {sh:.2f} mm off, limit {T['shift_max']:.2f}", dx, dy, th, **k)
    return answer(True, "", dx, dy, th, **k)
def changed(im, pos, empty, cam, at, t, P, pose):
    """Compares the pocket now with the picture of the empty tray. Returns the share of the part's body that looks different, the least share over its four edge strips, and how it differs: ends against middle, colour of the middle, brightness of the middle (an empty pocket seen in other light changes in brightness alone, and little)."""
    im0, pos0 = max(empty, key=lambda q: -np.hypot(*((cam.centre(q[1])[:2]-at)/(16, 9)))); ppm = 16.0; w, d = t.w+5, t.d+5; a, b = (cv2.GaussianBlur(rectify(i, cam, p, at[0]-w/2, at[1]-d/2, w, d, ppm, DECK)[0], (0, 0), 1.6).astype(np.float32)+8 for i, p in ((im, pos), (im0, pos0)))
    H, W = a.shape[:2]; Y, X = np.mgrid[0:H, 0:W].astype(np.float32); X = (X-(W-1)/2)/ppm-pose[0]; Y = ((H-1)/2-Y)/ppm-pose[1]; c, s = math.cos(pose[2]), math.sin(pose[2]); X, Y = X*c+Y*s, -X*s+Y*c; ring = np.maximum(np.abs(X)-t.w/2, np.abs(Y)-t.d/2) > 1.4; g = np.log(a)-np.log(b); g -= np.median(g[ring], 0); m = np.abs(g).max(2); e = m > np.clip(3*np.median(m[ring]), .07, .25)
    u, v = np.abs(X) < t.w/2-.1, np.abs(Y) < t.d/2-.1; q = .25; S = [u & (np.abs(Y-sy*(t.d/2-.1-q)) < q) for sy in (-1, 1)]+[v & (np.abs(X-sx*(t.w/2-.1-q)) < q) for sx in (-1, 1)]; mid = np.median(g[(np.abs(X) < t.w*.3) & (np.abs(Y) < t.d*.18)], 0); cap = [np.median(g[(np.abs(X-q[0]) < q[2]*.3) & (np.abs(Y-q[1]) < q[3]*.35)], 0) for q in P]; return float(e[u & v].mean()), float(min(e[m].mean() for m in S)), (float(min(np.abs(c-mid).max() for c in cap)), float(np.abs(mid-mid.mean()).max()), float(mid.mean()))
def tone(roi, P, pose, ppm, t):
    """How different pads are from what lies between them, 0 = same surface."""
    f = cv2.GaussianBlur(roi, (0, 0), 1.0).astype(np.float32); H, W = roi.shape[:2]; M = rotm(pose[2])
    def at(Q): q = np.asarray(Q) @ M.T+pose[:2]; return cv2.remap(f, ((W-1)/2+q[:, 0]*ppm).astype(np.float32)[None], ((H-1)/2-q[:, 1]*ppm).astype(np.float32)[None], cv2.INTER_LINEAR)[0]
    g = np.linspace(-.3, .3, 5); G = np.stack(np.meshgrid(g, g), -1).reshape(-1, 2); d = []
    for x, y, w, h in P:
        a = at((x, y)+G*(w, h)); s = -np.sign(x) if abs(x) > .1 else 0; v = -np.sign(y) if abs(y) > .1 and s == 0 else 0
        if s == 0 and v == 0: s = 1
        b = at((x, y)+np.array([s*(w/2+.35), v*(h/2+.3)])+G*(.3, .3)); q = [b] if t.hole or t.w > 4 else [b, at((x-(w/2+.95), y)+G*(.4, .4)), at((x+w/2+.95, y)+G*(.4, .4))]; d.append(max(np.abs(np.median(a, 0)-np.median(v, 0)).max()/(np.median(a)+np.median(v)+12) for v in q))        # chips: also against the floor beside them
    return float(np.median(d)), d

def look_cell(ims, info):
    """An AA cell in its trough, seen from above each end (from the middle the cell's own round top hides the nub): both long sides, and the + nub sticking out on the correct end."""
    job, cam, ref = info["job"], info["cam"], info["ref"]; t, x, y, rot = job.parts[ref]; bx, by = job.bed(x, y); z = DECK+t.proud-7.25; ppm = 16.0; plus = 1 if rot else -1; end = {}; sides = []; dys = []
    for im, pos in zip(ims, info["pos"]):
        s = 1 if cam.centre(pos)[0] > bx else -1; roi, seen = rectify(im, cam, pos, bx+s*22-7, by-9.5, 14, 19, ppm, z)                 # plane of the cell's axis, where its outline is
        if seen.mean() < .97: continue
        Ex, Ey = grads(roi, 1.2, True); H, W = Ex.shape; Ex = Ex if s > 0 else -Ex[:, ::-1]; Ey = Ey if s > 0 else Ey[:, ::-1]; f = np.abs(Ey[:, int(.5*ppm):int(6.5*ppm)].mean(1)); n = int(1.2*ppm); o = np.arange(-n, n+1); base = np.median(f)          # columns now run outwards from 15 to 29 mm
        v = f[int(H/2-7.1*ppm)+o]+f[int(H/2+7.1*ppm)+o]; i = int(v.argmax()); sides.append(float(min(f[int(H/2-7.1*ppm)+o[i]], f[int(H/2+7.1*ppm)+o[i]])-base)); dy = -o[i]/ppm; dys.append(dy); yc = H/2-dy*ppm; Y, _ = np.mgrid[0:H, 0:W]; d = np.abs(Y[:, 0]-yc)/ppm
        f3 = cv2.GaussianBlur(roi, (0, 0), 1.2).astype(np.float32); f3 = f3 if s > 0 else f3[:, ::-1]; c0, c1 = int((24.9-15)*ppm), int((25.6-15)*ppm); mid = np.median(f3[d < 1.6][:, c0:c1], 0); rim = np.median(f3[(d > 3.8) & (d < 5.4)][:, c0:c1], 0)
        end[s] = float((np.abs(mid-rim).max(1)/(mid.max(1)+rim.max(1)+25)).mean())        # just past the end: nub against trough floor, or floor against floor
    k = dict(ref=ref, side=round(min(sides), 3) if sides else 0, nub_plus=round(float(end.get(plus, np.nan)), 3), nub_minus=round(float(end.get(-plus, np.nan)), 3)); k["confidence"] = round(min(1.0, max(0, k["side"])*2), 3)
    if len(sides) < 2: return answer(False, f"{ref}: needs one picture above each end of the cell", **k)
    if k["side"] < T["cell_side"]: return answer(False, f"{ref}: no cell in the trough", **k)
    dy = float(np.mean(dys)); a, b = end[plus], end[-plus]
    if a-b < T["cell_nub"]: return answer(False, f"{ref}: cell the wrong way round" if b-a > T["cell_nub"] else f"{ref}: cannot see which end of the cell is +", 0, dy, **k)
    if abs(dy) > 1.0: return answer(False, f"{ref}: cell lies {dy:.1f} mm off", 0, dy, 0, **k)
    return answer(True, "", 0, dy, 0, **k)

# ================================================================ tray
def para(P, dz, c, z=DECK):
    """where a point dz above plane z seems to lie on that plane, seen from lens position c"""
    h = c[2]-z; return c[:2]+(np.asarray(P, float)-c[:2])*h/(h-dz)
def view_box(cam, pos, z, m=.6):
    uv = [(m*20, m*20), (cam.w-m*20, m*20), (cam.w-m*20, cam.h-m*20), (m*20, cam.h-m*20)]; q = cam.unproject(uv, pos, z); return max(q[0, 0], q[3, 0]), min(q[1, 0], q[2, 0]), max(q[2, 1], q[3, 1]), min(q[0, 1], q[1, 1])
def ring_score(im, cam, pos, x, y, z, r=1.3):
    """Signed edge round a circle at height z, in units of the noise around it."""
    a = np.arange(48)*2*math.pi/48; rr = np.arange(.7, 2.0, .05); best = 0; k = len(rr); P = np.stack([x+np.outer(np.cos(a), rr), y+np.outer(np.sin(a), rr), np.full((48, k), z)], -1).reshape(-1, 3); uv = cam.project(P, pos).astype(np.float32).reshape(48, k, 2); p = cv2.remap(im, uv[..., 0], uv[..., 1], cv2.INTER_LINEAR).astype(np.float32).mean(2); p = p/(p.mean()+6)
    g = np.gradient(cv2.GaussianBlur(p, (0, 0), 1.0), axis=1).reshape(8, 6, k).mean(1)                                      # 8 arcs
    lo = (rr > 1.08) & (rr < 1.52); on = np.abs(g[:, lo]).max(1); off = np.sqrt((g[:, ~lo]**2).mean())+.004; return float(np.sort(on)[2:].mean()/off), g[:, 6:18]
def side_score(E, x0, y0, W, H, ppm, box):
    """edge evidence along the four sides of a rectangle, best of +/-0.4 mm"""
    Ex, Ey = E; a, b, c, d = box; n = int(.45*ppm); out = []
    for v in (a, b): i = int(round((v-x0)*ppm)); r0, r1 = int((y0+H-d)*ppm)+3, int((y0+H-c)*ppm)-3; q = Ex[max(r0, 0):max(r1, 1), max(i-n, 0):i+n+1]; out.append(float(q.mean(0).max()) if q.size and q.shape[0] > 3 else None)
    for v in (c, d): i = int(round((y0+H-v)*ppm)); c0, c1 = int((a-x0)*ppm)+3, int((b-x0)*ppm)-3; q = Ey[max(i-n, 0):i+n+1, max(c0, 0):max(c1, 1)]; out.append(float(q.mean(1).max()) if q.size and q.shape[1] > 3 else None)
    return out
def stray(g, valid, ppm, line_thr, blob_thr, area, orient=20, seg=1.0, chain=3, pts=None, pair_thr=5.8, lattice=()):
    """Things that do not belong: strings and blobs in a surface that should be plain. Returns [(kind, col, row, strength, size)].
    A string is a chain of short collinear pieces, all brighter or all darker than their sides; shadows of pegs are short and curved and do not make a chain. pts: pegs (pixels); strings mostly run from peg to peg, so every pair is also tested along its whole length. lattice: pixel steps from peg to like peg; a blob that repeats with them is shadow.
    Every direction has its own noise level, which allows for raster lines (a string that runs along the raster is therefore hard to see)."""
    v = valid.astype(np.float32); w = cv2.GaussianBlur(v, (0, 0), 1.2*ppm)+1e-4; base = cv2.GaussianBlur(g*v, (0, 0), 1.2*ppm)/w; q = np.where(valid, g/(base+8)-1, 0).astype(np.float32); out = []; ok = cv2.erode(valid.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
    if ok.sum() < 200: return out
    L = int(round(seg*ppm)); Y, X = np.mgrid[-L:L+1, -L:L+1].astype(np.float32); H, W = g.shape; Z = np.zeros((H, W), np.float32); s1 = max(.9, .11*ppm); pairs = []
    if pts is not None and len(pts) > 1:
        a, b = np.triu_indices(len(pts), 1); d = pts[b]-pts[a]; l = np.hypot(*d.T); k = (l > 4.5*ppm) & (l < 27*ppm); a, d, l = a[k], d[k], l[k]; pairs = (pts[a], d/l[:, None], l, np.round(np.arctan2(-d[:, 1], d[:, 0])/math.pi*orient).astype(int) % orient)
    v2 = cv2.erode(v, np.ones((5, 5), np.uint8), borderType=cv2.BORDER_CONSTANT, borderValue=0)[::2, ::2]
    for i in range(orient):
        a = math.pi*i/orient; ca, sa = math.cos(a), -math.sin(a); u, n = X*ca+Y*sa, -X*sa+Y*ca; ker = np.exp(-(u/(.5*L))**4)*(1-(n/s1)**2)*np.exp(-n*n/2/s1/s1); ker -= ker.mean(); r = cv2.filter2D(q, cv2.CV_32F, ker, borderType=cv2.BORDER_CONSTANT)
        c = cv2.filter2D(v2, cv2.CV_32F, np.exp(-(u/(.5*L))**4-(n/2.7/s1)**8)[::2, ::2].astype(np.float32), borderType=cv2.BORDER_CONSTANT); good = cv2.resize((c > .985*c.max()).astype(np.uint8), (W, H), interpolation=cv2.INTER_NEAREST) > 0; sm = r[::3, ::3][good[::3, ::3]]; sd = 1.4826*float(np.median(np.abs(sm)))+1e-6 if len(sm) > 50 else 1e9; r = np.where(good, r/sd, 0).astype(np.float32); m = np.full((chain, H, W), 0, np.float32)
        for k in range(chain):
            t = (k-(chain-1)/2)*seg*ppm; m[k] = cv2.warpAffine(r, np.float32([[1, 0, t*ca], [0, 1, t*sa]]), (W, H), flags=cv2.INTER_NEAREST, borderValue=0)
        Z = np.maximum(Z, np.maximum(m.min(0), -m.max(0)))
        if len(pairs) and (pairs[3] == i).any():
            k = pairs[3] == i; p, d, l = pairs[0][k], pairs[1][k], pairs[2][k]; S = np.arange(1.5*ppm, l.max(), .33*ppm); O = np.arange(-1.0, 1.01, .1)*ppm; nn = np.c_[d[:, 1], -d[:, 0]]; Q = p[:, None, None]+d[:, None, None]*S[None, :, None, None]+nn[:, None, None]*O[None, None, :, None]; x, y = np.round(Q[..., 0]).astype(int), np.round(Q[..., 1]).astype(int)
            ins = (x >= 0) & (y >= 0) & (x < W) & (y < H) & (S[None, :, None] < l[:, None, None]-1.5*ppm); x, y = np.clip(x, 0, W-1), np.clip(y, 0, H-1); ins &= good[y, x]; val = np.where(ins, np.clip(r[y, x], -4, 4), 0); cnt = ins.sum(1); mean = val.sum(1)/np.maximum(cnt, 1); sg = np.sign(mean); same = ((val*sg[:, None] > .5) & ins).sum(1)/np.maximum(cnt, 1); sc = np.where((cnt*.33 > 2.2) & (same > .7), np.abs(mean)*np.sqrt(cnt*.33/seg), 0); j = sc.argmax(1); sc = sc[np.arange(len(sc)), j]
            for h in np.where(sc > pair_thr)[0]: c_ = p[h]+d[h]*l[h]/2; out.append(("pair", c_[0], c_[1], float(sc[h]), l[h]/ppm))
    n, lab, st, ce = cv2.connectedComponentsWithStats((Z > line_thr*.7).astype(np.uint8), connectivity=8)
    for i in range(1, n):
        x, y, w_, h_, a_ = st[i]; pk = float(Z[y:y+h_, x:x+w_][lab[y:y+h_, x:x+w_] == i].max())
        if pk > line_thr: out.append(("line", ce[i][0], ce[i][1], pk, math.hypot(w_, h_)/ppm+(chain-1)*seg))
    sup = cv2.GaussianBlur(v, (0, 0), .6*ppm) > .9                                             # blobs: curved the same way in both directions; edges, raster lines and shadows are not
    for sg in (.32, .55):
        f = cv2.GaussianBlur(q, (0, 0), sg*ppm)/np.maximum(cv2.GaussianBlur(v, (0, 0), sg*ppm), .3); xx, yy, xy = cv2.Sobel(f, cv2.CV_32F, 2, 0), cv2.Sobel(f, cv2.CV_32F, 0, 2), cv2.Sobel(f, cv2.CV_32F, 1, 1); t, d = (xx+yy)/2, np.sqrt(((xx-yy)/2)**2+xy**2); b = np.maximum(np.abs(t)-d, 0)*(sg*ppm)**2/4
        m = ok & sup; fl = .0025+1.4826*float(np.median(np.abs(t[m]-np.median(t[m]))))*(sg*ppm)**2/4*.25 if m.any() else 1; b = np.where(m, b/fl, 0); n, lab, st, ce = cv2.connectedComponentsWithStats((b > blob_thr*.5).astype(np.uint8))
        for i in range(1, n):
            x, y, w_, h_, a_ = st[i]; pk = float(b[y:y+h_, x:x+w_][lab[y:y+h_, x:x+w_] == i].max())
            if pk > blob_thr and lattice:
                e = [float(b[max(yy-3, 0):yy+4, max(xx-3, 0):xx+4].max()) for xx, yy in ((int(ce[i][0]+dx), int(ce[i][1]+dy)) for dx, dy in lattice) if 3 < xx < W-4 and 3 < yy < H-4 and sup[yy, xx]]
                if len(e) > 1 and sorted(e)[-2] > .5*pk: continue
            if pk > blob_thr and a_/ppm**2 >= area: out.append(("blob", ce[i][0], ce[i][1], pk, a_/ppm**2))
    return out

def gap_lines(im, cam, pos, pegs, vb, avoid, thr):
    """Strings along a row of pegs. The free gap is too short for stray(), but all gaps of one direction look alike (same shadows): each is compared with the median of the gaps round it."""
    P = np.array(pegs); out = []; z = DECK+1.2
    for a in (0.0, 60.0, 120.0):
        u = np.array([math.cos(math.radians(a)), math.sin(math.radians(a))]); n = np.array([-u[1], u[0]]); S = []; M = []
        for p in P:
            d = P-p; t = d @ u; e = np.abs(d @ n); j = np.where((t > 4.5) & (t < 7.5) & (e < .25))[0]
            if not len(j): continue
            m = p+u*t[j[0]]/2
            if not (vb[0]+3 < m[0] < vb[1]-3 and vb[2]+3 < m[1] < vb[3]-3) or (len(avoid) and np.abs(avoid[:, :2]-m).max(1).min() < 2.6): continue
            h = t[j[0]]/2-1.55; al = np.linspace(-h, h, 12); ac = np.arange(-1.1, 1.101, .1); G = m+al[:, None, None]*u+ac[None, :, None]*n; uv = cam.project(np.concatenate([G, np.full(G.shape[:2]+(1,), z)], -1).reshape(-1, 3), pos).astype(np.float32).reshape(12, -1, 2); q = cv2.remap(im, uv[..., 0], uv[..., 1], cv2.INTER_LINEAR).astype(np.float32).mean(2); S.append(q/(q.mean()+8)); M.append(m)
        if len(S) < 6: continue
        S, M = np.array(S), np.array(M); R_ = np.zeros((len(S), 3, S.shape[2]-4))
        for i in range(len(S)): o = np.argsort(((M-M[i])**2).sum(1))[1:9]; q = S[i]-np.median(S[o], 0); q = q.reshape(3, 4, -1).mean(1); R_[i] = q[:, 2:-2]-(q[:, :-4]+q[:, 4:])/2
        sd = 1.4826*np.median(np.abs(R_))+.004; z_ = np.maximum(R_.min(1), -R_.max(1)).max(1)/sd
        for i in np.where(z_ > thr)[0]: out.append(("line", *M[i], float(z_[i]), 3.0))
    return out

def look_tray(ims, info):
    """Pegs, pocket outlines, and strings or blobs on the free deck. NOT looked at: gates, wall slots, anything lying inside a pocket or a gate, and a strip of about 1.3 mm along the walls. They come back as not_checked."""
    job, cam = info["job"], info["cam"]; ox, oy = job.ox, job.oy; ppm = 9.0; pegs = [(x+ox, y+oy) for x, y in job.pg["pegs"]]; best = {}; strays = []; pock = {}; seen_all = np.zeros((int(job.D), int(job.W)), bool); blank = []
    for im, pos in zip(ims, info["pos"]):
        c = cam.centre(pos); vb = view_box(cam, pos, DECK); x0, x1, y0, y1 = max(vb[0], ox+R.WALL_T+.3), min(vb[1], ox+job.W-R.WALL_T-.3), max(vb[2], oy+R.WALL_T+.3), min(vb[3], oy+job.D-R.WALL_T-.3)
        if x1-x0 < 5 or y1-y0 < 5: continue
        vb = view_box(cam, pos, DECK+R.PEG_H, .2)
        for i, (x, y) in enumerate(pegs):
            if vb[0]+1.7 < x < vb[1]-1.7 and vb[2]+1.7 < y < vb[3]-1.7:
                d = max(abs(x-c[0])/16, abs(y-c[1])/9)
                if i not in best or d < best[i][0]: best[i] = (d, *ring_score(im, cam, pos, x, y, DECK+R.PEG_H))
        roi, _ = rectify(im, cam, pos, x0, y0, x1-x0, y1-y0, ppm, DECK); H, W = roi.shape[:2]; free = np.full((H, W), 255, np.uint8); px = lambda P: np.round(np.c_[(np.asarray(P)[:, 0]-x0)*ppm, (y1-np.asarray(P)[:, 1])*ppm]*16).astype(np.int32)
        def hide(P): cv2.fillConvexPoly(free, cv2.convexHull(px(P).reshape(-1, 1, 2)), 0, cv2.LINE_8, 4)
        an = np.arange(12)*math.pi/6; U = np.c_[np.cos(an), np.sin(an)]
        for x, y in pegs: hide(np.r_[U*1.45+(x, y), para(U*1.75+(x, y), R.PEG_H, c)])
        for g in job.pg["gates"]: B = np.array([(-1, -2.05), (1, -2.05), (1, 2.05), (-1, 2.05)])+(g["x"]+ox, g["y"]+oy); hide(np.r_[B, para(B, R.GATE_H, c)])
        m = int(1.3*ppm)                                                                       # the wall's own shadow
        if x0 < ox+R.WALL_T+.5: free[:, :m] = 0
        if x1 > ox+job.W-R.WALL_T-.5: free[:, -m:] = 0
        if y0 < oy+R.WALL_T+.5: free[-m:] = 0
        if y1 > oy+job.D-R.WALL_T-.5: free[:m] = 0
        E = grads(roi, 1.0)
        for k in job.used: ref, n = k.split("."); a, b, w, h = job.pad(ref, n); a += ox; b += oy; hide(np.array([(a-w/2-2.5, b-h/2-1.5), (a+w/2+2.5, b-h/2-1.5), (a+w/2+2.5, b+h/2+1.5), (a-w/2-2.5, b+h/2+1.5)]))
        for ref, (t, x, y, rot) in job.parts.items():
            x += ox; y += oy; w, d = t.w/2+.2, t.d/2+.2; e = side_score(E, x0, y0, (x1-x0), (y1-y0), ppm, (x-w, x+w, y-d, y+d)); inside = [x-w > x0+.6, x+w < x1-.6, y-d > y0+.6, y+d < y1-.6]; m = 5.9 if t.key else w+1.1; mm = 4.0 if t.key else d+1.1; hide(np.array([(x-m, y-mm), (x+m, y-mm), (x+m, y+mm), (x-m, y+mm)]))
            if t.kind == "cell": hide(np.array([(x-w-2.8, y-5), (x+w+2.8, y-5), (x+w+2.8, y+5), (x-w-2.8, y+5)]))
            for i in range(4):
                if e[i] is not None and inside[i] and (x0 < x < x1 if i > 1 else y0 < y < y1): pock.setdefault(ref, {}).setdefault(i, []).append(e[i])
        av = np.array([(g["x"]+ox, g["y"]+oy) for g in job.pg["gates"]]+[(job.pad(*k.split("."))[0]+ox, job.pad(*k.split("."))[1]+oy) for k in job.used]).reshape(-1, 2)
        strays += [("line", round(x-ox, 1), round(y-oy, 1), round(s, 1), l) for _, x, y, s, l in gap_lines(im, cam, pos, pegs, vb, av, T["gap"])]
        for kind, u, v, s, l in stray(roi.astype(np.float32).mean(2), free > 0, ppm, T["string"], T["blob"], T["blob_area"], pts=np.array([((x-x0)*ppm-.5, (y1-y)*ppm-.5) for x, y in pegs if x0-12 < x < x1+12 and y0-12 < y < y1+12]), pair_thr=T["pair"], lattice=[(a*ppm, b*ppm) for a, b in ((6, 0), (-6, 0), (3, 5.196), (-3, 5.196), (3, -5.196), (-3, -5.196))]): strays.append((kind, round(x0+(u+.5)/ppm-ox, 1), round(y1-(v+.5)/ppm-oy, 1), round(s, 1), round(l, 1)))
        seen_all[max(0, int(y0-oy)):int(y1-oy)+1, max(0, int(x0-ox)):int(x1-ox)+1] = True
    s = np.array([best[i][1] if i in best else np.nan for i in range(len(pegs))]); lost = [i for i in range(len(pegs)) if i not in best]; med = float(np.nanmedian(s)) if len(s) else 0; PG = np.array(pegs); rel = np.ones(len(pegs)); G = np.array([best[i][2] if i in best else np.full((8, 12), np.nan) for i in range(len(pegs))])
    for i in best:                                                                             # neighbours have their lit and shadow sides alike: does this peg's edge look like theirs?
        near = np.argsort(((PG-PG[i])**2).sum(1))[1:11]; m = np.nan_to_num(np.nanmedian(G[near], 0)); rel[i] = (G[i]*m).sum()/math.sqrt((G[i]**2).sum()*(m*m).sum()+1e-9)
    miss = [i for i in range(len(pegs)) if i in best and (s[i] < max(T["peg"], T["peg_rel"]*med) or rel[i] < T["peg_like"])]
    pk = {r: float(np.mean([max(v) for v in q.values()])) for r, q in pock.items() if len(q) >= 2}; mp = float(np.median(list(pk.values()))) if pk else 0; bad = [r for r in job.parts if pk.get(r, 0) < max(T["pocket"], T["pocket_rel"]*mp)]; k = dict(pegs_seen=len(pegs)-len(miss)-len(lost), pegs=len(pegs), pegs_missing=[tuple(np.round(job.pg["pegs"][i], 2)) for i in miss], pockets_bad=bad, stray=strays, peg_median=round(med, 2), confidence=round(min(1.0, med/4), 3)); k["not_checked"] = ["gates", "wall slots", "inside of pockets"]; k["_s"] = s; k["_rel"] = rel; k["_p"] = pk
    if lost or seen_all[3:-3, 3:-3].mean() < .98: return answer(False, f"the pictures do not cover the whole tray ({len(lost)} pegs unseen)", **k)
    if med < T["peg_med"] or mp < T["pocket_med"]: return answer(False, "this does not look like the tray (pegs and pockets hardly show)", **k)
    why = []
    if miss: why.append(f"{len(miss)} pegs missing, first at {k['pegs_missing'][0]}")
    if bad: why.append("pocket not found: "+", ".join(bad))
    if strays: q = max(strays, key=lambda q: q[3]); why.append(f"{'string' if q[0] != 'blob' else 'stray plastic'} at x {q[1]} y {q[2]}")
    return answer(not why, "; ".join(why), **k)

# ================================================================ wire
def track(im, cam, pos, A, B, z, half=1.6, ds=.1, do=.05):
    """Cross-sections of the picture along the line A-B at height z: rows = along, columns = sideways offset (+ = left of travel)."""
    A, B = np.asarray(A, float), np.asarray(B, float); L = math.dist(A, B); u = (B-A)/L; n = np.array([-u[1], u[0]]); s = np.arange(0, L+1e-6, ds); o = np.arange(-half, half+1e-6, do); P = A+s[:, None, None]*u+o[None, :, None]*n; uv = cam.project(np.c_[P.reshape(-1, 2), np.full(P.shape[0]*P.shape[1], z)], pos).astype(np.float32).reshape(len(s), len(o), 2)
    ok = (uv[..., 0] > 3) & (uv[..., 0] < im.shape[1]-4) & (uv[..., 1] > 3) & (uv[..., 1] < im.shape[0]-4); return cv2.remap(im, uv[..., 0], uv[..., 1], cv2.INTER_LINEAR).astype(np.float32), s, o, ok.all(1)
def ridge(P, do=.05, run=9):
    """How much each spot looks like a 0.23 mm copper line running along the rows, in noise units. Colour counts: enamelled copper is redder than its surroundings."""
    q = P/(cv2.blur(P, (61, 21))+10); lum = q.mean(2); red = q[..., 2]-.5*(q[..., 0]+q[..., 1]); o = np.arange(-8, 9)*do; s = .10; hat = ((1-(o/s)**2)*np.exp(-o*o/2/s/s)).astype(np.float32); hat -= hat.mean(); hat /= np.abs(hat).sum(); out = 0
    for c, w in ((red, 1.0), (lum, .55)):
        r = cv2.filter2D(c, cv2.CV_32F, hat[None], borderType=cv2.BORDER_REPLICATE); r = cv2.blur(r, (1, run)); n = np.percentile(np.abs(r), 30)/.385+.0022; out = out+w*np.clip(np.abs(r)/n, 0, 300)
    return out/1.55
def legs_of(path): return [(path[i], path[i+1]) for i in range(1, len(path)-1)]
def hidden_near(job, A, B, s):
    """which rows lie under a peg cap or in a gate (tray frame)"""
    u = (np.array(B)-A)/math.dist(A, B); Q = np.array(A)+s[:, None]*u; h = np.zeros(len(s), bool)
    for q in job.pg["pegs"]: h |= np.hypot(*(Q-q).T) < 2.1
    for g in job.pg["gates"]: h |= (np.abs(Q[:, 0]-g["x"]) < 1.0) & (np.abs(Q[:, 1]-g["y"]) < 1.9)
    return h | (Q[:, 0] > job.W-R.WALL_T-.6)
def leg_evidence(ims, info, A, B, others):
    """Share of the visible, unshared length of a leg on which a wire is seen where it should be. Returns (share, mm judged)."""
    job, cam = info["job"], info["cam"]; O = (job.ox, job.oy); L = math.dist(A[:2], B[:2]); best = None
    if L < 1.2: return None, 0
    for im, pos in zip(ims, info["pos"]):
        c = cam.centre(pos); m = (np.array(A[:2])+B[:2])/2+O; P, s, o, ok = track(im, cam, pos, np.array(A[:2])+O, np.array(B[:2])+O, DECK+.35)
        ok &= ~hidden_near(job, A[:2], B[:2], s)
        if ok.sum() < 8: continue
        u = (np.array(B[:2])-A[:2])/L; n = np.array([-u[1], u[0]]); Q = np.array(A[:2])+s[:, None]*u; off = np.abs((Q+O-c[:2]) @ n)/(c[2]-DECK); tol = .20+.75*off                       # height is unknown by about +/-0.7
        for a, b in others:                                                                  # rows where another wire runs in the same place cannot decide
            d = np.array(b[:2])-a[:2]; l2 = d @ d
            if l2 < 1e-6: continue
            t = np.clip(((Q-a[:2]) @ d)/l2, 0, 1); near = np.hypot(*(Q-(np.array(a[:2])+t[:, None]*d)).T) < .55+off*.7; par = abs(d @ u)/math.sqrt(l2) > .94; ok &= ~(near & par)
        if ok.sum() < 8: best = best or (None, 0.0); continue
        z = ridge(P); hit = np.where(np.abs(o)[None] <= tol[:, None], z, 0).max(1); side = np.where((np.abs(o)[None] > tol[:, None]+.25), z, 0); f = float((hit[ok] > T["wire_z"]).mean()); v = (f, ok.sum()*.1)
        if best is None or best[0] is None or v[1]*(.3+f) > best[1]*(.3+best[0]): best = v
    return best if best else (None, 0)
def joint_offset(ims, info, x, y, dirs):
    """Sideways position of the wire at a pad centre, from the bare wire on both sides of the solder. dirs: which sides (+1, -1) carry wire. Returns (offset, sigma, sides seen)."""
    job, cam = info["job"], info["cam"]; O = np.array((job.ox, job.oy)); k = min(range(len(ims)), key=lambda i: math.dist(cam.centre(info["pos"][i])[:2], (x+O[0], y+O[1]))); P, s, o, ok = track(ims[k], cam, info["pos"][k], (x-3.9+O[0], y+O[1]), (x+3.9+O[0], y+O[1]), DECK+.25, half=1.6, ds=.05, do=.025)
    if ok.mean() < .95: return None, 9, 0
    z = ridge(P[:, ::2], run=13); o = o[::2]; u = s-3.9; pts = []
    for d, w in dirs:
        lo, hi = (1.35, 3.7) if w else (1.35, 2.5); m = np.where((d*u > lo) & (d*u < hi))[0]; Z = z[m]
        # straight line through the strongest ridge: try offsets at both ends
        n = len(o); e = np.where(np.abs(o) < .85)[0]; I = np.linspace(0, 1, len(m)); best = (0, 0, 0); cum = Z.reshape(len(m), n); near = m if d > 0 else m
        seg = cum[:len(m)//6*6].reshape(6, -1, n).mean(1); f = (np.arange(6)+.5)/6; J = e[:, None]*(1-f)+e[None, :, None]*0
        A, B = np.meshgrid(e, e, indexing="ij"); keep = np.abs(A-B) <= 7; A, B = A[keep], B[keep]; R_ = np.round(A[:, None]*(1-f)+B[:, None]*f).astype(int); v = seg[np.arange(6), R_]; sc = np.log1p(v).mean(1)*4-.02*np.abs(A-B); j = int(sc.argmax())
        if T.get("debug"): print("side", d, w, np.round(v[j], 1), "at", np.round(o[R_[j]], 2))
        if (v[j] > T["wire_z"]).mean() < .6: continue
        xs = u[m[0]]+(u[m[-1]]-u[m[0]])*f; ys = o[R_[j]]; fine = []
        for q in range(6): i = R_[j][q]; fine.append(o[i]+parab(*seg[q, i-1:i+2])*(o[1]-o[0]))
        pts.append((d, xs, np.array(fine), float(sc[j])))
    if not pts: return None, 9, 0
    fit = []
    for d, xs, ys, sc in pts: a, b = np.polyfit(xs, ys, 1); e = float(np.abs(ys-a*xs-b).mean()); fit.append((b, .04+.15*abs(a)+1.2*e, dict(dirs)[d]))                        # carried on to the pad centre
    if T.get("debug"): print("fits", [tuple(np.round(q[:2], 3)) for q in fit], [np.round(p[2], 2).tolist() for p in pts])
    fit.sort(key=lambda q: q[1]+(0 if q[2] else .06))
    if len(fit) == 2 and abs(fit[0][0]-fit[1][0]) < .16: w = np.array([1/fit[0][1]**2, 1/(fit[1][1]+(0 if fit[1][2] else .06))**2]); return float((w[0]*fit[0][0]+w[1]*fit[1][0])/w.sum()), .8*fit[0][1], 2
    if not any(q[2] for q in fit): return float(fit[0][0]), 9, 1                              # only the loose tail was found
    q = next(q for q in fit if q[2]); return float(q[0]), q[1]+(.03 if len(fit) == 2 else 0), 1

def moved(ims, info, ref, x, y):
    """How far the part lies now from where its own look found it, at the pad (x, y), mm. None: cannot be told from these pictures. The wires pull on the parts after that look."""
    job, cam = info["job"], info["cam"]; t, px, py, _ = job.parts[ref]; a, b, th = info["parts"][ref]; c = job.bed(px, py); k = min(range(len(ims)), key=lambda i: math.dist(cam.centre(info["pos"][i])[:2], c))
    if not t.hole and not info.get("empty"): return None
    r = look_part([ims[k]], info | dict(ref=ref, pos=[info["pos"][k]]))
    if not (r["ok"] or "limit" in r["why"]) or r.get("pads_seen", 0) < min(3, len(t.pads)): return None                      # solder and wires may hide too much: then nothing is said
    dx, dy, dt = r["dx"]-a, r["dy"]-b, r["dtheta"]-th; return math.hypot(dx-dt*(y-py), dy+dt*(x-px))
def look_wire(ims, info):
    """The named wire: on its pads, and on its path between them. NOT looked for: other wires, offcuts or loose loops that do not belong. A part's place comes from its own earlier look; moved() checks it again where the pads still show."""
    job, cam, w = info["job"], info["cam"], info["wire"]
    if w not in job.wires: return answer(False, f"no path known for wire {w}")
    path = job.wires[w]["path"]; laid = info.get("laid") or []; others = [l for v in laid if v != w and v in job.wires for l in legs_of(job.wires[v]["path"])]; mv = {}; why = []; off = {}; J = [i for i, q in enumerate(path) if q[2] == "joint"]; worst = 0
    for i in J:
        x, y, _, key = path[i]; ref = key.split(".")[0]
        if ref in (info.get("parts") or {}): a, b, th = info["parts"][ref]; _, px, py, _ = job.parts[ref]; x, y = x+a-th*(y-py), y+b+th*(x-px)
        if ref in (info.get("parts") or {}) and ref not in mv: m = mv[ref] = moved(ims, info, ref, path[i][0], path[i][1]); m is not None and m > T["moved"] and why.append(f"{ref} has moved {m:.2f} mm since it was looked at")
        d = {}; pr, nx = path[i-1], path[i+1]; d[1 if pr[0] > path[i][0] else -1] = True; e = 1 if nx[0] > path[i][0] else -1; d[e] = d.get(e, False) or nx[2] != "tail"
        v, sg, n = joint_offset(ims, info, x, y, list(d.items())); off[key] = None if v is None else round(v, 3)
        if v is None: why.append(f"no wire seen at {key}")
        elif sg > T["wire_sigma"]: why.append(f"wire position at {key} is not clear")
        elif abs(v) > T["wire_tol"]: why.append(f"wire passes {abs(v):.2f} mm beside {key}")
        if v is not None: worst = max(worst, abs(v))
    # the way between the joints: straight runs, grouped from peg to peg
    long = [(a, b) for a, b in legs_of(path) if math.dist(a[:2], b[:2]) > 2.6 and b[2] != "tail" and a[2] != "joint" and b[2] != "joint"]; ev = []
    for a, b in long:
        f, mm = leg_evidence(ims, info, a, b, others); ev.append((a[:2], b[:2], f, round(mm, 1)))
        if f is not None and mm >= 1.0 and f < T["leg"]: why.append(f"wire {w} is not where it should be between ({a[0]:.0f}, {a[1]:.0f}) and ({b[0]:.0f}, {b[1]:.0f}) ({f:.0%} seen)")
    jl = [q for q in ev if q[2] is not None and q[3] >= 1.0]; judged = sum(q[3] for q in jl); total = sum(math.dist(q[0], q[1]) for q in ev); alone = [q for q in ev if q not in jl]
    return answer(not why, "; ".join(why), 0, worst, 0, wire=w, offsets=off, parts_moved={k: v if v is None else round(v, 2) for k, v in mv.items()}, legs=ev, legs_unjudged=len(alone), judged_mm=round(judged, 1), confidence=round(float(np.mean([q[2] for q in jl])) if jl else 0.0, 3))

# ================================================================ lid
def edge_line(E, n0, half, d_in):
    """Best straight line across an edge picture E (rows along, columns across; column n0 = expected place). d_in: columns further in where the chamfer's inner edge must show too. Returns (offset, slope per row, score)."""
    n = E.shape[1]; k = 12; m = E.shape[0]//k; S = E[:m*k].reshape(k, m, n).mean(1); S = S-np.median(S, 1)[:, None]; f = (np.arange(k)+.5)/k-.5; best = (-9, 0, 0); o = np.arange(-half, half+1)
    for t in np.arange(-10, 11): c = np.round(n0+o[:, None]+t*f[None]).astype(int); v = S[np.arange(k), np.clip(c, 0, n-1)]; u = S[np.arange(k), np.clip(c+d_in, 0, n-1)]; s = np.sort(v, 1)[:, 2:].mean(1)+.6*np.sort(u, 1)[:, 2:].mean(1); i = int(s.argmax()); best = max(best, (float(s[i]), int(o[i]), int(t)))
    s, i, t = best; q = [S[r, np.clip(int(round(n0+i+t*f[r]))+np.arange(-3, 4), 0, n-1)] for r in range(k)]; c = np.array([n0+i+t*f[r] if a.sum() <= 0 else round(n0+i+t*f[r])+(np.maximum(a, 0)*np.arange(-3, 4)).sum()/max(np.maximum(a, 0).sum(), 1e-6) for r, a in enumerate(q)]); g = np.abs(c-np.median(c)-t*f) < 2.5; b, a = np.polyfit(f[g], c[g], 1) if g.sum() > 4 else (t, n0+i); return a-n0, b/(m*k), s/1.6
def look_lid(ims, info, where):
    job, cam = info["job"], info["cam"]; X, Y, w, d = job.lid_nominal(where); top = job.lid_top(where); z = top-1.0; ppm = 12.0; rng = 4.0; rows, rhs, sc = [], [], []
    for im, pos in zip(ims, info["pos"]):
        c = cam.centre(pos); h = c[2]-z; vb = view_box(cam, pos, z, .4)
        for ax in (0, 1):
            half = (w, d)[ax]/2
            for sg in (-1, 1):
                e = (X, Y)[ax]+sg*half
                if not vb[2*ax]+rng+.5 < e < vb[2*ax+1]-rng*.6: continue
                lo, hi = max(vb[2-2*ax], (Y, X)[ax]-(d, w)[ax]/2+7.5), min(vb[3-2*ax], (Y, X)[ax]+(d, w)[ax]/2-7.5)
                if hi-lo < 8: continue
                out = min(rng, (vb[2*ax+1]-e if sg > 0 else e-vb[2*ax])-.2); lo_ = e-rng if sg > 0 else e-out; wid = rng+out
                roi, _ = rectify(im, cam, pos, *((lo_, lo, wid, hi-lo) if ax == 0 else (lo, lo_, hi-lo, wid)), ppm, z); Ex, Ey = grads(roi, 1.1); E = Ex[::-1] if ax == 0 else Ey[::-1].T        # rows: along +; columns: across +
                n0 = (e-lo_)*ppm-.5; inner = para(np.array([e-sg*1.0]*2), 1.0, np.array([c[ax]]*2+[c[2]]), z)[0]; din = int(round((inner-e)*ppm)); off, sl, s = edge_line(E, n0, int(min(3.2, out-.3)*ppm), din); sc.append(s); mid = (lo+hi)/2-(Y, X)[ax]; u = (e-c[ax])/h
                r = [0, 0, (-1 if ax == 0 else 1)*mid, u, 0, 0]; r[ax] = 1; r[4+ax] = u*sg/2; r[5-ax] = u*mid/(d, w)[ax]; rows.append(r); rhs.append(off/ppm); r = [0, 0, (-1 if ax == 0 else 1)*20.0, 0, 0, 0]; r[5-ax] = u*20.0/(d, w)[ax]; rows.append(r); rhs.append(sl*20.0)                    # position and slope
    k = dict(confidence=round(float(np.min(sc)) if sc else 0, 3), edges=len(sc))
    if len(sc) < 4: return answer(False, "lid edges are not in the pictures", **k)
    A, b, sc = np.array(rows, float), np.array(rhs), np.array(sc); W = np.repeat(np.maximum(sc, .02), 2); keep = np.ones(len(b), bool); pr = np.diag([.02, .02, 3.0, .15, .02, .02])
    for _ in range(4): AW = A[keep]*W[keep, None]; q = np.linalg.solve(AW.T @ AW+pr*.05, AW.T @ (b[keep]*W[keep])); e = np.abs(A @ q-b); keep = e < max(.15, 2.5*np.median(e))
    dx, dy, th, dz, *tilt = q; lift = dz+(abs(tilt[0])+abs(tilt[1]))/2; rms = float(np.sqrt((e[::2]**2).mean())); good = int(((sc > T["lid_score"]) & (e[::2] < .35)).sum()); k |= dict(dz=round(float(dz), 2), tilt=[round(float(v), 2) for v in tilt], rms=round(rms, 3), edges_good=good, _sc=np.round(sc, 2))
    if good < max(4, .7*len(sc)) or np.median(sc) < T["lid_score"]: return answer(False, f"no lid found ({good} of {len(sc)} edges)", **k)
    lim = T["lid_max"] if where == "lid" else T["lid_bed_max"]; sh = max(math.hypot(dx-th*b_, dy+th*a_) for a_ in (-w/2, w/2) for b_ in (-d/2, d/2))
    if sh > lim: return answer(False, f"lid lies {sh:.2f} mm off, limit {lim}", dx, dy, th, **k)
    if where == "lid" and dz > T["lid_dz"]: return answer(False, f"lid stands about {dz:.1f} mm too high: not closed", dx, dy, th, **k)
    if lift > T["lid_lift"]: return answer(False, f"lid stands about {lift:.1f} mm too high at one corner: {'not closed' if where == 'lid' else 'not flat on the bed'}", dx, dy, th, **k)
    if rms > T["lid_rms"]: return answer(False, f"the edges do not fit one flat lid ({rms:.2f} mm)", dx, dy, th, **k)
    return answer(True, "", dx, dy, th, **k)

# ================================================================ bed and comb
def look_bed(ims, info):
    cam = info["cam"]; ppm = 4.0; found = []; rough = 0; cover = np.zeros((220, 220), bool)
    for im, pos in zip(ims, info["pos"]):
        vb = view_box(cam, pos, 0.0, .3); x0, x1, y0, y1 = max(vb[0], 1), min(vb[1], 219), max(vb[2], 1), min(vb[3], 219); roi, _ = rectify(im, cam, pos, x0, y0, x1-x0, y1-y0, ppm, 0.0); f = cv2.GaussianBlur(roi, (0, 0), 1.6).astype(np.float32)+4; cover[int(y0):int(y1)+1, int(x0):int(x1)+1] = True
        L = np.log(f); z = 0
        Y, X = np.mgrid[0:roi.shape[0], 0:roi.shape[1]].astype(np.float32); X, Y = X/roi.shape[1]-.5, Y/roi.shape[0]-.5; A = np.stack([np.ones_like(X), X, Y, X*X, Y*Y, X*Y], -1).reshape(-1, 6); idx = np.arange(0, len(A), 37)
        for c in range(3):                                                                     # smooth light field, fitted to the majority of the picture
            v = L[..., c].reshape(-1); w = np.ones(len(idx)); a = A[idx]; b = v[idx]
            for _ in range(8): aw = a*w[:, None]; q = np.linalg.solve(aw.T @ aw+1e-6*np.eye(6), aw.T @ (b*w)); r = np.abs(b-a @ q); s = 1.4826*np.median(r)+1e-3; w = np.sqrt(1/(1+(r/(1.5*s))**4))
            rough = max(rough, s); z = np.maximum(z, np.abs(v-A @ q).reshape(X.shape)/max(s, T["bed_floor"]))
        n, lab, st, ce = cv2.connectedComponentsWithStats((z > T["bed_blob"]*.6).astype(np.uint8))
        for i in range(1, n):
            a = st[i][4]/ppm**2; bx, by, bw, bh = st[i][:4]; pk = float(np.percentile(z[by:by+bh, bx:bx+bw][lab[by:by+bh, bx:bx+bw] == i], 90)) if a > 1 else 0
            if a >= T["bed_area"] and pk > T["bed_blob"]*.75: found.append((round(x0+ce[i][0]/ppm, 1), round(y1-ce[i][1]/ppm, 1), round(a, 1), round(pk, 1)))
    if cover[4:-4, 4:-4].mean() < .98: return answer(False, "the pictures do not cover the whole bed", found=found)
    if rough > T["bed_rough"]: return answer(False, "surface too uneven to judge: covered, or not the bed", found=found, _rough=rough)
    if found: q = max(found, key=lambda q: q[2]); return answer(False, f"something on the bed at x {q[0]} y {q[1]}, about {q[2]:.0f} mm2", found=found)
    return answer(True, "", found=[], _rough=rough)

def look_comb(ims, info):
    """Each post is a flat bright pad 1.6 x 1.6 on a darker board (assumed). Clean = like its neighbours, alone, nothing across the gaps."""
    cam = info["cam"]; ppm = 20.0; z = R.COMB_TOP; res = {}; bad = {}
    for im, pos in zip(ims, info["pos"]):
        vb = view_box(cam, pos, z, .3); I = [i for i in range(R.COMB_N) if vb[2]+1.6 < R.COMB_Y0+i*R.COMB_PITCH < vb[3]-1.6]
        if not I: continue
        y0 = R.COMB_Y0+I[0]*R.COMB_PITCH-1.6; y1 = R.COMB_Y0+I[-1]*R.COMB_PITCH+1.6; roi, _ = rectify(im, cam, pos, R.COMB_X-2.2, y0, 4.4, y1-y0, ppm, z); f = cv2.GaussianBlur(roi, (0, 0), 1.0).astype(np.float32)
        at = lambda xa, xb, ya, yb: f[int(round((y1-yb)*ppm)):int(round((y1-ya)*ppm)), int(round((xa+2.2)*ppm)):int(round((xb+2.2)*ppm))].reshape(-1, 3)
        board = np.median(np.concatenate([at(-.7, .7, R.COMB_Y0+i*3+1.15, R.COMB_Y0+i*3+1.6) for i in I]+[at(-.7, .7, R.COMB_Y0+i*3-1.6, R.COMB_Y0+i*3-1.15) for i in I]), 0)
        G = {}
        for i in I:
            y = R.COMB_Y0+i*R.COMB_PITCH; p = at(-.6, .6, y-.6, y+.6); ring = np.concatenate([at(-1.6, -1.05, y-.7, y+.7), at(1.05, 1.6, y-.7, y+.7)]); up = at(-1.3, 1.3, y+1.1, y+1.55) if i != I[-1] or True else None; dn = at(-1.3, 1.3, y-1.55, y-1.1); dist = lambda q: np.abs(q-board).max(1)/(board.max()+40)
            G[i] = dict(tone=float(np.median(dist(p))), dark=float((dist(p) < .25).mean()), gap=float(max(np.percentile(dist(up), 90), np.percentile(dist(dn), 90))), around=float(np.percentile(dist(ring), 85)), lum=float(np.percentile(p.max(1), 25)))
        for i, q in G.items():
            if i not in res or abs(R.COMB_Y0+i*3-cam.centre(pos)[1]) < res[i][0]: res[i] = (abs(R.COMB_Y0+i*3-cam.centre(pos)[1]), q)
    if len(res) < R.COMB_N: return answer(False, f"only {len(res)} of {R.COMB_N} posts in the pictures")
    Q = {i: q for i, (_, q) in res.items()}; m = {k: np.percentile([q[k] for q in Q.values()], p) for k, p in (("gap", 25), ("around", 25), ("lum", 50))}
    for i, q in Q.items():
        if q["tone"] < T["comb_tone"] or q["dark"] > .45: bad[i] = "dirty or missing"
        elif q["lum"] < T["comb_dark"]*m["lum"]: bad[i] = "dark: burnt or flux"
        elif q["gap"] > m["gap"]+T["comb_off"]: bad[i] = "something in the gap"
        elif q["around"] > m["around"]+T["comb_off"]: bad[i] = "something beside it"
    k = dict(posts=len(Q), bad=bad, _q=Q); n = len(bad)
    if max(m["gap"], m["around"]) > T["comb_used"]: return answer(False, "something beside most of the posts: a used strip, or not the strip", **k)      # comparing with neighbours cannot see this
    if m["lum"] < T["comb_lum"]: return answer(False, "most posts are dark: burnt, flux, or too little light", **k)
    return answer(not n, "" if not n else "post "+", ".join(f"{i}: {v}" for i, v in list(bad.items())[:4]), **k)

def sharpness(im):
    """Fine detail against coarse detail, about .2 to .5 in a picture in focus, .1 to .15 when 6 px soft."""
    g = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY); q = im.shape[1]/1920; g = cv2.GaussianBlur(g, (0, 0), 1.2).astype(np.float32); a, b = (np.percentile(np.abs(g-cv2.GaussianBlur(g, (0, 0), s*q))[::2, ::2], 99.5) for s in (3, 12)); return float(a/(b+1))
def look(what, image, job_info):
    """what: part, tray, wire, lid, lid_bed, bed_clear, comb. image: BGR picture or list of pictures. Never raises for bad pictures: refuses instead."""
    info = dict(job_info); ims = list(image) if isinstance(image, (list, tuple)) else [image]; pos = info["pos"]; info["pos"] = [pos] if np.ndim(pos) == 1 else list(pos)
    if any(i is None or i.ndim != 3 or i.dtype != np.uint8 for i in ims) or len(ims) != len(info["pos"]): return answer(False, "no usable picture")
    if any((i.shape[1], i.shape[0]) != (info["cam"].w, info["cam"].h) for i in ims): return answer(False, "picture size differs from the calibration")
    lv = [float(np.percentile(i[::16, ::16], 95)) for i in ims]
    if min(lv) < 25: return answer(False, "picture is dark: ring light or camera failed")
    if max(float((i[::16, ::16].min(2) > 250).mean()) for i in ims) > .5: return answer(False, "picture is overexposed")
    if max(float(np.median(cv2.absdiff(i[::8, 1::8], i[::8, ::8])))/(float(i[::8, ::8].mean())+8) for i in ims) > .15: return answer(False, "picture is noise: camera or cable fault")
    if what in ("part", "tray", "wire") and min(map(sharpness, ims)) < T["focus"]: return answer(False, "picture is out of focus")
    try:
        if what == "part": r = look_part(ims, info)
        elif what == "tray": r = look_tray(ims, info)
        elif what == "wire": r = look_wire(ims, info)
        elif what in ("lid", "lid_bed"): r = look_lid(ims, info, what)
        elif what == "bed_clear": r = look_bed(ims, info)
        elif what == "comb": r = look_comb(ims, info)
        else: return answer(False, f"unknown check {what}")
    except (cv2.error, IndexError, ValueError, np.linalg.LinAlgError) as e: return answer(False, f"picture could not be judged ({type(e).__name__}: {str(e)[:80]})")
    return r if job_info.get("debug") else {k: v for k, v in r.items() if k[0] != "_"}
