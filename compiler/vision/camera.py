"""Camera model, calibration and rectifying for the Pads-Up One tool camera. numpy and opencv only.
Bed frame: X right, Y back, Z up from the bed surface, mm. The head datum pose is pos = (X, Y, Z) as in the job file, so the lens sits at pos + off.
Picture frame: u right = +X, v down = -Y (a mount turned by any angle is covered by rz)."""
import json, math
import numpy as np, cv2
NAMES = ["f", "cx", "cy", "k1", "k2", "rx", "ry", "rz", "ox", "oy", "oz"]
NOMINAL = dict(w=1920, h=1080, f=2100.0, k1=0.0, k2=0.0, rx=0.0, ry=0.0, rz=0.0, ox=32.0, oy=0.0, oz=41.0)      # 6 mm lens, 70 above the deck when Z = 36

def rot(rx, ry, rz):
    return cv2.Rodrigues(np.array([rx, ry, 0.0]))[0] @ cv2.Rodrigues(np.array([0.0, 0.0, rz]))[0]

class Camera:
    def __init__(s, **k):
        d = dict(NOMINAL); d.update(k); d.setdefault("cx", (d["w"]-1)/2); d.setdefault("cy", (d["h"]-1)/2); s.__dict__.update(d); s.R = rot(s.rx, s.ry, s.rz)
    def params(s): return {k: float(getattr(s, k)) for k in NAMES} | dict(w=int(s.w), h=int(s.h))
    def save(s, path): json.dump(s.params(), open(path, "w"), indent=1)
    @classmethod
    def load(cls, path): return cls(**json.load(open(path)))
    def centre(s, pos): return np.array([pos[0]+s.ox, pos[1]+s.oy, pos[2]+s.oz])
    def project(s, P, pos):
        """bed points (N,3) -> pixels (N,2)"""
        d = (np.asarray(P, float).reshape(-1, 3)-s.centre(pos))*(1, -1, -1); q = d @ s.R.T
        x, y = q[:, 0]/q[:, 2], q[:, 1]/q[:, 2]; r = x*x+y*y; g = 1+s.k1*r+s.k2*r*r
        return np.c_[s.f*g*x+s.cx, s.f*g*y+s.cy]
    def unproject(s, uv, pos, z):
        """pixels -> bed (x, y) on the plane at height z"""
        p = (np.asarray(uv, float).reshape(-1, 2)-(s.cx, s.cy))/s.f; q = p.copy()
        for _ in range(8): r = (q*q).sum(1); q = p/(1+s.k1*r+s.k2*r*r)[:, None]
        d = np.c_[q, np.ones(len(q))] @ s.R; C = s.centre(pos); k = (C[2]-z)/d[:, 2]
        return np.c_[C[0]+k*d[:, 0], C[1]-k*d[:, 1]]
    def pose_over(s, x, y, z=7.0, dist=70.0):
        """datum pose that puts bed point (x, y, z) on the optical axis, dist below the lens"""
        d = np.array([0, 0, 1.0]) @ s.R; return (x-s.ox-dist*d[0]/d[2], y-s.oy+dist*d[1]/d[2], z+dist-s.oz)
    def scale(s, pos, z): return s.f/(pos[2]+s.oz-z)                                        # px per mm

def coarse_map(fn, w, h, step=16):
    """Evaluate fn(points (N,2) in output pixels) -> (N,2) on a coarse grid and fill in between. Exact enough (0.01 px) and 100 times faster."""
    nx, ny = w//step+3, h//step+3; gx = (np.arange(nx)-1+.5)*step-.5; gy = (np.arange(ny)-1+.5)*step-.5
    G = np.stack(np.meshgrid(gx, gy), -1).reshape(-1, 2); m = fn(G).reshape(ny, nx, 2).astype(np.float32)
    return cv2.resize(m, (nx*step, ny*step), interpolation=cv2.INTER_LINEAR)[step:step+h, step:step+w]

def rectify(img, cam, pos, x0, y0, w, h, ppm, z):
    """Straight, scaled view of the plane at height z: column = (x-x0)*ppm-0.5, row = (y0+h-y)*ppm-0.5 (y up). Area w x h mm. Returns picture and mask of pixels really seen."""
    W, H = int(round(w*ppm)), int(round(h*ppm))
    def fn(g): return cam.project(np.c_[x0+(g[:, 0]+.5)/ppm, y0+h-(g[:, 1]+.5)/ppm, np.full(len(g), z)], pos)
    m = coarse_map(fn, W, H); seen = (m[..., 0] >= 1) & (m[..., 0] <= img.shape[1]-2) & (m[..., 1] >= 1) & (m[..., 1] <= img.shape[0]-2)
    k = int(cam.scale(pos, z)/ppm/1.25)                                                        # shrink first when much finer than asked: no aliasing, and quicker
    if k > 1: hh, ww = img.shape[0]//k*k, img.shape[1]//k*k; img = cv2.resize(img[:hh, :ww], (ww//k, hh//k), interpolation=cv2.INTER_AREA); m = (m+.5)/k-.5
    return cv2.remap(img, m[..., 0], m[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE), seen

# ---------------------------------------------------------------- calibration
def find_dots(img, dmin, dmax):
    """Round or square pads of either polarity: centres (sub-pixel) and diameters in px."""
    g = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY); g = cv2.GaussianBlur(g, (0, 0), 1.0); best = np.zeros((0, 3))
    k = int(dmax*2.2) | 1; bg = cv2.blur(g.astype(np.float32), (k, k))
    for sg in (1, -1):
        d = sg*(g.astype(np.float32)-bg); t = .35*np.percentile(d, 98); n, lab, st, _ = cv2.connectedComponentsWithStats((d > max(t, 6)).astype(np.uint8)); out = []
        for i in range(1, n):
            x, y, w, h, a = st[i]
            if not (dmin <= min(w, h) and max(w, h) <= dmax and a > .6*w*h and max(w, h) < 1.35*min(w, h)) or x < 2 or y < 2 or x+w > g.shape[1]-2 or y+h > g.shape[0]-2: continue
            c, _ = cv2.findContours((lab[y:y+h, x:x+w] == i).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE); c = max(c, key=cv2.contourArea); m = cv2.moments(c)
            if m["m00"] <= 0: continue
            cx, cy = x+m["m10"]/m["m00"], y+m["m01"]/m["m00"]; r = max(w, h)*.75                     # outline moments, so glare inside a pad does not pull the centre
            out.append((*edge_centre(g, cx, cy, max(w, h)/2), math.sqrt(4*a/math.pi)))
        if len(out) > len(best): best = np.array(out)
    return best

def edge_centre(g, cx, cy, r):
    """Refine a dot centre from the sub-pixel edge on 32 rays (circle or square: opposite rays are averaged)."""
    an = np.arange(32)*2*math.pi/32; rr = np.arange(.5*r, 1.6*r, .5, np.float32)
    P = cv2.remap(g, (cx+np.outer(np.cos(an), rr)).astype(np.float32), (cy+np.outer(np.sin(an), rr)).astype(np.float32), cv2.INTER_LINEAR).astype(np.float32); G = np.abs(np.gradient(P, axis=1)); G[:, [0, -1]] = 0
    i = np.clip(G.argmax(1), 1, len(rr)-2); a, b, c = G[np.arange(32), i-1], G[np.arange(32), i], G[np.arange(32), i+1]; q = np.where(a+c-2*b < -1e-6, .5*(a-c)/np.minimum(a+c-2*b, -1e-6), 0); e = rr[i]+.5*np.clip(q, -1, 1)
    d = (e[:16]-e[16:])/2; A = np.c_[np.cos(an[:16]), np.sin(an[:16])]; ok = np.ones(16, bool)
    for _ in range(3): s, *_ = np.linalg.lstsq(A[ok], d[ok], rcond=None); res = np.abs(A @ s-d); ok = res <= max(.35, 2*np.median(res))
    return cx+s[0], cy+s[1]

def calibrate(images, poses, grid, guess=None):
    """images: views of a flat grid of round pads from different datum poses [(X, Y, Z), ...], at least two heights 8 mm apart.
    grid: dict(pitch, nx, ny, x0, y0, z, big=(i, j)): bed position of pad (0,0), rows along +X/+Y, height z, one pad (i, j) about 1.5 times larger. x0, y0 come from touching the big pad with the iron, so the
    camera offset is measured against the iron. Returns dict(ok, why, cam, rms_px, px_per_mm, rotation_deg, k1, offset, dots)."""
    g0 = guess or Camera(w=images[0].shape[1], h=images[0].shape[0], f=NOMINAL["f"]*images[0].shape[1]/1920); obs = []; p = grid["pitch"]; bi, bj = grid["big"]
    for n, (im, pos) in enumerate(zip(images, poses)):
        s = g0.scale(pos, grid["z"])*p; D = find_dots(im, .2*s, .95*s)
        if len(D) < 12: continue
        b = int(np.argmax(D[:, 2]))
        if D[b, 2] < 1.18*np.median(D[:, 2]): continue                                         # the big pad is not in view: no way to tell which pad is which
        d = D[:, None, :2]-D[None, :, :2]; L = np.hypot(d[..., 0], d[..., 1])+1e9*np.eye(len(D)); nn = np.where((L < 1.35*np.median(L.min(1))))
        a = np.arctan2(d[nn][:, 1], d[nn][:, 0]); th = math.atan2(np.sin(4*a).mean(), np.cos(4*a).mean())/4; pit = np.median(L[nn])                    # rotation modulo 90
        th += round((g0.rz-th)/(math.pi/2))*math.pi/2; e1, e2 = np.array([math.cos(th), math.sin(th)]), np.array([math.sin(th), -math.cos(th)])
        idx = {b: (bi, bj)}; todo = [b]                                                      # walk from pad to pad, so distortion does not add up
        while todo:
            q = todo.pop()
            for k in np.where(L[q] < 1.35*pit)[0]:
                if k in idx: continue
                v = (D[k, :2]-D[q, :2])/pit; a_, b_ = v @ e1, v @ e2
                if abs(a_-round(a_))+abs(b_-round(b_)) < .4 and abs(round(a_))+abs(round(b_)) == 1: idx[k] = (idx[q][0]+round(a_), idx[q][1]+round(b_)); todo.append(k)
        for k, (i, j) in idx.items():
            if 0 <= i < grid["nx"] and 0 <= j < grid["ny"]: obs.append((n, i, j, D[k, 0], D[k, 1]))
    seen = sorted({o[0] for o in obs}); bad = dict(ok=False, cam=None, dots=len(obs))
    if len(seen) < 3 or len(obs) < 60: return bad | dict(why=f"only {len(obs)} grid pads recognised in {len(seen)} pictures")
    zs = [poses[n][2] for n in seen]
    if max(zs)-min(zs) < 8: return bad | dict(why="the pictures must cover two heights at least 8 mm apart")
    O = np.array(obs, float); P = np.array(poses, float)[O[:, 0].astype(int)]; th = np.array([g0.f, g0.cx, g0.cy, g0.k1, g0.k2, g0.rx, g0.ry, g0.rz, g0.ox, g0.oy, g0.oz, 0.0])
    sc = np.array([10, 5, 5, .02, .05, .003, .003, .003, .1, .1, .1, .003])                     # last parameter: grid not square to the bed
    prior = np.array([200, 15, 15, .4, 1.0, .02, .02, .1, 4, 4, 8, .03])                       # weak: only keeps what the pictures cannot tell (tilt against image centre) near the nominal
    def res(t):
        c = Camera(w=g0.w, h=g0.h, **dict(zip(NAMES, t[:11]))); a = t[11]; u, v = (O[:, 1]-bi)*p, (O[:, 2]-bj)*p
        W = np.c_[grid["x0"]+bi*p+u*math.cos(a)-v*math.sin(a)-P[:, 0], grid["y0"]+bj*p+u*math.sin(a)+v*math.cos(a)-P[:, 1], grid["z"]-P[:, 2]]
        return (c.project(W, (0, 0, 0))-O[:, 3:]).ravel()
    lam = 1e-2; r = res(th); keep = np.ones(len(O), bool); t0 = th.copy()
    def cost(t, r): q = np.abs(r[np.repeat(keep, 2)]); return np.where(q < 1, q*q, 2*q-1).sum()+.05*(((t-t0)/prior)**2).sum()
    for it in range(60):
        J = np.stack([(res(th+sc*1e-3*(np.arange(12) == k))-r)/1e-3 for k in range(12)], 1); w = (np.repeat(keep, 2)/np.maximum(1, np.abs(r)))[:, None]
        A = J.T @ (w*J)+.05*np.diag((sc/prior)**2); b = -(J.T @ (w[:, 0]*r))-.05*(th-t0)*sc/prior**2; step = np.linalg.solve(A+lam*np.diag(np.diag(A)), b)*sc; r2 = res(th+step)
        if cost(th+step, r2) < cost(th, r):
            done = np.abs(step/sc).max() < 1e-4; th, r, lam = th+step, r2, lam/5; e = np.hypot(r[::2], r[1::2]); keep = e < max(1.5, 5*np.median(e))
            if done: break
        else: lam *= 6
        if lam > 1e8: break
    e = np.hypot(r[::2], r[1::2]); rms = float(np.sqrt((e[keep]**2).mean())); cam = Camera(w=g0.w, h=g0.h, **{k: float(v) for k, v in zip(NAMES, th)}); ok = rms < .6 and keep.mean() > .9
    return dict(ok=bool(ok), why="" if ok else f"grid fit is poor: {rms:.2f} px, {keep.mean():.0%} of pads used", cam=cam, rms_px=rms, px_per_mm=cam.f/70, rotation_deg=math.degrees(cam.rz), k1=cam.k1, k2=cam.k2, offset=(cam.ox, cam.oy, cam.oz), dots=int(keep.sum()), pictures=len(seen))
