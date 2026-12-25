"""SYNTHETIC PICTURES ONLY. A renderer that draws what the tool camera might see. It is not a photo and proves nothing about real parts.
It draws every feature at its own height through the full camera model (so high things shift sideways), then adds glare, blur, noise and JPEG.
What it leaves out: true reflections, flux film, dust, bent legs, real clone boards, focus change with height."""
import math
import numpy as np, cv2
import jobinfo as JI
from jobinfo import R, LIB, RW
from camera import coarse_map
SH = 6; K = 1 << SH
DECK = R.DECK_Z

def rgb(*c): return np.array(c[::-1], np.float32)
PETG = {"black": rgb(.045, .045, .05), "grey": rgb(.33, .34, .35), "orange": rgb(.85, .33, .06), "blue": rgb(.05, .16, .5), "green": rgb(.08, .36, .15), "red": rgb(.55, .05, .05), "white": rgb(.78, .78, .76),
        "silver": rgb(.52, .53, .55), "copper": rgb(.55, .30, .18)}
PCB = {"black": rgb(.03, .03, .035), "blue": rgb(.03, .08, .35), "green": rgb(.02, .22, .08), "red": rgb(.45, .03, .04), "purple": rgb(.16, .04, .26), "white": rgb(.82, .82, .80)}
METAL = {"gold": rgb(.83, .62, .25), "tin": rgb(.62, .63, .64), "copper": rgb(.72, .38, .22), "hasl": rgb(.66, .67, .69)}

def style(rng, split):
    """Random appearance. split 'tune' and 'held' draw from the same families with different numbers; 'unseen' is a look that tuning never saw:
    white boards with domed tin pads, silver flake or copper coloured plastic, one half of the ring light dead."""
    u = rng.uniform; s = dict(split=split)
    if split == "unseen":
        s |= dict(petg=rng.choice(["silver", "copper"]), pcb="white", metal="hasl", dome=u(.6, 1), flake=u(.1, .3), side=u(.35, .6), layer=u(.05, .14))
    else:
        s |= dict(petg=rng.choice(["black", "grey", "orange", "blue", "green", "red", "white"] if split == "tune" else ["black", "grey", "orange", "blue", "green", "red", "white"]), pcb=rng.choice(["black", "blue", "green", "red", "purple"]),
                  metal=rng.choice(["gold", "tin", "copper", "hasl"]), dome=u(0, .8), flake=0.0, side=u(0, .22), layer=u(.02, .12))
    s |= dict(glare=u(.2, 1.0), gloss=u(.02, .15), light=u(.75, 1.25), lc=(u(-12, 12), u(-8, 8)), la=u(0, 6.28), vig=u(.05, .35), warm=u(-.12, .12), blur=u(.5, 1.7), move=u(0, 1.5), noise=u(.004, .018), jpeg=int(u(65, 96)), raster=rng.choice([1, -1]), shadow=u(.2, .55), seed=int(rng.integers(1 << 30)))
    if split == "held": s |= dict(glare=u(.2, 1.15), blur=u(.5, 1.9), noise=u(.004, .021), jpeg=int(u(60, 96)), layer=u(.02, .14))
    return s

class Painter:
    def __init__(s, cam, pos, sty):
        s.cam, s.pos, s.sty = cam, pos, sty; s.im = np.zeros((cam.h, cam.w, 3), np.float32); s.rng = np.random.default_rng(sty["seed"]); s._w = {}; c = cam.unproject([(cam.w/2, cam.h/2)], pos, 0)[0]; k = (pos[2]+cam.oz)/cam.f; s.see = (*c, cam.w/2*k*1.06+3, cam.h/2*k*1.06+3)
    def world(s, z):
        z = round(z.mid if callable(z) else z, 1)
        if z not in s._w: s._w[z] = coarse_map(lambda g: s.cam.unproject(g, s.pos, z), s.cam.w, s.cam.h)
        return s._w[z]
    def px(s, P, z): P = np.asarray(P, float); z = z(P) if callable(z) else z; return s.cam.project(np.c_[P[:, :2], np.broadcast_to(np.asarray(z, float), len(P))], s.pos)
    def _roi(s, q, m=2):
        x0, y0 = np.floor(q.min(0)).astype(int)-m; x1, y1 = np.ceil(q.max(0)).astype(int)+m+1; x0, y0 = max(x0, 0), max(y0, 0); x1, y1 = min(x1, s.cam.w), min(y1, s.cam.h); return (x0, y0, x1, y1) if x1-x0 > 1 and y1-y0 > 1 else None
    def mask(s, polys, z):
        q = [s.px(dens(p), z) for p in polys]; r = s._roi(np.concatenate(q))
        if r is None: return None, None
        x0, y0, x1, y1 = r; m = np.zeros((y1-y0, x1-x0), np.uint8)
        cv2.fillPoly(m, [np.round((np.clip(a, -4000, 6000)-(x0, y0))*K).astype(np.int32) for a in q], 255, cv2.LINE_AA, SH); return r, m.astype(np.float32)/255
    def fill(s, polys, z, col, alpha=1.0, tex=None):
        """col: colour or function(X, Y) -> picture"""
        if not isinstance(polys, list): polys = [polys]
        x, y, w, h = s.see; polys = [q for q in polys if q[:, 0].max() > x-w and q[:, 0].min() < x+w and q[:, 1].max() > y-h and q[:, 1].min() < y+h]
        if not polys: return
        r, m = s.mask(polys, z)
        if r is None: return
        x0, y0, x1, y1 = r; a = (m*alpha)[..., None]; c = col
        if callable(col): W = s.world(z)[y0:y1, x0:x1]; c = col(W[..., 0], W[..., 1])
        s.im[y0:y1, x0:x1] = s.im[y0:y1, x0:x1]*(1-a)+a*c
    def line(s, P, z, width, col, alpha=1.0):
        P = np.asarray(P, float); vx, vy, vw, vh = s.see
        if P[:, 0].max() < vx-vw or P[:, 0].min() > vx+vw or P[:, 1].max() < vy-vh or P[:, 1].min() > vy+vh: return
        z = np.broadcast_to(np.asarray(z, float), len(P)); q = s.cam.project(np.c_[P[:, :2], z], s.pos); w = max(1.0, width*s.cam.scale(s.pos, float(z.mean()))); r = s._roi(q, int(w)+3)
        if r is None: return
        x0, y0, x1, y1 = r; d = np.gradient(q, axis=0); d /= np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-9)[:, None]; n = np.c_[-d[:, 1], d[:, 0]]*max(.05, (w-.9)/2); m = np.zeros((y1-y0, x1-x0), np.uint8)
        for i in range(len(q)-1):
            pg = np.array([q[i]+n[i], q[i+1]+n[i+1], q[i+1]-n[i+1], q[i]-n[i]])-(x0, y0)
            if np.abs(pg).max() < 5000: cv2.fillPoly(m, [np.round(pg*K).astype(np.int32)], 255, cv2.LINE_AA, SH)
        a = (m.astype(np.float32)/255*alpha)[..., None]; s.im[y0:y1, x0:x1] = s.im[y0:y1, x0:x1]*(1-a)+a*np.asarray(col, np.float32)
    def paste(s, tex, al, x, y, th, ppm, z):
        """flat picture tex (rows from +y to -y), centre at bed (x, y), turned by th"""
        h, w = al.shape; hw, hh = w/ppm/2, h/ppm/2; c, d = math.cos(th), math.sin(th); q = s.px([(x+c*a-d*b, y+d*a+c*b) for a, b in ((-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh))], z); r = s._roi(q)
        if r is None: return
        x0, y0, x1, y1 = r
        def fn(g): W = s.cam.unproject(g+(x0, y0), s.pos, z)-(x, y); return np.c_[(W[:, 0]*c+W[:, 1]*d+hw)*ppm-.5, (hh-(-W[:, 0]*d+W[:, 1]*c))*ppm-.5]
        m = coarse_map(fn, x1-x0, y1-y0); k = ppm/s.cam.scale(s.pos, z)*.4
        if k > .35: tex, al = cv2.GaussianBlur(tex, (0, 0), k), cv2.GaussianBlur(al, (0, 0), k, borderType=cv2.BORDER_CONSTANT)
        t = cv2.remap(tex, m[..., 0], m[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE); a = cv2.remap(al, m[..., 0], m[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)[..., None]; s.im[y0:y1, x0:x1] = s.im[y0:y1, x0:x1]*(1-a)+a*t
    def shade(s, boxes, z=DECK):
        """soft dark halo of tall things"""
        q = 8; h, w = s.cam.h//q+1, s.cam.w//q+1; m = np.zeros((h, w), np.uint8); d = .5*np.array([math.cos(s.sty["la"]), math.sin(s.sty["la"])])
        for b in boxes: cv2.fillPoly(m, [np.round(np.clip((s.px(np.asarray(b)+d, z))/q, -500, 800)*K).astype(np.int32)], 255, cv2.LINE_AA, SH)
        m = cv2.GaussianBlur(m, (0, 0), .7*s.cam.scale(s.pos, z)/q); s.im *= (1-s.sty["shadow"]*cv2.resize(m, (s.cam.w, s.cam.h)).astype(np.float32)/255)[..., None]
    def plastic(s, tone=1.0, ang=None, pitch=.42):
        """printed surface: colour, raster lines, a little gloss"""
        st = s.sty; c = PETG[st["petg"]]*tone; a = (math.pi/4*st["raster"]) if ang is None else ang; ph = s.rng.uniform(0, 6.28); ax, ay = math.cos(a), math.sin(a); wob = s.rng.uniform(2, 9)
        def f(X, Y):
            u = (X*ax+Y*ay); v = -X*ay+Y*ax; l = np.sin(2*math.pi*u/pitch+ph+.8*np.sin(v/wob)); l2 = l*(1+.5*np.sin(v*1.7+np.floor(u/pitch)*2.4)); g = np.maximum(l2, 0)**4
            t = c*(1+st["layer"]*l2)[..., None]+(st["gloss"]*.35*g)[..., None]
            if st["flake"]: r = np.random.default_rng(1).random((64, 64)).astype(np.float32); i = (np.abs(X*9).astype(int)*7+np.abs(Y*9).astype(int)*13) % 64; j = (np.abs(Y*9).astype(int)*5+np.abs(X*9).astype(int)*3) % 64; t = t*(1+st["flake"]*(r[i, j]-.5)[..., None])
            return t
        return f
    def finish(s):
        st = s.sty; h, w = s.cam.h, s.cam.w; q = 16; Y, X = np.mgrid[0:h//q+2, 0:w//q+2].astype(np.float32)*q; k = s.cam.f/70; X = (X-w/2)/k-st["lc"][0]; Y = (Y-h/2)/k-st["lc"][1]; r2 = (X*X+Y*Y)/900
        L = st["light"]*(1-st["vig"]*r2)*(1+st["side"]*(X*math.cos(st["la"])+Y*math.sin(st["la"]))/25); L = np.clip(cv2.resize(L.astype(np.float32), None, fx=q, fy=q, interpolation=cv2.INTER_LINEAR)[:h, :w], .08, 3)
        im = s.im*L[..., None]*np.array([1-st["warm"], 1, 1+st["warm"]], np.float32); r = s.rng
        im = cv2.GaussianBlur(im, (0, 0), st["blur"])
        if st["move"] > .6: n = 7; a = r.uniform(0, math.pi); ker = np.zeros((n, n), np.float32); d = st["move"]; cv2.line(ker, tuple(int(v) for v in np.round((n//2+np.array([-math.cos(a), -math.sin(a)])*d))), tuple(int(v) for v in np.round((n//2+np.array([math.cos(a), math.sin(a)])*d))), 1.0, 1, cv2.LINE_AA); im = cv2.filter2D(im, -1, ker/ker.sum())
        im += r.standard_normal(im.shape, np.float32)*st["noise"]*np.sqrt(np.clip(im, 0, 1)+.05)*1.6
        im = (np.clip(im, 0, 1)**(1/2.2)*255).astype(np.uint8); return cv2.imdecode(cv2.imencode(".jpg", im, [cv2.IMWRITE_JPEG_QUALITY, st["jpeg"]])[1], 1)

def dens(p, step=3.0):
    p = np.asarray(p, float); o = []
    if np.ptp(p, axis=0).max() < step: return p
    for a, b in zip(p, np.roll(p, -1, 0)): n = max(1, int(math.dist(a, b)/step)); o += [a+(b-a)*i/n for i in range(n)]
    return np.array(o)
def rect(x0, x1, y0, y1): return np.array([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], float)
_U = {n: np.c_[np.cos(np.arange(n)*2*math.pi/n), np.sin(np.arange(n)*2*math.pi/n)] for n in (14, 28)}
def circ(x, y, r, n=28): return _U[n]*r+(x, y)
def rrect(x0, x1, y0, y1, r, n=8):
    o = []
    for cx, cy, a in ((x1-r, y1-r, 0), (x0+r, y1-r, 1), (x0+r, y0+r, 2), (x1-r, y0+r, 3)): t = (a+np.linspace(0, 1, n))*math.pi/2; o.append(np.c_[cx+r*np.cos(t), cy+r*np.sin(t)])
    return np.concatenate(o)

# ---------------------------------------------------------------- flat part pictures, drawn pads-up in the part's own frame
class Tex:
    def __init__(s, w, h, ppm=44): s.w, s.h, s.k = w, h, ppm; s.t = np.zeros((int(h*ppm), int(w*ppm), 3), np.float32); s.a = np.zeros(s.t.shape[:2], np.float32); s.h2, s.w2 = s.t.shape[0]/ppm/2, s.t.shape[1]/ppm/2
    def ij(s, P): P = np.asarray(P, float); return np.c_[(P[:, 0]+s.w2)*s.k-.5, (s.h2-P[:, 1])*s.k-.5]
    def m(s, P):
        q = s.ij(P); x0, y0 = np.maximum(np.floor(q.min(0)).astype(int)-2, 0); x1, y1 = np.ceil(q.max(0)).astype(int)+3; sl = np.s_[y0:max(y1, y0+1), x0:max(x1, x0+1)]; m = np.zeros(s.a[sl].shape, np.uint8)
        if m.size: cv2.fillPoly(m, [np.round((q-(x0, y0))*K).astype(np.int32)], 255, cv2.LINE_AA, SH)
        return m.astype(np.float32)/255, sl, q-(x0, y0)
    def fill(s, P, col, alpha=1.0, body=True):
        m, sl, _ = s.m(P); m = m*alpha; s.t[sl] = s.t[sl]*(1-m[..., None])+m[..., None]*np.asarray(col, np.float32)
        if body: s.a[sl] = np.maximum(s.a[sl], m)
    def metal(s, P, sty, rng, metal, col=None):
        """a pad with its own tilt and dome: mirror-dark, mirror-bright, or a ring or spot of glare"""
        c = METAL[metal] if col is None else col; m, sl, q = s.m(P)
        if not m.size: return
        cx, cy = (q.max(0)+q.min(0))/2; r = max(np.ptp(q[:, 0]), np.ptp(q[:, 1]))/2+1e-6; Y, X = np.mgrid[0:m.shape[0], 0:m.shape[1]].astype(np.float32); X = (X-cx)/r; Y = (Y-cy)/r
        g = sty["glare"]; b = rng.uniform(.45, 1.25); v = b*(1+rng.uniform(-.3, .3)*X+rng.uniform(-.3, .3)*Y); ox, oy = rng.uniform(-.5, .5, 2); d = np.hypot(X-ox, Y-oy); dm = sty["dome"]
        sp = g*rng.uniform(0, 1.3)*np.exp(-((d-rng.uniform(.1, .8)*dm)/rng.uniform(.12, .5))**2)
        if rng.random() < .15*g: sp = sp+rng.uniform(.6, 1.5)                                   # the whole pad mirrors the ring light
        s.t[sl] = s.t[sl]*(1-m[..., None])+m[..., None]*(c*v[..., None]+sp[..., None]); s.a[sl] = np.maximum(s.a[sl], m)
    def text(s, x, y, st, size, col, alpha, ang=0):
        f = cv2.FONT_HERSHEY_SIMPLEX; sc = size*s.k/22; (w, h), _ = cv2.getTextSize(st, f, sc, max(1, int(.13*s.k))); p = np.zeros((h+12, w+12), np.uint8); cv2.putText(p, st, (6, h+6), f, sc, 255, max(1, int(.13*s.k)), cv2.LINE_AA)
        p = np.rot90(p, ang).astype(np.float32)/255*alpha; q = s.ij([(x, y)])[0].astype(int); y0, x0 = q[1]-p.shape[0]//2, q[0]-p.shape[1]//2; y1, x1 = max(y0, 0), max(x0, 0); Y, X = min(y0+p.shape[0], s.t.shape[0]), min(x0+p.shape[1], s.t.shape[1])
        if Y > y1 and X > x1: a = p[y1-y0:Y-y0, x1-x0:X-x0][..., None]*s.a[y1:Y, x1:X][..., None]; s.t[y1:Y, x1:X] = s.t[y1:Y, x1:X]*(1-a)+a*col

def pad_shape(kind, x, y, w, h):
    if kind == "round": r = min(w, h)/2; return circ(x, y, r) if abs(w-h) < .25 else rrect(x-w/2, x+w/2, y-h/2, y+h/2, r*.98)
    return rrect(x-w/2, x+w/2, y-h/2, y+h/2, min(w, h)*(.02 if kind == "rect" else .25))

def part_tex(t, sty, rng, hidden=()):
    """Picture of a part seen pads-up. hidden: pads that cannot be seen (masked, dark or covered)."""
    T = Tex(max(t.w, 9.8 if t.name == "TACT6" else 0, max([2*abs(q[1])+q[3] for q in t.pads] or [0]))+1.0, max(t.d, max([2*abs(q[2])+q[4] for q in t.pads] or [0]))+1.0, 44 if t.w < 30 else 24)
    pcb = PCB[sty["pcb"]]; dark = pcb.mean() < .4; silk = (rgb(.85, .85, .82) if dark else rgb(.08, .08, .08)); u = rng.uniform; B = rect(-t.w/2, t.w/2, -t.d/2, t.d/2); metal = sty["metal"]; ks, kw = u(.88, 1.12), u(.88, 1.12); hole = t.hole; shape = rng.choice(["rect", "soft", "round"]); body = pcb; ptone = 1.0
    if t.kind == "ic" and t.name != "WS2812B":
        B = rrect(-t.w/2, t.w/2, -t.d/2, t.d/2, u(.1, 1.2)); T.fill(B, pcb); cu = pcb*u(1.05, 1.5)+.01
        for _ in range(int(u(3, 10))):                                                         # tracks under the mask
            x, y = u(-t.w/2, t.w/2), u(-t.d/2, t.d/2); l = u(2, 9); w = u(.12, .5); T.fill(rect(x, x+l, y, y+w) if rng.random() < .5 else rect(x, x+w, y, y+l), cu, .7, False)
        cx = 0 if len({q[1] for q in t.pads}) > 1 else -np.sign(t.pads[0][1])*t.w*.12
        for _ in range(int(u(2, 9))): T.metal(circ(cx+u(-.28, .28)*t.w, u(-.42, .42)*t.d, u(.2, .35)), sty, rng, metal)
        for _ in range(int(u(0, 5))):                                                          # small components or bare extra pads
            x, y = cx+u(-.22, .22)*t.w, u(-.4, .4)*t.d; w, h = u(.8, 3), u(.8, 3)
            if rng.random() < .5: T.fill(rect(x-w/2, x+w/2, y-h/2, y+h/2), rgb(.05, .05, .05) if rng.random() < .6 else rgb(.5, .38, .25))
            else: T.metal(rect(x-w/3, x+w/3, y-h/3, y+h/3), sty, rng, metal)
        for q in t.pads:
            sg = -np.sign(q[1]); T.text(q[1]+sg*u(2.0, 2.4), q[2], q[0].replace("IO", ""), u(.75, 1.05), silk, .9)
            if rng.random() < .08*sty.get("boxes", 1): pass
        if rng.random() < .5:                                                                  # white frame round the pads
            for q in t.pads:
                g = .3
                for r_ in (rect(q[1]-q[3]/2-g, q[1]+q[3]/2+g, q[2]+q[4]/2+g*.5, q[2]+q[4]/2+g*.5+.12), rect(q[1]-q[3]/2-g, q[1]+q[3]/2+g, q[2]-q[4]/2-g*.5-.12, q[2]-q[4]/2-g*.5)): T.fill(r_, silk, .85, False)
        T.text(cx, u(-.3, .3)*t.d, rng.choice(["V1.3", "HW-611", "SHT3x", "MINI", "2024", "GM0.96"]), u(1, 1.6), silk, .9, int(rng.integers(0, 4)))
    elif t.name == "WS2812B": T.fill(B, rgb(.8, .8, .74)*u(.8, 1.05)); T.fill(circ(0, 0, 1.7), rgb(.7, .69, .6)*u(.8, 1.1), .5); ptone = .9
    elif t.kind == "switch": T.fill(B, rgb(.05, .05, .055)*u(.8, 1.6)); T.fill(circ(0, 0, 1.6), rgb(.12, .12, .12)); metal = "tin"; [T.metal(circ(a*2.2, b*2.2, .35), sty, rng, "tin") for a in (-1, 1) for b in (-1, 1)]
    elif t.kind in ("clip",): T.fill(B, rgb(.30, .30, .29)*u(.7, 1.2)); T.fill(rect(-t.w/2+.4, t.w/2-.4, -t.d/2+.4, t.d/2-.4), rgb(.22, .22, .22)*u(.6, 1.3)); metal = "tin"; ks = kw = u(.96, 1.04); shape = "rect"
    elif t.kind == "hub": metal = rng.choice(["copper", "tin"]); ks = kw = 1.0
    else:
        c = {"r": rgb(.82, .82, .8), "c": rgb(.55, .42, .28), "led": rgb(.55, .62, .42), "d": rgb(.06, .06, .06)}[t.kind] if t.name != "PTC1206" else rgb(.08, .3, .12)
        T.fill(B, c*u(.85, 1.1)); metal = "tin"; ks, kw = u(.8, 1.2), 1.0; shape = "rect"
        if t.kind == "led": T.fill(np.array([(-.4, -.35), (.4, -.35), (0, .4)]), rgb(.1, .35, .12))
    for q in t.pads:
        n, x, y, w, h, e = q; o = np.sign(y)*(h/2) if t.kind in ("r", "c", "d", "led") else 0; hh = h*ks; yy = y+o-np.sign(y)*hh/2 if o else y       # end caps keep their outer edge
        P = pad_shape(shape if not o else "rect", x, yy, w*kw, hh)
        if n in hidden: T.fill(P, T.t[tuple(np.clip(T.ij([(x*.55, y+.9)])[0][::-1].astype(int), 0, np.array(T.a.shape)-1))]*u(.8, 1.2), 1.0, False); continue
        T.metal(P, sty, rng, metal, METAL[metal]*ptone)
        if hole and rng.random() < .97: T.fill(circ(x, y, .5), rgb(.02, .02, .02)+u(0, .12), 1.0, False)
    return T

def draw_cell(p, x, y, th, top, turned):
    """AA cell lying in its trough; + end at -x when th = 0"""
    r = 7.1; s = p.sty; u = p.rng.uniform; c = [rgb(.05, .05, .06), rgb(.75, .55, .1), rgb(.1, .35, .15), rgb(.6, .62, .65)][int(p.rng.integers(4))]; k = -1 if turned else 1; C, S = math.cos(th), math.sin(th)
    def L(P): P = np.asarray(P, float); P = P*(k, 1); return np.c_[x+C*P[:, 0]-S*P[:, 1], y+S*P[:, 0]+C*P[:, 1]]
    zc = top-7.25
    for i in range(13):
        a = math.pi/2*i/12; hw = r*math.cos(a); z = zc+r*math.sin(a); f = .35+.65*math.sin(a)+(s["glare"]*.5 if abs(i-8) < 1.5 else 0)
        p.fill(L(rect(-24.2, 24.6, -hw, hw)), z, c*f+(.03 if i > 7 else 0)); p.fill(L(rect(-24.2, -18, -hw, hw)), z, (rgb(.75, .5, .2) if c.mean() < .1 else rgb(.8, .8, .8))*f) if i % 1 == 0 else 0
        if hw < r: p.fill(L(rect(24.6, 24.9, -min(hw, 6.2), min(hw, 6.2))), z, METAL["tin"]*f)
        n = 2.7*math.cos(a); p.fill(L(rect(-25.4, -24.2, -n, n)), zc+2.7*math.sin(a), METAL["tin"]*f)

# ---------------------------------------------------------------- scenes
def draw_bed(p):
    r = p.rng; base = rgb(.10, .095, .08)*r.uniform(.7, 1.8) if r.random() < .6 else rgb(.42, .30, .12)*r.uniform(.6, 1.0); h, w = p.cam.h, p.cam.w; k = max(1.0, p.cam.scale(p.pos, 0)/30)
    n = cv2.resize(r.standard_normal((int(h/6/k)+2, int(w/6/k)+2)).astype(np.float32), (w, h), interpolation=cv2.INTER_CUBIC); g = p.sty["glare"]; p.im[:] = base*(1+.16*n)[..., None]+(.05*g*np.maximum(n-.9, 0))[..., None]
    if r.random() < .5:                                                                      # fine marks and scratches
        for _ in range(4): a = r.uniform(0, 220, 2); b = a+r.uniform(-25, 25, 2); p.line([a, b], 0, .1, base*r.uniform(1.1, 1.35), .5)

class Slope:
    """height of a tilted plane: mid at (x, y), tx and ty mm of rise over the width w and depth d"""
    def __init__(s, mid, x, y, gx, gy): s.mid, s.x, s.y, s.gx, s.gy = mid, x, y, gx, gy
    def __call__(s, P): return s.mid+(P[:, 0]-s.x)*s.gx+(P[:, 1]-s.y)*s.gy
def draw_lid(p, job, where, dx=0, dy=0, dth=0, dz=0, size=1.0, tx=0.0, ty=0.0):
    """tx, ty: how much higher the right and the back edge stand than the opposite one; dz is the middle"""
    x, y, w, d = job.lid_nominal(where); top = job.lid_top(where)+dz; z0 = max(0.0, top-(job.H-R.LID_RIM_Z)); C, S = size*math.cos(dth), size*math.sin(dth); T = lambda P: np.c_[x+dx+C*P[:, 0]-S*P[:, 1], y+dy+S*P[:, 0]+C*P[:, 1]]
    Z = (lambda z: Slope(z, x+dx, y+dy, tx/w, ty/d)) if tx or ty else (lambda z: z)
    P = lambda g: T(rrect(-w/2+g, w/2-g, -d/2+g, d/2-g, 6.3-g*.6)); p.shade([T(rect(-w/2-.8, w/2+.8, -d/2-.8, d/2+.8))], z0); side = PETG[p.sty["petg"]]*.45
    for i, z in enumerate(np.arange(z0, top-1.0, .4)): p.fill(P(0), Z(z), side*(1+.12*(i % 2)))
    for i in range(4): p.fill(P(i/3), Z(top-1+i/3), PETG[p.sty["petg"]]*(.6+.1*i)+p.sty["gloss"]*.4*(i == 2))
    p.fill(P(1.0), Z(top), p.plastic(1.0))

def fan(P, k=1): return np.asarray(P, float)
def wire_line(path):
    """[(x, y, kind...)] -> dense line and heights above the deck"""
    q = [path[0][:2]]; z = [.15]
    for a, b in zip(path, path[1:]):
        n = max(1, int(math.dist(a[:2], b[:2])/.8)); q += [(a[0]+(b[0]-a[0])*i/n, a[1]+(b[1]-a[1])*i/n) for i in range(1, n+1)]
    return np.array(q)

def draw_wire(p, job, path, off, joints=True, lift=None):
    """off: function(point index, path) giving the sideways error at every node is already in path. Heights: low on the deck, a little up at pegs."""
    r = p.rng; q = wire_line(path); s = np.r_[0, np.cumsum(np.hypot(*np.diff(q, axis=0).T))]; pegs = np.array(job.pg["pegs"]); d = np.hypot(q[:, None, 0]-pegs[None, :, 0], q[:, None, 1]-pegs[None, :, 1]).min(1) if len(pegs) else np.full(len(q), 9.0)
    up = r.uniform(0, 1.0); z = DECK+.14+up*np.exp(-((d-1.1)/2.5)**2); inside = q[:, 0] < job.W-1.5; z[~inside] = DECK+.6
    Q = q+(job.ox, job.oy); c = rgb(.62, .25, .10)*r.uniform(.75, 1.15); vis = Q[:, 0] < job.ox+job.W+3; Q, z, s = Q[vis], z[vis], s[vis]
    if len(Q) < 2: return
    p.line(Q+(.05, -.05), z-.1, .30, rgb(0, 0, 0), .35); p.line(Q, z, R.WIRE_D, c*.7); a = np.arctan2(*np.gradient(Q, axis=0).T[::-1]); g = p.sty["glare"]*(.35+.65*np.abs(np.cos(a-p.sty["la"])))
    for i in range(0, len(Q)-1, 4): p.line(Q[i:i+5], z[i:i+5], .09, c*1.3+g[i]*.75*(.6+.4*math.sin(i*.9)), .9)

def draw_joint(p, x, y, w, h):
    r = p.rng; k = r.uniform(.75, 1.05); rx, ry = max(.75, min(w/2*k, 1.4)), max(.55, min(h/2*k, 1.2)); a = np.arange(26)*2*math.pi/26; wob = 1+.06*np.sin(3*a+r.uniform(0, 6)); e = np.array([math.cos(p.sty["la"]), -math.sin(p.sty["la"])])*.15
    P = np.c_[x+rx*wob*np.cos(a), y+ry*wob*np.sin(a)]
    if r.random() < .6: p.fill(circ(x+r.uniform(-.3, .3), y+r.uniform(-.3, .3), max(rx, ry)*1.5), DECK+.02, rgb(.45, .3, .1), .18)
    for i in range(6): f = 1-i/6; p.fill((P-(x, y))*math.sqrt(f)+(x, y), DECK+.1+.12*i, METAL["tin"]*(.35+.11*i))
    p.fill(circ(x+e[0]*2, y+e[1]*2, r.uniform(.12, .3)), DECK+.7, rgb(1, 1, 1)*(.7+p.sty["glare"]), .95)

def draw_tray(p, job, parts=None, wires=(), defects=(), empty=False):
    """parts: {ref: dict(dx, dy, dth, type, turned, hidden) or None}; wires: list of paths already changed for their errors; defects: list of tuples, see below."""
    r = p.rng; W, D, ox, oy = job.W, job.D, job.ox, job.oy; top = DECK+R.WALL_ABOVE; O = lambda P: np.asarray(P, float)+(ox, oy); draw_bed(p); miss = {d[1] for d in defects if d[0] == "no_peg"}; pegs = [q for i, q in enumerate(job.pg["pegs"]) if i not in miss]; blocked = {d[1] for d in defects if d[0] == "no_pocket"}
    for z in (0, 2.3, 4.6, 6.4): p.fill(O(rrect(0, W, 0, D, 4)), z, PETG[p.sty["petg"]]*.4)
    p.fill(O(rrect(0, W, 0, D, 4)), DECK, p.plastic())
    p.shade([O(circ(x, y, 1.5)) for x, y in pegs]+[O(rect(-1, R.WALL_T+.6, 0, D)), O(rect(W-R.WALL_T-.6, W+1, 0, D)), O(rect(0, W, -1, R.WALL_T+.6)), O(rect(0, W, D-R.WALL_T-.6, D+1))]+[O(rect(g["x"]-.8, g["x"]+.8, g["y"]-1.8, g["y"]+1.8)) for g in job.pg["gates"]])
    floor = PETG[p.sty["petg"]]*r.uniform(.3, .55)
    for q in job.used:                                                                      # wells round the pads
        ref, n = q.split("."); x, y, w, h = job.pad(ref, n)
        if ref not in blocked: p.fill(O(rect(x-w/2-2, x+w/2+2, y-h/2-1, y+h/2+1)), DECK, floor*.9); p.fill(O(rect(x-w/2-1.9, x+w/2+1.9, y-h/2-.9, y+h/2+.9)), DECK-1, p.plastic(.62))
    for ref, (t, x, y, a) in job.parts.items():
        if ref in blocked: continue
        w, d = t.w/2+.2, t.d/2+.2
        if t.key: p.fill(O(rect(x-5.4, x+5.4, y-3.6, y+3.6)), DECK, floor*.9)
        if t.d > 5 and not t.last: p.fill(O(rect(x-w-.4, x+w+.4, y-d-.4, y+d+.4)), DECK, PETG[p.sty["petg"]]*.8)
        p.fill(O(rect(x-w, x+w, y-d, y+d)), DECK, floor*.55); f = max(1.6, DECK-t.h)
        F = rect(x-w+.15, x+w-.15, y-d+.15, y+d-.15); m = min(1.0, (DECK-f)*.02); p.fill(O(F), DECK-.01, p.plastic(r.uniform(.45, .7)), .95)
        if t.window: k = -1 if a else 1; wx, wy, ww, wh, kd = t.window; p.fill(O(rect(x+k*wx-min(ww, t.w-1)/2, x+k*wx+min(ww, t.w-1)/2, y+k*wy-min(wh, t.d-1)/2, y+k*wy+min(wh, t.d-1)/2)), DECK-.01, rgb(.04, .04, .04) if kd == "open" else PETG[p.sty["petg"]]*.9)
        if t.key: p.fill(O(circ(x, y, 1.7)), DECK-.01, PETG[p.sty["petg"]]*.8)
    cells = []
    if not empty:
        for ref, (t, x, y, a) in job.parts.items():
            q = (parts or {}).get(ref, {})
            if q is None: continue
            tt = LIB[q.get("type", t.name)]; th = math.radians(a+(180 if q.get("turned") else 0)+q.get("rot90", 0))+q.get("dth", 0); X, Y = ox+x+q.get("dx", 0), oy+y+q.get("dy", 0)
            if t.kind == "cell": cells.append((X, Y, q, a)); continue
            T = part_tex(tt, p.sty, r, q.get("hidden", ())); p.paste(T.t, T.a, X, Y, th, T.k, DECK+q.get("dz", 0))
            if tt.name == "OLED096": p.fill([(np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]]) @ rect(-6, 5, -9, 9).T).T+(X, Y)], DECK+1, rgb(.04, .04, .04)) if r.random() < .5 else None
    for g in job.pg["gates"]:
        x, y = g["x"], g["y"]; ga, sl = R.GATE_HALF, R.GATE_GAP/2
        for z in np.arange(0, R.GATE_H+.01, .6): s = sl if z <= R.GATE_STRAIGHT else sl+(z-R.GATE_STRAIGHT)/(R.GATE_H-R.GATE_STRAIGHT)*(R.GATE_MOUTH-sl); f = PETG[p.sty["petg"]]*(.55+.15*z/R.GATE_H) if z < R.GATE_H-.1 else PETG[p.sty["petg"]]*1.05+p.sty["gloss"]*.2; p.fill([O(rect(x-.6, x+.6, y+s, y+ga)), O(rect(x-.6, x+.6, y-ga, y-s))], DECK+z, f)
    for w in wires: draw_wire(p, job, w["path"], None)
    for w in wires:
        for q in w["path"]:
            if q[2] == "joint": a = job.pad(*q[3].split("."))[2:]; draw_joint(p, *O([w.get("joint_at", {}).get(q[3], q[:2])])[0], *a)
    for d in defects:
        if d[0] == "blob": P = O([d[1:3]])[0]; [p.fill(circ(*P, d[3]*math.sqrt(1-i/5)), DECK+.15*i, PETG[p.sty["petg"]]*(.6+.12*i)+(.3*p.sty["gloss"] if i == 4 else 0)) for i in range(5)]
    for x, y in pegs:
        P = O([(x, y)])[0]; pl = PETG[p.sty["petg"]]
        for z in np.arange(0, 3.05, .5): p.fill(circ(*P, 1.0), DECK+z, pl*(.5+.06*z))
        for z in np.arange(2.8, 3.5, .15): p.fill(circ(*P, 1.0+min(.3, (z-2.7)*.6)), DECK+z, pl*(.55+.1*z/3.5)+p.sty["gloss"]*.1)
        p.fill(circ(*P, 1.27), DECK+3.5, pl*r.uniform(.95, 1.12)+p.sty["gloss"]*r.uniform(.1, .5)); a = r.uniform(0, 6.28); p.line(circ(*P, .7, 14)[:9], DECK+3.5, .15, pl*r.uniform(.8, 1.25), .5)
    for X, Y, q, a in cells: draw_cell(p, X, Y, math.radians(a)+q.get("dth", 0), DECK+9.1, q.get("turned", False))
    for i in miss: x, y = job.pg["pegs"][i]; p.fill(O(circ(x, y, 1.05)), DECK+.3, PETG[p.sty["petg"]]*r.uniform(.7, .95)) if r.random() < .5 else None
    for d in defects:
        if d[0] == "string": a, b, wd = O([d[1:3], d[3:5]])[0], O([d[1:3], d[3:5]])[1], d[5]; n = 12; t = np.linspace(0, 1, n)[:, None]; sag = np.sin(t*math.pi)*r.uniform(-.4, .4); Q = a+(b-a)*t+sag*np.array([-(b-a)[1], (b-a)[0]])/max(math.dist(a, b), 1e-6); z = DECK+d[6]*(1-.5*np.sin(t[:, 0]*math.pi)); p.line(Q, z, wd, PETG[p.sty["petg"]]*.85); p.line(Q, z, wd*.4, PETG[p.sty["petg"]]*1.4+p.sty["gloss"]+.05+p.sty["glare"]*.18, .85)
    ys = [s_["y"] for s_ in job.pg["slots"]]; ring = [O(rect(0, R.WALL_T, 0, D)), O(rect(0, W, 0, R.WALL_T)), O(rect(0, W, D-R.WALL_T, D))]; e = sorted(ys); prev = 0; right = []
    for y in e: right.append((prev, y-.3)); prev = y+.3
    right.append((prev, D))
    for z in np.arange(DECK, top+.01, 1.0):
        c = PETG[p.sty["petg"]]*(.5+.03*(z-DECK)) if z < top-.2 else p.plastic(1.05, 0)
        for q in ring+[O(rect(W-R.WALL_T, W, a, b)) for a, b in right if b > a]: p.fill(q, z, c)

def scene_tray(cam, pos, sty, job, **k): p = Painter(cam, pos, sty); draw_tray(p, job, **k); return p.finish()
def scene_lid(cam, pos, sty, job, where, present=True, **k):
    p = Painter(cam, pos, sty)
    if where == "lid" and not present: draw_tray(p, job)
    else:
        draw_bed(p)
        if present: draw_lid(p, job, where, **k)
    return p.finish()
def scene_bed(cam, pos, sty, items=()):
    """items: ('box', x, y, w, d, h) a product or part left behind; ('blob', x, y, r); ('string', x0, y0, x1, y1, width)"""
    p = Painter(cam, pos, sty); draw_bed(p); c = PETG[sty["petg"]]
    for q in items:
        if q[0] == "box": [p.fill(rrect(q[1]-q[3]/2, q[1]+q[3]/2, q[2]-q[4]/2, q[2]+q[4]/2, min(q[3], q[4])*.1), z, c*(.45 if z < q[5]-1 else .95)) for z in np.arange(0, q[5]+.01, 1.0)]
        if q[0] == "blob": [p.fill(circ(q[1], q[2], q[3]*(1-i*.15)), .3*i, c*(.6+.12*i)) for i in range(4)]
        if q[0] == "string": p.line([(q[1]+(q[3]-q[1])*t, q[2]+(q[4]-q[2])*t+3*math.sin(t*5)) for t in np.linspace(0, 1, 20)], .4, q[5], c)
    return p.finish()
def scene_comb(cam, pos, sty, defects=()):
    """Strip assumed: dark board 16 x 100, post = flat tinned or gold pad 1.6 x 1.6 every 3.0, two notched plastic rails at x +/-3.2. defects: (kind, post, ...)"""
    p = Painter(cam, pos, sty); draw_bed(p); r = p.rng; T = Tex(16, 100, 40); T.fill(rect(-8, 8, -50, 50), PCB[sty["pcb"]]); kd = {}; m = sty["metal"] if sty["metal"] != "copper" else "gold"
    for d in defects: kd.setdefault(d[1], []).append(d)
    yc = R.COMB_Y0+(R.COMB_N-1)*R.COMB_PITCH/2; f = lambda i: R.COMB_Y0+i*R.COMB_PITCH-yc
    for i in range(R.COMB_N):
        T.fill(rect(.9, 5, f(i)-.12, f(i)+.12), PCB[sty["pcb"]]*1.4+.01, .8); ks = {d[0] for d in kd.get(i, [])}
        if "missing" in ks: continue
        T.metal(rrect(-.8, .8, f(i)-.8, f(i)+.8, .1), sty, r, m)
        if "burnt" in ks: T.fill(circ(r.uniform(-.2, .2), f(i), r.uniform(.6, 1.0)), rgb(.06, .04, .02), r.uniform(.75, .95))
        if i % 4 == 0: T.text(-6, f(i), str(i), 1.2, rgb(.85, .85, .82) if sty["pcb"] != "white" else rgb(.1, .1, .1), .9)
    p.paste(T.t, T.a, R.COMB_X, yc, 0, 40, R.COMB_TOP); c = PETG["grey"] if sty["petg"] != "grey" else PETG["black"]
    for sx in (-1, 1):
        for z in np.arange(0, 1.6, .3):
            s = .3+max(0, z-.6)*.7
            for i in range(R.COMB_N+1): y0 = R.COMB_Y0+(i-1)*R.COMB_PITCH+s; p.fill(rect(R.COMB_X+sx*3.2-.6, R.COMB_X+sx*3.2+.6, y0, y0+R.COMB_PITCH-2*s), R.COMB_TOP+z, c*(.6+.25*z))
    for d in defects:
        x, y = R.COMB_X, R.COMB_Y0+d[1]*R.COMB_PITCH
        if d[0] == "solder": [p.fill(circ(x+d[2], y+d[3], d[4]*math.sqrt(1-i/6)), .1*i, METAL["tin"]*(.3+.12*i)) for i in range(6)]; p.fill(circ(x+d[2]+.15, y+d[3]+.15, .2), .6, rgb(1, 1, 1)*(.6+sty["glare"]))
        if d[0] == "bridge": p.fill(rrect(x-.35, x+.35, y+.4, y+R.COMB_PITCH-.4, .3), .15, METAL["tin"]*r.uniform(.6, 1)); p.line([(x, y+.6), (x, y+R.COMB_PITCH-.6)], .3, .15, rgb(1, 1, 1)*.9, .7)
        if d[0] == "stub": a = r.uniform(-.6, .6); L = np.array([(x-d[2]*t, y+a*d[2]*t*.4) for t in np.linspace(-.3, 1, 8)]); p.line(L, .2, R.WIRE_D, rgb(.5, .2, .09)); p.line(L, .22, .09, rgb(.8, .4, .2)+sty["glare"]*.4)
        if d[0] == "plastic": p.line([(x-2.4, y-1), (x+2.2, y+1.4)], .8, d[2], PETG[sty["petg"]]*1.1+.05)
    return p.finish()
def scene_grid(cam, pos, sty, grid):
    """Calibration coupon: tinned or white round pads on a dark board"""
    p = Painter(cam, pos, sty); draw_bed(p); n, m, q = grid["nx"], grid["ny"], grid["pitch"]; cx, cy = (n-1)*q/2, (m-1)*q/2; T = Tex((n+1)*q, (m+1)*q, 40 if n*q < 70 else 30); T.fill(rect(-T.w/2, T.w/2, -T.h/2, T.h/2), rgb(.02, .02, .025)); a = grid.get("true_yaw", 0.0)
    for i in range(n):
        for j in range(m):
            P = circ(i*q-cx, j*q-cy, grid["dot"]/2*(1.5 if (i, j) == tuple(grid["big"]) else 1)); T.fill(P, rgb(.8, .8, .78)) if grid.get("printed", True) else T.metal(P, sty | dict(dome=.2), p.rng, "tin")
    b = np.array(grid["big"])*q-(cx, cy); X = np.array([grid["x0"], grid["y0"]])+np.array(grid["big"])*q-(math.cos(a)*b[0]-math.sin(a)*b[1], math.sin(a)*b[0]+math.cos(a)*b[1]); p.paste(T.t, T.a, *X, a, T.k, grid["z"]); return p.finish()
