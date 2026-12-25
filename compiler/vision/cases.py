"""SYNTHETIC test cases with known truth. Three separate sets: 'tune' (thresholds were set on it), 'held' (same families of looks, other random numbers), 'unseen' (a look that never occurs in 'tune').
Every set has its own virtual cameras. look() never gets the true camera: it gets the one calibrate() found from that camera's grid pictures, and the head pose without its positioning error."""
import math, os, pickle, sys, tempfile, zlib
import numpy as np, cv2
import jobinfo as JI, render as V
from camera import Camera, calibrate
from jobinfo import Job, LIB, R, views, shorten, HERE
CACHE = os.environ.get("VISION_CACHE", os.path.join(tempfile.gettempdir(), "vision_cache")); FIX = os.path.join(HERE, os.environ.get("VISION_FIXTURES", "fixtures")); PRODUCTS = tuple(sorted(f[:-6] for f in os.listdir(FIX) if f.endswith(".gcode"))); _J, _C = {}, {}
def job(n):
    if n not in _J: _J[n] = Job.load(FIX, n)
    return _J[n]
def rng_for(*k): return np.random.default_rng(zlib.crc32(repr(k).encode()))
GRID = dict(pitch=5.0, nx=17, ny=11, x0=80.0, y0=80.0, z=.8, big=(8, 5), dot=2.0)
def camera(split, m):
    """true camera, camera as calibrated"""
    if (split, m) in _C: return _C[(split, m)]
    r = rng_for("cam", split, m); u = r.uniform; hd = m % 2 == 1; w, h = (1280, 720) if hd else (1920, 1080); f = w/1920*2100*u(.97, 1.03)
    true = Camera(w=w, h=h, f=f, cx=(w-1)/2+u(-.01, .01)*w, cy=(h-1)/2+u(-.01, .01)*w, k1=u(-.14, .04), k2=u(-.05, .1), rx=u(-.012, .012), ry=u(-.012, .012), rz=u(-.03, .03), ox=32+u(-.8, .8), oy=u(-.8, .8), oz=41+u(-1, 1)); path = os.path.join(CACHE, f"cam_{split}_{m}.pkl")
    if os.path.exists(path): c = pickle.load(open(path, "rb"))
    else:
        g = GRID | dict(true_yaw=u(-.01, .01), printed=bool(r.random() < .5)); P = [(120-32+a, 105+b, .8+70-41+z) for z in (-8, 0, 8) for a, b in ((0, 0), (14, 7), (-14, -7))]; ims = [V.scene_grid(true, tuple(np.array(p)+r.normal(0, .015, 3)), V.style(r, split), g) for p in P]
        c = calibrate(ims, P, GRID); assert c.get("cam") is not None, (split, m, c["why"]);                    # a refused fit is still used here (a harder test) and evaluate.py reports the refusal
        os.makedirs(CACHE, exist_ok=True); pickle.dump(c, open(path, "wb"))
    _C[(split, m)] = (true, c["cam"], c); return _C[(split, m)]

def small(r, t, far=False):
    """a random pose of a part in its pocket; far: more than the 0.40 limit at some pad"""
    reach = max([math.hypot(q[1], q[2]) for q in t.pads] or [1]) or 2.0; lo, hi = (.50, .9) if far else (0, .30); s = r.uniform(lo, hi); a = r.uniform(0, 6.28); th = r.uniform(-1, 1)*min(.05, (.05 if far else .10)/reach); return dict(dx=s*math.cos(a), dy=s*math.sin(a), dth=th)
def pad_shift(t, rot, q): k = -1 if rot else 1; return [(q["dx"]-q["dth"]*k*b, q["dy"]+q["dth"]*k*a) for _, a, b, *_ in t.pads] or [(q["dx"], q["dy"])]

def flip_peg(j, path, r):
    """The same wire, but passing one of its pegs on the wrong side"""
    P = np.array(j.pg["pegs"]); fix = [i for i, q in enumerate(path) if q[2] != "bend"]; opts = []
    for a, b in zip(fix, fix[1:]):
        if b-a > 1:
            near = {}
            for i in range(a+1, b): k = int(np.argmin(np.hypot(*(P-path[i][:2]).T))); near.setdefault(k, []).append(i)
            opts += [(a, b, k, v) for k, v in near.items() if len(v) < 8]
    if not opts: return None
    a, b, k, v = opts[int(r.integers(len(opts)))]; c = P[k]; m = np.mean([path[i][:2] for i in v], 0)-c; m /= max(np.hypot(*m), 1e-6); mid = [tuple(c-m*1.5)]; line = [path[i][:2] for i in range(a, v[0])]+mid+[path[i][:2] for i in range(v[-1]+1, b+1)]; q = shorten(line, P)
    d = max(min(JIseg(p, x[:2], y[:2]) for x, y in zip(path[a:b+1], path[a+1:b+1])) for p in q)
    return None if d < .9 else list(path[:a+1])+[(*p, "bend", None) for p in q[1:-1]]+list(path[b:])
def JIseg(p, a, b): a, b, p = map(np.array, (a, b, p)); d = b-a; t = np.clip((p-a) @ d/max(d @ d, 1e-12), 0, 1); return float(np.hypot(*(p-a-t*d)))
def real_path(j, path, r, parts, offs):
    """wire as laid: small sideways play in gates, chosen offset at each real pad"""
    out = [list(q) for q in path]
    for i, q in enumerate(path):
        if q[2] == "bend": out[i][0] += r.normal(0, .02); out[i][1] += r.normal(0, .02)
        if q[2] == "gate": out[i][1] += r.uniform(-.1, .1)
    for i, q in enumerate(path):
        if q[2] == "joint":
            ref = q[3].split(".")[0]; s = parts.get(ref) or dict(dx=0, dy=0, dth=0); _, px, py, _ = j.parts[ref]; x, y = q[0]+s["dx"]-s["dth"]*(q[1]-py), q[1]+s["dy"]+s["dth"]*(q[0]-px); o = offs.get(q[3], 0.0); out[i][0], out[i][1] = x, y+o
            if path[i+1][2] == "tail": g = out[i-1]; L = max(abs(g[0]-x), 1.0); out[i+1][0] = x+math.copysign(2.6, path[i+1][0]-q[0]); out[i+1][1] = y+o+float(np.clip((y+o-g[1])/L, -.2, .2))*2.6 if path[i-1][2] == "gate" else y+o
    return [tuple(q) for q in out]

def make(split, what, n):
    """-> pictures, job_info for look() (product by name), truth"""
    r = rng_for(split, what, n); u = r.uniform; m = int(r.integers(4)); true, cam, _ = camera(split, m); sty = V.style(r, split); sty["seed"] = zlib.crc32(repr((split, what, n)).encode()); name = PRODUCTS[int(r.integers(len(PRODUCTS)))]; j = job(name); err = lambda p: tuple(np.array(p)+r.normal(0, .02, 3)*(1, 1, 3)); tr = dict(kind="good", want=True, product=name, look=(sty["petg"], sty["pcb"], sty["metal"])); info = dict(product=name, cam=(split, m)); im = []
    def styles(k): out = []; [out.append(sty | dict(seed=sty["seed"])) for _ in range(k)]; return out
    if what == "part":
        types = sorted({(LIB[p["type"]].name, q) for q in PRODUCTS for p in job(q).spec["parts"].values()}); ty = sorted({a for a, _ in types}); ty = ty[int(r.integers(len(ty)))]; name = sorted(q for a, q in types if a == ty); name = name[int(r.integers(len(name)))]; j = job(name); info["product"] = tr["product"] = name; refs = [k for k, p in j.parts.items() if p[0].name == ty]; ref = refs[int(r.integers(len(refs)))]; t, x, y, rot = j.parts[ref]; info["ref"] = ref; tr["type"] = ty
        parts = {k: small(r, p[0]) for k, p in j.parts.items()}; k = r.random(); q = parts[ref]
        if n >= 1000 and n % 4 == 0:                                                        # from case 1000 on: every fourth case is an empty chip pocket (the review found these too rare)
            c = [(q_, a) for q_ in PRODUCTS for a, p in job(q_).parts.items() if p[0].kind in ("r", "c", "d", "led")]; name, ref = c[int(r.integers(len(c)))]; j = job(name); info |= dict(product=name, ref=ref); t, x, y, rot = j.parts[ref]; tr |= dict(product=name, type=t.name); parts = {a: small(r, p[0]) for a, p in j.parts.items()}; k = .7; q = parts[ref]
        sym = t.name not in ("ESP32C3_MINI", "RP2040_ZERO", "SHT31_BRK", "OLED096", "AA_CELL")
        same = lambda a, b: len(a.pads) == len(b.pads) and all(min(sum(abs(p[i]-w[i]) for i in (1, 2, 3, 4)) for w in b.pads) < .15 for p in a.pads)
        if t.kind == "cell":
            if k < .6: q["dy"] = u(-.4, .4); q["dx"] = u(-.3, .3)
            elif k < .8: parts[ref] = None; tr |= dict(kind="missing", want=False)
            else: q["turned"] = True; tr |= dict(kind="turned", want=False)
        elif k < .60:
            if len(t.pads) >= 8 and r.random() < .5: q["hidden"] = tuple(a[0] for a in t.pads if r.random() < .12)
        elif k < .68: parts[ref] = small(r, t, True); tr |= dict(kind="too_far", want=False)
        elif k < .80: parts[ref] = None; tr |= dict(kind="missing", want=False)
        elif k < .90 or sym:
            c = [a for a in LIB.values() if a.name != t.name and a.w <= t.w+1.1 and a.d <= t.d+1.1 and a.kind != "cell" and a.w*a.d > .25*t.w*t.d]; like = [a for a in c if same(a, t)]; c = [a for a in c if a not in like]
            if (r.random() < .25 or not c) and like: q["type"] = like[int(r.integers(len(like)))].name; tr |= dict(kind="lookalike", want=False)
            elif c: q["type"] = c[int(r.integers(len(c)))].name; tr |= dict(kind="wrong_part", want=False)
            else: parts[ref] = None; tr |= dict(kind="missing", want=False)
        else: q["turned"] = True; tr |= dict(kind="turned", want=False)
        if parts[ref]: tr["shift"] = (parts[ref]["dx"], parts[ref]["dy"], parts[ref]["dth"]); tr["max"] = max(math.hypot(*a) for a in pad_shift(t, rot, parts[ref]))
        wires = []
        if r.random() < .25 and t.kind != "cell": wires = [dict(path=j.wires[w]["path"]) for w in j.order[:int(r.integers(3, 9))] if not any(a[2] == "joint" and a[3].split(".")[0] == ref for a in j.wires[w]["path"])]; tr["wires"] = len(wires)
        if t.kind != "cell": parts |= {k: None for k, p in j.parts.items() if p[0].last}
        P = views("part", j, cam, ref=ref); im = [V.scene_tray(true, err(p), sty, j, parts=parts, wires=wires) for p in P]
        if not t.hole and t.kind != "cell": a, b = j.bed(x, y); p = min(views("tray", j, cam), key=lambda p: math.hypot((cam.centre(p)[0]-a)/16, (cam.centre(p)[1]-b)/9)); im.append(V.scene_tray(true, err(p), sty | dict(seed=sty["seed"]+1), j, empty=True)); info["empty_pos"] = p          # the tray check's own picture of this pocket
    elif what == "tray":
        k = r.random(); d = []; pg = j.pg["pegs"]
        if k < .5: pass
        elif k < .65: d = [("no_peg", int(i)) for i in r.choice(len(pg), int(r.integers(1, 3)), replace=False)]; tr |= dict(kind="missing_peg", want=False)
        elif k < .72: c = [a for a, p in j.parts.items() if p[0].kind != "cell"]; d = [("no_pocket", c[int(r.integers(len(c)))])]; tr |= dict(kind="blocked_pocket", want=False)
        elif k < .90:
            while True:
                a, b = r.choice(len(pg), 2, replace=False); a, b = pg[a], pg[b]
                if 8 < math.dist(a, b) < 25: break
            wd = u(.12, .5); d = [("string", *a, *b, wd, u(.3, 3.4))]; tr |= dict(kind="string", want=False, width=round(wd, 2))
        else:
            while True:
                x, y = u(5, j.W-5), u(5, j.D-5)
                if min(math.hypot(x-a, y-b) for a, b in pg) > 2.9 and not any(abs(x-p[1]) < p[0].w/2+3.5 and abs(y-p[2]) < p[0].d/2+3.5 for p in j.parts.values()) and not any(abs(x-g["x"]) < 2.6 and abs(y-g["y"]) < 3.6 for g in j.pg["gates"]): break
            rad = u(.5, 1.5); d = [("blob", x, y, rad)]; tr |= dict(kind="stray", want=False, radius=round(rad, 2))
        P = views("tray", j, cam); im = [V.scene_tray(true, err(p), sty, j, defects=d, empty=True) for p in P]; tr["defect"] = d
    elif what == "wire":
        parts = {k: small(r, p[0]) for k, p in j.parts.items()} | {k: None for k, p in j.parts.items() if p[0].last}; i = int(r.integers(len(j.order))); w = j.order[i]; path = j.wires[w]["path"]; k = r.random(); J = [q[3] for q in path if q[2] == "joint"]; off = {a: u(-.18, .18) for a in J}; draw = path
        if k < .5: pass
        elif k < .70: a = J[int(r.integers(len(J)))]; off[a] = u(.32, .6)*r.choice([-1, 1]); tr |= dict(kind="off_pad", want=False, joint=a)
        elif k < .88:
            f = flip_peg(j, path, r)
            if f: draw = f; tr |= dict(kind="wrong_side", want=False)
        else: tr |= dict(kind="absent", want=False)
        W = [dict(path=real_path(j, j.wires[v]["path"], r, parts, {})) for v in j.order[:i]]
        if tr["kind"] != "absent": W.append(dict(path=real_path(j, draw, r, parts, off)))
        tr |= dict(off=off, wire=w, earlier=i); info |= dict(wire=w, laid=j.order[:i], parts={a: (q["dx"]+r.normal(0, .02), q["dy"]+r.normal(0, .02), q["dth"]) for a, q in parts.items() if q}); P = views("wire", j, cam, wire=w); im = [V.scene_tray(true, err(p), sty, j, parts=parts, wires=W) for p in P]
    elif what in ("lid", "lid_bed"):
        k = r.random(); s = dict(dx=u(-.28, .28), dy=u(-.28, .28), dth=u(-.0015, .0015), size=u(.998, 1.001)) if what == "lid" else dict(dx=u(-.6, .6), dy=u(-.6, .6), dth=u(-.003, .003), size=u(.998, 1.001)); here = True
        if k < .5: pass
        elif k < .68: a = u(0, 6.28); q = u(.9, 3) if what == "lid" else u(1.4, 3); s |= dict(dx=q*math.cos(a), dy=q*math.sin(a)); tr |= dict(kind="off", want=False)
        elif k < .84 and what == "lid": s["dz"] = u(1.5, 4); tr |= dict(kind="not_closed", want=False); n >= 1000 and r.random() < .6 and (s.update({("tx", "ty")[int(r.integers(2))]: (g := u(2, 5)*r.choice([-1, 1])), "dz": abs(g)/2}), tr.update(kind="one_edge_open", gap=round(abs(float(g)), 1)))
        elif k < .84: pass
        else: here = False; tr |= dict(kind="missing", want=False)
        tr["shift"] = (s["dx"], s["dy"], s["dth"]); P = views(what, j, cam); im = [V.scene_lid(true, err(p), sty, j, what, here, **s) for p in P]
    elif what == "bed_clear":
        k = r.random(); it = []; x, y = u(25, 195), u(25, 195)
        if k < .5: pass
        elif k < .65: it = [("box", x, y, u(30, 100), u(30, 100), u(8, 25))]; tr |= dict(kind="product_left", want=False)
        elif k < .85: q = u(1.5, 5); it = [("blob", x, y, q)]; tr |= dict(kind="blob", want=False, radius=round(q, 1))
        else: a = u(0, 6.28); l = u(30, 90); q = u(.5, 1.2); it = [("string", x, y, min(max(x+l*math.cos(a), 5), 215), min(max(y+l*math.sin(a), 5), 215), q)]; tr |= dict(kind="strand", want=False, width=round(q, 2))
        sty["blur"] = u(6, 11)*true.w/1920; P = views(what, j, cam); im = [V.scene_bed(true, err(p), sty, it) for p in P]                       # focus is fixed at 70 mm, so at 180 mm everything is soft
    elif what == "comb":
        k = r.random(); d = []; i = int(r.integers(R.COMB_N-1))
        if k >= .5: q = ["solder", "bridge", "stub", "missing", "burnt", "plastic"][int((k-.5)*12)]; d = [(q, i, *dict(solder=(u(-.4, .4), u(1.1, 1.6), u(.6, 1.0)), stub=(u(2, 5),), plastic=(u(.3, .8),)).get(q, ()))]; tr |= dict(kind=q, want=False)
        if n >= 1000 and d and r.random() < .35: sg = r.choice([-1, 1]); d = [e for i in range(int(r.integers(10, R.COMB_N+1))) for e in (("solder", i, u(-.1, .1), u(-.1, .1), u(.6, .8)), ("stub", i, sg*u(2, 5)))]; tr |= dict(kind="used_strip", posts=len(d)//2)
        P = views(what, j, cam); im = [V.scene_comb(true, err(p), sty, d) for p in P]
    info["pos"] = P; return im, info, tr

def get(split, what, n):
    d = os.path.join(CACHE, split); os.makedirs(d, exist_ok=True); f = os.path.join(d, f"{what}_{n}.pkl")
    if os.path.exists(f):
        try: q = pickle.load(open(f, "rb")); return [cv2.imdecode(b, 1) for b in q[0]], q[1], q[2]
        except Exception: pass
    im, info, tr = make(split, what, n); q = ([cv2.imencode(".jpg", i, [cv2.IMWRITE_JPEG_QUALITY, 97])[1] for i in im], info, tr); pickle.dump(q, open(f+".tmp%d" % os.getpid(), "wb")); os.replace(f+".tmp%d" % os.getpid(), f); return [cv2.imdecode(b, 1) for b in q[0]], info, tr
def ready(info, im=None):
    if "empty_pos" in info and im and len(im) > len(info["pos"]): info = info | dict(empty=[(im.pop(), info["empty_pos"])])
    return info | dict(job=job(info["product"]), cam=camera(*info["cam"])[1])
if __name__ == "__main__":                                   # cases.py split what n0 n1: render ahead into the cache
    cv2.setNumThreads(1); s, w, a, b = sys.argv[1:5]
    for n in range(int(a), int(b)): get(s, w, n)
