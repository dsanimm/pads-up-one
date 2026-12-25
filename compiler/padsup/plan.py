"""Turns a routed product into the assembly job (see JOB_FORMAT.md)."""
import math, json
import numpy as np
from shapely.geometry import box, Point, LineString
from shapely import affinity
from . import rules as R
from .lay import Chain, Field, REST
SAFE = 36.0; F_T = 9000; F_W = 2400; F_Z = 900
def stock(p):
    """Lay the parts out on the turntable. Pick radius r -> machine X = table_x - r. The low sector (+/-45 deg about 0) stays empty."""
    out, used = {}, []; items = sorted(p.parts, key=lambda r: -p.parts[r][0].w*p.parts[r][0].d)
    low = Point(0, 0).buffer(R.TABLE[2]+5).intersection(affinity.rotate(box(0, -200, 200, 200), 0, origin=(0, 0))); wedge = affinity.rotate(box(0, 0, 200, 200), -45, origin=(0, 0))
    for ref in items:
        t = p.parts[ref][0]; done = False
        for r in range(82, 13, -3):
            for th in range(50, 312, 3):
                for ori in (0, 90):
                    b = affinity.rotate(affinity.translate(affinity.rotate(box(-t.w/2-1.2, -t.d/2-1.2, t.w/2+1.2, t.d/2+1.2), ori, origin=(0, 0)), r, 0), th, origin=(0, 0))
                    if any(Point(c).distance(Point(0, 0)) > R.TABLE[2]-2 for c in b.exterior.coords) or b.distance(Point(0, 0)) < 7 or b.intersects(wedge) or any(b.intersects(q) for q in used): continue
                    used.append(b); out[ref] = dict(r=r, th=th, ori=ori); done = True; break
                if done: break
            if done: break
        if not done: raise RuntimeError(f"turntable full at {ref}")
    for i, ref in enumerate(out): out[ref]["slot"] = i+1
    return out
def dense(a, b, step=.5):
    n = max(1, int(math.dist(a, b)/step)); return [(a[0]+(b[0]-a[0])*i/n, a[1]+(b[1]-a[1])*i/n) for i in range(n+1)]
def needle_track(leg, pegs):
    """Needle centre path for a wire leg: same side of every peg as the wire, but NEEDLE_PEG away from peg centres."""
    out = [q for a, b in zip(leg, leg[1:]) for q in dense(a, b, .4)]
    for _ in range(40):                         # push off pegs, smooth, refill gaps; the ends stay put
        mv = 0
        for i in range(1, len(out)-1):
            x, y = out[i]
            for c in pegs:
                d = math.hypot(x-c[0], y-c[1])
                if d < R.NEEDLE_PEG: k = (R.NEEDLE_PEG+.05)/max(d, 1e-6); x, y = c[0]+(x-c[0])*k, c[1]+(y-c[1])*k; mv += 1
            out[i] = (x, y)
        new = [out[0]]
        for q in out[1:]:
            d = math.dist(new[-1], q)
            if d > .6: new += dense(new[-1], q, .4)[1:]
            elif d > .05: new.append(q)
        new[-1] = out[-1]; out = new
        if not mv: break
    keep = [out[0]]
    for i in range(1, len(out)-1):              # drop points that lie on a straight run
        a, b, c = keep[-1], out[i], out[i+1]
        if abs((b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]))/max(math.dist(a, c), 1e-6) > .015: keep.append(b)
    return keep+[out[-1]]
def expect(p, made):
    """Resistors and fuses below R.LOW_OHM join two nets on purpose. Without a wanted value the shorts test would call them solder bridges."""
    o = []
    for r, (t, *_) in p.parts.items():
        v = p.spec["parts"][r].get("value", t.value); q = [k for k in p.pads.values() if k.ref == r and k.key in made]
        if t.kind == "r" and v is not None and v < R.LOW_OHM and len(q) == 2 and q[0].net != q[1].net: o.append(f"{q[0].net}:{q[1].net}:{v:g}")
    return f"EXPECT={','.join(o)} " if o else ""
def check_for(p, key, net, made):
    """Electrical check the comb can make on this joint once it is soldered (see klipper_cfg/padsup_link.py). made = pads already soldered."""
    r, n = key.split("."); t = p.parts[r][0]; v = p.spec["parts"][r].get("value", t.value); gnd = next((k for k, q in p.nets.items() if q.get("kind") == "gnd"), None)
    if t.kind == "ic": return "d" if net != gnd and any(p.pads[k].net == gnd for k in made) else "none"      # protection diode from GND to this pin
    o = next((q for q in p.pads.values() if q.ref == r and q.key in made and q.net != net), None)      # two-pad parts: measurable once both ends are soldered
    if not o: return "none"
    if t.kind == "led": a, c = (net, o.net) if n == "1" else (o.net, net); return f"led:{a}:{c}"
    if t.kind == "r" and v: return f"r:{o.net}:{v:g}:{.1 if v > 10 else 1}"
    if t.kind == "c" and v and v >= 1: return f"c:{o.net}:{v:g}"
    return "none"
def plan(p, rt):
    memo = rt.__dict__.setdefault("tracks", {}); key0 = tuple(rt.site)
    def track(leg):                              # the same leg comes back for every wiring order that tune() tries
        k = (key0, tuple((float(a), float(b)) for a, b in leg))
        if k not in memo: memo[k] = needle_track(leg, rt.site)
        return memo[k]
    ox, oy = R.TRAY_X1-p.W, 108.5-p.D/2; o = []; A = o.append; st = rt.__dict__.get("table") or stock(p); rt.table = st; T = R.TOOL_DX; deck = R.DECK_Z
    A(f"; Pads-Up One assembly job: {p.name}. {p.spec.get('about', '')}"); A("; Generated file. Nothing here has run on a real machine.")
    for ref, s in st.items(): t = p.parts[ref][0]; A(f";SLOT {s['slot']} X={R.TABLE[0]-s['r']:.2f} Z={max(2.0, t.h*.5+t.proud):.2f} BIT={t.bit} REF={ref} TYPE={t.name} ANGLE={s['ori']}")
    A(f"ASSEMBLY_BEGIN PRODUCT={p.name} W={p.W} D={p.D} H={p.H}"); A("COMB_CHECK"); A("TOOL_UP TOOL=ALL"); A(f"G0 Z{SAFE} F{F_Z}"); A("LOOK WHAT=tray")
    def place(ref):
        t, x, y, a = p.parts[ref]; s = st[ref]; z = max(2.0, t.h*.5+t.proud); zt = deck+t.proud
        A(f"; place {ref} {t.name}"); A(f"TABLE SLOT={s['slot']} DEG={(180-s['th']) % 360}"); A("ROTATE A=0"); A(f"G0 X{R.TABLE[0]-s['r']-T['pick']:.3f} F{F_T}"); A("TOOL_DOWN TOOL=pick"); A(f"G1 Z{z:.3f} F{F_Z}"); A("VACUUM S=1"); A(f"G1 Z{SAFE} F{F_Z}")
        A(f"ROTATE A={(a-s['ori']) % 360}"); A(f"G0 X{ox+x-T['pick']:.3f} Y{oy+y:.3f} F{F_T}"); A(f"G1 Z{zt+2:.3f} F{F_Z}"); A(f"G1 Z{zt:.3f} F300"); A("VACUUM S=0"); A("PRESS FORCE=3"); A(f"G1 Z{SAFE} F{F_Z}"); A("TOOL_UP TOOL=pick")
        A(f"G0 X{ox+x-T['cam']:.3f} Y{oy+y:.3f} F{F_T}"); A(f"LOOK WHAT=part REF={ref}")
    first = [r for r in p.parts if not p.parts[r][0].last]; first.sort(key=lambda r: (p.parts[r][0].bit == "n08", p.parts[r][0].bit, -p.parts[r][0].w)); bit = None
    for r in first:
        if p.parts[r][0].bit != bit: bit = p.parts[r][0].bit; A(f"BIT BIT={bit}")
        place(r)
    laid = []; made = []; fl = Field(p, rt); rt.high = []; rt.block = []; rt.gate_h = {}
    for w in rt.order:
        fl.wire = w; path = rt.wires[w]; py = path[0][1]; i, _ = rt.post[w]; Zp = R.COMB_TOP+R.NEEDLE_Z; by = oy+py; own = []
        joints = [k for k, q in enumerate(path) if q[2] == "joint"]; side_of = {k: "L" if path[k-1][0] > path[k][0] else "R" for k in joints}           # needle ends opposite the arriving wire
        A(f"; wire {w} from post {i}"); A("TIP_CLEAN"); A(f"G0 Z{SAFE} F{F_Z}"); A("NEEDLE_SIDE SIDE=L"); side = "L"
        def nx(x): return x-T["needle_"+side]
        def go(x, y, z=None, f=F_W): A(f"G1 X{nx(ox+x):.3f} Y{oy+y:.3f}"+(f" Z{deck+z:.3f}" if z is not None else "")+f" F{f}")
        def rise(z): A(f"G1 Z{deck+z:.3f} F{F_Z}")
        A(f"G0 X{nx(R.COMB_X+8):.3f} Y{by:.3f} F{F_T}"); A("TOOL_DOWN TOOL=needle"); A("WIRE_FEED LEN=6"); A(f"G1 Z{Zp+2:.3f} F{F_Z}"); A(f"G1 X{nx(R.COMB_X+5.5):.3f} Z{Zp:.3f} F600"); A(f"G1 X{nx(R.COMB_X+2.3):.3f} F600"); A(f"G1 Z{R.COMB_TOP+R.NOTCH_DIP:.3f} F600"); A(f"G1 Z{Zp:.3f} F600"); A(f"G1 X{R.COMB_X:.3f} F600")
        A(f"JOINT ID=post{i} CLASS=post WIRE={w}"); A("TUG DX=-.3"); A("WIRE_FREE")
        s0 = side_of[joints[0]]
        if s0 != side: A(f"NEEDLE_SIDE SIDE={s0}"); side = s0
        xin = p.W-R.WALL_T-1.7; rise(R.WALL_ABOVE+2.0); A(f"G1 X{nx(ox+xin):.3f} F{F_W}"); cur = (xin, py); z = min(R.NEEDLE_HI, fl.need(*cur, R.NEEDLE_WRAP)); rise(z); prev = 1; ch = [Chain(p.W-R.WALL_T, py, m) for m in (0.0, .15, R.MU)]; start = cur
        def fly(trk, low, z0, bends, line, end=None):
            """Move along the flat track at safe heights; tell the wire model which pegs have been passed."""
            pr = fl.profile(trk, low, z0, end, own=np.array(own) if own else None); done = 0; run = 0.0; tot = sum(math.dist(a[:2], b[:2]) for a, b in zip(pr, pr[1:]))
            for a, b in zip(pr, pr[1:]):
                n = max(1, math.ceil(math.dist(a[:2], b[:2])/.8))
                for j in range(1, n+1):
                    q = tuple(u+(v-u)*j/n for u, v in zip(a, b)); at = line.project(Point(q[:2]))
                    while bends and at >= bends[0][3]-1e-6:
                        g = bends.pop(0); 
                        for c in ch: c.add(g[0], g[1], g[2], g[4], q[2], max(at-g[3], .05))
                        last[0] = g[3]; arcs.append(g[5])
                    for c in ch: c.needle(max(at-last[0], .05)+(math.dist(line.coords[-1], q[:2]) if at >= line.length-1e-6 else 0), q[2])
            for a, b in zip(pr, pr[1:]):
                if math.dist(a[:2], b[:2]) > .01 or abs(a[2]-b[2]) > .01: go(*b)
            return pr[-1][2]
        for n, k in enumerate(joints):
            tx, ty = path[k][0], path[k][1]; g = path[k-1]; far = tx+T["needle_"+side]; key = path[k][3]; q = p.pads[key]; t = p.parts[q.ref][0]; bends = []; arcs = []; j = prev+1
            pts = [path[prev][:2]]+[r[:2] for r in path[prev+1:k+1]]; cum = [0.0]
            for a_, b_ in zip(pts, pts[1:]): cum.append(cum[-1]+math.dist(a_, b_))
            lp = 0.0
            while j < k:                                            # pegs on this leg: contact point, wrap angle, place along the leg
                if path[j][2] == "bend":
                    e = j
                    while e+1 < k and path[e+1][2] == "bend" and path[e+1][3] == path[j][3]: e += 1
                    s_ = cum[j-prev]; bends.append((path[e][0], path[e][1], max(cum[e-prev]-s_, .02)/(R.PEG_D/2+R.WIRE_D/2+.03), cum[e-prev], s_-lp, [r[:2] for r in path[j:e+1]])); lp = cum[e-prev]; j = e+1
                else: j += 1
            line = LineString(pts); last = [0.0]
            if g[2] == "gate":                                      # run in along the wire's own line through the slot, dip in front of it, hop over, sink behind it
                e = k-2; sx, sy = path[e][:2]; sg = 1 if g[0] > tx else -1; sl = (g[1]-sy)/(g[0]-sx) if abs(g[0]-sx) > .5 else 0.0; aim = g[1]+sl*(far-g[0])
                run = (sx-g[0])*sg; out = min(2.0, max(1.45, run*.5)); lead = (g[0]+out*sg, g[1]+sl*out*sg); seg = [cur]+[r[:2] for r in path[prev+1:k-1]]
                if run > out+.1: seg.append(lead)
                if len(seg) > 1 and math.dist(cur, seg[-1]) > .1: z = fly(track(seg), R.NEEDLE_WRAP, z, bends, line, (9.0, .5))
                here = seg[-1]
                if run > out+.1:
                    zd = fl.need(*here, R.NEEDLE_Z, np.array(own) if own else None)
                    if zd < z-.05: rise(zd); [c.needle(max(line.project(Point(here))-last[0], .05), zd) for c in ch]; z = zd
                # over the gate and down behind it
                z = max(z, R.NEEDLE_HI); rise(z); go(far, aim); zs = fl.need(far, aim, R.NEEDLE_Z, np.array(own) if own else None); rest = lambda y: cum[-2]-last[0]+math.dist((g[0], g[1]), (far, y))
                for c in ch: c.needle(max(line.project(Point(here))-last[0], .05), z); c.needle(rest(aim), z); c.needle(rest(aim), zs)
                rise(zs); hg = max(c.h[-1]+(zs-c.h[-1])*max(cum[-2]-last[0], .01)/max(rest(aim), .02) for c in ch); sp = fl.rest((*(ch[0].p[-1] if len(ch[0].p) > 1 else cur), max(c.h[-1] for c in ch)), (far, aim, zs), np.array(own[:-1]) if len(own) > 1 else None)
                for a_, b_ in zip(sp, sp[1:]):                         # height where the span passes the gate, also when it rests on an earlier wire
                    if (a_[0]-g[0])*(b_[0]-g[0]) <= 0 and abs(a_[0]-b_[0]) > 1e-6: hg = max(hg, a_[2]+(b_[2]-a_[2])*(g[0]-a_[0])/(b_[0]-a_[0]))
                rt.gate_h[(w, key)] = round(hg, 2)
                if hg > R.GATE_STRAIGHT-.05: rt.high.append((w, key, round(hg, 2)))
                A(f"ALIGN REF={q.ref} DX={q.x-p.parts[q.ref][1]:.3f} DY={q.y-p.parts[q.ref][2]:.3f}"); pr = fl.profile([(far, aim), (far, ty)], R.NEEDLE_Z, zs, own=np.array(own) if own else None) if abs(aim-ty) > .05 else []
                for r in pr[1:]: go(*r)
                if pr and max(r[2] for r in pr) > zs+.05:              # the wire is pulled up again while the needle swings to the pad's row
                    up = max(c.h[-1]+(max(r[2] for r in pr)-c.h[-1])*max(cum[-2]-last[0], .01)/max(rest(ty), .02) for c in ch)
                    if up > R.GATE_STRAIGHT-.05: rt.high.append((w, key, round(up, 2)))
            else:
                z = fly(track([cur]+[r[:2] for r in path[prev+1:k]]+[(tx, ty)])+[(far, ty)], R.NEEDLE_WRAP, z, bends, line); A(f"ALIGN REF={q.ref} DX={q.x-p.parts[q.ref][1]:.3f} DY={q.y-p.parts[q.ref][2]:.3f}")
            zl = fl.need(far, ty, R.NEEDLE_Z, np.array(own) if own else None, .7)
            if zl > R.NEEDLE_Z+.25: rt.block.append((w, key, round(zl, 2)))
            go(far, ty, R.NEEDLE_Z); z = R.NEEDLE_Z
            for c in ch: c.needle(max(cum[-1]-last[0], .05)+R.NEEDLE_OFF, z)
            cl = "big" if q.w*q.h > 8 else "small" if t.kind in ("r", "c", "d", "led") else "hole" if t.hole else "pad"
            net = w.split("#")[0]; tw = [f"{q.ref}.{x}" for g_ in t.joined if q.name in g_ for x in g_ if x != q.name]
            A(f"JOINT ID={key} CLASS={cl} CHK={check_for(p, key, net, made)}{' COMMONED=1' if any(x in made for x in tw) else ''} WIRE={w}"); made.append(key); A(f"VERIFY ID={key} POST={i} WIRE={w}"); tg = .15 if q.exits == "LR" else .3; A(f"TUG DX={-tg if far < tx else tg}")
            # the leg just finished: worst height at every support, plus the stub up to the needle
            cp = ch[0].p+[(tx, ty)]; hh = [max(c.h[m] for c in ch) for m in range(len(ch[0].h))]+[REST]; P3 = [(*cp[0], hh[0])]+[(*q_, h) for ar, h in zip(arcs, hh[1:-1]) for q_ in ar]+[(*cp[-1], hh[-1])]
            if g[2] == "gate": P3.insert(-1, (g[0], g[1], min(rt.gate_h[(w, key)], R.GATE_STRAIGHT)))
            own += [[*a_, *b_] for u_, v_ in zip(P3, P3[1:]) for r_ in [fl.rest(u_, v_)] for a_, b_ in zip(r_, r_[1:])]; own_stub = [tx, ty, REST, far, ty, R.NEEDLE_Z]
            if n < len(joints)-1:
                s2 = side_of[joints[n+1]]; A("WIRE_FREE"); hi = R.NEEDLE_HI; A("ALIGN REF=NONE"); rise(hi)
                if s2 != side: A(f"NEEDLE_SIDE SIDE={s2}"); side = s2; far = tx+T["needle_"+side]
                gg = path[k+1]; dr = 1 if gg[0] > tx else -1; ch = [Chain(tx, ty, m) for m in (0.0, .15, R.MU)]
                if gg[2] == "gate":
                    cur = (gg[0]+2.0*dr, ty); go(*cur, hi); zd = min(R.NEEDLE_HI, fl.need(*cur, R.NEEDLE_Z, np.array(own))); rise(zd); z = zd; prev = k+1
                else: cur = (far, ty); go(*cur, hi); z = hi; prev = k
                if prev == k+1: ch = [Chain(gg[0], gg[1], m, min(R.GATE_STRAIGHT, REST+.3)) for m in (0.0, .15, R.MU)]
            else: own.append(own_stub)
        fl.lay([]) if not own else setattr(fl, "seg", np.vstack([fl.seg, np.array(own, float)])); fl.made += [path[k][:2] for k in joints]
        A("ALIGN REF=NONE"); rise(R.NEEDLE_Z+4.2); A("WIRE_SNIP"); A("TOOL_UP TOOL=needle"); A(f"G0 Z{SAFE} F{F_Z}"); laid.append(w); A(f"LOOK WHAT=wire WIRE={w}"); A(f"COMB_SHORTS {expect(p, made)}WIRES={','.join(laid)}")
    rt.over = [q[1:] for q in fl.over]; rt.over_w = [q[0] for q in fl.over]
    post = {w.split('#')[0]: rt.post[w][0] for w in reversed(rt.order)}; f = p.spec["flash"]
    A("; power, flash, test through the comb"); A(f"COMB_POWER ON=1 V={post[f['pwr']]} GND={post[f['gnd']]} AMAX=0.6"); A(f"COMB_FLASH TX={post[f['tx']]} RX={post[f['rx']]} BOOT={post[f['boot']] if f['boot'] else -1} GND={post[f['gnd']]} PWR={post[f['pwr']]} FILE={p.name}.bin")
    if any(t.key for t, *_ in p.parts.values()) and bit != "n08": A("BIT BIT=n08"); bit = "n08"
    for t in p.spec.get("tests") or ["controller id"]:
        r = t.split()[0]
        if "press" in t:
            x, y = p.parts[r][1:3]; A(f"G0 X{ox+x-T['pick']:.3f} Y{oy+y:.3f} F{F_T}"); A("TOOL_DOWN TOOL=pick"); A(f"G1 Z{deck:.3f} F{F_Z}"); A("PRESS FORCE=5"); A(f"SELFTEST NAME={t.replace(' ', '_')}"); A(f"G1 Z{SAFE} F{F_Z}"); A("TOOL_UP TOOL=pick")
        else: A(f"SELFTEST NAME={t.replace(' ', '_')}")
    A("COMB_POWER ON=0"); A("BIT BIT=knife"); A(f"KNIFE_CUT X={ox+p.W-R.KNIFE_IN:.2f} Y0={oy+R.WALL_T+R.KNIFE_END:.2f} Y1={oy+p.D-R.WALL_T-R.KNIFE_END:.2f}"); A(f"G0 Z{SAFE} F{F_Z}")
    cells = [r for r in p.parts if p.parts[r][0].last]
    if cells:
        A("; cells go in last, iron cold"); A("HEAT_OFF WAIT=55"); A("BIT BIT=cup10")
        for r in cells: place(r)
        A("SELFTEST NAME=runs_on_cells")
    A("; close"); A("BIT BIT=cup20"); A("LID_FREE"); A(f"G0 X{R.LID_X0+p.W/2+R.LID_GAP+R.LID_T-T['cam']:.3f} Y{oy+p.D/2:.3f} F{F_T}"); A("LOOK WHAT=lid_bed"); lx, ly = R.LID_X0+p.W/2+R.LID_GAP+R.LID_T, oy+p.D/2; hz = p.H-R.LID_RIM_Z
    A(f"G0 X{lx-T['pick']:.3f} Y{ly:.3f} F{F_T}"); A("ROTATE A=0"); A("TOOL_DOWN TOOL=pick"); A(f"G1 Z{hz:.3f} F{F_Z}"); A("VACUUM S=1"); A(f"G1 Z{hz+22:.3f} F{F_Z}"); A(f"G0 X{ox+p.W/2-T['pick']:.3f} F{F_T/3:.0f}"); A(f"G1 Z{p.H:.3f} F300"); A("PRESS FORCE=25"); A("VACUUM S=0"); A(f"G1 Z{SAFE+10} F{F_Z}"); A("TOOL_UP TOOL=pick"); A("LOOK WHAT=lid")
    if not cells: pass
    A("ASSEMBLY_END"); A("COOL_BED T=27"); A("EJECT BIN=pass"); A("LOOK WHAT=bed_clear")
    return "\n".join(o)+"\n"

def faults(rt):
    """tune() works on every gate above the slot top less 0.05; what still ends inside that 0.05 is left to the twin, which measures against the slot itself."""
    return [f"wire {w} would sit {h} high at the gate of {k}, slot reaches {R.GATE_STRAIGHT}" for w, k, h in rt.high if h > R.GATE_STRAIGHT]+[f"needle would have to fly {z} high over a wire at {x:.0f},{y:.0f}" for z, (x, y) in rt.over]+[f"needle cannot come down beside {k}: something stands {z} high there" for w, k, z in rt.block]
def tune(p, rt, tries=24):
    """Find a wiring order in which every wire enters its gate slots and the needle clears every wire laid before. Returns the job text."""
    def score(o): rt.order = o; g = plan(p, rt); return 10*len(rt.high)+10*len(rt.block)+6*len(rt.over)+sum(h for _, _, h in rt.high)+sum(z for z, _ in rt.over)*.1, g, [w for w, _, _ in rt.high+rt.block]+list(rt.over_w)
    best = (*score(list(rt.order)), list(rt.order)); seen = {tuple(rt.order)}; n = 0; go = True
    while best[2] and go and n < tries:
        go = False
        for w in dict.fromkeys(best[2]):
            o = best[3]; i = o.index(w); ch = sorted((j for j in range(len(o)) if j != i), key=lambda j: (j > i, j))
            for j in ch:
                q = o[:i]+o[i+1:]; q.insert(j, w)
                if tuple(q) in seen or not rt.order_ok(q) or n >= tries: continue
                seen.add(tuple(q)); n += 1; v = score(q)
                if v[0] < best[0]-1e-6: best = (*v, q); go = True; break
            if go: break
    rt.order = best[3]; return plan(p, rt)
