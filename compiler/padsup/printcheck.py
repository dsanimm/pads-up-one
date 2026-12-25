"""Will this part print? Looks at an STL layer by layer, in the way it lies on the bed, for two faults a slicer reports badly or not at all:
AIR   something starts with nothing under it.
WEAK  a piece that still stands alone would be pushed off the bed. Same sum as PrusaSlicer's stability check: grip of its first layer (0.3 MPa for PETG) against
      a push of 10 g at the height reached. The number is grip divided by push; below LIMIT it is refused. Calculated, not measured."""
import sys, numpy as np, trimesh
from shapely.ops import unary_union
GRIP = .3e6; PUSH = 10*9806.65; LIMIT = 1.5; LAYER = .25
def slices(m, z):
    s = m.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1])
    if s is None: return []
    P, T = s.to_2D(to_2D=trimesh.transformations.translation_matrix([0, 0, -z])); return [q.buffer(0) for q in P.polygons_full]
def integrals(p):
    """Area, first and second moments about the origin."""
    v = np.zeros(5)
    for n, ring in enumerate([p.exterior, *p.interiors]):
        c = np.array(ring.coords); x, y = c[:-1].T[:2]; X, Y = c[1:].T[:2]; k = x*Y-X*y; A = k.sum()/2
        v += (-1 if n else 1)*np.sign(A)*np.array([A, ((x+X)*k).sum()/6, ((y+Y)*k).sum()/6, ((x*x+x*X+X*X)*k).sum()/12, ((y*y+y*Y+Y*Y)*k).sum()/12])
    return v
def check(mesh, flip=False):
    m = trimesh.load(mesh) if isinstance(mesh, str) else mesh; z0, z1 = m.bounds[0][2], m.bounds[1][2]; prev = []; out = []; z = z0+LAYER/2; parts = []
    while z < z1:
        cur = []
        for p in slices(m, z):
            for p in getattr(p, "geoms", [p]):
                if p.area < .05: continue
                below = [k for q, k in prev if q.intersects(p) and q.intersection(p).area > .02]
                if z < z0+LAYER: parts.append(dict(v=integrals(p), foot=p.bounds, w=(99, 0))); k = len(parts)-1
                elif not below: out.append(f"AIR: starts {z-z0-LAYER/2:.1f} mm up with nothing under it, x {p.bounds[0]:.0f} to {p.bounds[2]:.0f}, y {p.bounds[1]:.0f} to {p.bounds[3]:.0f}"); parts.append(dict(v=np.zeros(5), foot=p.bounds, w=(99, 0))); k = len(parts)-1
                else:
                    ks = sorted(set(below)); k = ks[0]
                    for o in ks[1:]: parts[k]["v"] = parts[k]["v"]+parts[o]["v"]; prev = [(q, k if a == o else a) for q, a in prev]; cur = [(q, k if a == o else a) for q, a in cur]
                cur.append((p, k))
        for k in {a for _, a in cur}:
            a, sx, sy, xx, yy = parts[k]["v"]; h = z-z0
            if a <= 0 or h < .3: continue
            b = unary_union([q for q, o in cur if o == k]).bounds; cx, cy = sx/a, sy/a
            r = min((xx-a*cx*cx)/max(cx-b[0], b[2]-cx, 1e-6), (yy-a*cy*cy)/max(cy-b[1], b[3]-cy, 1e-6))*GRIP/(PUSH*h)
            if r < parts[k]["w"][0]: parts[k]["w"] = (r, h)
        prev = cur; z += LAYER
    return out, sorted((round(float(q["w"][0]), 2), round(float(q["w"][1]), 1), [round(float(v), 1) for v in q["foot"]]) for q in parts if q["w"][0] < 99)
def faults(mesh):
    air, weak = check(mesh); return air+[f"WEAK: {r} at {h} mm, foot {f}" for r, h, f in weak if r < LIMIT]
if __name__ == "__main__":
    bad = 0
    for f in sys.argv[1:]: e = faults(f); bad += len(e); print(f, "ok" if not e else "", *e, sep="\n  " if e else " ")
    sys.exit(bool(bad))
