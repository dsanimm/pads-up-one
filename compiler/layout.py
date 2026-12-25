import sys, trimesh
for n in sys.argv[1:]:
    t = trimesh.load(f'out/{n}_tray.stl'); l = trimesh.load(f'out/{n}_lid.stl'); W, D = [float(v) for v in t.extents[:2]]
    import json; W, D, H = json.load(open(f'jobs/{n}.placed.json'))['size']; oy = 108.5-D/2
    t.apply_translation([113+100-W, oy, 0]); l.apply_translation([5+2.3, oy, -l.bounds[0][2]]); m = trimesh.util.concatenate([t, l]); assert m.bounds[0][0] > 0 and m.bounds[1][0] < 220; m.export(f'out/{n}_plate.stl'); print(n, m.bounds.round(1).tolist())
