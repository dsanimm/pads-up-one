"""python -m pytest tests, or python tests/test_vision.py. All pictures are synthetic (render.py): passing says the program does what it should on drawings, not on photos."""
import math, os, sys, unittest
os.environ.setdefault("VISION_FIXTURES", "fixtures_c")          # the jobs in ../jobs, copied by make_fixtures.py c. fixtures/ holds revision B jobs, made with the old, mirrored pin table
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np, cv2
import look as L, render as V, cases as C
from camera import Camera, calibrate, rectify
from jobinfo import Job, LIB, R, RW, shorten, views, HERE
cv2.setNumThreads(1); rng = np.random.default_rng
STY = dict(split="test", petg="grey", pcb="blue", metal="gold", dome=.3, flake=0.0, side=.05, layer=.06, glare=.5, gloss=.08, light=1.0, lc=(2, 1), la=.7, vig=.15, warm=0.0, blur=.8, move=0, noise=.008, jpeg=90, raster=1, shadow=.35, seed=7)
CAM = Camera(f=2080, cx=965, cy=536, k1=-.06, rx=.004, ry=-.005, rz=.01, ox=32.3, oy=.4, oz=41.2); HD = Camera(w=1280, h=720, f=1390, k1=-.04)
class Geometry(unittest.TestCase):
    def test_project_back(self):
        P = np.array([(150+a, 100+b, 7.0) for a in (-25, 0, 25) for b in (-14, 0, 14)]); p = (118, 100, 36); self.assertLess(np.abs(CAM.unproject(CAM.project(P, p), p, 7.0)-P[:, :2]).max(), 1e-6)
    def test_directions(self):
        c = Camera(); p = c.pose_over(100, 100); a, b, d = c.project([(100, 100, 7), (110, 100, 7), (100, 110, 7)], p); self.assertGreater(b[0], a[0]+200); self.assertLess(d[1], a[1]-200)
    def test_shorten(self):
        q = shorten([(0, 0), (5, 3), (10, 0)], [(5, 0)]); self.assertTrue(all(abs(math.hypot(x-5, y)-RW) < .03 and y > 0 for x, y in q[1:-1])); self.assertEqual(len(shorten([(0, 0), (5, 3), (10, 0)], [(5, 6)])), 2)
    def test_shorten_keeps_a_full_turn(self):
        t = np.linspace(-math.pi/2, 1.5*math.pi, 40); q = shorten([(-5, -2)]+[(2*math.cos(a), 2*math.sin(a)) for a in t]+[(5, -2)], [(0, 0)]); a = np.unwrap([math.atan2(y, x) for x, y in q]); self.assertGreater(abs(a[-1]-a[0]), 5.5)
    def test_paths_from_gcode(self):
        for n in C.PRODUCTS:
            j = C.job(n); self.assertEqual(set(j.wires), set(j.pg["posts"]))
            for w, d in j.wires.items():
                self.assertEqual(d["post"], j.pg["posts"][w])
                for q in d["path"]:
                    if q[2] == "joint": x, y, *_ = j.pad(*q[3].split(".")); self.assertLess(math.dist(q[:2], (x, y)), .05, (n, w, q))
                    if q[2] == "bend": self.assertLess(abs(min(math.dist(q[:2], p) for p in j.pg["pegs"])-RW), .03)
class Calibration(unittest.TestCase):
    def test_recovers_camera(self):
        P = [(88+a, 105+b, 29.8+z) for z in (-8, 8) for a, b in ((0, 0), (14, 7), (-14, -7))]; r = calibrate([V.scene_grid(CAM, p, STY, C.GRID) for p in P], P, C.GRID); self.assertTrue(r["ok"], r["why"]); c = r["cam"]; Q = np.array([(120+a, 105+b, 7.0) for a in (-20, 0, 20) for b in (-12, 0, 12)]); p = (88, 105, 36)
        self.assertLess(np.abs(c.unproject(CAM.project(Q, p), p, 7.0)-Q[:, :2]).max(), .02)
    def test_refuses(self):
        P = [(88, 105, 29.8)]*3; im = np.full((1080, 1920, 3), 120, np.uint8); self.assertFalse(calibrate([im]*3, P, C.GRID)["ok"])
        P = [(88+a, 105, 29.8) for a in (-10, 0, 10)]; self.assertIn("height", calibrate([V.scene_grid(CAM, p, STY, C.GRID) for p in P], P, C.GRID)["why"])
class Part(unittest.TestCase):
    j = C.job("air_node")
    def shot(self, ref, cam=CAM, q=None, **k): p = views("part", self.j, cam, ref=ref); return L.look("part", [V.scene_tray(cam, a, STY, self.j, parts={ref: q} if q is not False else {ref: None}, **k) for a in p], dict(job=self.j, cam=cam, pos=p, ref=ref))
    def test_shift_and_align_rule(self):
        d = dict(dx=.21, dy=-.12, dth=.012); r = self.shot("U1", q=d); self.assertTrue(r["ok"], r["why"]); t = self.j.parts["U1"][0]
        for _, DX, DY, *_ in t.pads:                                                          # contract: shift = (dx - dtheta*DY, dy + dtheta*DX)
            self.assertLess(abs((r["dx"]-r["dtheta"]*DY)-(d["dx"]-d["dth"]*DY)), .06); self.assertLess(abs((r["dy"]+r["dtheta"]*DX)-(d["dy"]+d["dth"]*DX)), .06)
    def test_720p(self): r = self.shot("U2", HD, dict(dx=-.15, dy=.1, dth=0)); self.assertTrue(r["ok"], r["why"]); self.assertLess(math.hypot(r["dx"]+.15, r["dy"]-.1), .08)
    def test_hidden_pads(self): r = self.shot("U1", q=dict(hidden=("IO3", "IO8"))); self.assertTrue(r["ok"], r["why"])
    def test_missing(self): self.assertFalse(self.shot("U1", q=False)["ok"])
    def test_turned(self): r = self.shot("U1", q=dict(turned=True)); self.assertFalse(r["ok"]); self.assertIn("way round" if "way round" in r["why"] else "turned", r["why"])
    def test_too_far(self): r = self.shot("DS1", q=dict(dx=.6)); self.assertFalse(r["ok"]); self.assertIn("off", r["why"])
    def test_small_part_needs_empty_picture(self): r = self.shot("R1", q={}); self.assertFalse(r["ok"]); self.assertIn("before placing", r["why"])
    def test_unknown_ref(self): self.assertFalse(L.look("part", np.full((1080, 1920, 3), 90, np.uint8), dict(job=self.j, cam=CAM, pos=(0, 0, 36), ref="U9"))["ok"])
class ReviewFindings(unittest.TestCase):
    """Wrong results that the first version accepted."""
    def test_module_one_pad_step_off(self):
        j = C.job("air_node")
        for ref in ("U2", "DS1"):
            p = views("part", j, CAM, ref=ref)
            for d in (-2.54, 2.54): r = L.look("part", [V.scene_tray(CAM, p[0], STY, j, parts={ref: dict(dy=d)})], dict(job=j, cam=CAM, pos=p, ref=ref)); self.assertFalse(r["ok"], (ref, d))
    def test_empty_chip_pocket_in_other_light(self):
        for n in (72, 1900, 1904, 1908, 1912): im, info, tr = C.make("held", "part", n); self.assertEqual(tr["kind"], "missing"); r = L.look("part", im[:1], C.ready(info, list(im))); self.assertFalse(r["ok"], n)
    def test_out_of_focus(self):
        j = C.job("air_node"); p = views("part", j, CAM, ref="U1"); im = V.scene_tray(CAM, p[0], STY, j, parts={"U1": {}}); f = lambda i: L.look("part", i, dict(job=j, cam=CAM, pos=p, ref="U1")); self.assertTrue(f(im)["ok"]); self.assertIn("focus", f(cv2.GaussianBlur(im, (0, 0), 6))["why"])
    def test_lid_open_at_one_edge(self):
        j = C.job("glow_tile"); P = views("lid", j, CAM); f = lambda **d: L.look("lid", [V.scene_lid(CAM, p, STY, j, "lid", True, **d) for p in P], dict(job=j, cam=CAM, pos=P))
        for d in (dict(tx=2.5, dz=1.25), dict(ty=-2.5, dz=1.25)): self.assertFalse(f(**d)["ok"], d)
    def test_strip_used_on_every_post(self):
        P = views("comb", None, CAM); f = lambda d: L.look("comb", [V.scene_comb(CAM, p, STY, d) for p in P], dict(job=None, cam=CAM, pos=P))
        for n in (14, 32): self.assertFalse(f([e for i in range(n) for e in (("solder", i, 0, 0, .7), ("stub", i, 4))])["ok"], n)
        self.assertFalse(f([("burnt", i) for i in range(32)])["ok"])
    def test_part_moved_after_its_look(self):
        j = C.job("air_node"); w, ref = next((w, q[3].split(".")[0]) for w in j.order for q in j.wires[w]["path"] if q[2] == "joint" and q[3][:3] in ("U2.", "DS1")); P = views("wire", j, CAM, wire=w); parts = {k: (0.0, 0.0, 0.0) for k in j.parts}
        f = lambda q: L.look("wire", [V.scene_tray(CAM, p, STY, j, parts={"BT1": None, "BT2": None, "BT3": None, ref: q}, wires=[dict(path=j.wires[w]["path"])]) for p in P], dict(job=j, cam=CAM, pos=P, wire=w, parts=parts)); self.assertLess(f({})["parts_moved"][ref], .15); r = f(dict(dy=.6)); self.assertFalse(r["ok"]); self.assertIn("moved", r["why"])
    def test_pictures_are_repeatable(self): self.assertEqual(C.job("air_node").used, sorted(C.job("air_node").used))
class BadPictures(unittest.TestCase):
    def test_all_checks_refuse(self):
        j = C.job("air_node"); flat = lambda v: np.full((1080, 1920, 3), v, np.uint8); noise = [cv2.resize(rng(1).integers(0, 255, (1080//q, 1920//q, 3), np.uint8), (1920, 1080)) for q in (1, 3, 8)]
        for w, k in (("part", dict(ref="U1")), ("tray", {}), ("wire", dict(wire="GND#0")), ("lid", {}), ("lid_bed", {}), ("comb", {}), ("bed_clear", {}), ("nonsense", {})):
            P = views(w, j, CAM, **k) if w != "nonsense" else [(0, 0, 36)]
            for im in [flat(0), flat(255)]+noise:
                r = L.look(w, [im]*len(P), dict(job=j, cam=CAM, pos=P, **k)); self.assertFalse(r["ok"], (w, im[0, 0])); self.assertTrue(r["why"])
    def test_size_and_count(self):
        j = C.job("air_node"); P = views("part", j, CAM, ref="U1"); self.assertIn("size", L.look("part", np.full((720, 1280, 3), 90, np.uint8), dict(job=j, cam=CAM, pos=P[0], ref="U1"))["why"]); self.assertFalse(L.look("tray", [], dict(job=j, cam=CAM, pos=P))["ok"])
class Others(unittest.TestCase):
    def test_tray(self):
        j = C.job("glow_tile"); P = views("tray", j, CAM); pg = j.pg["pegs"]; info = dict(job=j, cam=CAM, pos=P); a = pg[30]; b = min((p for p in pg if 12 < math.dist(a, p) < 20), key=lambda p: math.dist(a, p))
        f = lambda *d: L.look("tray", [V.scene_tray(CAM, p, STY, j, defects=list(d), empty=True) for p in P], info); r = f(); self.assertTrue(r["ok"], r["why"]); r = f(("no_peg", 40)); self.assertFalse(r["ok"]); self.assertEqual(r["pegs_missing"], [tuple(np.round(pg[40], 2))]); r = f(("string", *a, *b, .35, 2.0)); self.assertFalse(r["ok"]); self.assertIn("string", r["why"]); r = f(("no_pocket", "L3")); self.assertEqual(r["pockets_bad"], ["L3"])
    def test_wire(self):
        j = C.job("air_node"); w = "FUSED#0"; P = views("wire", j, CAM, wire=w); path = j.wires[w]["path"]; info = dict(job=j, cam=CAM, pos=P, wire=w); sh = lambda ws: [V.scene_tray(CAM, p, STY, j, parts={"BT1": None, "BT2": None, "BT3": None}, wires=ws) for p in P]
        r = L.look("wire", sh([dict(path=path)]), info); self.assertTrue(r["ok"], r["why"]); self.assertFalse(L.look("wire", sh([]), info)["ok"]); q = C.real_path(j, path, rng(3), {}, {"F1.2": .45}); r = L.look("wire", sh([dict(path=q)]), info); self.assertFalse(r["ok"]); self.assertIn("F1.2", r["why"])
    def test_comb(self):
        P = views("comb", None, CAM); k = dict(job=None, cam=CAM, pos=P); f = lambda d: L.look("comb", [V.scene_comb(CAM, p, STY, d) for p in P], k); self.assertTrue(f(())["ok"]); r = f([("bridge", 5)]); self.assertFalse(r["ok"]); self.assertIn(5, r["bad"])
    def test_lid(self):
        j = C.job("glow_tile"); P = views("lid", j, CAM); f = lambda h=True, **d: L.look("lid", [V.scene_lid(CAM, p, STY, j, "lid", h, **d) for p in P], dict(job=j, cam=CAM, pos=P)); r = f(dx=.2, dy=-.1); self.assertTrue(r["ok"], r["why"]); self.assertLess(math.hypot(r["dx"]-.2, r["dy"]+.1), .1); self.assertFalse(f(dz=2.5)["ok"]); self.assertFalse(f(False)["ok"])
    def test_bed(self):
        P = views("bed_clear", None, CAM); s = STY | dict(blur=8); f = lambda d: L.look("bed_clear", [V.scene_bed(CAM, p, s, d) for p in P], dict(job=None, cam=CAM, pos=P)); self.assertTrue(f(())["ok"]); self.assertFalse(f([("box", 100, 100, 60, 40, 15)])["ok"])
if __name__ == "__main__": unittest.main(verbosity=1)
