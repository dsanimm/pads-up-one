"""Vision service of Pads-Up One: the other end of LOOK and COMB_CHECK. Runs beside Klipper, never inside it. Untested on hardware.
  python3 padsup_look.py padsup_look.cfg
For every LOOK Klipper (padsup_link.py) asks three things: which head poses ("views"), a picture at each ("shot"), the verdict ("judge").
This program takes the pictures with the command in the config file and gives them to look() of the vision folder.
Rule: whatever goes wrong here is a "no" with a reason. No camera, no calibration, no picture, no vision code: the job stops.
--simulated-camera-for-tests FOLDER reads <what>[_<ref or wire>][_<n>].png there instead of taking pictures, and says so in every answer. Never on a machine."""
import sys, os, json, socket, time, shlex, subprocess, importlib, configparser, traceback

SHIFT = ((0, 0), (6, 4), (-6, 4))                                         # mm, first, second and third look
class NoCamera:
    def shot(s, name, n, pos): raise RuntimeError("no camera is configured in padsup_look.cfg")

class CommandCamera:
    """Runs a command that writes one fresh picture to {file}."""
    def __init__(s, cmd, folder, limit): s.cmd = cmd; s.folder = folder; s.limit = limit; s.last = None; os.makedirs(folder, exist_ok=True)
    def shot(s, name, n, pos):
        import cv2
        f = os.path.join(s.folder, f"{name}_{n}.jpg")
        if os.path.exists(f): os.unlink(f)                              # an old picture must never pass for a new one
        p = subprocess.run([w.replace("{file}", f) for w in shlex.split(s.cmd)], timeout=s.limit, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        im = cv2.imread(f) if p.returncode == 0 and os.path.isfile(f) else None
        if im is None: raise RuntimeError(f"the camera gave no picture: {p.stderr.decode(errors='replace').strip()[-200:] or p.returncode}")
        same = s.last is not None and s.last.shape == im.shape and (s.last == im).all(); s.last = im      # sensor noise makes two real pictures differ
        if same: raise RuntimeError("the camera gave the same picture twice: the stream is frozen")
        return im

class SimulatedCameraForTests:
    """Pictures from a folder. For tests only: it does not see the machine."""
    def __init__(s, folder): s.folder = folder; print("SIMULATED CAMERA FOR TESTS: pictures come from", folder, flush=True)
    def shot(s, name, n, pos):
        import cv2
        for f in (f"{name}_{n}.png", f"{name}.png"):
            im = cv2.imread(os.path.join(s.folder, f))
            if im is not None: return im
        raise RuntimeError(f"simulated camera: no picture {name}")

class Service:
    def __init__(s, cfg, sim=None):
        g = lambda sec, key, d="": cfg.get(sec, key, fallback=d).strip(); here = os.path.dirname(os.path.abspath(cfg_path))
        path = lambda p: os.path.normpath(os.path.join(here, os.path.expanduser(p))) if p else ""
        s.sock_path = path(g("klipper", "socket", "~/printer_data/comms/klippy.sock")); s.jobs = path(g("klipper", "jobs", "~/printer_data/gcodes")); s.vision = path(g("vision", "folder")); s.calib = path(g("camera", "calibration"))
        cmd = g("camera", "command"); s.cam = SimulatedCameraForTests(sim) if sim else CommandCamera(cmd, path(g("camera", "pictures", "/tmp/padsup_pictures")), cfg.getfloat("camera", "timeout", fallback=20)) if cmd else NoCamera()
        s.shots = []; s.tray = (None, []); s.v = s.job = s.camera = None; s.job_name = None
    # ---- what the vision folder is asked
    def load(s, m):
        """Vision code, calibration and job files. Read again for each LOOK, so that a new job or a new calibration counts at once."""
        if isinstance(s.cam, NoCamera): s.cam.shot("", 0, None)
        if not s.vision or not os.path.isdir(s.vision): raise RuntimeError("no vision folder is configured in padsup_look.cfg")
        if s.vision not in sys.path: sys.path.insert(0, s.vision)
        s.v = importlib.import_module("look"); ji = importlib.import_module("jobinfo"); Camera = importlib.import_module("camera").Camera
        if not os.path.isfile(s.calib): raise RuntimeError("the camera is not calibrated: no file " + (s.calib or "named in padsup_look.cfg"))
        s.camera = Camera.load(s.calib); s.job = ji.Job.load(s.jobs, m["product"]) if m.get("product") else None; s.ji = ji
        if s.job is None and m["what"] not in ("comb", "bed_clear"): raise RuntimeError(f"LOOK {m['what']} needs the job files of a product")
    def step(s, m):
        what, name = m["what"], "_".join(str(w).replace("/", "_") for w in (m["what"], m.get("ref") or m.get("wire")) if w)
        if m["step"] == "views":
            s.load(m); s.shots = []
            if what in ("tray", "comb"): s.tray = (None, [])                   # a new product begins: the old empty tray must not serve for it
            ox, oy = SHIFT[int(m.get("again") or 0) % len(SHIFT)]                 # a second look stands a little to the side, so glare and shadows fall elsewhere
            return dict(views=[[float(v[0]) + ox, float(v[1]) + oy, float(v[2])] for v in s.ji.views(what, s.job, s.camera, ref=m.get("ref"), wire=m.get("wire"))])
        if m["step"] == "shot":
            if m["n"] != len(s.shots): raise RuntimeError("pictures out of order")
            s.shots.append((s.cam.shot(name, m["n"], m["pos"]), tuple(m["pos"]))); return {}
        if not s.shots: raise RuntimeError("no picture was taken")
        info = dict(job=s.job, cam=s.camera, pos=[p for _, p in s.shots], ref=m.get("ref"), wire=m.get("wire"), product=m.get("product"), size=m.get("size"), laid=m.get("laid") or [], parts=m.get("parts") or {},
                    empty=s.tray[1] if s.tray[0] == m.get("product") else [])     # pictures of the tray before parts went in: part looks compare with them
        r = s.v.look(what, [im for im, _ in s.shots], info)
        if what == "tray" and r.get("ok") is True: s.tray = (m.get("product"), s.shots)
        s.shots = []
        out = {k: float(r[k]) for k in ("dx", "dy", "dtheta") if r.get(k) is not None}
        return out if r.get("ok") is True else dict(out, no=str(r.get("why") or "rejected"), seen=True)
    def answer(s, m):
        try: r = s.step(m); no = r.pop("no", None); return dict(r, ok=no is None, err=no or "", simulated=isinstance(s.cam, SimulatedCameraForTests))
        except Exception as e: traceback.print_exc(); return dict(ok=False, err=f"vision service: {e}"[:300])
    # ---- Klipper's API socket: JSON messages that end with 0x03
    def serve(s):
        q = socket.socket(socket.AF_UNIX); q.connect(s.sock_path)
        send = lambda method, **p: q.sendall(json.dumps(dict(id=1, method=method, params=p)).encode() + b"\x03")
        send("register_remote_method", response_template={"method": "padsup_look"}, remote_method="padsup_look"); print("connected to Klipper", flush=True); buf = b""
        while True:
            d = q.recv(65536)
            if not d: return
            *msgs, buf = (buf + d).split(b"\x03")
            for m in map(json.loads, msgs):
                if m.get("method") == "padsup_look": p = m["params"]; r = s.answer(p); print(p["step"], p["what"], p.get("ref") or p.get("wire") or "", r, flush=True); send("padsup/result", req=p["req"], **r)

if __name__ == "__main__":
    a = sys.argv[1:]; sim = None
    if "--simulated-camera-for-tests" in a: i = a.index("--simulated-camera-for-tests"); sim = a[i + 1]; del a[i:i + 2]
    if len(a) != 1 or not os.path.isfile(a[0]): sys.exit(__doc__)
    cfg_path = a[0]; c = configparser.ConfigParser(interpolation=None, inline_comment_prefixes=("#",)); c.read(cfg_path); s = Service(c, sim)
    while True:                                                             # Klipper drops the connection at every restart
        try: s.serve()
        except OSError as e: print("Klipper:", e, flush=True)
        time.sleep(1)
