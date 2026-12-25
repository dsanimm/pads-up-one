"""Test of padsup_look.py against a stand-in for Klipper's API socket. All pictures are SYNTHETIC: drawn by the vision folder's own render.py. No real camera.
  look_test.py VISION_FOLDER JOB_FOLDER WORKDIR [PRODUCT]        JOB_FOLDER holds <product>.placed.json, .pegs.json, .gcode"""
import sys, os, json, socket, subprocess, time, shutil
V, JOBS, W = map(os.path.abspath, sys.argv[1:4]); name = sys.argv[4] if len(sys.argv) > 4 else 'glow_tile'; here = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, V); sys.dont_write_bytecode = True
import numpy as np, cv2
import render, jobinfo, camera
W += '/look'; shutil.rmtree(W, ignore_errors=True); os.makedirs(W + '/pics'); fails = 0
def say(ok, t):
    global fails; fails += not ok; print("PASS" if ok else "FAIL", t, flush=True)
job = jobinfo.Job.load(JOBS, name); cam = camera.Camera(); cam.save(W + '/cam.json'); sty = render.style(np.random.default_rng(5), 'tune')
srv = socket.socket(socket.AF_UNIX); srv.bind(W + '/sock'); srv.listen(1); srv.settimeout(30)

class Klipper:
    """Starts the service with a config, takes its connection and asks like padsup_link.py does."""
    def __init__(s, sim=None, vision=V, **c):
        c = dict(dict(command='', calibration=W + '/cam.json', pictures=W + '/shots', timeout='5'), **c)
        open(W + '/look.cfg', 'w').write(f"[klipper]\nsocket: {W}/sock\njobs: {JOBS}\n[vision]\nfolder: {vision}\n[camera]\n" + ''.join(f'{k}: {v}\n' for k, v in c.items()))
        s.log = open(W + '/service.log', 'a'); s.p = subprocess.Popen([sys.executable, '-B', here + '/../padsup_look.py', W + '/look.cfg'] + (['--simulated-camera-for-tests', sim] if sim else []), stdout=s.log, stderr=s.log)
        s.c, _ = srv.accept(); s.c.settimeout(60); s.b = b''; s.n = 0; m = s.get(); assert m['method'] == 'register_remote_method' and m['params']['remote_method'] == 'padsup_look', m
    def get(s):
        while b'\x03' not in s.b:
            d = s.c.recv(65536)
            if not d: raise RuntimeError('service closed the connection')
            s.b += d
        m, s.b = s.b.split(b'\x03', 1); return json.loads(m)
    def ask(s, **p): s.n += 1; s.c.sendall(json.dumps({'method': 'padsup_look', 'params': dict(p, req=s.n)}).encode() + b'\x03'); m = s.get(); assert m['method'] == 'padsup/result' and m['params']['req'] == s.n, m; return m['params']
    def look(s, what, draw=None, **k):
        """The three steps. draw(pos) makes the picture for each pose."""
        q = dict(dict(what=what, ref=None, wire=None, product=name, size=[job.W, job.D, job.H], posts={}, laid=[], parts={}), **k); r = s.ask(step='views', **q)
        if not r['ok']: return r
        s.views = r['views']
        for n, v in enumerate(s.views):
            if draw: cv2.imwrite(f"{W}/pics/{'_'.join(w for w in (what, k.get('ref') or k.get('wire')) if w)}_{n}.png".replace('#', '#'), draw(v))
            r = s.ask(step='shot', n=n, pos=v, **q)
            if not r['ok']: return r
        return s.ask(step='judge', **q)
    def close(s): s.p.terminate(); s.p.wait(); s.c.close(); s.log.close()

# --- things that must never pass
k = Klipper(); r = k.look('comb'); say(not r['ok'] and 'no camera is configured' in r['err'], f"no camera configured: {r['err']}"); k.close()
k = Klipper(sim=W + '/pics', calibration=''); r = k.look('comb'); say(not r['ok'] and 'not calibrated' in r['err'], f"no calibration: {r['err']}"); k.close()
k = Klipper(sim=W + '/pics', vision=''); r = k.look('comb'); say(not r['ok'] and 'no vision folder' in r['err'], f"no vision code: {r['err']}"); k.close()
os.makedirs(W + '/shots'); [cv2.imwrite(f'{W}/shots/comb_{n}.jpg', render.scene_comb(cam, (198, 108.5, 29), sty)) for n in range(9)]       # good old pictures
k = Klipper(command='false {file}'); r = k.look('comb'); say(not r['ok'] and 'camera gave no picture' in r['err'], f"camera fails while old pictures lie there: {r['err']}"); k.close()
k = Klipper(command='sleep 30', timeout='1'); r = k.look('comb'); say(not r['ok'] and 'timed out' in r['err'], f"camera hangs: {r['err'][:90]}"); k.close()
# --- a camera command, real files
clean = lambda v: render.scene_comb(cam, v, sty); cv2.imwrite(W + '/dark.jpg', np.zeros((cam.h, cam.w, 3), np.uint8)); k = Klipper(command=f'cp {W}/dark.jpg {{file}}'); r = k.look('comb'); say(not r['ok'], f"camera command that writes a black picture: {r['err']}"); k.close()
cv2.imwrite(W + '/grey.jpg', np.full((cam.h, cam.w, 3), 120, np.uint8)); k = Klipper(command=f'cp {W}/grey.jpg {{file}}'); r = k.look('bed_clear'); say(not r['ok'] and 'frozen' in r['err'], f"frozen stream, the same grey picture at every pose: {r['err']}"); k.close()
# --- rendered pictures through the real vision code
k = Klipper(sim=W + '/pics'); r = k.look('comb', clean); say(r['ok'], f"clean strip, {len(k.views)} pictures: {r}"); say(r['simulated'] is True, "every answer says that the camera was simulated")
r = k.look('comb', lambda v: render.scene_comb(cam, v, sty, [('bridge', 9), ('stub', 20, 2.0)])); say(not r['ok'] and '9' in r['err'], f"strip with a bridge and a wire end: {r['err']}")
kind = lambda q: job.spec['parts'][q]['type']; cells = [q for q in job.parts if 'CELL' in kind(q)]; small = [q for q in job.parts if '1206' in kind(q)]; solder = small[:1] + [q for q in job.parts if q not in cells + small[:1]]      # cells lie loose in a trough and are judged on their own below
ref = solder[0]; one = lambda v: render.scene_tray(cam, v, sty, job, parts={ref: dict(dx=.15, dy=-.12, dth=.008)}); r = k.look('part', one, ref=ref); say(not r['ok'], f"small part without an earlier picture of the empty tray: {r['err']}")
no = []                                         # a faultless empty tray may be refused in some looks; that only stops the job, but it is counted here
for seed in range(5, 11):
    sty = render.style(np.random.default_rng(seed), 'tune'); r = k.look('tray', lambda v: render.scene_tray(cam, v, sty, job, empty=True))
    if r['ok']: break
    no.append(r['err'])
say(r['ok'], f"empty tray, {len(k.views)} pictures, accepted in look {seed}; faultless trays refused before that: {len(no)} {no}")
a, b = (k.ask(step='views', what='part', ref=solder[0], product=name, again=n)['views'][0] for n in (0, 1)); say(b[0] - a[0] == 6 and b[1] - a[1] == 4 and b[2] == a[2], f"the second look stands {b[0] - a[0]:.0f}, {b[1] - a[1]:.0f} mm to the side")
got = 0; refs = solder[:4]
for i, ref in enumerate(refs):
    d = (.15 * (-1) ** i, -.12, .008 * (-1) ** (i // 2)); r = k.look('part', lambda v: render.scene_tray(cam, v, sty, job, parts={ref: dict(dx=d[0], dy=d[1], dth=d[2])}), ref=ref); good = r['ok'] and abs(r['dx'] - d[0]) < .1 and abs(r['dy'] - d[1]) < .1 and abs(r['dtheta'] - d[2]) < .03; got += good
    print(f"     {ref} ({job.spec['parts'][ref]['type']}): drawn at {d}, answer", {q: r.get(q) for q in ('ok', 'dx', 'dy', 'dtheta', 'err')})
    if r['ok'] and not good: say(False, f"{ref}: a wrong position was passed")
say(got >= len(refs) - 1, f"{got} of {len(refs)} drawn parts come back with the right sign and size of the shift (the rest were refused, which stops the job)")
for q in cells:
    see = lambda d: k.look('part', lambda v: render.scene_tray(cam, v, sty, job, parts={q: d} if d else {c: None for c in cells}), ref=q)
    r = see(dict(dx=.15, dy=-.12)); say(r['ok'] and abs(r['dy'] + .12) < .3, f"{q}: battery in its trough is accepted, dy {r['dy']:.2f} (drawn at -0.12)")
    r = see(dict(turned=True)); say(not r['ok'], f"{q}: battery the wrong way round: {r['err']}"); r = see(None); say(not r['ok'], f"{q}: no battery: {r['err']}")
r = k.look('part', lambda v: render.scene_tray(cam, v, sty, job, empty=True) * 0 + 120, ref=refs[0]); say(not r['ok'], f"grey picture without a part: {r['err']}")
r = k.look('comb', clean); r = k.look('part', one, ref=ref); say(not r['ok'], f"after the next strip check the old tray pictures are gone: {r['err']}")
r = k.look('part', ref='X99'); say(not r['ok'], f"unknown part: {r['err']}"); r = k.look('part', ref=refs[0], product='nosuch'); say(not r['ok'], f"product without files: {r['err'][:90]}")
r = k.ask(step='shot', n=5, what='comb', pos=[198, 100, 29]); say(not r['ok'], f"pictures out of order: {r['err']}")
# --- Klipper restarts
k.c.close(); time.sleep(.2); srv.settimeout(10); k.c, _ = srv.accept(); k.c.settimeout(60); k.b = b''; m = k.get(); say(m['method'] == 'register_remote_method', "after a Klipper restart the service connects and registers again"); k.close()
print("vision service test:", "all passed" if not fails else f"{fails} failed"); sys.exit(fails > 0)
