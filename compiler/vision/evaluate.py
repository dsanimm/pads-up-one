"""Runs look() on the synthetic cases. evaluate.py split what n [-1 (one process)] [--list]. Results for the report: evaluate.py --report writes RESULTS.txt and RESULTS.json"""
import json, math, os, sys, time
for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS"): os.environ.setdefault(k, "1")          # one thread per picture, so that CPU time means something
import numpy as np, cv2
from multiprocessing import get_context
import cases as C, look as L
from jobinfo import R, HERE
def one(k):
    cv2.setNumThreads(1); split, what, n = k; im, info, tr = C.get(split, what, n); info = C.ready(info, im) | dict(debug=True); t = time.process_time(); a = L.look(what, im, info); t = time.process_time()-t; return k, a, tr, (t/len(im), t, len(im))
def judge(what, a, tr, job):
    """-> (class, position error or None). class: right, false_accept, false_refusal, grey (true value within 0.05 of a limit, or not detectable by design)"""
    want, e = tr["want"], None
    if what == "part":
        t, x, y, rot = job.parts[tr["ref"]]
        if tr.get("max") is not None and tr["kind"] in ("good", "too_far"):
            if a["pads_seen"] if "pads_seen" in a else a["ok"]:
                k = -1 if rot else 1; d = tr["shift"]; b = (a["dx"], a["dy"], a["dtheta"]); P = [(k*q[1], k*q[2]) for q in t.pads] or [(0, 0)]
                if a["ok"]: e = 0.0 if t.kind == "cell" else max(math.hypot(d[0]-d[2]*v-b[0]+b[2]*v, d[1]+d[2]*u-b[1]-b[2]*u) for u, v in P)
            if .35 < tr["max"] < .45: return "grey", e
        if tr["kind"] == "lookalike": return "lookalike", None
    if what == "wire":
        w = max(abs(v) for v in tr["off"].values()); s = [abs(a["offsets"][j]-tr["off"][j]) for j in tr["off"] if a.get("offsets", {}).get(j) is not None] if tr["kind"] in ("good", "off_pad") else []; e = max(s) if s and a["ok"] else None
        if tr["kind"] == "good" and w > .20: return "grey", e
    if what in ("lid", "lid_bed") and tr["kind"] in ("good", "off", "not_closed") and a["ok"]: d = tr["shift"]; e = math.hypot(d[0]-a["dx"], d[1]-a["dy"])
    if a["ok"] and e is not None and what == "part" and e > .20: return "false_accept", e                                   # accepted with a wrong position
    return ("right" if a["ok"] == want else "false_accept" if a["ok"] else "false_refusal"), e
def table(split, what, n, jobs=2, show=False, n0=0):
    k = [(split, what, i) for i in range(n0, n0+n)]; rows = []
    if jobs > 1:
        with get_context("spawn").Pool(jobs) as p:      # fork after opencv has started its threads hangs
            r = list(p.imap(one, k, 4))
    else: r = [one(q) for q in k]
    cnt = {}; err = []; T = []; A = []; M = []; by = {}
    for (_, _, i), a, tr, dt in r:
        if "ref" in a: tr["ref"] = a["ref"]
        elif what == "part": tr["ref"] = C.get(split, what, i)[1]["ref"]
        c, e = judge(what, a, tr, C.job(tr["product"])); cnt[c] = cnt.get(c, 0)+1; T.append(dt[0]); A.append(dt[1]); M.append(dt[2]); q = by.setdefault(tr["kind"], {}); q[c] = q.get(c, 0)+1; rows.append((i, c, e, a, tr))
        if e is not None: err.append(e)
        if show and (c.startswith("false") or (e or 0) > .1): print(i, c, tr.get("type", tr.get("wire", "")), {k: v for k, v in tr.items() if k not in ("off", "product", "want", "defect")} | dict(off=[round(v, 2) for v in tr.get("off", {}).values()]), "->", {k: v for k, v in a.items() if k not in ("legs", "same_look", "stray")}, e and round(e, 3))
    w = lambda f: sum(1 for _, c, _, _, tr in rows if f(c, tr)); res = dict(split=split, what=what, n=n, should_accept=w(lambda c, t: t["want"] and c in ("right", "false_accept", "false_refusal")), false_refusal=cnt.get("false_refusal", 0), should_refuse=w(lambda c, t: not t["want"] and c in ("right", "false_accept", "false_refusal")), false_accept=cnt.get("false_accept", 0), grey=cnt.get("grey", 0), lookalike=cnt.get("lookalike", 0), by=by, err_n=len(err), err_median=round(float(np.median(err)), 4) if err else None, err_p99=round(float(np.percentile(err, 99)), 4) if err else None, err_max=round(max(err), 4) if err else None, cpu_ms_per_picture=round(1000*float(np.median(T))), cpu_ms_worst=round(1000*max(T)), pictures=int(np.median(M)), cpu_ms_per_look=round(1000*float(np.median(A))), cpu_ms_per_look_worst=round(1000*max(A)), wrong=[(i, c, str(tr["kind"]), str(a["why"])[:90]) for i, c, _, a, tr in rows if c.startswith("false")])
    return res, rows
# RESULTS_run1 used tray cases from 0, RESULTS_run2 from 1000. After each, the held-out tray failures were studied and the tray check improved, so the tray is reported on fresh cases from 2000 on.
# An independent review then changed part, wire, lid, lid_bed and comb and made the drawings repeatable, so everything is drawn again: cases from 1000 on (part from 2000, tray from 3000), none seen before.
SETS = [("held", (("part", 240, 2000), ("tray", 60, 3000), ("wire", 80, 1000), ("lid", 60, 1000), ("lid_bed", 40, 1000), ("bed_clear", 40, 1000), ("comb", 80, 1000))), ("unseen", (("part", 120, 2000), ("tray", 24, 3000), ("wire", 40, 1000), ("lid", 30, 1000), ("lid_bed", 20, 1000), ("bed_clear", 20, 1000), ("comb", 30, 1000)))]
SETS_C = [("held", (("part", 80, 6000), ("tray", 24, 6000), ("wire", 40, 6000)))]          # revision C jobs: VISION_FIXTURES=fixtures_c evaluate.py --report-c
PI = (4, 6)                                                  # ASSUMED: one core of a Pi 4 class computer is 4 to 6 times slower than one core here. Not measured.
def upper(k, n):
    """95 % upper limit of a rate after k failures in n (exact binomial, by bisection)"""
    if not n or k >= n: return 1.0
    lo, hi = k/n, 1.0
    for _ in range(40): p = (lo+hi)/2; c = sum(math.comb(n, i)*p**i*(1-p)**(n-i) for i in range(k+1)); lo, hi = (p, hi) if c > .05 else (lo, p)
    return hi
def calibration(split):
    """per virtual camera: did calibrate() accept, fit in px, and the largest position error on the deck within +/-25 x 14 mm"""
    out = []
    for m in range(4):
        true, cam, c = C.camera(split, m); p = (88, 105, 36); q = true.centre(p); P = np.array([(q[0]+a, q[1]+b, 7.0) for a in np.linspace(-25, 25, 7) for b in np.linspace(-14, 14, 5)]); out.append(dict(split=split, camera=m, width=true.w, ok=c["ok"], rms_px=round(float(c["rms_px"]), 2), error_mm=round(float(np.hypot(*(cam.unproject(true.project(P, p), p, 7.0)-P[:, :2]).T).max()), 3)))
    return out
NOTE = "Fresh cases after an independent review: numbered from 1000 (part from 2000, because the first new run showed refusals that were then cured; tray from 3000), none looked at before. The review found faults the earlier cases hardly held, and those are now in the mix: every fourth part case is an empty chip pocket, lids open at one edge, strips used before. So the counts cannot be compared with RESULTS_run1 to run3. The wire check is told the true place of the parts +/-0.02 mm; on the machine it gets the less exact result of the part check. Known gaps: nothing between 0.18 and 0.32 mm off a pad, no part that stands too high, no missing gate, no extra wire, no scrap inside a pocket."
NOTE_C = "The three revision C jobs (air_node, glow_tile, macro_pad) as they were in ../jobs when this was run, drawn in the held-out looks, cases from 6000 on, run once after the review's changes."
def report(jobs=2, sets=SETS, out="RESULTS"):
    R_ = []; t = ["SYNTHETIC PICTURES ONLY. These numbers measure the program against drawings made by render.py.", "They do not prove how it behaves on real photos. No real photo has been used.", ""]
    for split, L_ in sets:
        t += ["", {"held": "HELD-OUT SET: same family of looks as the tuning set, other random numbers, wider noise, blur and glare, other cameras", "unseen": "UNSEEN STYLE: white board with domed tinned pads, silver-flake or copper plastic, half of the ring light dead. Never used for tuning"}.get(split, split), f"{'check':10}{'wrongly refused':>18}{'wrongly accepted':>18}{'(95% limit)':>12}{'error mm: median':>18}{'p99':>8}{'max':>8}{'cases':>7}{'ms/look here':>14}{'Pi 4 guess, s':>15}"]
        K = calibration(split); R_ += [dict(what="calibrate", **q) for q in K]; t.insert(len(t)-1, "calibrate(), 4 cameras: "+"; ".join(f"{'accepted' if q['ok'] else 'REFUSED (fit used all the same)'} {q['rms_px']} px, worst error {q['error_mm']} mm" for q in K))
        for what, n, *n0 in L_:
            r, _ = table(split, what, n, jobs, n0=(n0 or [0])[0]); R_.append(r); f = lambda v: "-" if v is None else f"{v:.3f}"; print(json.dumps(r), flush=True)
            t.append(f"{what:10}{r['false_refusal']:>9} of {r['should_accept']:<5}{r['false_accept']:>9} of {r['should_refuse']:<5}{upper(r['false_accept'], r['should_refuse']):>11.1%}{f(r['err_median']):>18}{f(r['err_p99']):>8}{f(r['err_max']):>8}{r['err_n']:>7}{r['cpu_ms_per_look']:>14}{r['cpu_ms_per_look']*PI[0]/1000:>9.1f}-{r['cpu_ms_per_look']*PI[1]/1000:.1f}")
            if r["grey"] or r["lookalike"]: t.append(f"{'':10}not counted: {r['grey']} within 0.05 mm of a limit, {r['lookalike']} look-alike parts that no picture can tell apart")
            if r["wrong"]: t.append(f"{'':10}wrong: "+"; ".join(f"{k} {c[6:]}ed" if c.endswith("accept") else f"{k} refused" for k, c in ((f"{q[2]}#{q[0]}", q[1]) for q in r["wrong"])))
    t += ["", NOTE_C if out.endswith("revC") else NOTE, "Position error: part = worst pad of an accepted part; wire = worst joint of an accepted wire; lid = centre of an accepted lid. A part accepted with a pad more than 0.20 mm wrong counts as wrongly accepted.", "Times: CPU time of one core on this computer for all pictures of one look, without taking the pictures or unpacking JPEG. The Pi 4 column is that time x 4 to 6, an assumption, not a measurement."]
    open(os.path.join(HERE, out+".txt"), "w").write("\n".join(t)+"\n"); json.dump(R_, open(os.path.join(HERE, out+".json"), "w"), indent=1); print("\n".join(t))
if __name__ == "__main__":
    a = [q for q in sys.argv[1:] if q[0] != "-"]; jobs = 1 if "-1" in sys.argv else 2
    if "--report" in sys.argv: report(jobs); sys.exit()
    if "--report-c" in sys.argv: report(jobs, SETS_C, "RESULTS_revC"); sys.exit()
    res, _ = table(a[0], a[1], int(a[2]), jobs, "--list" in sys.argv); print(json.dumps(res))
