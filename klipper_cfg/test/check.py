"""Checks for run_batch.sh: static (pins), output (decoded micro-controller commands of the macro test or of a real job), bad (cases klippy must refuse).
Needs numpy."""
import re, sys, json, configparser
mode, here = sys.argv[1:3]; fails = 0
def say(ok, text):
    global fails; fails += not ok; print("PASS" if ok else "FAIL", text)
clamp = lambda v: min(210, max(10, v))
def mesh(x, y): return .004 * (clamp(x) - 110) + .002 * (clamp(y) - 110)      # the tilted bed of test.cfg; Klipper holds the edge value outside
def places(log, gcode):
    """GET_POSITION results against the '; CHECK name axis value ... AT <bed x under the tool>' lines."""
    pos = [dict(zip('XYZ', map(float, p))) for p in re.findall(r'^toolhead: X:(\S+) Y:(\S+) Z:(\S+)', log, re.M)]; names = re.findall(r'^; CHECK (\w+) (.*?) AT (\S+)', open(gcode).read(), re.M)
    say(len(names) == len(pos) > 0, f"all {len(names)} position checks reached")
    for (n, want, at), p in zip(names, pos):
        q = want.split(); w = {a: float(v) for a, v in zip(q[::2], q[1::2])}; y = w.get('Y', p['Y'])
        w['Z'] += 0 if at in ('table', 'parked') else mesh(230, y) / 2 if at == 'half' else mesh(float(at), y); e = max(abs(p[a] - v) for a, v in w.items()); lim = .65 if at == 'parked' else .011        # parked: high up after a change of carriage. Z was set at another place on the bed; the next move sets it anew
        say(e < lim, f"{n}: carriage {p}, wanted {({a: round(v, 3) for a, v in w.items()})} with the tilted bed under X {at}")
    return pos
def cfg(path):
    c = configparser.RawConfigParser(strict=False, inline_comment_prefixes=(';', '#')); c.read(path); return c

if mode == 'static':
    c = cfg(here + '/padsup.cfg'); use = {}
    for s in c.sections():
        for k, v in c.items(s):
            if k.endswith('pin'): use.setdefault(re.sub(r'[\^~!\s]', '', v), []).append(s + '.' + k)
    asm = {int(k[8:]): v for k, v in use.items() if k.startswith('asm:gpio')}
    shared = {k: v for k, v in use.items() if len(v) > 1}
    say(all(all(n.endswith('enable_pin') for n in v) for v in shared.values()), f"only enable pins are shared: {sorted(shared)}")
    say(set(asm) == set(range(23)) | {26, 27, 28}, f"Pico M uses {len(asm)} of the 26 header GPIOs, none internal")
    pu = cfg(here + '/macros.cfg')['gcode_macro _PU_CFG']; z = lambda k: float(pu['variable_' + k]); D = float(pu['variable_size_max'].strip('[]').split(',')[1]) / 2 + z('skirt')
    say(108.5 + D - z('bump_back') + 1 <= 220 and 108.5 - D - z('bump_front') - 1 >= 0, f"LID_FREE and EJECT reach both edges of the deepest product allowed ({2 * (D - z('skirt')):.0f}), Y {108.5 - D - z('bump_front'):.1f} to {108.5 + D - z('bump_back'):.1f}")
    trim = [f'{f}:{i}' for f in ('macros.cfg', 'padsup.cfg') for i, l in enumerate(open(f'{here}/{f}'), 1) if not l.startswith('#') and re.search(r'\{-|-\}', l)]; say(not trim, f"no template starts with brace + minus (Jinja would drop that sign) {trim or ''}")
    say(asm[26] == ['padsup_link.vacuum_pin'], "the analog input is on an ADC pin (26)")
    hw = [p for p, v in asm.items() if any(c.get(n.split('.')[0], 'hardware_pwm', fallback='False') == 'True' for n in v)]
    say(len({(p >> 1) & 7 for p in hw}) == len(hw), f"hardware PWM pins {hw} do not share a slice")
    m = cfg(here + '/macros.cfg')
    have = {s.split()[1].upper() for s in m.sections() if s.startswith('gcode_macro')} | set(re.findall(r"(?<!\w)\('([A-Z_]{3,})', '", open(here + '/padsup_link.py').read(), re.M)) | {'G0/G1'}
    want = {w for row in re.findall(r'^\| (`.*?) \|', open(here + '/../docs/JOB_FORMAT.md').read(), re.M) for w in re.findall(r'`([A-Z][A-Z_0-9/]+)', row)}
    say(want <= have, f"every command in JOB_FORMAT.md exists ({len(want)}): missing {sorted(want - have)}")
    job = open(here + '/test/all_macros.gcode').read(); own = {h for h in have if not h.startswith('_') and h != 'G0/G1'}
    left = {h for h in own - {'JC_CLEAR', 'PADSUP_SCRAP'} if not re.search(rf'^{h}\b', job, re.M)}
    say(not left, f"the test jobs call every public command (PADSUP_SCRAP in scrap_test.py) {sorted(left) or ''}")

if mode == 'mesh':
    log = open(f'{sys.argv[3]}/mesh.log', errors='replace').read(); say('Unknown command' not in log, "mesh run: no unknown command"); places(log, here + '/test/mesh.gcode')
if mode == 'output':
    w, tag = sys.argv[3:5]; job = tag != 'all'; log = open(f'{w}/{tag}.log', errors='replace').read(); pos = re.findall(r'^toolhead: X:(\S+) Y:(\S+) Z:(\S+)', log, re.M)
    say('Unknown command' not in log, f"{tag}: no unknown command (Klipper only warns about them)")
    if not job: places(log, here + '/test/all_macros.gcode')
    # rebuild motion from the step commands of both boards; times in seconds on the shared print clock
    def board(path, F, wraps):
        st = {}; pins = {}; ev = {}; dig = {}; last = 0
        def un(c, last): return c + (max(0, -((c - last + int(20 * F)) // 2**32)) * 2**32 if wraps else 0)      # donor: commands come less than 7 s out of order (measured)
        for line in open(path, errors='replace'):
            f = line.split(); a = dict(x.split('=') for x in f[1:] if '=' in x); o = a.get('oid')
            if f[:1] in (['config_stepper'], ['config_digital_out']): pins[o] = a.get('step_pin', a.get('pin')).replace('gpio', '')
            elif f[:1] == ['reset_step_clock']: st[o] = [un(int(a['clock']), last), 1]; last = max(last, st[o][0])
            elif f[:1] == ['set_next_step_dir']: st.setdefault(o, [0, 1])[1] = 1 if a['dir'] == '1' else -1
            elif f[:1] == ['queue_step']:
                s = st.setdefault(o, [0, 1]); iv, n, ad = int(a['interval']), int(a['count']), int(a['add']); i = np.arange(1, n + 1)
                ev.setdefault(pins[o], []).append((s[0] + iv * i + ad * i * (i - 1) // 2, s[1])); s[0] += iv * n + ad * n * (n - 1) // 2; s[0] = un(s[0], last) if n == 1 else s[0]; last = max(last, s[0])
            elif f[:1] == ['queue_digital_out'] and o in pins: c = un(int(a['clock']), last); last = max(last, c); dig.setdefault(pins[o], []).append((c / F, int(a['on_ticks']) / F))
        return {p: (np.concatenate([t for t, d in q]) / F, np.cumsum(np.concatenate([np.full(len(t), d) for t, d in q]))) for p, q in ev.items()}, dig
    import numpy as np
    step, dig = board(f'{w}/{tag}.serial-asm.txt', 2e6, False); dstep, _ = board(f'{w}/{tag}.serial.txt', 72e6, True); step = {int(k): v for k, v in step.items()}; dig = {int(k): v for k, v in dig.items()}
    deg = lambda on: (on - .0005) / .002 * 180
    def at(track, t):
        """Position of a (times, positions) track at time t."""
        i = np.searchsorted(track[0], t, 'right') - 1; return np.where(i < 0, track[1][0], track[1][np.maximum(i, 0)])
    def windows(pin, angle):
        out = []; t0 = None
        for t, on in dig[pin]:
            down = on > 0 and abs(deg(on) - angle) < 1
            if down and t0 is None: t0 = t
            if not down and t0 is not None: out.append((t0, t)); t0 = None
        return out
    m = re.search(r'Exiting \(print time ([\d.]+)s', log); pt = float(m[1]); r = float(re.search(r'Exiting \(print time ([\d.]+)s', open(f"{w}/real_{tag.replace('job_', '')}.log", errors='replace').read())[1])
    say(pt < 2100 and abs(max(q[0][-1] for q in dstep.values()) - pt) < 3 and max(q[0][-1] for q in step.values()) < pt and max(q[-1][0] for q in dig.values()) < pt + 3, f"{tag}: both decoded clocks fit the log's print time, {pt:.0f} s")
    say(abs(pt - r) < .5, f"{tag}: trace run and real run take the same time ({pt - r:+.3f} s)")
    # known place: when ASSEMBLY_BEGIN first drives the rock servo, B still stands at its home X 430 and the nozzle at z_high
    rock = [t for t, on in dig[16] if on]; homed = rock[0]; end = 1e9 if job else rock[-1]      # the macro test homes again at its end
    inv = lambda s: -1 if re.search(r'^\[' + s + r'\].*\n(?:[^\[\n].*\n|\n)*?dir_pin: *!', open(here + '/padsup.cfg').read(), re.M) else 1      # '!' reverses the pin, not the axis
    track = lambda q, ref, mm: (q[0][q[0] < end], ref + (q[1][q[0] < end] - at(q, homed)) * mm); x2 = track(step[0], 430, inv('dual_carriage') * 40 / 3200); y0 = 0 if job else 100; z = track(dstep['PB5'], 60 + .05 * (not job) + mesh(-122, y0), inv('stepper_z') * 8 / 3200); y = track(dstep['PB7'], y0, inv('stepper_y') * 40 / 3200); xa = track(dstep['PB9'], -122, inv('stepper_x') * 40 / 3200)
    want = float(pos[-1][2]) if job else .4 + 6 + .05 + mesh(230, 74); got = z[1][-1] if job else float(at(z, (windows(13, 120) or [[0]])[1][0]))
    say(abs(got - want) < .06, f"{tag}: Z rebuilt from step pulses is {got:.2f} where Klipper says {want:.2f}")
    iron = windows(13, 120); needle = windows(14, 120); pick = windows(15, 120)
    ov = lambda A, B: [(a, b) for a, b in A for c, d in B if a < d and c < b]
    tt = step[10][0]; run = tt[(tt > homed) & (tt < end)]; zz, xx = at(z, run) - 6, at(x2, run); over = xx >= 270
    say(len(run) and (~over | (zz >= 9.99)).all(), f"{tag}: table turns only with the head at Z >= 10 or away from it (lowest tip over the table while turning Z{min(zz[over], default=0):.1f}, {len(run)} steps)")
    say(not any(((run > a) & (run < b + .15)).any() for a, b in iron + needle + pick), f"{tag}: no tool is down, or was lifted less than 0.15 s before, while the table turns")
    ang = [(t, round(deg(on))) for t, on in dig[16] if on > 0]; ang = [q for k, q in enumerate(ang) if not k or q[1] != ang[k - 1][1]]
    say(not any(a - .02 < t < b + .28 or t < a < t + .28 for t, _ in ang for a, b in iron), f"{tag}: all {len(ang)} needle rocks start 0.28 s or more after the iron went up and end before it comes down")
    say(x2[1][x2[0] > homed].min() >= -32.02, f"{tag}: carriage B stays at or right of X{x2[1][x2[0] > homed].min():.2f} (limit -32)")
    say(not ov(iron + needle, pick), f"{tag}: the pick is never down together with iron or needle")
    # knife: pick down with the datum at the cut + 30. Two passes, and the blade follows the bed
    kn = [(a, b) for a, b in pick if abs(float(at(x2, (a + b) / 2)) - 239.8) < .05]; say(len(kn) == 1, f"{tag}: one knife stroke at X 209.8")
    if kn:
        tt = np.arange(*kn[0], .05); yy, zz = at(y, tt), at(z, tt); low = zz < zz.min() + 1.2; q = yy[low]; e = zz[low] - .05 * (not job) - 6 - np.array([mesh(209.8, v) for v in q]); s = (e < e.min() + .1) & (np.abs(q - q[0]) > .5)      # rolling, not the last bit of the plunge
        turns = [q[0]] + [v for u, v, w_ in zip(q, q[1:], q[2:]) if (v - u) * (w_ - v) < 0 or (v != u and w_ == v and abs(v - q[0]) > 30)] + [q[-1]]
        say(abs(q.max() - q.min() - (max(turns) - min(turns))) < .1 and abs(q[0] - q[-1]) < .1 and np.abs(np.diff(q)).sum() > 1.99 * (q.max() - q.min()), f"{tag}: knife rolls Y {q.min():.1f} to {q.max():.1f} and back"); say(np.ptp(e[s]) < .05 and abs(np.median(e[s]) - 6) < .03, f"{tag}: while it cuts it stays {np.median(e[s]) - 7:+.2f} from the deck, within {np.ptp(e[s]):.3f}, on the tilted bed")
    # gate: level while the bed travels, tipped only when the ram stroke has ended, and long enough
    gate = [(t, 0 if not on else round(float(deg(on)))) for t, on in dig[19]]; tips = []; n = 1 if job else 3                 # tips: start, end, angles on the way
    for (t, a), (u, _) in zip(gate, gate[1:]):
        if a in (0, 90): continue
        if tips and abs(tips[-1][1] - t) < 1e-6: tips[-1][1] = u; tips[-1][2].append(a); tips[-1][3] = u - t
        else: tips.append([t, u, [a], u - t])
    ang = [q[2][-1] for q in tips]; say(len(tips) == n and ang == ([55] if job else [125, 125, 55]), f"{tag}: the gate tips {len(tips)} times, to {ang}")
    say(all(h >= 2.95 and len(a) == 5 and abs(at(y, np.arange(t, u, .05)) - 218).max() < .05 for t, u, a, h in tips), f"{tag}: at every tip the bed stands at Y 218, the gate moves in 5 steps and then holds {min([q[3] for q in tips] or [0]):.1f} s")
    say(all([g for g in gate if g[0] < t][-1][1] == 90 and [g for g in gate if g[0] >= u - 1e-6][0][1] == 90 for t, u, *_ in tips), f"{tag}: the gate is level before and after every tip")
    # lid: carriage A low over the left half
    W, D, H = [float(v) for v in re.search(r'ASSEMBLY_BEGIN PRODUCT=\S+ W=(\S+) D=(\S+) H=(\S+)', open(f'{w}/jobs/{tag[4:]}.gcode' if job else here + '/test/all_macros.gcode').read()).groups()]
    t0 = float(kn[0][1]) if kn else 0; t1 = min([t for t, on in dig[19] if on and t > t0] or [1e9]); tt = np.arange(t0, min(t1, z[0][-1]), .02); low = (at(z, tt) < 30) & (np.abs(at(xa, tt) - (7.3 + W / 2)) < .1); yy = at(y, tt); half = D / 2 + 2.3; strokes = []
    for k in np.flatnonzero(low):
        if not strokes or k - strokes[-1][-1] > 1: strokes.append([])
        strokes[-1].append(k)
    say(len(strokes) == 3, f"{tag}: LID_FREE makes {len(strokes)} low strokes")
    if len(strokes) == 3:
        a, b, c = [yy[s] for s in strokes]; q = [108.5 + half - (a.min() - 20), 108.5 - half - (b.max() + 18), 108.5 + half - (c.min() - 20)]
        say(abs(q[0] - 1.5) < .05 and abs(q[1]) < .05 and abs(q[2]) < .05, f"{tag}: lid pushed {q[0]:.2f} forward from behind, then the front bar ends {q[1]:+.2f} and the back bar {q[2]:+.2f} from the edges of the centred lid")
        say(b.max() < 108.5 - half - 5 and a.min() > 108.5 + half + 5 and c.min() > 108.5 + half + 5, f"{tag}: the hot end stays outside the lid during all pushes")
        zn = min(float(at(z, tt[s[len(s) // 2]])) for s in strokes); lid = H - 7.15; say(zn + 6 + .8 < lid < zn + 23, f"{tag}: bars {zn + 6:.1f} to {zn + 24:.1f} above the bed meet a lid {lid:.2f} high, the fan shroud clears it")
    if job:
        text = open(f'{w}/jobs/{tag[4:]}.gcode').read(); n = len(re.findall(r'^JOINT ', text, re.M)); c = len(re.findall(r'^TIP_CLEAN', text, re.M)); m = re.search(r'SD result: ([a-z]+.*)', log)
        say(m and m[1].startswith('complete'), f"{tag}: unchanged file ran through virtual_sdcard: {m and m[1]}")
        say(len(iron) == n + c, f"{tag}: {len(iron)} iron strokes for {n} joints and {c} tip cleans")
        jx = [float(v) for v in re.findall(r'^G[01] .*?X(-?[\d.]+)', text, re.M)]; say(min(jx) >= -32 and max(jx) <= 430, f"{tag}: X in the file {min(jx)} to {max(jx)}")
        # every joint is made where the job says plus the shift that ALIGN computes from the simulated camera
        cam = {k: tuple(map(float, v.split('/'))) for k, v in re.findall(r'(\w+)=([-\d./]+)', open(w + '/' + sys.argv[5]).read().split('simulated_camera_for_tests:')[1].split('\n')[0])}; px = py = pz = sx = sy = 0; worst = 0; mz = 0; na = 0; strokes = iter(iron); top = 0
        for l in text.splitlines():
            if l.startswith('TIP_CLEAN'): next(strokes, 0)
            for a_, v in re.findall(r' ([XYZ])(-?[\d.]+)', l) if re.match('G[01] ', l) else (): px, py, pz = (float(v) if a_ == 'X' else px), (float(v) if a_ == 'Y' else py), (float(v) if a_ == 'Z' else pz)
            if l.startswith('ALIGN'):
                g = dict(re.findall(r'(\w+)=(\S+)', l)); r_ = g['REF']; c_ = cam.get(r_, (0, 0, 0)); dx, dy = float(g.get('DX', 0)), float(g.get('DY', 0)); sx, sy = (0, 0) if r_ == 'NONE' else (c_[0] - c_[2] * dy, c_[1] + c_[2] * dx); na += r_ != 'NONE'; top = max(top, (sx * sx + sy * sy) ** .5)
            if l.startswith('JOINT'):
                t = next(strokes, (0,))[0]; worst = max(worst, abs(float(at(x2, t)) - px - sx), abs(float(at(y, t)) - py - sy)); mz = max(mz, abs(float(at(z, t)) - 6 - pz - mesh(px + sx, py + sy)))
        say(worst < .02 and mz < .02, f"{tag}: all {n} joints are within {worst:.3f} in X and Y of nominal + measured shift ({na} ALIGN, largest {top:.2f}) and {mz:.3f} in Z of the tilted bed")
        say(log.count('no ALIGN, the nominal position') == 0, f"{tag}: no pad joint without ALIGN"); say(log.count('pulled, not measured') == len(re.findall(r'^JOINT .*CLASS=post', text, re.M)), f"{tag}: every post joint is pulled")
        sm = step[8][0]; k = [len(sm[(sm > a) & (sm < b + .1)]) * 25.13 / 32000 for a, b in iron]; cl = re.findall(r'^(?:JOINT .*?CLASS=(\w+)|TIP_(CLEAN))', text, re.M); hol = [round(v, 2) for v, (u, _) in zip(k, cl) if u == 'hole']; say(all(abs(v - 9) < .02 for v in hol), f"{tag}: {len(hol)} plated holes get {sorted(set(hol))} mm of solder each")
        ch = re.findall(r'^JOINT .*?CHK=(\w+)', text, re.M); sent = [json.loads(q) for q in re.findall(r'padsup_link sim: (\{.*?\}) ->', log)]; jj = [q for q in sent if q['cmd'] == 'joint']
        say([q['chk']['k'] for q in jj if q['cls'] != 'post'] == ch, f"{tag}: J gets every CHK= of the job: {({k: ch.count(k) for k in sorted(set(ch))})}")
        say(sum(bool(q.get('commoned')) for q in jj) == text.count(' COMMONED=1'), f"{tag}: J gets every COMMONED=1 ({text.count(' COMMONED=1')})")
        wires = re.findall(r'^JOINT .*WIRE=(\S+)$', text, re.M); post = {}
        for q, wn in zip(jj, wires): post.setdefault(wn, q['post'])
        say(len(wires) == n and len(set(post.values())) == len(post) and all(q['post'] == post[wn] for q, wn in zip(jj, wires)), f"{tag}: {len(post)} wire names, {sum('#' in v for v in post)} with #, each on its own post")
        sys.exit(1 if fails else 0)
    say(len(iron) == 7, f"iron pulses: {len(iron)} strokes (6 joints, 1 tip clean)")
    say(max(b - a for a, b in iron) < 5, f"longest iron stroke {max(b - a for a, b in iron):.1f} s (Pico S trips at 6 s; real joint times come from J)")
    jx = [float(at(x2, a)) for a, b in iron[1:]]; say(all(abs(p - q) < .02 for p, q in zip(jx, (230, 200.4, 190, 230, 190, 180))), f"X2 step counts put the six joints at {[round(p, 2) for p in jx]}")
    say(len(ov(iron, needle)) == 6, "needle is down during all 6 joints and up for the tip clean")
    mv = [w0 for w0 in iron if ((x2[0] > w0[0]) & (x2[0] < w0[1])).any()]
    say(len(mv) == 1 and mv[0] == iron[0], "X2 stands still while the iron is down, except for the wool wipe")
    sol = step[8][0]; joints = iron[1:]
    say(sum(((sol >= a + .3) & (sol <= b)).sum() for a, b in joints) == len(sol), f"all {len(sol)} solder steps are inside an iron stroke, after the 0.3 s drop")
    k = [len(sol[(sol > a) & (sol < b + .1)]) * 25.13 / 32000 for a, b in joints]; say(abs(k[-1] - 9) < .02 and max(k[:-1]) < 5, f"solder per joint {[round(v, 2) for v in k]} mm, the last is CLASS=hole")
    q = (x2[0] > joints[0][1]) & (x2[0] < joints[1][0]); say(abs(x2[1][q].max() - 230.3) < .02, f"TUG right after the post joint pulls to X {x2[1][q].max():.2f} and comes back")
    w0 = [(a, b) for a, b in pick if abs(float(at(x2, b)) - 160) < .05 and float(at(y, b)) > 99]; tt = np.arange(*w0[0], .02); q = at(z, tt)[(np.abs(at(x2, tt) - 160) < .05)].min() - 6.05 - mesh(130, 100); say(abs(q - 7.2) < .02, f"PRESS FORCE=8 at Z 8 pushes down to Z {q:.2f}")
    pump = [(t, v) for t, v in dig[20]]; say(any(v for t, v in pump) and not pump[-1][1], "pump switched on and ends off")
    say(not any(v[-1][1] for k, v in dig.items() if 13 <= k <= 19), "all seven servos end without pulses")
    d = open(w + '/all.serial.txt', errors='replace').read()
    print("info", f"{len(d.splitlines())} donor and {sum(1 for _ in open(w + '/all.serial-asm.txt'))} Pico M commands")

if mode == 'bad':
    pre = "TABLE_IS_LOW\nG28\nG90\n"; raw = pre + "ASSEMBLY_BEGIN PRODUCT=glow_tile W=100 D=90 H=17\n"; beg = raw + "COMB_CHECK\n"
    post = beg + "G0 X230 Y74 Z20 F6000\nTOOL_DOWN TOOL=needle\nG1 Z0.4\nJOINT ID=post4 CLASS=post WIRE=GND#0\n"
    pad = post + "G1 X200 Y80 Z7.4\n"; cam = beg + "LOOK WHAT=part REF=U1\n" + post[len(beg):] + "G1 X200 Y80 Z7.4\n"      # U1 lies 0.15, -0.08, 0.01 rad off
    for i, (g, want, extra) in enumerate([
        (pre, "pin gpio13 used multiple times in config", "[output_pin clash]\npin: asm:gpio13\n"),
        ("G28\n", "Turn the turntable's low sector", ""),
        (pre + "TOOL_DOWN TOOL=iron\n", "only between ASSEMBLY_BEGIN", ""),
        ("ASSEMBLY_BEGIN PRODUCT=glow_tile W=100 D=90 H=17\n", "home before the print", ""),
        (pre + "ASSEMBLY_BEGIN PRODUCT=glow_tile W=100 D=90\n", "ASSEMBLY_BEGIN: H=0.0, needs above 0", ""),
        (pre + "ASSEMBLY_BEGIN PRODUCT=glow_tile W=100 D=175 H=17\n", "D=175.0, needs above 0 and at most 174", ""),
        (beg + "G28\n", "G28 in assembly mode", ""),
        (beg + "G0 X431\n", "Move out of range", ""),
        (beg + "G0 X-32.1 Z20\n", "Move out of range: -32.100", ""),
        (beg + "WIRE_SNIP\n", "no finished joint holds this wire", ""),
        (beg + "G0 X229 Y74 Z20\nJOINT ID=post4 CLASS=post WIRE=GND#0\n", "the needle must be down", ""),
        (beg + "G0 X230 Y77 Z20\nTOOL_DOWN TOOL=needle\nJOINT ID=post4 CLASS=post WIRE=GND#0\n", "the iron is at post5", ""),
        (beg + "G0 X200 Y77 Z20\nTOOL_DOWN TOOL=needle\nJOINT ID=U1.1 CLASS=pad WIRE=GND#0\n", "a wire starts at a comb post", ""),
        (post + "TIP_CLEAN\n", "TIP_CLEAN: a wire is attached", ""),
        (beg + "EJECT BIN=level\n", "EJECT: BIN=pass|reject", ""),
        (beg + "EJECT BIN=pass\n", "the lid is not on, BIN=pass refused", ""),
        (beg + "ASSEMBLY_END\nEJECT BIN=reject\n", "Take the lid off by hand", ""),
        (post + "EJECT BIN=reject\n", "EJECT: a wire is attached", ""),
        (post + "BIT BIT=knife\n", "BIT: a wire is attached", ""),
        (post + "TOOL_UP TOOL=ALL\nTOOL_DOWN TOOL=pick\n", "no wire attached", ""),
        (post + "ASSEMBLY_END\n", "ASSEMBLY_END: a wire is attached", ""),
        (post + "TUG DX=0.5\n", "DX must be at most 0.3", ""),
        (pad + "COMB_SHORTS WIRES=GND#0,SDA#0\n", "'SDA#0' is neither a post", ""),
        (beg + "TOOL_DOWN TOOL=needle\nNEEDLE_SIDE SIDE=R\n", "needle must be up", ""),
        (beg + "KNIFE_CUT X=209.8 Y0=60 Y1=150\n", "BIT BIT=knife first", ""),
        (beg + "BIT BIT=knife\nKNIFE_CUT X=239.8 Y0=60 Y1=150\n", "is not the anvil line", ""),
        (beg + "TABLE SLOT=3\n", "TABLE SLOT=3: DEG=0..360 missing", ""),
        (post + "TOOL_DOWN TOOL=iron\nNEEDLE_SIDE SIDE=R\n", "iron is down, the needle would hit it", ""),
        (post + "G1 X229 Z17\nNEEDLE_SIDE SIDE=R\n", "not over the joint just made", ""),
        (beg + "G0 X372 Y100 Z9\n_TABLE_GO DEG=60\n", "head over the table at Z9.0, needs Z10", ""),
        (beg + "G0 X100 Y100 Z20\nTOOL_DOWN TOOL=pick\nTABLE SLOT=1 DEG=60\n", "TABLE: a tool is down", ""),
        (beg + "G0 X100 Y100 Z20\nTOOL_DOWN TOOL=pick\n_TABLE_GO DEG=60\n", "table: a tool is down", ""),
        (beg + "HEAT_OFF WAIT=30\n", "T must have minimum of 45", ""),
        (beg + "PRESS FORCE=5\n", "the pick is not down", ""),
        (pad + "JOINT ID=U1.1 CLASS=pad WIRE=GND#0\n", "JOINT U1.1 failed: simulated failure (next step: second_wire)", "[padsup_link]\nsimulate_fail: U1.1\n"),
        (pad + "JOINT ID=U1.1 CLASS=pad WIRE=GND#0\nM118 reheat worked\nNO_SUCH_THING\nTUG DX=0.9\n", "U1.1: simulated failure, reheat_solder", "[padsup_link]\nsimulate_fail: U1.1*2\n"),
        (beg + "COMB_SHORTS EXPECT=1:3:0.5 WIRES=1,2\n", "bad EXPECT=1:3:0.5", ""),
        (beg + "COMB_SHORTS WIRES=1,2\n", "COMB_SHORTS failed: simulated failure", "[padsup_link]\nsimulate_fail: shorts\n"),
        (raw, "joint controller: cannot open J", (("simulated_camera_for_tests", "#"), "[padsup_link]\nsimulate: False\nserial: /dev/no-such-port\n")),
        # ---- revision C
        (post, "COMB_CHECK failed: comb: no camera", (("simulated_camera_for_tests", "#"), "")),
        (raw + "LOOK WHAT=tray\n", "LOOK failed: tray: no camera", (("simulated_camera_for_tests", "#"), "")),
        (raw, "simulated_camera_for_tests needs simulate: True", "[padsup_link]\nsimulate: False\n"),
        (raw + post[len(beg):], "COMB_CHECK has not passed in this assembly", ""),
        ("TABLE_IS_LOW\nCOMB_CHECK\n", "COMB_CHECK: home first", ""),
        (pre + "COMB_CHECK\n", "COMB_CHECK failed: simulated failure", "[padsup_link]\nsimulate_fail: shorts\n"),
        (pre + "COMB_CHECK\n", "COMB_CHECK failed: comb: simulated failure", "[padsup_link]\nsimulate_fail: comb\n"),
        (beg, "COMB_CHECK failed: comb: simulated failure", "[padsup_link]\nsimulate_fail: comb\n"),
        (beg + "BIT BIT=knife\nKNIFE_CUT X=209.8 Y0=60 Y1=150\nCOMB_CHECK\n", "tails lie on this strip already", ""),
        (pad + "ALIGN REF=U1 DX=0 DY=0\n", "ALIGN U1 failed: no LOOK WHAT=part result", ""),
        (cam + "ALIGN REF=U1 DX=0 DY=-27\n", "ALIGN U1 failed: the pad is 0.43 mm off its place, limit 0.40", ""),
        (cam + "ALIGN REF=U1 DX=0 DY=0\nG1 X200\nJOINT ID=U1.1 CLASS=pad WIRE=GND#0\n", "JOINT U1.1: no Y move since ALIGN", ""),
        (cam + "ALIGN REF=U1 DX=0 DY=0\nALIGN REF=U1 DX=1 DY=0\nG1 Y80\nJOINT ID=U1.1 CLASS=pad WIRE=GND#0\n", "JOINT U1.1: no X move since ALIGN", ""),
        (pre + "LOOK WHAT=lid_beds\n", "LOOK: WHAT=tray|part|wire|lid|lid_bed|bed_clear", ""),
        (cam + "ALIGN REF=U1 DX=0\n", "ALIGN: bad or missing DY=", ""),
        (cam + "ALIGN REF=U1 DX=0 DY=0\nJOINT ID=U2.1 CLASS=pad WIRE=GND#0\n", "JOINT U2.1: positions are shifted for U1", ""),
        (cam + "ALIGN REF=U1 DX=0 DY=0\nWIRE_SNIP\nTOOL_UP TOOL=ALL\nTIP_CLEAN\n", "TIP_CLEAN: positions are still shifted for U1", ""),
        (beg + "LOOK WHAT=part REF=U1\nALIGN REF=U1 DX=0 DY=0\n" + post[len(beg):], "JOINT post4: positions are shifted for U1", ""),
        (beg + "LOOK WHAT=part REF=U1\n", "LOOK failed: part U1: vision gave an impossible position", "[padsup_link]\nsimulated_camera_for_tests: U1=0.1/0.1/5.0\n"),
        (post + "LOOK WHAT=part REF=U1\n", "LOOK: a wire is attached", ""),
        (post + "TUG DX=-0.2\nTUG DX=0.2\n", "TUG: DX=0.2 pushes the wire, needle side L pulls with DX<0", ""),
        (post + "G1 X225 Z17\nTUG DX=-0.2\n", "TUG: needs the needle down at the last joint", ""),
        (pad + "JOINT ID=U1.1 CLASS=holes WIRE=GND#0\n", "CLASS=post|pad|hole|small|big", ""),
        (raw, "[bed_mesh] uses fade", "[bed_mesh]\nfade_start: 1\nfade_end: 10\n"),
    ]):
        open(f'{here}/bad{i}.gcode', 'w').write(g)
        drop, extra = extra if isinstance(extra, tuple) else (('', ''), extra)
        open(f'{here}/bad{i}.cfg', 'w').write(open(f'{here}/test.cfg').read().replace('/vars.cfg', f'/vars_bad{i}.cfg').replace(drop[0] or '@', drop[1] + drop[0] if drop[0] else '@') + extra)
        print(f"{i}|{want}")
sys.exit(1 if fails else 0)

