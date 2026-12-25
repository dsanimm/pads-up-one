"""Unit tests plus random trials of the joint sequence through the real App (JSON in, JSON out) on a simulated joint.
Usage: sim_test.py [trials per row, default 2000] [processes, default all]. RATES COME FROM AN ASSUMED MODEL (sim_hw.ASSUME), NOT FROM SOLDERED JOINTS."""
import json, math, random, sys, time
import jc_core as C, pins as P, main_j
from sim_hw import Sim, ASSUME
from safety_core import Safety

class Host:
    """The job runner: obeys down / lift / tug_go with USB-like delay."""
    def __init__(s, hw, settle=True):
        s.hw = hw; s.out = []; s.app = main_j.App(hw, lambda t: s.out.append(json.loads(t))); s.n = 0; s.todo = []; s.log = []
        if settle: s.app.iron.t = 390.0; s.app.iron.i = 0
        s.ask(cmd='iron', set=390)
    def frame(s, line=None):
        s.app.frame(line)
        for t, d in s.todo[:]:
            if s.hw.t >= t: s.hw.tip(d); s.todo.remove((t, d))
    def ask(s, limit=60000, **q):
        s.n += 1; q['id'] = s.n; line = json.dumps(q); t0 = s.hw.t
        while s.hw.t - t0 < limit:
            s.frame(line); line = None
            while s.out:
                m = s.out.pop(0); s.log.append(m)
                if m.get('ev') == 'down': s.todo.append((s.hw.t + s.hw.r.uniform(100, 250), True))
                elif m.get('ev') == 'lift': s.todo.append((s.hw.t + s.hw.r.uniform(40, 150), False))
                elif m.get('ev') == 'tug_go': s.hw.start_tug()
                if m.get('id') == s.n and 'ok' in m: return m
            if int(s.hw.t) % 2000 < 20 and not line: line = '{"cmd":"status","id":-1,"run":1}' if s.app.jt is None and s.app.job is None else None
        raise RuntimeError('no answer to ' + str(q))

CHK = {'k': 'd', 'gnd': 0}; GROUPS = [[0, 6], [1], [2], [3], [4]]
def trial(seed, fault, k, cls='pad', common=False, flag=False, learner=None, leak=None, nochk=False):
    """joint -> verify -> tug -> verify -> shorts, stop at the first failure. Returns (outcome, stage, sim, joint result)."""
    hw = Sim(seed, k, fault, common, cls, leak); h = Host(hw); chk = {'k': 'none'} if common or nochk else dict(CHK, n=k)
    if learner: h.app.learn = learner
    j = h.ask(cmd='joint', j='X', cls=cls, post=1, commoned=flag, chk=chk)
    if not j['ok']: return 'fail', 'joint:' + str(j['why']), hw, j
    un = None
    for c, kw in (('verify', {}), ('tug', {}), ('verify', {'cool': 1000}), ('shorts', {})):
        r = h.ask(cmd=c, j='X', post=1, chk=chk, **kw) if c != 'shorts' else h.ask(cmd='shorts', groups=GROUPS)
        if r['v'] == 'fail': return 'fail', c + ':' + (r.get('why') or r['bad'][0]['k']), hw, j
        if r['v'] in ('unsure', 'untested'): un = un or c + ':' + r['v']
    return ('unsure', un, hw, j) if un else ('pass', '', hw, j)

def wilson(k, n, z=1.96):
    p = k / n; d = 1 + z * z / n; c = p + z * z / 2 / n; e = z * math.sqrt(p * (1 - p) / n + z * z / 4 / n / n); return max(0, (c - e) / d), min(1, (c + e) / d)

def batch(a):
    fault, k, cls, n, seed0, kw = a; kw = dict(kw); old = dict(ASSUME); ASSUME.update(kw.pop('set', {})); kw.pop('row', None); out = {'fail': 0, 'unsure': 0, 'pass': 0}; why = {}; q = 0
    for i in range(n):
        o, w, hw, j = trial(seed0 + i, fault, k, cls, **kw)
        good = hw.joined() and not (hw.bridge) and hw.strength > 1.2
        if fault == 'good' and not good: q += 1; continue                       # a "good" draw that the timing itself spoiled
        out[o] += 1; why[w] = why.get(w, 0) + 1
    ASSUME.update(old); return a, out, why, q

def common_batch(a):
    """Commoned pads: how often is the enamel still whole when the iron lifts, and who knows?"""
    mode, n, seed0 = a; bad = auto = t = 0; lr = C.Learner(); C.EARLY_MS = -1 if mode == 'naive' else 150
    if mode == 'learned':
        for i in range(30): trial(seed0 - 100 + i, 'good', 0, learner=lr)
    for i in range(n):
        o, w, hw, j = trial(seed0 + i, 'good', 2, common=True, flag=mode in ('flagged', 'learned'), learner=lr if mode == 'learned' else None)
        bad += not hw.broken; auto += j['auto_commoned']; t += j['contact']
    return mode, bad, auto, t / n, n

# ---------------- unit tests ----------------
def ok(name, c):
    T.append((name, bool(c))); print(('  ok    ' if c else '  FAIL  ') + name)
T = []
def test_iron():
    r = random.Random(1); g = C.HeatGate(); t = 0; on = []
    for _ in range(200000):
        t += r.choice((0, 1, 2, 3, 20)); n = g.pulse(t, r.choice((-5, 0, 1, 13, 500, 10**6)))
        if n: on.append((t, t + n))
    ok('heat gate: 200k random requests, no pulse > %d ms, every gap >= %d ms' % (C.MAX_ON_MS, C.MIN_GAP_MS), all(b - a <= C.MAX_ON_MS for a, b in on) and all(on[i + 1][0] - on[i][1] >= C.MIN_GAP_MS for i in range(len(on) - 1)))
    hw = Sim(1); hw.temp = 30.0; h = Host(hw, False); t90 = None; pk = 0
    while hw.t < 60000:
        h.frame('{"cmd":"status","id":-1,"run":1}' if int(hw.t / 20) % 50 == 0 else None)
        if t90 is None and hw.temp > 380: t90 = hw.t
        pk = max(pk, hw.temp)
    ok(f'iron 30 -> 380 C in {t90/1000:.0f} s, peak {pk:.0f} C, holds {hw.temp:.0f} C (model: 1.8 J/K, 16 W loss)', t90 < 40000 and pk < 402 and abs(hw.temp - 390) < 4)
    h.ask(cmd='iron', set=390)
    for _ in range(500): h.frame('{"cmd":"status","id":-1,"run":1}')
    hw.tip(True); lo = 999
    for _ in range(150): h.frame(); lo = min(lo, hw.temp)
    hw.tip(False); ok(f'3 s of joint load dips the tip to {lo:.0f} C', lo > 375)
    ok('heartbeat never pauses 100 ms', max(b - a for a, b in zip(hw.beats, hw.beats[1:])) < 100)
    hw = Sim(1); h = Host(hw); hw.tc_v = 3.0
    for _ in range(20): h.frame()
    ok('open cartridge -> tc_open, heater off', h.app.iron.fault == 'tc_open' and hw.p_j == 0 and not h.ask(cmd='iron', set=390)['ok'])
    hw = Sim(1); hw.temp = 30; hw.dead_heater = True; h = Host(hw, False)
    for _ in range(700): h.frame('{"cmd":"status","id":-1,"run":1}')
    ok('heater flat out without rise -> no_heating', h.app.iron.fault == 'no_heating')
    hw = Sim(1); h = Host(hw)
    for _ in range(300): h.frame()
    ok('host silent 5 s -> iron off', h.app.iron.set == 0)
def test_joint():
    def fsm(path, cls='pad', tip=lambda t: True, commoned=False):
        """tip(ms since down); path(ms since down)."""
        j = C.Joint(0, cls, C.Learner(), commoned); t = 0; dn = None; up = None; ev = []
        while j.st != 'DONE' and t < 60000:
            d = None if dn is None else t - dn; down = dn is not None and up is None and tip(d)
            e = j.tick(t, 390, down, path(d) if down else False, 0)
            if e: ev.append((e, t))
            if e == 'down': dn = t
            if e == 'lift': up = t
            t += 20
        return j, ev
    j, ev = fsm(lambda t: t >= 600); ok(f'breakthrough at 600 ms -> held 100 ms, wet 400 ms, lift at {j.contact} ms', j.ok and [e for e, _ in ev] == ['down', 'feed', 'lift', 'done'] and 1080 <= j.contact <= 1160)
    j, _ = fsm(lambda t: 300 <= t < 380 or t >= 900); ok('80 ms flicker is not breakthrough', j.ok and j.t_break >= 860)
    j, _ = fsm(lambda t: 500 <= t < 700 or t >= 1400); ok('path lost while wetting restarts the wait', j.ok and j.reopen == 1 and j.contact >= 1880)
    j, _ = fsm(lambda t: False); ok('insulated -> no_break at the class limit', not j.ok and j.why == 'no_break' and j.contact <= 3600)
    j, _ = fsm(lambda t: True); ok('path at once -> commoned by itself, long dwell', j.ok and j.auto and j.contact >= 2000)
    j, _ = fsm(lambda t: True, commoned=True); ok('flagged commoned -> long dwell', j.ok and not j.auto and j.contact >= 2000)
    j, _ = fsm(lambda t: False, commoned=True); ok('commoned but no path at the end -> fail', not j.ok)
    j, _ = fsm(lambda t: True, 'post'); ok('comb post -> fixed 2.5 s', j.ok and 2480 <= j.contact <= 2560)
    j, _ = fsm(lambda t: False, tip=lambda t: t < 400); ok('tip switch opens early -> tip_lost', j.why == 'tip_lost')
    w = max(min(c.get('cap', C.CONTACT_CAP_MS), max(c['max'], c['blind']) + C.HOLD_MS + c['wet']) for c in C.CLASSES.values()); ok(f'longest possible contact {min(w, C.CONTACT_CAP_MS)} ms < 6000 ms safety trip', min(w, C.CONTACT_CAP_MS) + 1000 <= 6000)
    # ---- plated through-hole: two steps of solder
    at = lambda ev, k: [t for e, t in ev if e == k]
    j, ev = fsm(lambda t: t >= 600, 'hole'); d, f, l = at(ev, 'feed')[0], at(ev, 'feed'), at(ev, 'lift')[0]; ok(f'hole: 3 mm at contact, 6 mm {f[1] - d} ms after contact, 100 ms after breakthrough, lift at {j.contact} ms, {j.fed} mm in all', j.ok and len(f) == 2 and 680 <= f[1] - d <= 760 and j.fed == 9 and l - f[1] >= 2100)
    late = [fsm(lambda t, x=x: t >= x, 'hole') for x in range(1000, 4600, 40)]; good = [(j, ev) for j, ev in late if j.ok]
    ok(f'hole: breakthrough at any time from 1.0 to 4.6 s: lift is ordered by {max(at(e, "lift")[0] - at(e, "feed")[0] for _, e in late)} ms (limit 4500), always 2.1 s or more after the second step', all(at(e, 'lift')[0] - at(e, 'feed')[0] <= 4500 for _, e in late) and all(at(e, 'lift')[0] - at(e, 'feed')[1] >= 2100 for _, e in good) and len(good) > 20)
    bad = [(j, ev) for j, ev in late if not j.ok]; ok('hole: too late a breakthrough fails with no_break and gets no second step', bad and all(j.why == 'no_break' and j.fed == 3 for j, _ in bad))
    j, ev = fsm(lambda t: 500 <= t < 1200 or t >= 1600, 'hole'); ok('hole: path lost while it fills: waits again, no third step', j.ok and j.reopen == 1 and j.fed == 9 and len(at(ev, 'feed')) == 2)
    j, ev = fsm(lambda t: 500 <= t < 1200 or t >= 4350, 'hole'); ok(f'hole: path comes back too late: contact_cap, lift ordered at {at(ev, "lift")[0] - at(ev, "feed")[0]} ms', not j.ok and j.why == 'contact_cap' and at(ev, 'lift')[0] - at(ev, 'feed')[0] == 4500)
    j, ev = fsm(lambda t: True, 'hole', commoned=True); f = at(ev, 'feed'); ok(f'hole on a commoned pad: second step at a fixed {f[1] - f[0]} ms, contact {j.contact} ms', j.ok and j.fed == 9 and 1580 <= f[1] - f[0] <= 1640 and 3680 <= j.contact <= 3780)
    hw = Sim(4); hw.tb = 3.0; h = Host(hw); q = dict(cmd='joint', j='X', cls='hole', post=1, chk=CHK); a = h.ask(**q); b = h.ask(retry=1, dry=1, **q); ok(f"hole: {a['why']} after {a['fed']} mm, the dry reheat still gives the missing {b['fed']} mm", not a['ok'] and a['fed'] == 3 and b['ok'] and b['fed'] == 6)
    c = h.ask(retry=1, mm=1.0, **q); ok('hole: a later reheat gives no third step', c['fed'] == 1)
    L = C.Learner(); [L.add('hole', 1200, 100) for _ in range(20)]; [L.add('pad', 600, 50) for _ in range(20)]; ok(f"learner keeps the classes apart: blind dwell hole {L.blind('hole')} ms, pad {L.blind('pad')} ms", L.blind('hole') == 3700 and L.blind('pad') == 2000)
    r = random.Random(3); L = C.Learner(); [L.add('hole', max(300, r.gauss(1600, 300)), 100) for _ in range(40)]; j = C.Joint(0, 'hole', L, True); ok(f"learner: slow holes raise the blind dwell to {L.blind('hole')} ms, never over 4500", 3700 < L.blind('hole') <= 4500)
    ok('unknown class is refused', h.ask(cmd='joint', j='Y', cls='holes', post=1)['err'] == 'bad_args')
    ok('longest joint, warm-up and shared-net reading included, fits the 65 s that Klipper waits', 45 + 3 + 4.5 + 1 + max(c['freeze'] for c in C.CLASSES.values()) / 1000 + 5 < 65)
    hw = Sim(3); h = Host(hw); h.app.frame('{"cmd":"joint","id":9,"j":"X","post":1}'); hw_tip = hw.tip; n = 0
    while h.app.jt is not None and n < 3000:
        n += 1; h.app.frame()
        if h.app.jt is not None and h.app.jt.st == 'DOWN' and not hw.tip_dn: hw.tip(True)
    ok('iron never lifts -> stuck_down, heater locked off, stop_machine', h.app.iron.fault == 'stuck_down' and h.out[-1]['ladder']['next'] == 'stop_machine')
    hw = Sim(4); hw.tb = 4.2; h = Host(hw); a = h.ask(cmd='joint', j='X', post=1, chk=CHK); b = h.ask(cmd='joint', j='X', post=1, chk=CHK, retry=1, dry=1); v = h.ask(cmd='verify', j='X', post=1, chk=CHK)
    ok(f"slow enamel: first try {a['why']}, told to {a['ladder']['next']}, second try passes", not a['ok'] and a['ladder']['next'] == 'reheat_dry' and b['ok'] and v['ok'])
    L = C.Ladder(); seq = []
    for _ in range(6): L.joint('a', 1500); seq.append(L.next('a', 'fail', 'part_open')['next'])
    ok('ladder order ' + ' > '.join(seq[:5]), seq == list(C.Ladder.STEPS) + ['reject'])
    L.joint('b', 3500); L.next('b', 'fail', 'x'); L.joint('b', 3500); ok('liquid time over 6 s skips to second_wire', L.next('b', 'fail', 'x')['next'] == 'second_wire')
    ok('unsure -> firmware_test, never a reheat', L.next('c', 'unsure')['next'] == 'firmware_test')
def test_meter():
    def run(chk, setup, cmd='verify', was=0.0):
        hw = Sim(5); hw.t = 0; setup(hw); h = Host(hw); h.app.base['q'] = {'kind': 'cap', 'uf': was} if chk['k'] == 'c' else None; return h.ask(cmd=cmd, j='q', post=1, chk=chk, cool=0)
    r = run({'k': 'r', 'to': 3, 'ohm': 330}, lambda h: h.res.update({(1, 3): 330.0})); ok(f"330 ohm reads {r['ohm']}", r['v'] == 'pass' and abs(r['ohm'] - 330) < 5)
    r = run({'k': 'r', 'to': 3, 'ohm': 10000}, lambda h: h.res.update({(1, 3): 10000.0})); ok(f"10 k reads {r['ohm']}", r['v'] == 'pass' and abs(r['ohm'] - 10000) < 200)
    ok('open resistor fails', run({'k': 'r', 'to': 3, 'ohm': 330}, lambda h: None)['v'] == 'fail')
    for uf in (1.0, 10.0, 100.0):
        r = run({'k': 'c', 'to': 3, 'uf': uf}, lambda h: h.cap_uf.update({(1, 3): uf})); ok(f"{uf:g} uF reads {r.get('uf')}", r['v'] == 'pass' and abs(r['uf'] / uf - 1) < .25)
    def capjoint(before, new):                                     # the whole sequence: reading before, joint, check. new = 0: C1's other end is not soldered
        hw = Sim(5, cls='small'); hw.cap_uf.update({(1, 3): before}); hw.cap_new = {(1, 3): new} if new else {}; h = Host(hw); q = dict(j='C1.2', post=1, chk={'k': 'c', 'to': 3, 'uf': 10})
        j = h.ask(cmd='joint', cls='small', **q); return h.ask(cmd='verify', **q) if j['ok'] else j
    for before in (1e-4, 10.0, 22.0):
        r = capjoint(before, 10.0); ok(f"10 uF added to {before:g} uF reads {r.get('uf')} -> pass", r['v'] == 'pass')
        r = capjoint(before, 0); ok(f"nothing added to {before:g} uF -> fail, although the net itself reads as a capacitor", r['v'] == 'fail' and r['why'] == 'part_open')
    ok('10 uF on top of 100 uF -> unsure, not passed', capjoint(100.0, 10.0)['v'] == 'unsure')
    ok('capacitor without a reading from before the joint -> unsure', (lambda h: h.ask(cmd='verify', j='z', post=1, chk={'k': 'c', 'to': 3, 'uf': 10}, cool=0))(Host((lambda w: (w.cap_uf.update({(1, 3): 10.0}), w)[1])(Sim(5))))['v'] == 'unsure')
    ok('missing capacitor fails', run({'k': 'c', 'to': 3, 'uf': 10}, lambda h: h.cap_uf.update({(1, 3): 1e-4}))['v'] == 'fail')
    ok('100 nF is reported untestable, not passed', run({'k': 'c', 'to': 3, 'uf': .1}, lambda h: None)['v'] == 'untested')
    ok('no check possible is reported untested', run({'k': 'none'}, lambda h: None)['v'] == 'untested')
    ok('shared net without a reading from before the joint -> unsure', run(dict(CHK, n=1), lambda h: None if h.net.parts.append([2.5e-14, 0, 0]) else None)['v'] == 'unsure')
    hw = Sim(5); hw.res[(9, 21)] = .05; hw.res[(2, 30)] = 4.0; hw.res[(5, 11)] = 60.0; hw.cap_uf[(0, 1)] = 1000.0; h = Host(hw); t = hw.t
    r = h.ask(cmd='shorts', groups=[[0, 6]] + [[i] for i in range(1, 32) if i != 6], expect=[[2, 30, 4.0]]); bad = {(b['a'], b['b']): b['k'] for b in r['bad']}
    ok(f"32 posts, {r['pairs']} pairs in {(hw.t-t)/1000:.1f} s (model time): finds the 0.05 ohm short and the 60 ohm leak, accepts the 4 ohm coil and an empty 1000 uF capacitor", bad == {(9, 21): 'short', (5, 11): 'leaky'})
    for ohm, want in ((.15, True), (.75, True), (4.0, False)):          # the battery fuse of the air sensor: 0.15 to 0.75 ohm, wanted 0.5
        hw = Sim(5); hw.res[(9, 21)] = ohm; r = Host(hw).ask(cmd='shorts', groups=[[9], [21]], expect=[[9, 21, .5]]); r0 = Host(hw).ask(cmd='shorts', groups=[[9], [21]])
        ok(f"{ohm} ohm between two nets: {'accepted' if want else 'refused'} when 0.5 is wanted, a fault when nothing is", r['ok'] == want and not r0['ok'])
    h = Host(Sim(5)); r = h.ask(cmd='shorts', groups=[[0, 6], [1, 2]]); ok('two posts of one net that are not joined -> open', r['bad'] == [{'a': 1, 'b': 2, 'k': 'open', 'ohm': 1e6}])
    # ---- the empty post strip (COMB_CHECK)
    ALL = [[i] for i in range(32)]; ask = lambda hw: Host(hw).ask(cmd='shorts', groups=ALL, live=1)
    def strip(res=(), dead=()): hw = Sim(5); [hw.res.pop(k, None) for k in list(hw.res)]; hw.net.parts = []; hw.res[(0, 6)] = 5e7; hw.res.update(res); hw.dead = set(dead); return hw
    r = ask(strip()); ok(f"empty strip: {r['pairs']} pairs open, all 32 posts reached by the meter", r['ok'] and r['pairs'] == 496 and not r['bad'])
    r = ask(strip({(7, 8): .05, (12, 30): 120.0})); ok('strip with a solder bridge and a 120 ohm flux film is refused, both are named', not r['ok'] and [(b['a'], b['b'], b['k']) for b in r['bad']] == [(7, 8, 'short'), (12, 30, 'leaky')])
    r = ask(strip(dead=range(16, 32))); ok('half of the switches dead: everything reads open, but the strip is not passed', not r['ok'] and len(r['bad']) == 16 and all(b['k'] == 'dead' for b in r['bad']))
    h = Host(Sim(5, leak=2e-6)); r = h.ask(cmd='coupon'); h2 = Host(Sim(5, leak=1e-4)); r2 = h2.ask(cmd='coupon'); ok(f"coupon: tip hum {r['tip_pp_mv']} mV accepted, {r2['tip_pp_mv']} mV refused", r['ok'] and not r2['ok'])
def test_power():
    def up(load, amax=.5, ms=400):
        hw = Sim(1); h = Host(hw); assert h.ask(cmd='power', on=1, v=[4], gnd=[2], amax=amax)['err'] == 'shorts_not_passed'
        h.ask(cmd='shorts', groups=GROUPS); hw.load = load; a = h.ask(cmd='power', on=1, v=[4], gnd=[2], amax=amax); t0 = hw.t; t = None
        while hw.t < t0 + ms:
            h.frame()
            if hw.pwr is None and t is None: t = hw.t - t0
        return h, hw, a, t
    h, hw, a, t = up(.12); ok('normal load stays on', a['ok'] and t is None and abs(h.ask(cmd='status')['amps'] - .12) < .02)
    ok('iron and meter refused while powered', h.ask(cmd='joint', j='X', post=1).get('err') == 'product_powered')
    r = h.ask(cmd='flash', tx=3, rx=5, boot=7); ok('flash: bridge opens with power on and BOOT released', r['ok'] and hw.sel == (3, 5, None) and hw.pwr)
    for _ in range(450): h.frame()
    ok('bridge closes by itself', h.app.bridge == 0 and h.ask(cmd='status')['ok'])
    hw.reply = b'boot junk\n{"test":"D1","ok":true,"v":3}\n'; r = h.ask(cmd='selftest', name='D1', tx=3, rx=5); ok('selftest sends TEST D1 and passes the answer on', r['ok'] and r['v'] == 3 and hw.sent == b'TEST D1\n' and hw.uart is None)
    r = h.ask(cmd='selftest', name='D2', tx=3, rx=5, timeout=2); ok('silent product -> no_answer', not r['ok'] and r['why'] == 'no_answer')
    ok('serial pin on a 5 V post is refused', h.ask(cmd='selftest', name='D2', tx=3, rx=4)['err'] == 'bad_args')
    ok('unknown command is named as such', h.ask(cmd='dance')['err'] == 'unknown_cmd')
    _, hw, a, t = up(lambda ms: 1.4 if ms < 6 else .2); ok('6 ms inrush rides through', t is None)
    _, hw, a, t = up(3.0); ok(f'dead short off in {t:.0f} ms', t is not None and t <= 40)
    _, hw, a, t = up(.6); ok(f'20 % over the limit off in {t:.0f} ms', t is not None and 20 < t < 130)
    h = Host(Sim(1)); h.ask(cmd='shorts', groups=GROUPS); ok('same post as supply and ground is refused', h.ask(cmd='power', on=1, v=[3], gnd=[2, 3])['err'] == 'bad_args')
    ok('garbage line is answered, not fatal', (h.frame('{oops'), h.out.pop()['err'])[1] == 'bad_json')
    ws = [P.sr_word(f=i) for i in range(32)] + [P.sr_word(s=i) for i in range(32)] + [P.sr_word(r=i) for i in range(32)]; en = [sum(not w >> b + e & 1 for b in P.BUS.values() for e in (4, 5)) for w in ws]
    ok('shift-register words: 96 distinct, exactly one mux enabled, all off when idle', len(set(ws)) == 96 and set(en) == {1} and sum(not P.IDLE >> b + e & 1 for b in P.BUS.values() for e in (4, 5)) == 0)
def test_host():
    """The heartbeat to Pico S must stop when nobody is in charge."""
    RUN = '{"cmd":"status","id":-1,"run":1}'
    def last(h, hw, ms, line=None):
        t0 = hw.t; n = len(hw.beats)
        while hw.t < t0 + ms: h.frame(line); line = None
        return hw.beats[-1] - t0 if len(hw.beats) > n else -1
    hw = Sim(1); h = Host(hw); hw.beats = []; ok('no heartbeat before Klipper has said it is ready, whoever else asks for status', last(h, hw, 3000, '{"cmd":"status","id":-1}') == -1 and not hw.beats)
    last(h, hw, 1000, RUN); x = last(h, hw, 9000, RUN); ok(f'host silent: last beat after {x:.0f} ms, Pico S trips 0.5 s later', 4900 <= x <= 5050 and h.app.iron.set == 0)
    last(h, hw, 500, RUN); x = last(h, hw, 3000, '{"cmd":"halt","id":-1}'); ok(f'Klipper shutdown (halt): last beat after {max(x, 0):.0f} ms, iron off', x <= 20 and h.app.iron.set == 0 and h.app.want == 0)
    x = last(h, hw, 1000, RUN); ok('beats again when Klipper is ready again', x > 900)
    hw = Sim(2); h = Host(hw); h.ask(cmd='status', run=1); h.app.frame('{"cmd":"joint","id":9,"j":"X","post":1}'); n = 0
    while h.app.jt is not None and n < 3000:
        n += 1; h.app.frame()
        if h.app.jt is not None and h.app.jt.st == 'DOWN' and not hw.tip_dn: hw.tip(True); t0 = hw.t
    while hw.t < t0 + 9000: h.app.frame()
    ok(f'host dies with the iron down: heater off (stuck_down), last beat {hw.beats[-1] - t0:.0f} ms after contact', h.app.iron.fault == 'stuck_down' and hw.beats[-1] - t0 < 5600)
    def bridge(pump, limit=60000, **q):
        hw = Sim(1); h = Host(hw); h.ask(cmd='status', run=1); h.ask(cmd='shorts', groups=GROUPS); hw.load = .1; h.ask(cmd='power', on=1, v=[4], gnd=[2]); hw.log = []
        r = h.ask(**dict(dict(cmd='flash', tx=3, rx=5, boot=7), **q)); t0 = hw.t; hw.pump = lambda: pump(hw.t - t0)
        while h.app.bridge and hw.t < t0 + limit: h.frame()
        return h, hw, r, hw.t - t0
    h, hw, r, t = bridge(lambda ms: (0, 0)); on = [x for x in hw.log if x[1] == 'on']; low = [x for x in hw.log if x[1] == 'mux']
    ok('flash with BOOT: the strap post is low when power comes back, then released', low[0][2:] == (3, 5, 7) and low[0][0] < on[0][0] < low[1][0] and low[1][2:] == (3, 5, None))
    ok(f'bridge without a host ends after {t/1000:.1f} s, then power is cycled so the new program starts', 7900 < t < 8500 and len(on) == 2 and hw.pwr)
    h, hw, r, t = bridge(lambda ms: (0, 0), boot=None); low = [x for x in hw.log if x[1] == 'mux']; on = [x for x in hw.log if x[1] == 'on']
    ok('flash without BOOT: the product RX post is low for 150 ms after power comes back, then it carries data', low[0][2:] == (None, 5, 3) and low[0][0] < on[0][0] and low[1][0] - on[0][0] >= 150 and low[1][2:] == (3, 5, None))
    h, hw, r, t = bridge(lambda ms: (9, 9) if ms < 10000 or 15000 < ms < 20000 else (0, 0)); ok(f'a 5 s wait of the flash tool does not end the bridge; it ends {t/1000 - 20:.1f} s after the last byte', 26900 < t < 27500)
    h, hw, r, t = bridge(lambda ms: (9 if ms < 2000 else 0, 9)); n = hw.beats[-1] - 0; t1 = hw.t
    while hw.t < t1 + 9000: h.frame()
    ok(f'host dies while the product keeps talking: bridge ends after {t/1000:.0f} s, heartbeat {(hw.beats[-1] - t1)/1000:.1f} s later', 16500 < t < 17500 and hw.beats[-1] - t1 < 3100)

class Plant:
    """The wiring around Pico S after bom/safety_chain.md: contacts, relays and supplies, with faults. Not Pico code."""
    def __init__(s, **k):
        s.t = 0; s.s = Safety(0); s.k = (False,) * 3; s.s04 = False; s.don = 0.0; s.fan = 0.0; s.estop = False; s.door = [False, False]; s.btn = False; s.klipper = True; s.heatreq = True; s.sleeve = 25.0; s.log = []
        s.weld = set(k.get('weld', ())); s.cut = set(k.get('cut', ())); s.bridge_nc = k.get('bridge_nc', ()); s.airflow = True; s.smoke = False; s.mosfet = False
    def inputs(s):
        loop = not s.estop and not s.smoke and all(not d or n in s.bridge_nc for n, d in enumerate(s.door))        # items 1 to 6
        coil = loop and (s.k[0] or 'k1' in s.weld) and (s.btn or s.s04); s.s04 = coil or 's04' in s.weld
        s01 = coil or 's01' in s.weld; s.don = min(1.0, s.don + .005) if s01 else max(0.0, s.don - .001); s.fan = min(1.0, s.fan + .001) if s01 else max(0.0, s.fan - .0005)      # 1 s up, 2 s hold-up (assumed)
        dc = s.don > .5; air = s.s04 and s.fan > .7 and s.airflow; hot = dc and ((s.k[2] and air) or 'k3' in s.weld); pulse = s.t % 20 < 10
        on = hot and (s.mosfet or (s.heatreq and s.klipper and pulse)); s.sleeve += .015 if on else -.0004 * (s.sleeve - 25) / 10
        i = dict(loop=loop, donor=dc, bed=dc and (s.k[1] or 'k2' in s.weld), hot=hot, iron=on, air=air, iron_gap=hot and s.t % 20 == 0 and not s.mosfet, beat=s.klipper and s.t % 20 == 0,
                 tip_down=False, door1=s.door[0], door2=s.door[1], start=s.btn, sleeve=min(s.sleeve, 390.0), hotend=25.0)
        for c in s.cut: i[c] = None if c in ('sleeve', 'hotend') else False
        return i
    def run(s, ms, stop=None):
        t0 = s.t
        while s.t < t0 + ms:
            i = s.inputs(); s.k = s.s.step(s.t, i); s.t += 5; e = (s.s.st, tuple(s.s.why))
            if not s.log or s.log[-1][1:] != e: s.log.append((s.t, *e))
            if stop and s.s.st == stop: break
        return s
    def start(s, hold=1000, ms=20000): s.btn = False; s.run(100); s.btn = True; s.run(hold); s.btn = False; return s.run(ms - hold, 'ARMED' if ms > hold else None)

def test_safety():
    G = dict(tip_down=False, loop=True, door1=False, door2=False, donor=True, bed=True, hot=True, iron=False, iron_gap=True, air=True, beat=True, sleeve=390.0, hotend=25.0, start=False)
    DEAD = dict(donor=False, bed=False, hot=False, air=False)
    def go(s, t, ms, **k):
        """Run ms; k overrides inputs (callables get elapsed ms). Returns time of trip or None."""
        t0 = t[0]; tr = None
        while t[0] - t0 < ms:
            was = s.st; i = dict(G, **{a: (b(t[0] - t0) if callable(b) else b) for a, b in k.items()}); s.step(t[0], i)
            if s.st == 'TRIPPED' and was != 'TRIPPED' and tr is None: tr = t[0] - t0
            t[0] += 5
        return tr
    def armed():
        s = Safety(0); t = [0]; go(s, t, 100, **DEAD); go(s, t, 100, start=True, **DEAD); go(s, t, 3000, bed=lambda ms: s.st == 'ARMED', hot=lambda ms: s.st == 'ARMED'); assert s.st == 'ARMED', (s.st, s.why, s.wait); return s, t
    def att(btn, ms):
        s, t = armed(); s.attend = 900000; s.att = t[0]; w = []
        def b(e): 
            if s.warn(t[0]) and not w: w.append(e)
            return btn(e)
        live = lambda e: s.st == 'ARMED'                    # rails and donor die with the relays, as in the real wiring
        return go(s, t, ms, start=b, donor=live, bed=live, hot=live, air=live), w, s
    x, w, s = att(lambda e: False, 1000000); ok(f'commissioning: nobody presses, heat off after {x/60000:.1f} min, buzzer from {w[0]/60000:.1f} min', 899000 < x < 901000 and 779000 < w[0] < 781000 and s.why == ['nobody_there'])
    x, w, s = att(lambda e: 600000 < e < 600500, 1400000); ok('commissioning: one fresh press at 10 min keeps it on', x is None)
    x, w, s = att(lambda e: True, 1000000); ok('commissioning: a taped button does not count', x is not None and x < 901000)
    x, w, s = att(lambda e: 600000 < e < 600030, 1000000); ok('commissioning: a 30 ms contact bounce does not count', x is not None)
    s = Safety(0); ok('powers up with all three relays open', s.step(0, dict(G, **DEAD)) == (False,) * 3)
    s, t = armed(); ok('arms after the button and 2 s of good inputs with both rails dead', s.out() == (True,) * 3)
    chop = lambda ms: ms % 20 < 13
    ok('normal chopped heating and a 5 s joint do not trip', go(s, t, 5000, iron=chop, iron_gap=lambda ms: ms % 20 == 0, tip_down=True) is None)
    ok('rails that stay live all the time do not trip: only the iron output is timed', go(s, t, 60000) is None)
    def case(name, lo, hi, why, **k):
        s, t = armed(); x = go(s, t, 12000, **k); ok(f'{name}: trips after {x} ms ({why})', x is not None and lo <= x <= hi and why in s.why and s.out() == (False,) * 3); return s, t
    case('tip down', 6000, 6010, 'tip_down', tip_down=True); case('iron on without a gap', 2000, 2010, 'iron_stuck_on', iron=True, iron_gap=False)
    case('sleeve 431 C', 0, 5, 'sleeve_hot', sleeve=431); case('hotend 301 C', 0, 5, 'hotend_hot', hotend=301); case('NaN reading', 0, 5, 'sleeve_hot', sleeve=float('nan'))
    case('sleeve thermocouple open', 1500, 1510, 'sleeve_sensor', sleeve=None); case('hotend thermocouple open', 1500, 1510, 'hotend_sensor', hotend=None); case('heartbeat lost', 500, 510, 'heartbeat', beat=False)
    case('no airflow', 1000, 1010, 'airflow', air=False); case('door 1', 20, 25, 'door1', door1=True, loop=False); case('door 2', 20, 25, 'door2', door2=True, loop=False); case('E-stop', 20, 25, 'loop_open', loop=False)
    case('donor 24 V lost', 20, 25, 'donor_24v_lost', donor=False); case('bed rail dead (fuse, K2 or sense wire)', 1500, 1510, 'bed_rail_dead', bed=False); case('hotend rail dead', 1500, 1510, 'hot_rail_dead', hot=False)
    case('iron gets hot but its output never reads live', 5000, 8000, 'iron_sense', sleeve=lambda ms: 25 + ms / 100)
    s, t = armed(); go(s, t, 50, door1=True, loop=False); go(s, t, 60000, **DEAD); ok('stays latched for a minute after the fault clears', s.st == 'TRIPPED' and 'door1' in s.why)
    go(s, t, 200, start=True, **DEAD); ok('button restarts, K1 first', s.out() == (True, False, False))
    s, t = armed(); go(s, t, 50, loop=False, start=True); go(s, t, 5000, start=True, **DEAD); ok('jammed button does not restart', s.st == 'TRIPPED')
    s = Safety(0); go(s, [0], 5000, start=True, **DEAD); ok('button taped down at power-up does not start', s.st == 'TRIPPED')
    s, t = armed(); go(s, t, 50, loop=False); go(s, t, 500, start=True, loop=False, door1=True, **DEAD); ok('no start with a door open', s.st == 'TRIPPED' and 'door1' in s.wait)
    s, t = armed(); go(s, t, 50, loop=False); go(s, t, 60, **DEAD); go(s, t, 200, start=True); ok('no start while donor 24 V is still up', s.st == 'TRIPPED' and 'donor_live' in s.wait)
    s = Safety(0); t = [0]; go(s, t, 100, **DEAD); go(s, t, 100, start=True, **DEAD); x = go(s, t, 9000, **DEAD); ok(f'donor 24 V never comes: gives up after {x} ms', 4800 < x < 5100 and 'no_donor_24v' in s.why)
    s = Safety(0); t = [0]; go(s, t, 100, **DEAD); go(s, t, 100, start=True, **DEAD); x = go(s, t, 130000, bed=False, hot=False, air=False); ok(f'start without airflow gives up after {x/1000:.0f} s, K2 and K3 never close', 119000 < x < 120500 and s.why[0] == 'airflow')
    s = Safety(0); t = [0]; go(s, t, 100, **DEAD); go(s, t, 100, start=True, **DEAD); go(s, t, 60000, bed=False, hot=False, beat=False); a = s.out(); go(s, t, 2500, bed=False, hot=False); ok('waits up to 2 min for Klipper with heat off, arms 2 s after its heartbeat', a == (True, False, False) and s.st == 'ARMED')
    # ---- the whole chain with relays, contactor and supplies
    p = Plant().start(); ok(f'chain: S03 for 1 s -> S01 seals, armed after {p.log[-1][0]/1000:.1f} s', p.s.st == 'ARMED'); p.run(60000); ok('chain: runs a minute with chopped heating', p.s.st == 'ARMED' and p.k == (True,) * 3)
    p.estop = True; p.run(100); a = p.k; p.estop = False; p.run(8000); ok('chain: E-stop opens all; released, it stays off and no lock is set', a == (False,) * 3 and not p.s04 and p.don == 0 and p.s.lock == []); ok('chain: restart works after an ordinary stop', p.start().s.st == 'ARMED')
    p.door[1] = True; p.run(3000); p.door[1] = False; p.run(5000); ok('chain: door 2 is named, no false lock', 'door2' in p.s.why + [w for _, _, l in p.log for w in l] and p.s.lock == [])
    ok('chain: button released after 30 ms does nothing', Plant().start(hold=30).s.st == 'TRIPPED')
    for w, lock in (('s01', 'contactor_stuck'), ('k1', 'contactor_stuck')):
        p = Plant(); p.start(); p.weld.add(w); p.klipper = False; p.run(12000); ok(f'chain: {w} welded -> {lock}, heat off, start refused', p.s.lock == [lock] and p.k == (False,) * 3 and p.start().s.st == 'TRIPPED')
    for w in ('k2', 'k3'):
        p = Plant(weld=[w]).start(); ok(f'chain: {w} bridged before the start -> {w}_welded, start refused', p.s.st == 'TRIPPED' and f'{w}_welded' in p.s.lock and p.start().s.st == 'TRIPPED' and p.sleeve < 90)
    p = Plant(weld=['s04']); p.start(); p.klipper = False; p.run(12000); p.klipper = True; p.run(20000); ok('chain: welded S04 does not restart the machine when a fault clears (S itself cannot see this weld)', p.s.st == 'TRIPPED' and p.don == 0 and not p.s.lock)
    p = Plant(bridge_nc=[0]); p.door[0] = True; p.start(); ok('chain: NC contact of an open door bridged -> door1_bypassed, start refused', p.s.st == 'TRIPPED' and p.s.lock == ['door1_bypassed']); p.door[0] = False; ok('chain: ... and it stays locked when the door closes', p.start().s.st == 'TRIPPED')
    p = Plant().start(); p.mosfet = True; t0 = p.t; p.run(6000); ok('chain: shorted iron MOSFET -> iron_stuck_on, sleeve stays cool', 'iron_stuck_on' in p.s.why and p.sleeve < 60)
    p = Plant().start(); p.klipper = False; t0 = p.t; p.run(3000, 'TRIPPED'); ok(f'chain: heartbeat stops -> all relays open after {p.t - t0} ms', p.k == (False,) * 3 and p.t - t0 < 600)
    for c, why in (('bed', 'bed_rail_dead'), ('hot', 'hot_rail_dead'), ('iron', 'iron_sense'), ('donor', 'no_donor_24v'), ('air', 'airflow'), ('loop', '')):
        p = Plant(cut=[c]); p.start(ms=130000); p.run(60000); ok(f'chain: sense wire "{c}" broken -> ' + (why or 'start refused'), p.s.st == 'TRIPPED' and (why in p.s.why if why else 'loop_open' in p.s.wait or p.s.why == ['power_on']))
    ok('J gives up at 425 C, below the 430 C trip of S', C.T_MAX < 430)
    r = random.Random(2); bad = 0; latch = 0
    for _ in range(300):                                                       # fuzz: heat relays may be closed only in ARMED, and only the button leaves TRIPPED
        s, t = armed(); prev = s.st
        for _ in range(400):
            i = dict(G, tip_down=r.random() < .1, iron=r.random() < .3, iron_gap=r.random() < .5, beat=r.random() < .7, door1=r.random() < .01, loop=r.random() < .99, air=r.random() < .9, donor=r.random() < .7, bed=r.random() < .5, hot=r.random() < .5,
                     sleeve=r.choice((390.0, None, 420.0, 431.0 if r.random() < .02 else 380.0)), start=r.random() < .05)
            a, b, c = s.step(t[0], i); t[0] += r.choice((2, 10, 40)); h = b or c; bad += h and s.st != 'ARMED' or (h and not a) or (h and (i['sleeve'] or 0) > 430)
            latch += prev == 'TRIPPED' and s.st != 'TRIPPED' and not i['start']; prev = s.st
    ok('120k random steps: heat relays only when armed and never with a hot sleeve; only the button leaves TRIPPED', bad == 0 and latch == 0)

def pct(k, n): a, b = wilson(k, n); return f'{100*k/n:6.2f}% [{100*a:5.1f}-{100*b:5.1f}]'
def main():
    import multiprocessing as mp
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 2000        # 0 = unit tests only
    t0 = time.time(); print('UNIT TESTS')
    for f in (test_iron, test_joint, test_meter, test_power, test_host, test_safety): f()
    print(f'{sum(b for _, b in T)}/{len(T)} passed\n')
    if not n: return sum(not b for _, b in T)
    jobs = [('good', k, 'pad') for k in (0, 1, 2, 4)] + [('good', 0, 'small'), ('good', 0, 'big'), ('good', 0, 'hole'), ('insulated', 0, 'hole'), ('cold', 0, 'hole')] + [('unwetted', k, 'pad') for k in (0, 1, 2, 4)] + [('insulated', k, 'pad') for k in (0, 2)] + \
           [('bridged', k, 'pad') for k in (0, 1)] + [('cold', k, 'pad') for k in (0, 1, 2, 4)]
    N = 8; args = [(f, k, c, n // N, 10**6 * (i + 1) + 10**5 * p, {}) for i, (f, k, c) in enumerate(jobs) for p in range(N)]
    more = [('good', 'leak 100 uA pk through the iron (24 V minus not earthed)', {'leak': 1e-4}), ('insulated', 'same leak', {'leak': 1e-4}),
            ('unwetted', 'job gives no CHK, or GND itself: part path cannot be read', {'nochk': True}), ('cold', 'job gives no CHK', {'nochk': True}),
            ('cold', 'joints weaker than assumed, median 0.4 N', {'set': {'cold_strength_N': (.4, .6)}}), ('cold', 'joints stronger than assumed, median 1.5 N', {'set': {'cold_strength_N': (1.5, .6)}}),
            ('cold', 'tug slips at 0.2 N (feeder not locked)', {'set': {'tug_N': (.2, .02)}}), ('unwetted', 'half of unwetted pads touch electrically', {'set': {'touch_p': .5}}),
            ('good', 'servo spikes in 3 % of tugs', {'set': {'servo_spike_p': .03}}), ('good', 'enamel twice as slow, median 1.2 s', {'set': {'enamel_median_s': {'pad': 1.2, 'small': 1.2, 'big': 1.8}}}),
            ('cold', 'idler spring too soft, slips at 0.6 N', {'set': {'tug_N': (.6, .05)}})]
    args += [(f, 0, 'pad', n // N, 9 * 10**7 + i * 10**6 + p * 10**4, dict(kw, row=i + 1)) for i, (f, t, kw) in enumerate(more) for p in range(N)]; R = {}
    with mp.Pool(int(sys.argv[2]) if len(sys.argv) > 2 else None) as pool:
        for a, o, w, q in pool.imap_unordered(batch, args):
            key = a[:3] + (a[5].get('row', 0),); r = R.setdefault(key, [{'fail': 0, 'unsure': 0, 'pass': 0}, {}, 0]); r[2] += q
            for x in o: r[0][x] += o[x]
            for x in w: r[1][x] = r[1].get(x, 0) + w[x]
        CM = list(pool.imap(common_batch, [(m, max(200, n // 2), 8 * 10**7 + i * 10**5) for i, m in enumerate(('naive', 'auto', 'flagged', 'learned'))]))
    print('RANDOM TRIALS. Rates come from the assumed model below, not from soldered joints. Electrical checks only: no camera, no load cell, no firmware test.')
    print('FAIL = sent to the retry ladder; UNSURE = sent to the firmware test; PASS = shipped on. Brackets: 95 % sampling interval only (model error is larger).')
    print(f"{'joint':10s}{'class':6s}{'parts already on net':>21s}{'n':>6s}   {'FAIL':24s}{'UNSURE':24s}{'PASS':24s}main reasons"); 
    for f, k, c in jobs:
        o, w, q = R[(f, k, c, 0)]; m = sum(o.values()); top = ', '.join(f'{a or "pass"} {b*100/m:.1f}%' for a, b in sorted(w.items(), key=lambda x: -x[1]) if a)[:110]
        print(f'{f:10s}{c:6s}{k:21d}{m:6d}   {pct(o["fail"], m):24s}{pct(o["unsure"], m):24s}{pct(o["pass"], m):24s}{top}' + (f'  ({q} draws dropped: not truly good)' if q else ''))
    print('For "good" FAIL is the false-reject rate. For the others PASS is the escape rate.')
    print('\nWHAT IF (first part on the net, class pad)')
    for i, (f, t, kw) in enumerate(more):
        o, w, q = R[(f, 0, 'pad', i + 1)]; m = sum(o.values()); print(f'{f:10s}{t:62s}FAIL {pct(o["fail"], m):24s}UNSURE {pct(o["unsure"], m):24s}PASS {pct(o["pass"], m)}')
    print('\nCOMMONED PADS (second GND pad of one module): enamel still whole when the iron lifts. Nothing electrical can see this afterwards.')
    for m, bad, au, t, nn in CM:
        print({'naive': 'trusting breakthrough (no early-path rule)', 'auto': 'not flagged, early path detected by itself ', 'flagged': 'flagged by the compiler, default dwell      ', 'learned': 'flagged, dwell learned from 30 real joints  '}[m], pct(bad, nn), f' mean contact {t/1000:.2f} s, auto-detected {au*100/nn:.1f}%')
    print('\nASSUMPTIONS'); [print(f'  {k} = {v}') for k, v in ASSUME.items()]
    print('  tug: 0.8 to 1.0 N (idler spring) reached at the joint, 300 ms half sine; "cold" joints are electrically perfect until the tug opens them, so their detection rate is mostly these strength numbers')
    print('  bridges are 5 mohm to 1 ohm; some go to a pad that has no wire (yet) and cannot be seen by the matrix')
    print('  each fault class is simulated alone; no wrong part, damaged part, or operator error')
    print(f'\n{time.time()-t0:.0f} s'); return sum(not b for _, b in T)
if __name__ == '__main__': sys.exit(1 if main() else 0)
