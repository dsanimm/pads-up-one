"""Joint controller logic (Pico J). Pure Python, runs on CPython and MicroPython. No hardware imports.
Meter jobs are generators: they yield an operation, the caller performs it and sends the result back.
  ('mux',f,s,r)      connect posts to the Force, Sense, Return buses (None = open)
  ('drive',mode)     OFF (hi-Z) | Z0 (0 V) | LV (0.2 V, silicon stays off) | LO (0.1 mA) | HI (1 mA)
  ('wait',ms)
  ('adc',ch)      -> volts; ch = 'I' (across the 1k sense), 'S' sense bus, 'D' drive node, 'TIP' iron sleeve
  ('cap',n,us,drive) -> n raw 16-bit samples of the sense bus, us apart; drive is applied at the first sample
All numbers marked EST need a bench test."""
import math

# ---- circuit constants (see circuit.md) ----
R_SENSE = 1000.0       # 0.1 %, in series with Force
R_TIP = 1000.0         # tip sleeve to 0 V, permanent
R_MUX = 70.0           # CD74HC4067 at 5 V, typical
R_LV = 72.0            # source resistance of the 0.2 V drive
ADC16 = 3.3 / 65535    # Pico read_u16 to volts
TC_UV_K = 22.0         # EST T12 thermocouple slope; calibrate on the coupon
HEATER_W = 72.0        # 24 V, 8 ohm

# ---- heater timing ----
FRAME_MS = 20          # one mains cycle at 50 Hz; at 60 Hz set 50 (three cycles) or accept less leakage rejection
MAX_ON_MS = 13         # longest heater pulse in a frame
MIN_GAP_MS = 3         # heater off at least this long between pulses
MAX_STREAK_MS = 1000   # hard promise: a gap at least once a second

# ---- joint timing, ms (EST; min/wet from the heat model in ../sim/heat.csv) ----
#        feed mm (one figure per step), wet after breakthrough, shortest and longest contact, dwell when breakthrough means nothing, freeze
CLASSES = {
    'post':  dict(feed=(3.0,), wet=0,    min=2500, max=2500, blind=2500, freeze=1500),
    'pad':   dict(feed=(2.5,), wet=400,  min=800,  max=3500, blind=2000, freeze=1500),
    'small': dict(feed=(1.5,), wet=350,  min=800,  max=2200, blind=1600, freeze=2200),
    'big':   dict(feed=(4.0,), wet=1000, min=2200, max=4500, blind=3200, freeze=1500),
    # plated through-hole: 3 mm makes the first bridge to pad and wire; 6 mm more fill the hole once the wire is bare. 'after' = from asking for
    # the second step to lifting: 300 host and queue + 1060 to push 6 mm at 6 mm/s + 740 to flow. 'last' = the latest moment to start it,
    # so that the iron is told to lift at 4500 at the very latest
    'hole':  dict(feed=(3.0, 6.0), wet=400, min=2500, max=4500, blind=3700, freeze=2500, after=2100, last=2380, cap=4500),
}
T_JOINT = 390; T_WIN = 10; T_STANDBY = 200; T_MAX = 425
HOLD_MS = 100          # breakthrough must stay closed this long
EARLY_MS = 150         # enamel cannot fail this fast: a path here means the pad is already joined
LOST_MS = 60           # path lost this long during wetting: start again
CONTACT_CAP_MS = 5000  # safety board trips at 6000
R_CLOSED = 500.0       # above the worst mux (160 ohm); a pinhole or char film reads higher

# ---- verdict limits, volts ----
I_OPEN = 8e-6
STEP_PASS = 0.004; STEP_FAIL = 0.0015
TAU_MS = 12000.0       # EST how fast a freshly soldered part cools
SHORT_OHM = 10.0; LEAKY_OHM = 200.0; SAME_NET_OHM = 15.0
GLITCH_V = 0.005


class HeatGate:
    """Last stage before the FET. Whatever is asked, no pulse beats MAX_ON_MS and every pulse is followed by a gap."""
    def __init__(s): s.end = -10**9
    def pulse(s, now, ms):
        if now - s.end < MIN_GAP_MS or ms <= 0: return 0
        ms = min(int(ms), MAX_ON_MS); s.end = now + ms
        return ms


class IronLoop:
    """T12: thermocouple in series with the heater, so volts are only valid in a gap. PI plus feed-forward, whole-ms pulses."""
    KP = 1.6; KI = 0.25; HOLD_W_K = 0.045            # W/K, W/(K s), hold power slope: EST
    def __init__(s, now=0, amb=40.0, uv_k=TC_UV_K):
        s.amb = amb; s.uv_k = uv_k; s.set = 0; s.t = amb; s.i = 0.0; s.carry = 0.0; s.gate = HeatGate()
        s.fault = None; s.last = now; s.ref_t = None; s.ref_ms = now; s.energy = 0.0; s.bad = 0
    def temp(s, volts): return s.amb + volts * 1e6 / s.uv_k
    def trip(s, why):
        if not s.fault: s.fault = why
        s.set = 0
    def step(s, now, volts):
        """Call once a frame with a gap reading (None = read failed). Returns ms of heat to apply now."""
        dt = min(200, max(1, now - s.last)) / 1000; s.last = now
        if volts is None or volts > 0.05 or volts < -0.005:           # open cartridge is pulled to the rail
            s.bad += 1
            if s.bad >= 5: s.trip('tc_open')
            return 0
        s.bad = 0; t = s.temp(volts); s.t += 0.5 * (t - s.t)
        if s.t > T_MAX: s.trip('over_temp')
        if s.fault or s.set <= 0: s.i = 0.0; s.ref_t = None; return 0
        e = s.set - s.t; want = s.HOLD_W_K * (s.set - s.amb) + s.KP * e + s.i
        cap = HEATER_W * MAX_ON_MS / FRAME_MS
        if 0 < want < cap: s.i += s.KI * e * dt
        want = min(cap, max(0.0, want))
        if want >= cap and e > 60:                                    # flat out must heat: catches a sleeve off or a dead heater
            if s.ref_t is None: s.ref_t = s.t; s.ref_ms = now
            elif now - s.ref_ms > 6000:
                if s.t - s.ref_t < 20: s.trip('no_heating')
                s.ref_t = s.t; s.ref_ms = now
        else: s.ref_t = None
        ms = want / HEATER_W * FRAME_MS + s.carry; n = s.gate.pulse(now, ms)
        s.carry = min(1.0, max(0.0, ms - n)); s.energy += n * HEATER_W / 1000
        return n


class Learner:
    """Breakthrough times and heat per joint class, from joints whose signal was real."""
    def __init__(s): s.d = {}
    def add(s, cls, t, e):
        q = s.d.setdefault(cls, []); q.append((t, e))
        if len(q) > 40: q.pop(0)
    def _st(s, cls, k):
        q = [x[k] for x in s.d.get(cls, ())]; n = len(q)
        if n < 8: return n, 0.0, 0.0
        m = sum(q) / n; return n, m, math.sqrt(sum((x - m) ** 2 for x in q) / (n - 1))
    def blind(s, cls):
        """Dwell for pads where breakthrough is meaningless. 'Mean plus 30 %' alone misses the slow tail, so also mean + 3 sigma."""
        c = CLASSES[cls]; n, m, sd = s._st(cls, 0)
        w = c.get('after', c['wet'])                                 # a second step of solder starts only when the wire is bare
        return c['blind'] if n < 8 else int(min(c['max'], max(c['blind'], 1.3 * m + w, m + 3 * sd + w)))
    def odd(s, cls, t, e):
        out = []
        for k, x, name in ((0, t, 'odd_time'), (1, e, 'odd_heat')):
            n, m, sd = s._st(cls, k)
            if n >= 12 and abs(x - m) > 4 * max(sd, 0.05 * m): out.append(name)
        return out


class ChopMeter:
    """Comb post to tip. Drive alternates LV / 0 V each frame; the difference cancels thermal volts, offsets and,
    because samples are one mains cycle apart, 50 Hz leakage through the iron."""
    def __init__(s, v_drive): s.vd = v_drive; s.prev = None; s.on = False; s.ohm = None
    def next_mode(s): return 'LV' if s.on else 'Z0'
    def feed(s, v_tip):
        """v_tip was sampled under the current phase. Returns True closed, False open, None no answer yet."""
        out = None
        if s.prev is not None:
            d = v_tip - s.prev if s.on else s.prev - v_tip
            s.ohm = 1e9 if d < 1e-3 else s.vd * R_TIP / d - R_TIP - R_SENSE - R_MUX
            out = s.ohm < R_CLOSED
        s.prev = v_tip; s.on = not s.on
        return out


class Joint:
    """PREHEAT -> DOWN -> BREAK -> WET -> LIFT -> FREEZE -> DONE. tick() returns an event for the host or None:
    'down' lower the iron, 'feed' push s.mm of solder, 'lift' raise the iron, 'done'.
    feed: mm per step. The first goes in at contact, the second after breakthrough (at a fixed time on blind joints)."""
    def __init__(s, now, cls, learner, commoned=False, t_set=T_JOINT, feed=None):
        s.c = CLASSES[cls]; s.cls = cls; s.lr = learner; s.blind = commoned or cls == 'post'; s.auto = False
        s.set = t_set; s.st = 'PREHEAT'; s.t0 = s.t_ok = None; s.ts = now; s.tc = s.lost = None; s.tw = 0
        s.ok = False; s.why = None; s.t_break = None; s.contact = 0; s.reopen = 0; s.e0 = s.heat = 0; s.tmin = 999; s.closed = False
        s.feed = list(s.c['feed'] if feed is None else feed); s.mm = 0; s.fed = 0.0; s.t2 = None; s.steps = 0
    def _go(s, st, now): s.st = st; s.ts = now
    def _lift(s, now, ok, why=None): s.ok = ok; s.why = why; s._go('LIFT', now); return 'lift'
    def _feed(s, now, second=False):
        s.mm = s.feed.pop(0) if s.feed else 0; s.fed += s.mm; s.steps += 1
        if second: s.t2 = now
        return 'feed'
    def tick(s, now, temp, tip_down, closed, energy, fault=None):
        el = now - s.ts
        if fault and s.st not in ('LIFT', 'FREEZE', 'DONE'): return s._lift(now, False, fault)
        if s.st == 'PREHEAT':
            if abs(temp - s.set) > T_WIN: s.t_ok = None
            elif s.t_ok is None: s.t_ok = now
            elif now - s.t_ok >= 300: s._go('DOWN', now); return 'down'
            if el > 45000: return s._lift(now, False, 'iron_not_ready')
        elif s.st == 'DOWN':
            if tip_down: s.t0 = now; s.e0 = energy; s._go('BREAK', now); return s._feed(now)
            if el > 3000: return s._lift(now, False, 'no_tip_contact')
        elif s.st in ('BREAK', 'WET'):
            dt = now - s.t0; s.tmin = min(s.tmin, temp)
            if closed is not None: s.closed = closed
            if not tip_down: return s._lift(now, False, 'tip_lost')
            if dt >= s.c.get('cap', CONTACT_CAP_MS): return s._lift(now, s.blind and s.closed, None if s.blind and s.closed else 'contact_cap')
            if s.blind:
                need = s.c['blind'] if s.cls == 'post' else s.lr.blind(s.cls)
                if s.feed and dt >= need - s.c['after']: return s._feed(now, True)
                if dt >= need: return s._lift(now, s.closed, None if s.closed else 'no_break')
            elif s.st == 'BREAK':
                if closed and s.tc is None: s.tc = now
                elif closed is False: s.tc = None
                if s.tc is not None and now - s.tc >= HOLD_MS:
                    if s.tc - s.t0 <= EARLY_MS: s.blind = s.auto = True
                    else: s.t_break = s.tc - s.t0; s.lost = None; s.tw = now; s.st = 'WET'
                    if s.feed and not s.blind: return s._feed(now, True)
                elif dt >= (s.c['last'] if s.feed else s.c['max']): return s._lift(now, False, 'no_break')
            else:
                if closed is False:
                    if s.lost is None: s.lost = now
                    elif now - s.lost >= LOST_MS: s.st = 'BREAK'; s.tc = None; s.reopen += 1
                elif closed: s.lost = None
                if s.st == 'WET' and now - s.tw >= s.c['wet'] and dt >= s.c['min'] and (s.t2 is None or now - s.t2 >= s.c['after']): return s._lift(now, True)
        elif s.st == 'LIFT':
            if not tip_down:
                if s.t0 is not None: s.contact = now - s.t0; s.heat = energy - s.e0
                s._go('FREEZE', now)
            elif el > 1000: s.ok = False; s.why = 'stuck_down'
        elif s.st == 'FREEZE' and el >= s.c['freeze']: s._go('DONE', now); return 'done'
        return None
    def result(s):
        r = {'ok': s.ok, 'why': s.why, 't_break': s.t_break, 'contact': s.contact, 'heat_j': round(s.heat, 1),
             'commoned': s.blind and s.cls != 'post', 'auto_commoned': s.auto, 'reopen': s.reopen, 't_min': round(s.tmin), 'fed': s.fed, 'flags': []}
        if s.ok and s.t_break is not None:
            r['flags'] = s.lr.odd(s.cls, s.t_break, s.heat); s.lr.add(s.cls, s.t_break, s.heat)
        return r


# ---- meter jobs ----
def g_pair(f, r, drive, wait=2):
    """Volts between two posts (both sensed after the muxes, so mux resistance drops out) and the current."""
    yield ('mux', f, f, r); yield ('drive', drive); yield ('wait', wait)
    a = yield ('adc', 'S'); i = (yield ('adc', 'I')) / R_SENSE
    yield ('mux', f, r, r); b = yield ('adc', 'S')
    return a - b, i

def g_stable(f, r, drive, tmax=1500):
    """Repeat until the reading stops moving: supply nets carry capacitors."""
    v, i = yield from g_pair(f, r, drive); w = 4; t = 0
    while t < tmax:
        yield ('wait', w); v2, i = yield from g_pair(f, r, drive, 0); t += w; w = min(200, w * 2)
        if abs(v2 - v) < 0.0004: return v2, i, True
        v = v2
    return v, i, False

def g_diode(f, r):
    v2, i2, s2 = yield from g_stable(f, r, 'HI'); v1, i1, s1 = yield from g_stable(f, r, 'LO')
    yield ('drive', 'Z0')
    return {'kind': classify(v1, i1, v2, i2), 'v1': v1, 'i1': i1, 'v2': v2, 'i2': i2, 'settled': s1 and s2}

def g_baseline(f, r):
    """Reading before the joint. Parts soldered a moment ago are still cooling (2 mV/K), so note the slope as well."""
    d = yield from g_diode(f, r); d['slope'] = 0.0
    if d['kind'] in ('diode', 'led'):
        yield ('wait', 1000); v, i, _ = yield from g_stable(f, r, 'LO'); yield ('drive', 'Z0'); d['slope'] = (v - d['v1']) / 1000; d['v1'] = v
    return d

def classify(v1, i1, v2, i2):
    """Two currents a decade apart separate a junction (45-300 mV rise) from a resistor (10x) and from nothing."""
    if i1 < I_OPEN or i2 < 10 * I_OPEN: return 'open' if i2 < 10 * I_OPEN else 'high'
    if v2 / i2 < SHORT_OHM: return 'short'
    if abs(v1 / i1 - v2 / i2) < 0.25 * v2 / i2: return 'res'
    if 0.040 < v2 - v1 < 0.300: return 'diode' if 0.25 < v1 < 0.95 else ('led' if 1.3 < v1 < 3.0 else 'odd')
    return 'odd'

def g_cap(post, chk):
    """Capacitance between post and chk['to'] in uF. None: a direct short."""
    rs = R_SENSE + R_LV + 2 * R_MUX; tau = chk['uf'] * rs                       # us
    yield ('mux', post, post, chk['to']); yield ('drive', 'Z0'); yield ('wait', int(tau / 25) + 5)
    n = 200; us = max(50, int(tau / 100)); q = yield ('cap', n, us, 'LV'); yield ('wait', int(tau / 25) + 5)
    vf = yield ('adc', 'S'); yield ('drive', 'Z0')
    a = sum(q[5:25]) / 20 * ADC16; b = sum(q[90:110]) / 20 * ADC16
    if vf < 0.1: return None
    return 0.0 if a > 0.85 * vf else 85 * us / math.log((vf - a) / max(1e-4, vf - b)) / rs

def g_capbase(post, chk):
    """Before the joint: what is already on the net, for example the output capacitor of a module."""
    if chk['uf'] < 1: return None
    u = yield from g_cap(post, chk)
    return None if u is None else {'kind': 'cap', 'uf': u}

def g_verify(post, chk, base=None, cool_ms=0):
    """Part-side check with the iron up. chk: {'k':'d','gnd':g,'n':parts already on the net} pin against GND; {'k':'led','a':p,'c':p};
    {'k':'r','to':p,'ohm':x,'tol':.1}; {'k':'c','to':p,'uf':x}; {'k':'none'}.
    base = g_baseline before soldering, plus 'age' ms: with other parts already on the net only the change proves this joint.
    With two or more parts there a small step proves nothing either way, so the answer is 'unsure', not 'fail'."""
    k = chk.get('k', 'none')
    if k == 'none': return {'v': 'untested'}
    if cool_ms: yield ('wait', cool_ms)
    if k in ('d', 'led'):
        f, r = (chk['gnd'], post) if k == 'd' else (chk['a'], chk['c'])
        d = yield from g_diode(f, r); want = 'diode' if k == 'd' else 'led'
        out = {'kind': d['kind'], 'v1': round(d['v1'], 5), 'v2': round(d['v2'], 5), 'i2': d['i2']}
        if k == 'led' and d['kind'] in ('high', 'odd') and 1.3 < d['v1'] < 3.1: d['kind'] = 'led'      # blue/white LED: 3.3 V cannot reach 1 mA
        if d['kind'] != want: out['v'] = 'fail'; out['why'] = 'part_' + d['kind']; return out
        if base and base.get('kind') == want:
            was = base['v1'] + base.get('slope', 0) * TAU_MS * (1 - math.exp(-base.get('age', 0) / TAU_MS))
            out['step'] = st = round(was - d['v1'], 5)
            out['v'] = 'pass' if st > STEP_PASS else ('fail' if st < STEP_FAIL and chk.get('n', 2) < 2 else 'unsure')
            if out['v'] == 'fail': out['why'] = 'part_open'
        elif not d['settled'] or chk.get('n', 0) > 0: out['v'] = 'unsure'       # shared net without a 'before' reading
        else: out['v'] = 'pass'
        return out
    if k == 'r':
        v, i, _ = yield from g_stable(post, chk['to'], 'LV'); yield ('drive', 'Z0')
        ohm = 1e9 if i < 2e-7 else v / i; tol = chk.get('tol', 0.1); ok = abs(ohm - chk['ohm']) <= tol * chk['ohm'] + 3
        return {'v': 'pass' if ok else 'fail', 'ohm': round(ohm, 1), 'why': None if ok else 'part_value'}
    if k == 'c':
        if chk['uf'] < 1: return {'v': 'untested', 'why': 'small_c'}
        uf = yield from g_cap(post, chk)
        if uf is None: return {'v': 'fail', 'why': 'part_short'}
        was = base['uf'] if base and base.get('kind') == 'cap' else None
        if was is None: return {'v': 'unsure', 'uf': round(uf, 2), 'why': 'no_reading_before'}
        if was > 5 * chk['uf']: return {'v': 'unsure', 'uf': round(uf, 2), 'was': round(was, 2)}     # one more small capacitor does not show
        uf -= was                                                                  # only the increase proves this joint
        if uf < 0.1 * chk['uf']: return {'v': 'fail', 'why': 'part_open', 'uf': round(max(0.0, uf), 2), 'was': round(was, 2)}
        ok = chk.get('lo', 0.4) * chk['uf'] <= uf <= chk.get('hi', 1.8) * chk['uf']
        return {'v': 'pass' if ok else 'fail', 'uf': round(uf, 2), 'why': None if ok else 'part_value'}
    return {'v': 'untested', 'why': 'unknown_check'}


class Glitch:
    """Looks for steps and dropouts in the tug recording. 8-sample means see 5 mV; two raw samples in a row see 40 mV."""
    def __init__(s): s.n = 0; s.acc = 0.0; s.base = None; s.first = []; s.hits = 0; s.peak = 0.0; s.fast = 0; s.last = []; s.inhit = False
    def feed(s, v):
        s.n += 1; s.acc += v
        if s.base is not None:
            if abs(v - s.base) > 0.040:
                s.fast += 1
                if s.fast == 2 and not s.inhit: s.hits += 1; s.inhit = True
            else: s.fast = 0
        if s.n % 8: return
        m = s.acc / 8; s.acc = 0.0
        if len(s.first) < 16:
            s.first.append(m)
            if len(s.first) == 16: s.base = sum(s.first) / 16
            return
        d = m - s.base; s.peak = max(s.peak, abs(d)); s.last.append(m)
        if len(s.last) > 32: s.last.pop(0)
        if abs(d) > GLITCH_V:
            if not s.inhit: s.hits += 1; s.inhit = True
        else: s.inhit = False; s.base += d / 64                       # follows slow cooling, not steps
    def result(s):
        end = sum(s.last) / len(s.last) - s.base if s.last else 0.0
        return {'hits': s.hits, 'peak_mv': round(s.peak * 1000, 1), 'end_mv': round(end * 1000, 1)}

def g_tug(post, chk, ms=800, us=100):
    """Record the part path at 1 mA while the host moves the needle. Yields ('event','tug_go') when the recorder is armed."""
    k = chk.get('k', 'none')
    if k == 'none' or k == 'c': return {'v': 'untested'}
    f, r = (chk['gnd'], post) if k == 'd' else ((chk['a'], chk['c']) if k == 'led' else (post, chk['to']))
    v, i, _ = yield from g_stable(f, r, 'HI')
    if i < 10 * I_OPEN: yield ('drive', 'Z0'); return {'v': 'fail', 'why': 'part_open'}
    yield ('mux', f, f, r); yield ('drive', 'HI'); yield ('wait', 5); g = Glitch(); n = 1000; todo = max(1, ms * 1000 // (n * us)); rec = []
    q = yield ('cap', 256, us, None); rec.append(q); yield ('event', 'tug_go')
    for _ in range(todo): q = yield ('cap', n, us, None); rec.append(q)
    yield ('drive', 'Z0')
    for q in rec:
        for x in q: g.feed(x * ADC16)
        yield ('wait', 0)
    out = g.result(); bad = out['hits'] > 0; out['v'] = 'fail' if bad else 'pass'; out['why'] = 'tug_glitch' if bad else None
    return out

def g_shorts(groups, expect=(), live=False):
    """groups: lists of posts that belong together. Every other pair must be open at 0.2 V. expect: [a,b,ohm] wanted low values.
    live: first read every post against itself. The loop then closes inside the switches, so a dead drive, switch or shift chain
    cannot pass for 'everything open'. It does not prove that the post strip is plugged in."""
    where = {}; bad = []; n = 0
    for g, ps in enumerate(groups):
        for p in ps: where[p] = g
    ex = {}
    for a, b, o in expect: ex[(min(a, b), max(a, b))] = o
    ps = sorted(where); yield ('drive', 'LV')
    for p in ps if live else ():
        yield ('mux', p, p, p); yield ('wait', 1); cur = (yield ('adc', 'I')) / R_SENSE
        if cur < 0.7 * 0.194 / (R_SENSE + R_LV + 2 * R_MUX): bad.append({'a': p, 'b': p, 'k': 'dead'})
    for x, i in enumerate(ps):
        for j in ps[x + 1:]:
            n += 1; same = where[i] == where[j]
            yield ('mux', i, i, j); yield ('wait', 1); cur = (yield ('adc', 'I')) / R_SENSE
            if not same and cur < 0.2 / (R_SENSE + R_LV + 2 * R_MUX + 2 * LEAKY_OHM): continue
            v, cur = yield from g_pair(i, j, 'LV', 0); ohm = v / cur if cur > 1e-6 else 1e9
            if same:
                if ohm > SAME_NET_OHM: bad.append({'a': i, 'b': j, 'k': 'open', 'ohm': round(min(ohm, 1e6), 1)})
                continue
            for w in (5, 20, 100, 500):                                # an empty capacitor looks like a short at first
                if ohm > LEAKY_OHM: break
                yield ('wait', w); v, cur = yield from g_pair(i, j, 'LV', 0); ohm = v / cur if cur > 1e-6 else 1e9
            if (i, j) in ex:
                if abs(ohm - ex[(i, j)]) > 0.3 * ex[(i, j)] + 2: bad.append({'a': i, 'b': j, 'k': 'value', 'ohm': round(ohm, 1)})
            elif ohm < LEAKY_OHM: bad.append({'a': i, 'b': j, 'k': 'short' if ohm < SHORT_OHM else 'leaky', 'ohm': round(ohm, 2)})
    yield ('drive', 'Z0'); yield ('mux', None, None, None)
    return {'v': 'fail' if bad else 'pass', 'pairs': n, 'bad': bad}


class PowerGuard:
    """Software fuse behind the P-FET. A resettable fuse is the backstop."""
    def __init__(s, now, amax, vnom=5.0): s.t0 = now; s.amax = amax; s.vnom = vnom; s.over = s.low = None; s.trip = None; s.peak = 0.0; s.mean = 0.0
    def step(s, now, amps, volts):
        el = now - s.t0; s.peak = max(s.peak, amps); s.mean += 0.05 * (amps - s.mean)
        if s.trip: return s.trip
        if amps > 1.5 * s.amax + 0.2 and el > 10: s.trip = 'hard_over'
        if amps > s.amax:
            if s.over is None: s.over = now
            elif now - s.over > 50: s.trip = 'over'
        else: s.over = None
        if el > 100 and volts < 0.9 * s.vnom:
            if s.low is None: s.low = now
            elif now - s.low > 20: s.trip = 'sag'
        else: s.low = None
        return s.trip


class Ladder:
    """Next step for a failed joint. Total liquid time per joint is capped because fresh tin eats 0.2 mm copper."""
    STEPS = ('reheat_dry', 'reheat_solder', 'second_wire', 'replace_part', 'reject'); LIQUID_CAP = 6000
    def __init__(s): s.j = {}
    def joint(s, jid, contact_ms): q = s.j.setdefault(jid, [0, 0, None]); q[1] += contact_ms
    def next(s, jid, verdict, why=None):
        if verdict == 'pass': return {'next': 'ok', 'tries': s.j.get(jid, [0])[0]}
        if verdict == 'unsure': return {'next': 'firmware_test', 'tries': s.j.get(jid, [0])[0]}      # never reheat on a doubtful reading
        if verdict == 'untested': return {'next': 'camera_and_selftest', 'tries': s.j.get(jid, [0])[0]}
        if why in ('tc_open', 'over_temp', 'no_heating', 'iron_not_ready', 'stuck_down', 'no_tip_contact'): return {'next': 'stop_machine', 'why': why}
        q = s.j.setdefault(jid, [0, 0, None]); k = q[0]
        if k < 2 and q[1] >= s.LIQUID_CAP: k = 2
        if k == 1 and why == 'bridge': k = 3                          # more solder never clears a bridge
        k = min(k, len(s.STEPS) - 1); q[0] = k + 1; q[2] = why
        if s.STEPS[k] == 'replace_part': q[1] = 0
        return {'next': s.STEPS[k], 'tries': q[0], 'why': why, 'liquid_ms': q[1]}
