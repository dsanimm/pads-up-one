"""Simulated hardware and joint for sim_test.py. Every number in ASSUME is an assumption, not a measurement."""
import math, random
from sim_model import SRC, R1, loop, dut_diodes, dut_res
import jc_core as C
ASSUME = {
 'enamel_median_s': {'pad': .6, 'small': .6, 'big': .9, 'hole': .9}, 'enamel_log_sigma': .35,   # P155 enamel data says about 0.5 s at 390 C
 'flicker_p': .2, 'flicker_ms': 50,          # pinhole contacts before real breakthrough
 'is_log_sigma': .8, 'diode_is': 2.5e-14,    # part-to-part spread of the protection diodes
 'old_dT': 4.0, 'new_dT': 12.0, 'tau_s': 12.0, 'tau_log_sigma': .3, 'drift_K': .3,   # parts already on the net / part just heated / cooling / slow drift
 'mux_ohm': (55, 110), 'leak_A': 10e-6, 'mains_err_hz': .2, 'jitter_ms': .5,
 'ads_lsb_noise': 1.0, 'ads_offset_V': 2e-5, 'pico_noise_V': .002, 'pickup_V': .001,
 'good_strength_N': (5.0, .35), 'cold_strength_N': (.7, .6), 'touch_strength_N': (.25, .6),   # median, log sigma
 'tug_N': (.9, .05), 'full_open_p': .6, 'touch_p': .15,          # unwetted pad that still touches electrically
 'servo_spike_p': .003, 'bridge_to_unwired_pad_p': .1, 'bridge_to_gnd_p': .3}
A = ASSUME
def logn(r, med, s): return med * math.exp(r.gauss(0, s))

class Net:
    """Protection diodes from GND to a net."""
    def __init__(s, r, k): s.parts = [[A['diode_is'] * math.exp(r.gauss(0, A['is_log_sigma'])), r.uniform(0, A['old_dT']), 0.0] for _ in range(k)]

class Sim:
    """World plus the interface of hw_pico.HW."""
    def __init__(s, seed=0, parts_on_net=0, fault='good', commoned=False, cls='pad', leak=None):
        r = s.r = random.Random(seed); s.t = 0.0; s.fr = 0.0; s.sel = (None,) * 3; s.mode = 'OFF'; s.temp = 390.0; s.heat_end = -1; s.liftpin = 0; s.beats = []
        s.fault = fault; s.cls = cls; s.k = parts_on_net; s.net = Net(r, s.k); s.other = Net(r, 1); s.commoned = commoned
        s.newpart = [A['diode_is'] * math.exp(r.gauss(0, A['is_log_sigma'])), r.uniform(2, A['new_dT']), 0.0]; s.drift = r.gauss(0, A['drift_K'])
        s.tip_t0 = None; s.tip_dn = False; s.broken = False; s.wet = False; s.strength = 9; s.bridge = None; s.isopen = False; s.contact = 0; s.lifted = 0
        s.tb = logn(r, A['enamel_median_s'].get(cls, .6), A['enamel_log_sigma']) if fault != 'insulated' else 1e9
        s.flick = (r.uniform(.2, 1) * min(s.tb, 1.5), r.expovariate(1000 / A['flicker_ms'])) if r.random() < A['flicker_p'] else (9e9, 0)
        s.ron = [r.uniform(*A['mux_ohm']) for _ in range(2)]; s.leak = r.uniform(0, A['leak_A']) if leak is None else leak; s.ph = r.uniform(0, 6.28); s.fm = 50 + r.uniform(-1, 1) * A['mains_err_hz']
        s.r1 = r.gauss(0, .0005); s.off = {c: r.gauss(0, A['ads_offset_V']) for c in ('I', 'S', 'D', 'TIP')}; s.rail = r.gauss(1, .01); s.thermo = r.uniform(0, .005)
        s.tug = None; s.spike = None; s.pwr = None; s.load = 0.0; s.res = {}; s.dead = set(); s.cap_uf = {}; s.cap_new = {}; s.vc = 0.0; s.vt = 0.0; s.tc_v = None; s.dead_heater = False; s.pump = None; s.log = []
        s.tau = logn(r, A['tau_s'], .3)
    # ---- time ----
    def now(s): return int(s.t)
    def _adv(s, ms):
        if s.cap_new and s.joined():                    # cap_new: what the part under the iron adds once it is joined
            for k, u in s.cap_new.items(): s.cap_uf[k] = s.cap_uf.get(k, 0) + u
            s.cap_new = {}
        if s.cap_uf: s._capstep(ms)
        s.t += ms
    def sleep(s, ms): s._adv(ms)
    def frame_wait(s, ms): s._adv(max(0.0, s.fr + ms - s.t)); s.fr = s.t = round(s.t) + s.r.uniform(0, A['jitter_ms']); s._iron(ms)
    def frame_left(s, ms): return s.fr + ms - s.t
    def beat(s, on=True):
        if on: s.beats.append(s.t)
    # ---- iron: one lump, loss 16 W at 390 C, joint takes extra ----
    def _iron(s, ms):
        s.temp += (s.p_j if hasattr(s, 'p_j') else 0) / 1.8; s.p_j = 0
        s.temp -= (s.temp - 30) * (16 / 360 + (.06 if s.tip_dn else 0)) * ms / 1000 / 1.8
    def heat_ms(s, ms):
        if ms > 0: s.heat_end = s.t + ms; s.p_j = 0 if s.dead_heater else 72 * ms / 1000
    def tc(s):
        if s.t < s.heat_end + 2: s._adv(s.heat_end + 2 - s.t)
        s._adv(3); return s.tc_v if s.tc_v is not None else (s.temp - 40) * 22e-6 + s.r.gauss(0, 8e-6)
    # ---- joint ----
    def tip(s, down):
        if down: s.tip_t0 = s.t; s.tip_dn = True
        elif s.tip_dn: 
            s.contact += (s.t - s.tip_t0) / 1000; s.tip_dn = False; s.lifted = s.t; r = s.r
            if s.contact >= s.tb: s.broken = True
            f = s.fault; s.wet = f != 'unwetted' or r.random() < A['touch_p']
            m, q = A['cold_strength_N'] if f == 'cold' else (A['touch_strength_N'] if f == 'unwetted' else A['good_strength_N']); s.strength = logn(r, m, q)
            if f == 'bridged' and s.bridge is None: u = r.random(); s.bridge = ('gnd' if u < A['bridge_to_gnd_p'] else ('none' if u > 1 - A['bridge_to_unwired_pad_p'] else 'net'), 10 ** r.uniform(-2.3, 0))
    def tip_down(s): return s.tip_dn
    def _path(s):
        """Wire core to iron tip, right now."""
        if not s.tip_dn: return False
        d = (s.t - s.tip_t0) / 1000; e = s.contact + d
        return e >= s.tb or s.flick[0] <= e < s.flick[0] + s.flick[1] or (s.commoned and d > .03)
    def joined(s): return s.broken and s.wet and not s.isopen
    # ---- electrics ----
    def _iss(s, with_new=True):
        out = []; q = list(s.net.parts)
        for p in q: out.append(p[0] * math.exp(.0737 * (p[1] * math.exp(-s.t / 1000 / s.tau) + s.drift * s.t / 10000)))
        if with_new and s.joined(): out.append(s.newpart[0] * math.exp(.0737 * s.newpart[1] * math.exp(-(s.t - s.lifted) / 1000 / s.tau)))
        if s.bridge and s.bridge[0] == 'net' : out.append(s.other.parts[0][0])
        return out
    def _dut(s, f, r):
        """Posts: 0,6 = GND, 1 = net under test, 2 = neighbour net, others separate. s.res[(a,b)] adds resistors."""
        k = (min(f, r), max(f, r))
        if f == r: return dut_res(0.0 if f not in s.dead else 5e7)      # both switches on one post
        if k in s.res: return dut_res(s.res[k])
        if k == (0, 6): return dut_res(.3)
        g = f in (0, 6); gb = r in (0, 6); b = s.bridge
        if b and b[0] == 'gnd' and 1 in (f, r) and (g or gb): return dut_res(b[1])
        if b and b[0] == 'net' and k == (1, 2): return dut_res(b[1])
        if g and s.mode != 'LV':
            q = s._iss() if r == 1 else (s._iss() if b and b[0] == 'net' and r == 2 else ([s.other.parts[0][0]] if r in (2, 3, 4) else []))
            if q: return dut_diodes(q)
        return dut_res(5e7)
    def _solve(s):
        f, _, r = s.sel; v, rs = SRC[s.mode]; v *= s.rail
        if f is None or r is None: return v, 0.0, v, 0.0
        if s.cap_uf and (min(f, r), max(f, r)) in s.cap_uf:
            i = (v - s.vc) / (rs + R1 + sum(s.ron)); return s.vc, i, s.vc + i * s.ron[1], i * s.ron[1]
        dv, i, vf = loop(v, rs, sum(s.ron) / 2, s._dut(f, r)); return dv, i, dv + i * s.ron[1], i * s.ron[1]
    def _capstep(s, ms):
        f, _, r = s.sel
        if f is None or r is None or (min(f, r), max(f, r)) not in s.cap_uf or s.mode == 'OFF': return
        v, rs = SRC[s.mode]; tau = (rs + R1 + sum(s.ron)) * s.cap_uf[(min(f, r), max(f, r))] * 1e-3; s.vc = v + (s.vc - v) * math.exp(-ms / tau)
    def mux(s, f, snd, r): s._adv(.02); s.sel = (f, snd, r); s.log.append((s.t, 'mux', f, snd, r))
    def drive(s, m): s._adv(.2); s.mode = m
    def read(s, ch):
        s._adv(1.6); r = s.r
        if ch == 'TIP':
            v, rs = SRC[s.mode]; x = v * s.rail * 1000 / (rs + R1 + s.ron[0] + 1000 + .5) if s.sel[0] == 1 and s.sel[2] is None and s._path() else 0.0
            x += s.leak * 1000 * math.sin(2 * math.pi * s.fm * s.t / 1000 + s.ph) + s.thermo
        else:
            _, i, vf, vr = s._solve(); vs, rs = SRC[s.mode]
            x = {'I': i * R1 * (1 + s.r1), 'D': vs * s.rail - i * rs, 'S': vf if s.sel[1] == s.sel[0] else vr}[ch]
        lsb = 7.8e-6 if abs(x) < .24 else (3.1e-5 if abs(x) < .95 else (6.2e-5 if abs(x) < 1.95 else 1.25e-4))
        return round((x + s.off[ch] + r.gauss(0, A['ads_lsb_noise'] * lsb)) / lsb) * lsb
    def start_tug(s, delay=150):
        r = s.r; f = r.gauss(*A['tug_N']); t0 = s.t + delay; s.tug = (t0, f); s.ev = []
        if s.joined() and s.strength < f:
            tx = t0 + 300 * math.asin(min(1, s.strength / f)) / math.pi
            if r.random() < A['full_open_p']: s.ev = [(tx, 1e12)]; s.opens_at = tx
            else: s.ev = [(tx + r.uniform(0, 100), 10 ** r.uniform(-.7, 1.3)) for _ in range(r.randint(1, 3))]
        s.spike = (t0 + r.uniform(0, 300), r.uniform(.5, 3), r.uniform(.006, .05)) if r.random() < A['servo_spike_p'] else None
    def cap(s, n, us, drive):
        import numpy as np
        if drive: s.mode = drive
        r = np.random.default_rng(s.r.getrandbits(32)); t = s.t + np.arange(n) * us / 1000
        if s.cap_uf:
            v0 = s.vc; v, rs = SRC[s.mode]; tau = (rs + R1 + sum(s.ron)) * list(s.cap_uf.values())[0] * 1e-3; x = v + (v0 - v) * np.exp(-(t - s.t) / tau)
        else:
            x = np.full(n, s._solve()[2]); ev = getattr(s, 'ev', [])
            if ev:
                was = s.isopen; s.isopen = True; vo = s._solve()[2]; s.isopen = was
                for a, d in ev: x[(t >= a) & (t < a + d)] = vo
            if s.spike: x[(t >= s.spike[0]) & (t < s.spike[0] + s.spike[1])] += s.spike[2]
        x = x + r.normal(0, A['pico_noise_V'], n) + A['pickup_V'] * np.sin(2 * math.pi * s.fm * t / 1000 + s.ph); s._adv(n * us / 1000)
        if hasattr(s, 'opens_at') and s.t > s.opens_at: s.isopen = True
        return (np.clip(np.round(x / 3.3 * 4095), 0, 4095) * 16).astype(int).tolist()
    # ---- power ----
    def power(s, v, g): s.pwr = (list(v), list(g), s.t); s.log.append((s.t, 'on'))
    def power_off(s): s.pwr = None; s.log.append((s.t, 'off'))
    def amps_volts(s):
        s._adv(.6)
        if not s.pwr: return 0.0, 0.0
        i = s.load(s.t - s.pwr[2]) if callable(s.load) else s.load; return i, 5.0 if i < 2 else 2.0
    def uart_on(s, b): s.uart = b
    def uart_off(s): s.uart = None
    def bridge_pump(s): return s.pump() if s.pump else (0, 0)
    def uart_send(s, b): s.sent = b
    def uart_recv(s): b, s.reply = getattr(s, 'reply', b''), b''; return b
    def lift(s, v): s.liftpin = v
