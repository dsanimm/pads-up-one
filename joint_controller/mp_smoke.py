"""Runs under the MicroPython unix port (no board): imports every module, checks the bytes hw_pico sends against fake chips,
and drives one joint and the safety loop. Usage: micropython mp_smoke.py"""
import sys, time, json
LOG = {'spi': [], 'i2c': []}; LEVEL = {}; T0 = time.ticks_ms()
class Pin:
    IN = 0; OUT = 1; PULL_UP = 2; PULL_DOWN = 3; IRQ_RISING = 1; IRQ_FALLING = 2
    def __init__(s, n, mode=0, pull=None, value=None): s.n = n; s.init(mode, pull, value)
    def init(s, mode=0, pull=None, value=None): s.mode = mode; LEVEL[s.n] = value if value is not None else LEVEL.get(s.n, 1 if pull == 2 else 0)
    def __call__(s, v=None):
        if v is None: return LEVEL[s.n]
        LEVEL[s.n] = 1 if v else 0
    def toggle(s): LEVEL[s.n] ^= 1
    def irq(s, *a, **k): pass
class SPI:
    def __init__(s, *a, **k): pass
    def write(s, b): LOG['spi'].append(bytes(b))
    def read(s, n): return bytes((0x01, 0x90, 0x19, 0x00) if LEVEL.get(20) == 0 else (0x18, 0x60, 0x19, 0x00))      # MAX31855: hotend 25 C, sleeve 390 C
VOLT = {(0x48, 6): .605, (0x48, 0): .110, (0x48, 7): .0895, (0x48, 4): .194, (0x49, 0): .0077}
class I2C:
    def __init__(s, *a, **k): s.cfg = None
    def writeto_mem(s, a, r, b):
        LOG['i2c'].append((a, r, bytes(b)))
        if a != 0x40: s.cfg = (b[0] >> 4 & 7, {1: 4.096, 2: 2.048, 3: 1.024, 5: .256}[b[0] >> 1 & 7], b)
    def readfrom_mem(s, a, r, n):
        if a == 0x40: return b'\x04\xb0' if r == 1 else bytes((1250 << 3 >> 8, 1250 << 3 & 255))      # 120 mA, 5 V
        v = int(VOLT[(a, s.cfg[0])] / s.cfg[1] * 32768); assert -32768 <= v < 32768; return bytes((v >> 8 & 255, v & 255))
class ADC:
    def __init__(s, p): pass
    def read_u16(s): return 12000
class Timer:
    ONE_SHOT = 0
    def init(s, mode=0, period=0, callback=None): s.cb = callback; callback(s)     # fires at once here
class WDT:
    def __init__(s, timeout=0): pass
    def feed(s): pass
class UART:
    def __init__(s, *a, **k): pass
    def deinit(s): pass
class M: pass
m = M()
for c in (Pin, SPI, I2C, ADC, Timer, WDT, UART): setattr(m, c.__name__, c)
sys.modules['machine'] = m
sys.path.insert(0, __file__.rsplit('/', 1)[0] if '/' in __file__ else '.')
import jc_core as C, pins as P, main_j, safety_core, main_s, hw_pico
hw = hw_pico.HW(); near = lambda a, b: abs(a - b) < 2e-3 * max(1, abs(b))
word = lambda: int.from_bytes(LOG['spi'][-1], 'big')
assert word() == P.IDLE
hw.mux(5, 20, None); w = word(); assert w & 15 == 5 and w >> 4 & 3 == 2 and w >> 6 & 15 == 4 and w >> 10 & 3 == 1 and w >> 16 & 3 == 3
for ch, v in (('S', .605), ('I', .110), ('TIP', .0895), ('D', .194), ('TC', .0077)): assert near(hw.read(ch), v), ch
hw.mux(None, None, None); hw.power((4,), (2,)); w = word(); assert w >> 20 & 1 and not w >> 19 & 1 and not w >> 54 & 1 and w >> 55 & 1 and LEVEL[P.PWR_EN] == 1; a, v = hw.amps_volts(); assert near(a, .12) and near(v, 5.0); hw.power_off(); assert word() & P.IDLE == P.IDLE and LEVEL[P.PWR_EN] == 0
assert len(hw.cap(50, 100, 'HI')) == 50
out = []; app = main_j.App(hw, lambda t: out.append(json.loads(t))); hw.tip = lambda: 1; app.iron.t = 390.0; app.iron.amb = 40.0
VOLT[(0x49, 0)] = 350 * 22e-6
def joint(cls):
    global t_dn
    t_dn = None; n = 0; k = len(out); app.frame('{"cmd":"joint","id":1,"j":"X' + cls + '","post":3,"cls":"' + cls + '"}')
    while app.jt is not None and n < 900: n += 1; one(k)
    return out[-1]
def one(k):
    global t_dn
    app.frame(); ev = [x.get('ev') for x in out[k:]]
    if 'down' in ev and t_dn is None: t_dn = time.ticks_ms(); hw.tip = lambda: 0
    if t_dn is not None: VOLT[(0x48, 7)] = .0895 if time.ticks_diff(time.ticks_ms(), t_dn) > 500 and app.meter and app.meter.on else 0.0001
    if 'lift' in ev: hw.tip = lambda: 1
h = joint('hole'); assert h['ok'] and h['fed'] == 9 and 2500 < h['contact'] < 4500 and [x['mm'] for x in out if x.get('ev') == 'feed'] == [3.0, 6.0], h
r = joint('pad'); assert r['ok'] and 400 < r['t_break'] < 700, r
VOLT[(0x48, 7)] = 0
app.frame('{"cmd":"tug","id":2,"j":"X","post":3,"ms":300,"chk":{"k":"r","to":4,"ohm":100}}')
while app.job is not None: app.frame()
assert out[-1]['v'] == 'pass', out[-1]
inp = main_s.In(); i = inp.read(0); i = inp.read(0) if i['sleeve'] is None and i['hotend'] is None else i; assert i['sleeve'] == 390.0 or i['hotend'] == 25.0
assert set(i) == {'tip_down', 'door1', 'door2', 'start', 'iron', 'iron_gap', 'air', 'donor', 'bed', 'hot', 'loop', 'beat', 'sleeve', 'hotend'}
# Pico S: the real input class and logic through button, start and arming
lv = lambda **k: [LEVEL.__setitem__(dict(main_s.HIGH, **main_s.LOW)[a], v) for a, v in k.items()]
lv(tip_down=1, door1=1, door2=1, start=1, iron=0, air=0, donor=0, bed=0, hot=0, loop=1); s = safety_core.Safety(0); t = 0
def run(ms):
    global t
    for _ in range(ms // 10): t += 10; time.sleep_ms(5); inp._beat(None); s.step(t, inp.read(t))
run(100); lv(start=0); run(100); lv(start=1); assert s.out() == (True, False, False), (s.why, s.wait)
lv(donor=1, air=1); run(2500); assert s.out() == (True, True, True), (s.why, s.wait)
lv(bed=1, hot=1, door2=0); run(50); assert s.out() == (False, False, False) and s.why == ['door2'], s.why
h0 = LEVEL[P.HEARTBEAT]; hw.beat(False); assert LEVEL[P.HEARTBEAT] == h0; hw.beat(True); assert LEVEL[P.HEARTBEAT] != h0
print('micropython smoke test ok:', sys.implementation[0], sys.implementation[1], 'hole contact', h['contact'], 'ms, joint', r['t_break'], 'ms to breakthrough,', r['contact'], 'ms contact')
