"""Pico J for the live test: the real App of joint_controller/main_j.py on its own simulated hardware, slowed to wall-clock
time and wired to klippy: a pty for USB, and the iron tip follows the servo pulses Pico M really puts out.
  fake_j.py JOINT_CONTROLLER_DIR PTY_LINK GPIO_LOG CONTROL_FILE EVENT_LOG
The product is an RP2040 with a stand-in for the Katapult bootloader: same frames and same entry rule (RX low at power-up, or no
program), written from Katapult's src/command.c and src/flashcmd.c, so that the real flashtool.py can talk to it through J's bridge."""
import sys, os, time, tty, fcntl, json, math, struct, hashlib
jc, link, gpio, ctl, evlog = sys.argv[1:6]; sys.path.insert(0, jc); sys.dont_write_bytecode = True
import main_j, sim_hw
IRON = 13; DROP = .15                        # servo pin; seconds the slide needs (assumption)
m, sl = os.openpty(); tty.setraw(m); tty.setraw(sl); fcntl.fcntl(m, fcntl.F_SETFL, os.O_NONBLOCK)
if os.path.islink(link): os.unlink(link)
os.symlink(os.ttyname(sl), link); os.close(sl)     # or the flash tool finds the port in use
ev = open(evlog, 'a', buffering=1)
note = lambda *a: ev.write(json.dumps([time.monotonic(), *a]) + '\n')

class Katapult:
    APP = 0x10004000
    def __init__(s): s.flash = {}; s.up = False; s.buf = b''; s.end = 0
    def power(s, rx_low): s.up = rx_low or not s.flash; s.buf = b''; s.end = 0; note('product_boots', 'bootloader' if s.up else 'program')
    @staticmethod
    def crc(b):
        c = 0xffff
        for d in b: d ^= c & 0xff; d ^= (d & 15) << 4; c = ((d << 8) | (c >> 8)) ^ (d >> 4) ^ (d << 3)
        return struct.pack('<H', c & 0xffff)
    def frame(s, k, b): b = bytes((k, len(b) // 4)) + b; return b'\x01\x88' + b + s.crc(b) + b'\x99\x03'
    def rx(s, d):
        out = b''; s.buf += d if s.up else b''
        while len(s.buf) >= 8:
            n = s.buf[3] * 4 + 8
            if s.buf[:2] != b'\x01\x88': s.buf = s.buf[1:]; continue
            if len(s.buf) < n: break
            m, s.buf = s.buf[:n], s.buf[n:]; c = m[2]; p = m[4:-4]; r = None
            if s.crc(m[2:-4]) == m[-4:-2]:
                a = struct.unpack('<I', p[:4])[0] if p else 0
                if c == 0x11: r = struct.pack('<III', 0x010100, s.APP, 64) + b'rp2040\0\0' + b'\0' * 4 + b'stand-in'
                elif c == 0x12 and len(p) == 68 and a >= s.APP: s.flash[a] = p[4:]; r = p[:4]
                elif c == 0x13: r = struct.pack('<I', (len(s.flash) + 3) // 4)
                elif c == 0x14: r = p[:4] + s.flash.get(a, b'\xff' * 64)
                elif c == 0x15: r = b'\0' * 4; s.up = False; note('product_flashed', len(s.flash) * 64, hashlib.sha1(b''.join(s.flash[k] for k in sorted(s.flash))).hexdigest())
            out += s.frame(0xf2, b'') if r is None else s.frame(0xa0, struct.pack('<I', c) + r)
        return out
kat = Katapult()

class HW(sim_hw.Sim):
    def __init__(s):
        super().__init__(seed=3); s.on = None; s.temp = 30.0; s.wall0 = time.monotonic() * 1000 - s.t; s.g = open(gpio); s.rest = ''; s.rise = 0; s.width = 0.0; s.seen = 0; s.want = False; s.t_want = 0; s.load = .1
    def ctl(s):
        try: return open(ctl).read().split()
        except OSError: return []
    def servo(s):
        """Pulse width of the iron servo. 1.83 ms = 120 deg = down; no pulse for 50 ms = limp = the spring lifts."""
        d = s.rest + s.g.read(); *lines, s.rest = d.split('\n')
        for q in lines:
            t, pin, v = q.split(); t = int(t) / 1e9
            if int(pin) != IRON: continue
            if v == '1': s.rise = s.rise or t
            elif s.rise: s.width = (t - s.rise) * 1000; s.seen = t; s.rise = 0      # a repeated 0 is no pulse
        now = time.monotonic(); w = s.width > 1.5 and now - s.seen < .05
        if w != s.want: s.want = w; s.t_want = now; note('servo_down' if w else 'servo_up')
        if s.want != s.tip_dn and now - s.t_want >= DROP:
            if 'stuck' in s.ctl() and not s.want: return      # the slide jams at the bottom
            if s.want: s.contact = 0; s.broken = False; s.fault = 'insulated' if 'insulated' in s.ctl() else 'good'; s.tb = 1e9 if s.fault == 'insulated' else .6; s.isopen = False
            s.tip(s.want); note('tip_down' if s.want else 'tip_up')
    def beat(s, on=True):
        if on != s.on: s.on = on; note('beat_on' if on else 'beat_off')
    def power(s, v, g): super().power(v, g); kat.power(s.sel[0] is None and s.sel[2] == 9)     # R bus (0 V) on post 9, the product's RX
    def frame_wait(s, ms):
        if 'cold' in s.ctl(): s.temp = min(s.temp, 45.0)
        super().frame_wait(ms); d = s.wall0 + s.t - time.monotonic() * 1000
        if d > 0: time.sleep(d / 1000)
        s.servo()
    def read(s, ch):
        if ch != 'TIP': return super().read(ch)
        q = s.sel; s.sel = (1, 1, None); v = super().read(ch); s.sel = q; return v      # Sim only knows post 1
    def bridge_pump(s):
        try: d = os.read(m, 4096)
        except OSError: return 0, 0
        q = kat.rx(d); note('product', len(d))
        if q: os.write(m, q)
        return len(d), len(q)
    def uart_send(s, b): note('product', b.decode()); n = b[5:].strip().decode(); s.reply = json.dumps({'test': n, 'ok': 'bad' not in n}).encode() + b'\n'

hw = HW()
def out(t):
    q = json.loads(t); unstrip(q)
    if q.get('id') is not None or 'ev' in q: note('out', q)
    if 'mute' not in hw.ctl(): os.write(m, t.encode() + b'\n')
hw.res[(4, 12)] = .5; app = main_j.App(hw, out); buf = b''; lines = []; product = None
def strip(line):
    """COMB_CHECK looks at an empty strip: take the simulated product off the posts until its answer is out. 'bridge' in the control file joins posts 4 and 5."""
    global product
    if '"shorts"' in line and '"live"' in line: product = (hw.res, hw.net.parts); hw.net.parts = []; hw.res = {(a, b): 5e7 for a in range(32) for b in range(a + 1, 32)}; hw.res.update({(4, 5): .05} if 'bridge' in hw.ctl() else {})
def unstrip(q):
    global product
    if product and 'pairs' in q: hw.res, hw.net.parts = product; product = None
while True:
    if not app.bridge:
        try: buf += os.read(m, 4096)
        except OSError: pass
        *q, buf = buf.split(b'\n'); lines += q
        if lines and b'"status"' not in lines[0]: note('in', lines[0].decode())
    c = hw.ctl()
    if 'trip' in c and hw.tip_dn: app.iron.trip('over_temp')
    line = lines.pop(0).decode() if lines else None; strip(line or ''); app.frame(line)
    if app.want is not None and app.iron.set != getattr(app, 'last_set', None): app.last_set = app.iron.set; note('iron_set', app.iron.set)
