"""Pico J main program. One JSON object per line over USB, both ways.
Requests carry "id" (echoed). Replies: {"id":..,"ok":true/false,...}; progress lines: {"id":..,"ev":...}.
  {"cmd":"status"} {"cmd":"clear"} {"cmd":"abort"}
  {"cmd":"status","run":1}                 the same, and "Klipper is ready": the only message that keeps the heartbeat to Pico S going, for 5 s
  {"cmd":"halt"}                           Klipper shut down: abort, and stop the heartbeat at once. Pico S then opens every relay
  {"cmd":"iron","set":390}                 0 = off. Goes to standby after 60 s without a joint, off after 5 min or 5 s of host silence
  {"cmd":"coupon"}                         sleeve leakage and drive self-check, iron up and hot
  {"cmd":"joint","j":"U1.GND","cls":"pad","post":3,"commoned":false,"chk":{..}}
        cls: post, pad, hole, small, big. hole gets its solder in two steps, so a second feed event comes after breakthrough.
        events: down -> lower the iron; feed(mm) -> push solder; lift -> raise it. The tip switch closes the loop.
        chk is read once before the joint (baseline for shared nets). Retries: "retry":1, and "dry":1 for no solder or "mm":x.
        A hole that failed before its second step still gets that step in the retry
  {"cmd":"verify","j":..,"post":3,"chk":{"k":"d","gnd":2}}      see jc_core.g_verify for the kinds. Without chk the answer is "untested".
        chk n = parts already on the net; left out, J counts the joints it has passed on this post
  {"cmd":"tug","j":..,"post":3,"chk":{..}}  event tug_go -> move the needle now
  {"cmd":"shorts","groups":[[2,6],[3],[4]],"expect":[[3,4,4.0]]}   "live":1 also checks that the meter reaches every post (COMB_CHECK)
  {"cmd":"power","on":1,"v":[4],"gnd":[2],"amax":0.5}   {"cmd":"power","on":0}
  {"cmd":"flash","tx":3,"rx":5,"boot":7,"baud":115200}   power first; BOOT is held low while power is cycled, then raw bytes
        pass through until 7 s of silence (8 s before the first byte) or 15 s without a byte from the host. Then power is cycled
        again so that the new program starts, and {"ev":"bridge_end"} is sent. boot null: the RX pin of the product (post tx)
        is held low instead, the entry signal of the resident bootloader for RP2040 modules (circuit.md, section 9)
  {"cmd":"selftest","name":"D1","tx":3,"rx":5,"timeout":30}   sends "TEST D1" to the powered product, waits for {"test":"D1","ok":true}
Host watch: send something at least every 5 s while the iron is on. The heartbeat to Pico S needs status with run:1."""
import json
import jc_core as C
import pins as P

CMDS = ('status', 'abort', 'halt', 'clear', 'iron', 'power', 'flash', 'selftest', 'joint', 'verify', 'tug', 'shorts', 'coupon')
HOST_MS = 5000; BRIDGE_MS = 7000; BRIDGE_FIRST_MS = 8000; BRIDGE_HOST_MS = 15000; STANDBY_MS = 60000; OFF_MS = 300000

class App:
    def __init__(s, hw, write):
        s.hw = hw; s.write = write; now = hw.now()
        s.iron = C.IronLoop(now); s.learn = C.Learner(); s.ladder = C.Ladder(); s.base = {}
        s.jt = None; s.jreq = None; s.meter = None; s.job = None; s.jobreq = None; s.wake = 0; s.val = None
        s.guard = None; s.vd = 0.2; s.shorts_ok = False; s.last_rx = now; s.last_joint = now; s.fault = None; s.bridge = 0; s.want = 0
        s.volts = None; s.parts = {}; s.fed2 = {}; s.st = None; s.run = None; s.b_host = 0
    def say(s, req, **k): k['id'] = req.get('id') if req else None; s.write(json.dumps(k))
    # ---- one 20 ms frame ----
    def frame(s, line=None):
        hw = s.hw; now = hw.now(); hw.beat(s.alive(now))
        if s.bridge: s._bridge(now); hw.frame_wait(C.FRAME_MS); return
        if line: s.last_rx = now; s._line(line, now)
        s.volts = hw.tc()                                           # waits for the gap
        closed = None
        if s.meter is not None:
            closed = s.meter.feed(hw.read('TIP')); hw.drive(s.meter.next_mode())
        if s.jt is not None: s._joint(now, closed)
        if s.st is not None: s._selftest(now)
        s._policy(now)
        was = s.iron.fault; n = s.iron.step(now, s.volts); hw.heat_ms(n)
        if s.iron.fault and not was: s.say(None, ev='fault', why=s.iron.fault)
        while True:                                                 # rest of the frame: product power watch and meter jobs
            if s.guard: s._power(hw.now())
            if hw.frame_left(C.FRAME_MS) < 4: break
            if s.job is None or hw.now() < s.wake or s.meter is not None:
                if s.guard: hw.sleep(1); continue
                break
            s._slice()
        hw.frame_wait(C.FRAME_MS)
    def alive(s, now):
        """May Pico S believe that somebody is in charge? Not without a recent run message; a flash bridge counts, it is limited by its own timeouts."""
        return s.run is not None and (bool(s.bridge) or now - s.run <= HOST_MS)
    def _policy(s, now):
        if s.want and now - s.last_rx > HOST_MS and s.jt is None: s.want = 0; s.say(None, ev='iron_off', why='host_silent')
        idle = now - s.last_joint
        if s.jt is None and s.want and idle > OFF_MS: s.want = 0; s.say(None, ev='iron_off', why='idle')
        if not s.iron.fault: s.iron.set = s.jreq_t if s.jt is not None else (min(s.want, C.T_STANDBY) if idle > STANDBY_MS else s.want)
    # ---- joint ----
    def _joint(s, now, closed):
        hw = s.hw; j = s.jt; ev = j.tick(now, s.iron.t, hw.tip_down(), closed, s.iron.energy, s.iron.fault)
        if ev == 'feed': s.say(s.jreq, ev='feed', mm=j.mm)
        elif ev in ('down', 'lift'):
            if ev == 'lift': hw.lift(1); s._meter_off()
            s.say(s.jreq, ev=ev)
        if j.why == 'stuck_down': s.iron.trip('stuck_down'); ev = 'done'
        if ev == 'done':
            hw.lift(0); r = j.result(); jid = s.jreq.get('j', '?'); s.ladder.joint(jid, j.contact); s.fed2[jid] = s.fed2.get(jid, False) or j.steps > 1
            if not r['ok']: r['ladder'] = s.ladder.next(jid, 'fail', j.why)
            s.jt = None; s.last_joint = now; s.shorts_ok = False; s.say(s.jreq, **r)
    def _meter_off(s): s.meter = None; s.hw.drive('Z0'); s.hw.mux(None, None, None)
    def _start_joint(s, req, base):
        now = s.hw.now(); jid = req.get('j', '?')
        if base is not None: base['t'] = now; s.base[jid] = base
        cls = req.get('cls', 'pad'); f = C.CLASSES[cls]['feed']; feed = [0 if req.get('dry') else req.get('mm', f[0])]
        if not req.get('retry'): s.fed2[jid] = False
        if not s.fed2.get(jid): feed += f[1:]
        s.jt = C.Joint(now, cls, s.learn, req.get('commoned', False), s.jreq_t, feed)
        s.jreq = req; s.last_joint = now; s.hw.mux(req['post'], req['post'], None); s.meter = C.ChopMeter(s.vd); s.hw.drive('Z0')
    # ---- generator jobs ----
    def _run(s, req, gen, done): s.job = gen; s.jobreq = (req, done); s.wake = 0; s.val = None
    def _slice(s):
        try: op = s.job.send(s.val)
        except StopIteration as e:
            req, done = s.jobreq; s.job = None; s.val = None; done(req, e.value); return
        hw = s.hw; k = op[0]; s.val = None
        if k == 'adc': s.val = hw.read(op[1])
        elif k == 'mux': hw.mux(op[1], op[2], op[3])
        elif k == 'drive': hw.drive(op[1])
        elif k == 'cap': s.val = hw.cap(op[1], op[2], op[3])
        elif k == 'event': s.say(s.jobreq[0], ev=op[1])
        elif k == 'wait':
            if op[1] <= 2: hw.sleep(op[1])
            else: s.wake = hw.now() + op[1]
    def _done_check(s, req, r):
        jid = req.get('j', '?')
        if req['cmd'] == 'verify' and r['v'] == 'pass' and req['chk'].get('k') == 'd': s.parts.setdefault(req['post'], set()).add(jid)
        r['ladder'] = s.ladder.next(jid, r['v'], r.get('why')); r['ok'] = r['v'] == 'pass'; s.hw.mux(None, None, None); s.say(req, **r)
    def _done_shorts(s, req, r): s.shorts_ok = r['ok'] = r['v'] == 'pass'; s.say(req, **r)
    def _done_coupon(s, req, r): s.vd = r['vd'] if r['ok'] else s.vd; s.say(req, **r)
    def _g_coupon(s):
        yield ('drive', 'LV'); yield ('wait', 2); vd = yield ('adc', 'D'); yield ('drive', 'Z0'); yield ('wait', 2); vd -= (yield ('adc', 'D'))
        lo = 9.0; hi = -9.0
        for _ in range(40):
            v = yield ('adc', 'TIP'); lo = min(lo, v); hi = max(hi, v); yield ('wait', 3)
        return {'ok': 0.14 < vd < 0.30 and hi - lo < 0.020, 'vd': round(vd, 4), 'tip_pp_mv': round((hi - lo) * 1000, 2), 'tip_dc_mv': round((hi + lo) * 500, 2)}
    # ---- product power and flash ----
    def _power(s, now):
        a, v = s.hw.amps_volts(); t = s.guard.step(now, a, v)
        if t: s.hw.power_off(); g = s.guard; s.guard = None; s.shorts_ok = False; s.say(None, ev='power_trip', why=t, peak=round(g.peak, 3))
    def _bridge(s, now):
        up, down = s.hw.bridge_pump()                               # bytes from the host, bytes from the product
        if s.guard: s._power(now)
        if up: s.b_host = now; s.first = False
        if up or down: s.bridge = now
        if s.guard and now - s.bridge <= (BRIDGE_FIRST_MS if s.first else BRIDGE_MS) and now - s.b_host <= BRIDGE_HOST_MS: return
        hw = s.hw; hw.uart_off(); hw.mux(None, None, None)
        if s.guard: a = s.guard.amax; hw.power_off(); hw.sleep(150); hw.power(*s.pw); s.guard = C.PowerGuard(hw.now(), a)       # start the new program
        s.bridge = 0; s.last_rx = hw.now(); s.run = s.run and s.last_rx - HOST_MS + 3000; s.write(json.dumps({'ev': 'bridge_end'}))
    def _selftest(s, now):
        q, buf, end = s.st; buf += s.hw.uart_recv(); r = None
        while b'\n' in buf:
            i = buf.index(b'\n'); l = buf[:i]; buf = buf[i + 1:]
            try: m = json.loads(l)
            except ValueError: continue
            if isinstance(m, dict) and m.get('test') == q['name']: r = m; r['ok'] = bool(m.get('ok')); break
        if r is None and (now > end or not s.guard): r = {'ok': False, 'why': 'no_answer' if s.guard else 'power_lost'}
        if r is None: s.st = (q, buf[-400:], end); return
        r['amps'] = round(s.guard.mean, 4) if s.guard else 0; s.st = None; s.hw.uart_off(); s.hw.mux(None, None, None); s.say(q, **r)
    # ---- requests ----
    def _line(s, line, now):
        try: q = json.loads(line); c = q['cmd']
        except Exception: s.say(None, ok=False, err='bad_json'); return
        try: s._do(q, c, now)
        except (KeyError, ValueError, TypeError) as e: s.say(q, ok=False, err='bad_args', what=str(e))
    def _do(s, q, c, now):
        busy = s.jt is not None or s.job is not None or s.st is not None
        if c not in CMDS: s.say(q, ok=False, err='unknown_cmd'); return
        if c == 'status':
            if q.get('run'): s.run = now
            s.say(q, ok=True, t=round(s.iron.t, 1), set=s.iron.set, fault=s.iron.fault, busy=busy, tip=s.hw.tip_down(), power=s.guard is not None,
                  amps=round(s.guard.mean, 4) if s.guard else 0); return
        if c in ('abort', 'halt'):
            if c == 'halt': s.run = None
            s.job = s.st = None; s._meter_off(); s.want = 0; s.iron.set = 0; s.hw.power_off(); s.guard = None
            if s.jt is not None: s.hw.lift(1); s.say(s.jreq, ev='lift'); s.say(s.jreq, ok=False, why='abort'); s.jt = None; s.hw.lift(0)
            s.say(q, ok=True); return
        if c == 'clear': s.iron.fault = None; s.iron.bad = 0; s.want = 0; s.say(q, ok=True); return
        if busy: s.say(q, ok=False, err='busy'); return
        if c == 'iron':
            t = int(q['set'])
            if not 0 <= t <= 400: raise ValueError('set')
            if s.iron.fault: s.say(q, ok=False, err=s.iron.fault); return
            s.ladder = s.ladder if s.want else C.Ladder(); s.want = t; s.last_joint = now; s.say(q, ok=True); return
        if c == 'power': s._do_power(q, now); return
        if c in ('flash', 'selftest') and s.guard and set(s.pw[0]) & {q['tx'], q['rx'], q.get('boot')}: raise ValueError('signal on a supply post')
        if c == 'flash': s._do_flash(q); return
        if c == 'selftest':
            if not s.guard: s.say(q, ok=False, err='no_power'); return
            s.hw.mux(q['tx'], q['rx'], None); s.hw.uart_on(q.get('baud', 115200)); s.hw.uart_send(b'TEST ' + q['name'].encode() + b'\n')
            s.st = (q, b'', now + 1000 * q.get('timeout', 30)); return
        if s.guard: s.say(q, ok=False, err='product_powered'); return          # the meter and the iron need a dead product
        if c == 'joint':
            if s.iron.fault: s.say(q, ok=False, err=s.iron.fault); return
            if s.hw.tip_down(): s.say(q, ok=False, err='tip_down'); return
            P.sr_word(q['post']); C.CLASSES[q.get('cls', 'pad')]; s.jreq_t = min(400, q.get('t', C.T_JOINT)); chk = q.get('chk', {}); s.last_joint = now
            if q.get('cls') == 'post': s.parts.pop(q['post'], None)
            if not q.get('retry'): s.base.pop(q.get('j'), None)
            if chk.get('k') == 'd' and not q.get('retry'): s._run(q, C.g_baseline(chk['gnd'], q['post']), s._start_joint)
            elif chk.get('k') == 'c' and not q.get('retry'): s._run(q, C.g_capbase(q['post'], chk), s._start_joint)
            else: s._start_joint(q, None)
        elif c == 'verify':
            b = s.base.get(q.get('j')); cool = q.get('cool', 5000)
            if b and 't' in b: b['age'] = now + cool - b['t']
            chk = q.setdefault('chk', {}); known = s.parts.get(q['post'], set())
            if chk.get('k') == 'd' and 'n' not in chk: chk['n'] = len([x for x in known if x != q.get('j')])
            s._run(q, C.g_verify(q['post'], chk, b, cool), s._done_check)
        elif c == 'tug': s._run(q, C.g_tug(q['post'], q.get('chk', {}), min(2000, q.get('ms', 800))), s._done_check)
        elif c == 'shorts': s._run(q, C.g_shorts(q['groups'], q.get('expect', ()), q.get('live')), s._done_shorts)
        elif c == 'coupon': s._run(q, s._g_coupon(), s._done_coupon)
    def _do_power(s, q, now):
        if not q.get('on'): s.hw.power_off(); s.guard = None; s.say(q, ok=True); return
        if not s.shorts_ok: s.say(q, ok=False, err='shorts_not_passed'); return
        for p in q['v']:
            if p not in P.PWR_POSTS: s.say(q, ok=False, err='post_cannot_supply', post=p); return
        for p in q['gnd']:
            if p not in P.GND_POSTS: s.say(q, ok=False, err='post_cannot_ground', post=p); return
        a = q.get('amax', 0.5)
        if set(q['v']) & set(q['gnd']) or not q['v'] or not q['gnd']: raise ValueError('posts')
        if not 0 < a <= 0.7 * min(len(q['v']), len(q['gnd'])): raise ValueError('amax')
        s.pw = (q['v'], q['gnd']); s.hw.mux(None, None, None); s.hw.drive('OFF'); s.hw.power(*s.pw); s.guard = C.PowerGuard(now, a); s.say(q, ok=True)
    def _do_flash(s, q):
        if not s.guard: s.say(q, ok=False, err='no_power'); return
        g = s.guard; hw = s.hw; hw.power_off(); b = q.get('boot'); f = q['tx']
        hw.mux(None if b is None else f, q['rx'], f if b is None else b); hw.sleep(150)      # R bus is 0 V: BOOT, or else the product's RX, is low
        hw.power(*s.pw); hw.uart_on(q.get('baud', 115200)); hw.sleep(150); s.guard = C.PowerGuard(hw.now(), g.amax)
        hw.mux(f, q['rx'], None); s.say(q, ok=True, ev='bridge'); s.bridge = s.b_host = hw.now(); s.first = True

def main():
    import sys, select, micropython
    from hw_pico import HW
    hw = HW(); out = sys.stdout; app = App(hw, lambda t: out.write(t + '\n')); poll = select.poll(); poll.register(sys.stdin, select.POLLIN); buf = ''
    inb = sys.stdin.buffer; outb = sys.stdout.buffer
    def pump():
        """Raw bytes both ways for up to 15 ms."""
        import time
        up = down = 0; t = time.ticks_ms(); micropython.kbd_intr(-1)
        while time.ticks_diff(time.ticks_ms(), t) < 15:
            k = 0
            while poll.poll(0) and k < 64: hw.uart.write(inb.read(1)); k += 1
            m = hw.uart.any()
            if m: outb.write(hw.uart.read(m))
            up += k; down += m or 0
        return up, down
    hw.bridge_pump = pump
    while True:
        line = None
        if not app.bridge:
            while poll.poll(0):
                c = sys.stdin.read(1)
                if c == '\n': line = buf; buf = ''; break
                if len(buf) < 4096: buf += c
        app.frame(line)
        if not app.bridge: micropython.kbd_intr(3)

if __name__ == '__main__': main()
