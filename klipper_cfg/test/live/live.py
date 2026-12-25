"""Live test: klippy in real time against two Linux-process MCUs and the simulated Pico J. Called by run_live.sh."""
import sys, os, re, json, hashlib, signal, socket, subprocess, threading, time, glob
here, W, KL, JC, PJ, FT = sys.argv[1:7]; PY = sys.executable; cfgdir = here + '/../..'
fails = 0; procs = []
# the simulated boards stop with 'too far in past' on a busy PC: give this test's own processes priority where that is allowed
RT = ['chrt', '-f', '5'] if subprocess.run(['chrt', '-f', '5', 'true'], stderr=subprocess.DEVNULL).returncode == 0 else []
def say(ok, t):
    global fails; fails += not ok; print("PASS" if ok else "FAIL", t, flush=True)
def put(p, t): open(f'{W}/{p}', 'w').write(t)
for f in glob.glob(W + '/*'):
    if os.path.isfile(f) and not f.endswith(('.elf', '.dict')): os.unlink(f)
os.makedirs(W + '/adc', exist_ok=True); os.makedirs(W + '/gcodes', exist_ok=True)
put('adc/0', '3911'); put('adc/1', '3633'); put('adc/2', '2383')          # hotend 25 C, bed about 48 C, vacuum about -60 kPa
put('ctl', ''); put('gpio.log', ''); put('ev.log', '')
# the product's program: 12 kB. Real flash tool if there is one, else only the bridge is used
FW = bytes((i * 7 + i // 251) & 255 for i in range(12288)); open(W + '/gcodes/x.bin', 'wb').write(FW)
FLASH = f'{PY} {FT} -d {{port}} -b 115200 -f {{file}}' if FT else '/bin/true {port} {file}'
# ---- config: real files, pins renamed for the Linux MCU, endstops always pressed
c = open(cfgdir + '/padsup.cfg').read()
c = c.replace('PC5', 'analog0').replace('PC4', 'analog1').replace('asm:gpio26', 'asm:analog2')
c = re.sub(r'\bP([A-C])(\d+)\b', lambda m: f"gpio{100 + 16 * (ord(m[1]) - 65) + int(m[2])}", c)
c = re.sub(r'microsteps: \d+', 'microsteps: 2', c)                      # a Linux process cannot time fast steps
c = c.replace('[include macros.cfg]', f'[include {cfgdir}/macros.cfg]').replace('restart_method: command\n', '')
c += f'''
[mcu]
serial: {W}/mcu
[mcu asm]
serial: {W}/asm
[stepper_x]
homing_retract_dist: 0
[stepper_y]
homing_retract_dist: 0
[stepper_z]
homing_retract_dist: 0
[dual_carriage]
homing_retract_dist: 0
[output_pin ring_light]
hardware_pwm: False
cycle_time: 0.01
[virtual_sdcard]
path: {W}/gcodes
[save_variables]
filename: {W}/vars.cfg
[padsup_link]
serial: {W}/j
firmware_dir: {W}/gcodes
flash_command: /bin/false
flash_command_resident: {FLASH}
flash_log: {W}/flash.log
'''
put('live.cfg', c)
def boards():
    for n, pins in (('mcu', ''), ('asm', '13,14,15')):
        e = dict(os.environ, PADSUP_ADC=W + '/adc', PADSUP_PINS=pins, PADSUP_LOG=W + '/gpio.log')
        procs.append(subprocess.Popen(RT + [W + '/klipper.elf', '-I', f'{W}/{n}'], env=e, stdout=open(f'{W}/{n}.out', 'w'), stderr=subprocess.STDOUT))
    return procs[-2:]
def klippy():
    procs.append(subprocess.Popen(RT + [PY, KL + '/klippy/klippy.py', W + '/live.cfg', '-a', W + '/sock', '-l', W + '/klippy.log', '-I', W + '/tty'], stderr=open(W + '/klippy.err', 'w'))); return procs[-1]
mcus = boards()
jproc = subprocess.Popen(RT + [PJ, '-B', here + '/fake_j.py', JC, W + '/j', W + '/gpio.log', W + '/ctl', W + '/ev.log'], stderr=open(W + '/j.err', 'w')); procs.append(jproc)
time.sleep(1.5)
kl = klippy()

class Api:
    def __init__(s):
        for _ in range(100):
            try: s.s = socket.socket(socket.AF_UNIX); s.s.connect(W + '/sock'); break
            except OSError: time.sleep(.1)
        s.n = 0; s.r = {}; s.out = []; s.look_ok = True; s.looks = []; s.views = [[190, 90, 36], [198, 108.5, 29]]; s.where = dict(dx=.2, dy=-.1, dtheta=.02); s.cv = threading.Condition(); threading.Thread(target=s.rx, daemon=True).start()
    def send(s, method, **p):
        s.n += 1; s.s.sendall(json.dumps(dict(id=s.n, method=method, params=p)).encode() + b'\x03'); return s.n
    def rx(s):
        b = b''
        while True:
            d = s.s.recv(65536)
            if not d: return
            b += d; *q, b = b.split(b'\x03')
            for m in map(json.loads, q):
                if m.get('method') == 'look':
                    # SIMULATED CAMERA AND VISION FOR TESTS: names two head poses, 'takes' two pictures, says what the test wants
                    p = m['params']; s.looks.append(p); k = dict(views=s.views) if p['step'] == 'views' else s.where if p['step'] == 'judge' else {}
                    s.send('padsup/result', req=p['req'], ok=s.look_ok or p['step'] != 'judge', err='pad not found', **k)
                elif m.get('method') == 'out': s.out.append(m['params']['response'])
                else:
                    with s.cv: s.r[m.get('id')] = m; s.cv.notify_all()
    def call(s, method, t=60, **p):
        n = s.send(method, **p); end = time.time() + t
        with s.cv:
            while n not in s.r:
                if not s.cv.wait(max(0, end - time.time())) and time.time() > end: return {'error': 'timeout'}
            return s.r.pop(n)
    def g(s, t, wait=120): return s.call('gcode/script', wait, script=t)
    def q(s, o, k): return s.call('objects/query', objects={o: [k]})['result']['status'][o][k]
def pu(k): return a.q('gcode_macro _PU', k)
def events(since=0): return [e for e in map(json.loads, open(W + '/ev.log')) if e[0] >= since]
def until(f, t):
    end = time.time() + t
    while time.time() < end:
        if f(): return True
        time.sleep(.05)
    return False
def tip_up_now(): e = [x[1] for x in events() if x[1] in ('tip_down', 'tip_up')]; return not e or e[-1] == 'tip_up'
def job(text, wait):
    """Print a file; returns 'paused', 'complete' or 'error'."""
    put('gcodes/t.gcode', text); a.g('SDCARD_RESET_FILE'); a.g('SDCARD_PRINT_FILE FILENAME=t.gcode'); time.sleep(.3)
    until(lambda: a.q('print_stats', 'state') != 'printing', wait); time.sleep(.3); return a.q('print_stats', 'state')

def beat(): e = [x for x in events() if x[1].startswith('beat')]; return e[-1] if e else (0, 'beat_off')
ready = lambda: a.call('info').get('result', {}).get('state') == 'ready'
signal.signal(signal.SIGTERM, lambda *x: sys.exit(1))
try:
    a = Api(); ok = until(lambda: a.call('info')['result']['state'] == 'ready', 30); say(ok, "klippy ready with two MCUs in real time")
    if not ok: print(a.call('info')); raise SystemExit
    a.call('gcode/subscribe_output', response_template={'method': 'out'}); a.call('register_remote_method', response_template={'method': 'look'}, remote_method='padsup_look')
    say(until(lambda: beat()[1] == 'beat_on', 5), "Klipper ready: J starts its heartbeat to the safety board")
    a.g('TABLE_IS_LOW\nG28\nG90\nG0 Z40 F600')
    BEG = 'ASSEMBLY_BEGIN PRODUCT=glow_tile W=100 D=90 H=17\nCOMB_CHECK\n'
    # 0 --- the check before a print, from a file, with carriage A in use
    t0 = time.monotonic(); st = job('COMB_CHECK\nM118 print may start\n', 90); q = next((x[2] for x in events(t0) if x[1] == 'out' and 'pairs' in x[2]), {}); L = [x for x in a.looks if x['what'] == 'comb']
    say(st == 'complete' and any('print may start' in o for o in a.out) and q.get('pairs') == 496 and a.q('dual_carriage', 'carriage_0') == 'PRIMARY', f"COMB_CHECK before a print: {q.get('pairs')} pairs open in J's real code, {st}, carriage A active again, {time.monotonic() - t0:.0f} s")
    say([x['step'] for x in L] == ['views', 'shot', 'shot', 'judge'] and [x['pos'] for x in L[1:3]] == [[190, 90, 36], [198, 108.5, 29]], f"the camera stood at the asked poses: {[x.get('pos') for x in L[1:3]]}")
    put('ctl', 'bridge'); st = job('COMB_CHECK\nM118 must not run\n', 90); put('ctl', ''); say(st == 'error' and any('posts 4 and 5 joined' in o for o in a.out) and not any('must not run' in o for o in a.out), f"bridge on the strip: the print does not start, {st}: " + next((o for o in a.out if 'posts 4 and 5' in o), '-'))
    a.look_ok = False; st = job('COMB_CHECK\nM118 must not run\n', 90); a.look_ok = True; say(st == 'error' and not any('must not run' in o for o in a.out) and pu('assembly') == 0, f"camera sees a dirty strip: {st}")
    v, a.views = a.views, [[198, 300, 36]]; r = str(a.g('COMB_CHECK')); a.views = v; say('out of range' in r and a.q('dual_carriage', 'carriage_0') == 'PRIMARY' and a.q('output_pin ring_light', 'value') == 0, f"vision asks for a pose outside the machine: refused, carriage A back, light off: {r[:140]}")
    def wire(net, post, x, joints): return (f'G0 X230 Y{62 + 3 * post} Z20 F9000\nTOOL_DOWN TOOL=needle\nG1 Z0.4 F600\nJOINT ID=post{post} CLASS=post WIRE={net}\nTUG DX=-.3\nWIRE_FREE\nG1 X{x} Z7.4 F6000\n' + joints)
    END = 'WIRE_SNIP\nG0 Z20 F600\nTOOL_UP TOOL=ALL\n'
    # 1 --- a whole small job from a file
    t0 = time.monotonic()
    st = job(BEG + 'LOOK WHAT=part REF=U1\nG0 X200 Y100 Z20 F9000\nTOOL_DOWN TOOL=pick\nVACUUM S=1\nVACUUM S=0\nTOOL_UP TOOL=pick\n'
        + wire('GND#0', 6, 200, 'ALIGN REF=U1 DX=5 DY=-3\nG1 X200 F2400\nJOINT ID=U1.GND CLASS=pad WIRE=GND#0\nVERIFY ID=U1.GND WIRE=GND#0 POST=6\nTUG DX=-0.2\nALIGN REF=NONE\nG1 X200 F2400\n') + END
        + wire('5V#0', 4, 200, 'JOINT ID=U1.5V CLASS=hole WIRE=5V#0\n') + END
        + wire('TXD#0', 1, 190, 'JOINT ID=U1.IO21 CLASS=pad WIRE=TXD#0 CHK=d\nVERIFY ID=U1.IO21 WIRE=TXD#0 POST=1\nTUG DX=-0.2\n') + END
        + wire('BAT#0', 12, 180, 'JOINT ID=F1.1 CLASS=hole WIRE=BAT#0\n') + END      # fake_j.py joins posts 4 and 12 with 0.5 ohm: a fuse
        + 'COMB_SHORTS EXPECT=BAT:5V:0.5 WIRES=GND#0,5V#0,TXD#0,BAT#0\nCOMB_POWER ON=1 V=4 GND=6 AMAX=0.5\nCOMB_FLASH TX=1 RX=9 BOOT=-1 GND=6 PWR=4 FILE=x.bin\nSELFTEST NAME=SW1_press\nCOMB_POWER ON=0\n', 240)
    say(st == 'complete', f"file with 8 joints and a fuse, verify, tug, shorts, power, flash bridge and self-test against the real Pico J code: {st}, {time.monotonic() - t0:.0f} s")
    e = events(t0); f = [x for x in e if x[1] == 'product_flashed']; b = [x[2] for x in e if x[1] == 'product_boots']
    if FT: say(len(f) == 1 and f[0][3] == hashlib.sha1(FW).hexdigest() and b[-2:] == ['bootloader', 'program'], f"BOOT=-1: Katapult's own flashtool.py wrote and verified {f and f[0][2]} bytes through J's bridge into the stand-in bootloader; product starts: {b}")
    else: print('SKIP flashtool.py not given, the bridge carried no program')
    say(not any(x[1] == 'beat_off' for x in e), "heartbeat runs through the whole file, the flash bridge included")
    if st != 'complete' or not ready(): print('   ', re.findall(r"^MCU '.*' shutdown: .*", open(W + '/klippy.log', errors='replace').read(), re.M)[:1]); print('   ', a.out[-6:], open(W + '/j.err').read()[-500:])
    e = events(t0); lat = {}
    for k, n in (('down', 'servo_down'), ('lift', 'servo_up')):
        d = []
        for i, x in enumerate(e):
            if x[1] == 'out' and x[2].get('ev') == k: y = next((z for z in e[i:] if z[1] == n), None); d += [y[0] - x[0]] if y else []
        lat[k] = d
    say(len(lat['lift']) == 8 and max(lat['lift']) < .35, f"J 'lift' to servo pulse: {min(lat['lift'] or [9]) * 1000:.0f}-{max(lat['lift'] or [9]) * 1000:.0f} ms; 'down' to servo pulse: {min(lat['down'] or [9]) * 1000:.0f}-{max(lat['down'] or [9]) * 1000:.0f} ms (test PC, includes up to 20 ms servo frame)")
    con = [x[2]['contact'] for x in e if x[1] == 'out' and 'contact' in x[2]]; say(bool(con) and max(con) < 6000, f"contact times seen by J: {con} ms (Pico S trips at 6000)")
    i = next((i for i, x in enumerate(e) if x[1] == 'out' and x[2].get('ev') == 'feed' and x[2]['mm'] == 6), 0); f1 = next((x for x in e[:i][::-1] if x[1] == 'out' and x[2].get('ev') == 'feed'), (0, 0, {})); h = next((x for x in e[i:] if x[1] == 'out' and 'contact' in x[2]), (0, 0, {}))
    say(i > 0 and f1[2].get('mm') == 3 and h[2].get('ok') is True and h[2]['contact'] <= 4500, f"CLASS=hole: J asked for 3 mm, then 6 mm {(e[i][0] - f1[0]) * 1000 if i else 0:.0f} ms later, contact {h[2].get('contact')} ms (limit 4500)")
    up = next((x[0] - e[i][0] for x in e if x[1] == 'tip_up' and x[0] > e[i][0]), 0) if i else 0; say(1.36 < up < 5, f"the tip stays down {up:.2f} s after the second step was asked for; 0.3 s of drop time and 1.06 s of feeding have to fit")
    say(sum('pulled, not measured' in o for o in a.out) == 4, "TUG right after each of the 4 post joints")
    say(any('LOOK part U1: +0.200 -0.100 mm, +0.0200 rad' in o for o in a.out), "the measured position of U1 reached the host with dx, dy and dtheta")
    say(any('U1.IO21' in o and 'ok, breakthrough' in o for o in a.out), "breakthrough was measured on a pad joint: " + next((o for o in a.out if 'U1.IO21 ok' in o), '-'))
    say(any('untested' in o for o in a.out), "without CHK= VERIFY and TUG say 'untested' instead of passing")
    if not ready(): print('FAIL Klipper is shut down, the rest of the live test cannot run'); fails += 1; raise SystemExit
    # 2 --- a joint that never breaks through: both reheats, then pause
    put('ctl', 'insulated'); t0 = time.monotonic()
    st = job('G0 X200 Y100 Z20 F9000\n' + wire('SDA#0', 9, 190, 'JOINT ID=U1.IO3 CLASS=small WIRE=SDA#0\nM118 after the bad joint\nWIRE_SNIP\nTOOL_UP TOOL=ALL\nG0 Z20 F600\nM118 job finished\n'), 120)
    n = sum(x[1] == 'tip_down' for x in events(t0)); time.sleep(.5)   # contacts: one late PWM pulse of the Linux MCU does not move the slide
    # the post joint is 'closed' only through a real path, so it fails first here
    say(st == 'paused' and n == 3 and tip_up_now(), f"dead joint: {n} attempts (first, dry reheat, reheat with solder), then {st}, iron up")
    say(any('next step: second_wire' in o for o in a.out[-8:]), "message names J's next step: " + next((o for o in a.out if 'second_wire' in o), '-'))
    it = [x[2] for x in events() if x[1] == 'iron_set']; say(it[-1] == 0 and a.q('heater_bed', 'target') == 48 and pu('needle') == 1, "pause: iron heater off, bed still 48 C, needle left down because a wire is attached")
    put('ctl', ''); r = a.g('RESUME'); until(lambda: a.q('print_stats', 'state') == 'complete', 30)
    it = [x[2] for x in events() if x[1] == 'iron_set']; say('error' not in r and a.out[-1:] != [] and any('job finished' in o for o in a.out) and it[-1] != 0, "RESUME heats the iron again and finishes the file")
    # 2b -- a new file started over a paused one must still be stoppable
    job('ATTENDED REASON="left paused"\n', 30); st = job('ATTENDED REASON="again"\nM118 must not run\n', 30); say(st == 'paused' and not any('must not run' in o for o in a.out), f"new file started while the old one is paused: its own stop still works, {st}"); a.g('CLEAR_PAUSE\n_JC_IRON ON=1')
    # 3 --- J goes silent with the iron down
    for what, note_ in (('mute', 'J stops answering'), ('trip', 'J reports an iron fault')):
        put('ctl', ''); t0 = time.monotonic(); put('gcodes/t.gcode', 'G0 X200 Y100 Z20 F9000\n' + wire('A#0', 12, 190, '') + 'M118 must not run\n')
        a.g('SDCARD_RESET_FILE'); a.g('SDCARD_PRINT_FILE FILENAME=t.gcode'); until(lambda: any(x[1] == 'tip_down' for x in events(t0)), 40); t1 = time.monotonic(); put('ctl', what)
        until(lambda: a.q('print_stats', 'state') != 'printing', 90); st = a.q('print_stats', 'state'); up = [x[0] for x in events(t1) if x[1] == 'tip_up']
        say(st == 'paused' and bool(up) and up[0] - t1 < 5, f"{note_} during contact: {st}, tip up after {up[0] - t1 if up else 99:.1f} s (limit 5, Pico S trips at 6)")
        put('ctl', ''); a.g('CANCEL_PRINT'); time.sleep(.5); say(pu('assembly') == 1 and any('Wire still attached' in o for o in a.out[-12:]), "CANCEL_PRINT with a wire attached refuses to drive away")
        a.g('JC_CLEAR'); r = a.g('PADSUP_RESET'); say(pu('assembly') == 0 and 'error' not in r, "PADSUP_RESET parks B and gives carriage A back"); a.g(BEG)
    # 4 --- plain G-code error in a file with the iron down
    t0 = time.monotonic(); st = job('G0 X200 Y100 Z20 F9000\nTOOL_DOWN TOOL=iron\nG4 P500\nG0 X999\nM118 must not run\n', 30); time.sleep(.8)
    say(st == 'error' and tip_up_now() and pu('iron') == 0 and pu('heat') == 0, f"out-of-range move in a file: {st}, iron up, iron heat off"); a.g('_JC_IRON ON=1')
    # 5 --- vision and vacuum say no
    a.look_ok = False; st = job('LOOK WHAT=part REF=U9\n', 30); say(st == 'paused' and any('pad not found' in o for o in a.out[-6:]), f"vision rejects a part: {st}"); a.look_ok = True; a.g('CLEAR_PAUSE')
    st = job('LOOK WHAT=part REF=U1\n' + wire('Q#0', 14, 200, 'ALIGN REF=U1 DX=0 DY=-27\nG1 X200 Y104\nJOINT ID=U1.1 CLASS=pad WIRE=Q#0\nM118 must not run\n'), 60); r = str(a.g('ALIGN REF=U1 DX=0')); a.g('RESUME'); until(lambda: a.q('print_stats', 'state') != 'printing', 30)
    say(st == 'paused' and 'missing DY=' in r and a.q('print_stats', 'state') == 'error' and any('ALIGN of U1 failed' in o for o in a.out) and not any('must not run' in o for o in a.out), "ALIGN refused, a person mistypes it and resumes: no joint at the nominal place"); a.g('WIRE_SNIP\nTOOL_UP TOOL=ALL\nG0 Z40 F600\n_JC_IRON ON=1')
    put('adc/2', '500'); st = job('TOOL_DOWN TOOL=pick\nVACUUM S=1\n', 30); say(st == 'paused' and any('VACUUM failed' in o for o in a.out[-6:]), f"nothing on the nozzle: {st}, " + next((o for o in a.out[-6:] if 'VACUUM' in o), '-')); a.g('CLEAR_PAUSE\nTOOL_UP TOOL=ALL')
    # 6 --- person
    st = job('TOOL_UP TOOL=ALL\nATTENDED REASON="fit cells"\nM118 cells fitted\n', 60); say(st == 'paused' and pu('heat') == 0, f"ATTENDED: {st}, iron off"); a.g('RESUME'); say(until(lambda: any('cells fitted' in o for o in a.out[-5:]), 10), "RESUME goes on after the person"); r = a.g('TOOL_DOWN TOOL=needle\nJOINT ID=x CLASS=pad WIRE=GND#0')
    say('switched off for good' in str(r), "no joint after ATTENDED"); a.g('TOOL_UP TOOL=ALL')
    # 7 --- idle timeout with a tool left down
    a.g('_JC_IRON ON=1\nTOOL_DOWN TOOL=iron'); a.g('SET_IDLE_TIMEOUT TIMEOUT=3'); ok = until(lambda: a.q('idle_timeout', 'state') == 'Idle', 25); time.sleep(.8)
    it = [x[2] for x in events() if x[1] == 'iron_set']; say(ok and tip_up_now() and it[-1] == 0 and pu('assembly') == 0 and a.q('toolhead', 'homed_axes') == '' and a.q('heater_bed', 'target') == 0, "idle timeout: iron up, all heat off, motors off, assembly mode left")
    a.g('SET_IDLE_TIMEOUT TIMEOUT=600')
    # 8 --- interlock on the slide's own switch, and waiting for a cold iron
    a.g('G28\nG0 Z40 F600\n' + BEG + 'TOOL_DOWN TOOL=iron\nG4 P300\nM400'); put('ctl', 'stuck'); a.g('TOOL_UP TOOL=ALL\nG4 P500\nM400'); r = str(a.g('NEEDLE_SIDE SIDE=R')); side = pu('side')
    say('not at its upper stop' in r and side == 'L', "iron servo is up but the slide is stuck down: NEEDLE_SIDE refuses, needle stays"); put('ctl', ''); time.sleep(.6)
    say('error' not in a.g('NEEDLE_SIDE SIDE=R') and pu('side') == 'R', "slide up again: NEEDLE_SIDE works")
    a.g('_JC_IRON ON=1'); time.sleep(8); put('gcodes/t.gcode', 'HEAT_OFF WAIT=55\nM118 iron is cold\n'); a.g('SDCARD_RESET_FILE'); a.g('SDCARD_PRINT_FILE FILENAME=t.gcode'); time.sleep(6); w = a.q('print_stats', 'state') == 'printing' and not any('iron is cold' in o for o in a.out); put('ctl', 'cold')
    ok = until(lambda: any('iron is cold' in o for o in a.out), 10); say(w and ok, "HEAT_OFF WAIT=55 holds the file while J reads a hot iron and goes on when it reads a cold one"); put('ctl', ''); a.g('PADSUP_RESET')
    # 9 --- heartbeat and RESTART
    t1 = time.monotonic(); a.g('RESTART', 5); ok = until(lambda: any(x[1] == 'in' and 'halt' in x[2] for x in events(t1)), 10); time.sleep(.3); off = [x[0] - t1 for x in events(t1) if x[1] == 'beat_off']
    say(ok and bool(off), f"RESTART: J gets 'halt', heartbeat stops after {off[0] if off else 99:.1f} s"); time.sleep(1); a = Api(); say(until(ready, 30) and until(lambda: beat()[1] == 'beat_on', 5), "Klipper ready again: heartbeat back (the safety board still wants its start button)")
    a.call('gcode/subscribe_output', response_template={'method': 'out'}); a.g('TABLE_IS_LOW')
    # 10 --- emergency stop with the iron down
    a.g('G28\nG0 Z40 F600'); r = str(a.g('COMB_CHECK')); say('COMB_CHECK failed' in r and 'camera' in r.lower() or 'vision' in r.lower(), f"no vision service is connected: COMB_CHECK refuses: {r[:160]}")
    a.g(BEG.split('\n')[0] + '\nTOOL_DOWN TOOL=iron\nG4 P300\nM400'); time.sleep(.5); d = not tip_up_now(); t1 = time.monotonic(); a.call('emergency_stop'); ok = until(tip_up_now, 5); up = [x[0] for x in events(t1) if x[1] == 'tip_up']; time.sleep(.3)
    say(d and ok and bool(up), f"emergency stop: servo pulses end, spring lifts the tip after {up[0] - t1 if up else 99:.2f} s (0.15 s of that is the assumed slide time)")
    off = [x[0] - t1 for x in events(t1) if x[1] == 'beat_off']; say(any(x[1] == 'in' and 'halt' in x[2] for x in events(t1)) and bool(off) and off[0] < .5, f"J gets 'halt' on shutdown and stops the heartbeat after {off[0] if off else 99:.2f} s")
    time.sleep(7); say(beat()[1] == 'beat_off', "heartbeat stays off while Klipper is shut down but its process still runs")
    # 11 --- host hangs: a new klippy, then frozen
    kl.terminate(); kl.wait(10); [p.kill() for p in mcus]; [p.wait() for p in mcus]; boards(); time.sleep(1); kl = klippy(); time.sleep(1); a = Api()
    ok = until(ready, 30) and until(lambda: beat()[1] == 'beat_on', 5); a.g('_JC_IRON ON=1'); time.sleep(1.2); t1 = time.monotonic(); os.kill(kl.pid, signal.SIGSTOP); until(lambda: beat()[1] == 'beat_off', 9); time.sleep(.3); b = beat(); it = [x for x in events(t1) if x[1] == 'iron_set']
    say(ok and b[1] == 'beat_off' and 3.5 < b[0] - t1 < 5.5 and it and it[-1][2] == 0, f"klippy frozen: heartbeat stops after {b[0] - t1:.1f} s (limit 5 s after the last message), iron heater off"); os.kill(kl.pid, signal.SIGCONT)
finally:
    for p in procs[::-1]: p.terminate()
print("live test:", "all passed" if not fails else f"{fails} failed"); sys.exit(fails > 0)
