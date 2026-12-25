"""on_fail: scrap. Which faults send the product into the reject bin without a person, and which still wait for one? klippy in file-output mode, simulated Pico J and camera.
  scrap_test.py WORKDIR KLIPPY_PYTHON"""
import sys, os, re, time, subprocess
W, PY = sys.argv[1:3]; fails = 0; DONE = 'Exiting SD card print'
HOME = 'TABLE_IS_LOW\nG28\nBED_MESH_PROFILE LOAD=default\nG90\n'; PRINT = HOME + 'SDCARD_PRINT_FILE FILENAME=t.gcode'
BEGIN = 'ASSEMBLY_BEGIN PRODUCT=m W=60 D=60 H=17\nCOMB_CHECK\nLOOK WHAT=part REF=U1\n'
WIRE = 'G0 X230 Y74 Z20 F6000\nTOOL_DOWN TOOL=needle\nG1 Z0.4\nJOINT ID=post4 CLASS=post WIRE=GND#0\nG1 X200 Y80 Z7.4\n'; PAD = 'G1 X200 Y80\nJOINT ID=U1.1 CLASS=pad WIRE=GND#0\nGET_POSITION\n'
def run(console, job='', extra=''):
    """console: list of texts; each one after the first waits until the job file has stopped. Returns the positions and the log."""
    t = W + '/scrap'; os.makedirs(t + '_jobs', exist_ok=True); open(t + '_jobs/t.gcode', 'w').write(job)
    for f in ('.log', '.serial', '.serial-asm', '.vars', '.in'): os.path.exists(t + f) and os.unlink(t + f)
    open(t + '.cfg', 'w').write(re.sub(r'\S+/vars\.cfg', t + '.vars', re.sub(r'(?m)^path: .*', f'path: {t}_jobs', open(W + '/test.cfg').read())) + extra); os.mkfifo(t + '.in')
    p = subprocess.Popen([PY, W + '/klipper/klippy/klippy.py', t + '.cfg', '-i', t + '.in', '-o', t + '.serial', '-l', t + '.log', '-d', W + '/stm32f103-serial.dict', '-d', f'asm={W}/rp2040.dict'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    log = lambda: open(t + '.log', errors='replace').read() if os.path.exists(t + '.log') else ''
    try:
        with open(t + '.in', 'w') as f:
            for n, c in enumerate(console):
                end = time.time() + 120
                while log().count(DONE) < n and p.poll() is None and time.time() < end: time.sleep(.1)
                f.write(c + '\n'); f.flush()
    except BrokenPipeError: pass
    try: p.wait(120)
    except subprocess.TimeoutExpired: p.kill()
    return [tuple(map(float, q)) for q in re.findall(r'^toolhead: X:(\S+) Y:(\S+) Z:(\S+)', log(), re.M)], log()
def say(what, got, want):
    global fails; ok = got is not None and all(abs(a - b) < .011 for a, b in zip(got, want)); fails += not ok; print('PASS' if ok else 'FAIL', f'{what}: carriage {got}, wanted {want}', flush=True)
at = lambda p, n=-1: p[n] if p else None
bed = lambda x, y: .004 * (x - 110) + .002 * (y - 110)      # the tilted bed of test.cfg


SC = 'on_fail: scrap\n'; MARK = 'G0 X150 Y60 Z40\nGET_POSITION\n'     # the job goes on to here only if nothing stopped it
K = ["assembly", "wire", "needle", "iron", "pick", "power", "heat", "cut", "lid", "align"]; STATE = '{action_raise_error("STATE " ~ [%s]|join(" "))}' % ', '.join(f'printer["gcode_macro _PU"].{k}' for k in K)
MAC = '[gcode_macro T_STATE]\ngcode:\n    ' + STATE + '\n'
def case(what, job, fail, scrapped, files=1, limit=1, clear=True):
    global fails
    p, l = run([HOME + 'SDCARD_PRINT_FILE FILENAME=t.gcode'] + ['SDCARD_PRINT_FILE FILENAME=t.gcode'] * (files - 1) + ['T_STATE'], job + MARK, f'[padsup_link]\non_fail: scrap\nscrap_limit: {limit}\nsimulate_fail: {fail}\n' + MAC)
    n = l.count('product given up'); fin = l.count('Finished SD card print'); st = re.findall(r'(?m)^(?:.*Error: )?STATE (\d.*)', l); st = st[0].strip() if st else 'no state: ' + ' / '.join(re.findall(r'CommandError: (.*)|(?m:^)Error (.*)', l)[-1] if 'Error' in l else [])[:200]
    clean = st.startswith('0 0 0 0 0 0 0 0 none'); ok = n == scrapped and (len(p) == 0) and (fin == (scrapped if clear else 0) and (clean if scrapped == files else st.startswith('1')))
    fails += not ok; print('PASS' if ok else 'FAIL', f'{what}: given up {n}, files finished {fin}, went on {len(p)}, state {st}', flush=True)
PADS = WIRE + 'ALIGN REF=U1 DX=0 DY=0\n' + PAD.replace('GET_POSITION\n', '')
END = 'ALIGN REF=NONE\nG1 Z12\nWIRE_SNIP\nTOOL_UP TOOL=ALL\nG0 Z36\n'
case('part refused on its pictures', BEGIN, 'U1', 1)
case('joint fails, wire attached, positions shifted', BEGIN + PADS, 'U1.1', 1)
case('first joint of a wire fails, at the post', BEGIN + WIRE, 'post4', 1)
case('pull test fails', BEGIN + PADS + 'TUG DX=-0.15\n', 'tug', 1)
case('wire refused on its pictures', BEGIN + PADS + END + 'LOOK WHAT=wire WIRE=GND#0\n', 'look_wire', 1)
case('current test of a joint fails', BEGIN + PADS + 'VERIFY ID=U1.1 POST=4 WIRE=GND#0\n', 'verify', 1)
FL = 'COMB_POWER ON=1 V=5 GND=4 AMAX=0.6\nCOMB_FLASH FILE=x.bin TX=6 RX=7\n'
case('self-test fails with the power on', BEGIN + PADS + END + FL + 'SELFTEST NAME=blink\n', 'blink', 1)
CUT = 'BIT BIT=knife\nKNIFE_CUT X=209.8 Y0=88 Y1=129\nG0 Z36\n'
case('firmware does not go in', BEGIN + PADS + END + FL, 'flash', 1)
case('bed not clear after the reject: waits', BEGIN + PADS, 'U1.1, look_bed_clear', 1, clear=False)
case('self-test fails after the tails are cut, cells may be on board: waits', BEGIN + PADS + END + CUT + 'SELFTEST NAME=runs_on_cells\n', 'runs_on_cells', 0)
case('part refused after the tails are cut: waits', BEGIN + PADS + END + CUT + 'LOOK WHAT=part REF=BT1\n', 'BT1', 0)
case('pictures of the empty tray refused: waits', BEGIN.replace('LOOK WHAT=part REF=U1', 'LOOK WHAT=tray'), 'tray', 0)
case('post strip refused: waits', BEGIN, 'comb', 0)
case('second product in a row: waits', BEGIN, 'U1', 1, files=2)
case('second product in a row with scrap_limit 2: given up as well', BEGIN, 'U1', 2, files=2, limit=2)
print('scrap test:', 'all passed' if not fails else f'{fails} failed'); sys.exit(fails > 0)
