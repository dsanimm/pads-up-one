"""Offsets after a pause, a reset, an error or the idle timeout. Called by run_batch.sh; klippy in file-output mode, simulated Pico J and camera, no hardware.
  pause_test.py WORKDIR KLIPPY_PYTHON        U1 lies 0.15, -0.08, 0.01 rad off (test.cfg), so its pads belong at nominal + (0.15, -0.08)"""
import sys, os, re, time, subprocess
W, PY = sys.argv[1:3]; fails = 0; DONE = 'Exiting SD card print'
HOME = 'TABLE_IS_LOW\nG28\nBED_MESH_PROFILE LOAD=default\nG90\n'; PRINT = HOME + 'SDCARD_PRINT_FILE FILENAME=t.gcode'
BEGIN = 'ASSEMBLY_BEGIN PRODUCT=m W=60 D=60 H=17\nCOMB_CHECK\nLOOK WHAT=part REF=U1\n'
WIRE = 'G0 X230 Y74 Z20 F6000\nTOOL_DOWN TOOL=needle\nG1 Z0.4\nJOINT ID=post4 CLASS=post WIRE=GND#0\nG1 X200 Y80 Z7.4\n'; PAD = 'G1 X200 Y80\nJOINT ID=U1.1 CLASS=pad WIRE=GND#0\nGET_POSITION\n'
def run(console, job='', extra=''):
    """console: list of texts; each one after the first waits until the job file has stopped. Returns the positions and the log."""
    t = W + '/pause'; os.makedirs(t + '_jobs', exist_ok=True); open(t + '_jobs/t.gcode', 'w').write(job)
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

p, _ = run([PRINT, 'ALIGN REF=U1 DX=0 DY=0\nRESUME', ''], BEGIN + WIRE + 'ALIGN REF=U1 DX=0 DY=-27\n' + PAD); say('ALIGN refused, a person types a good one, RESUME: the joint is made at the measured place', at(p), (200.15, 79.92, 13.4 + bed(200.15, 79.92)))
p, _ = run([PRINT, 'ALIGN REF=NONE\nRESUME', ''], BEGIN + WIRE + 'ALIGN REF=U1 DX=0 DY=0\n' + PAD.replace('GET', 'G1 X200 Y80\nGET'), '[padsup_link]\nsimulate_fail: U1.1\n'); say('joint fails under ALIGN, a person types ALIGN REF=NONE, RESUME: nominal again', at(p), (200, 80, 13.4 + bed(200, 80)))
p, _ = run([PRINT, 'RESUME', ''], BEGIN + WIRE + 'ALIGN REF=U1 DX=0 DY=0\n' + PAD.replace('GET', 'G1 X199 Y80\nGET'), '[padsup_link]\nsimulate_fail: U1.1\n'); say('joint fails under ALIGN, plain RESUME: still shifted once', at(p), (199.15, 79.92, 13.4 + bed(199.15, 79.92)))
p, l = run([PRINT, 'PADSUP_RESET\nGET_POSITION\nRESUME', ''], BEGIN + 'G0 X200 Y80 Z8\nALIGN REF=U1 DX=0 DY=0\nPAUSE\nG0 X100 Y80\nGET_POSITION\n'); say('PADSUP_RESET while paused, then RESUME: refused, carriage A stays parked' if 'the assembly was left with PADSUP_RESET' in l else 'RESUME after PADSUP_RESET was not refused', at(p) if 'the assembly was left with PADSUP_RESET' in l else None, (-122, 80, 60))
LOST = 'G0 X200 Y80 Z20\nALIGN REF=U1 DX=0 DY=0\n_PU_SAFE\n_PU_FORGET\nTURN_OFF_HEATERS\nM84\n'      # an error, then what [idle_timeout] runs
p, _ = run([HOME + 'SET_GCODE_OFFSET Z=0.05\n' + BEGIN + LOST + HOME + 'G0 X60 Y50 Z7 F6000\nGET_POSITION\n' + BEGIN + 'G0 X200 Y80 Z20\nGET_POSITION']); say('idle timeout in an assembly with ALIGN on, home, next print: only its own babystep', at(p, 0), (60, 50, 7.05 + bed(60, 50))); say('... and the next assembly: offsets have not added up', at(p, 1), (200, 80, 26.05 + bed(200, 80)))
p, l = run([HOME + 'LOOK WHAT=part\nG0 X60 Y50 Z7 F6000\nGET_POSITION']); say('LOOK without REF outside an assembly: refused before the carriages change', at(p) if 'REF= missing' in l else None, (60, 50, 7 + bed(60, 50)))
print('pause test:', 'all passed' if not fails else f'{fails} failed'); sys.exit(fails > 0)
