"""Runs the ngspice netlists and checks them against jc_core's decisions and the analytic meter model in sim_model.py."""
import os, re, subprocess, sys
import jc_core as C
from sim_model import loop, dut_diodes, dut_res, SRC
HERE = os.path.dirname(os.path.abspath(__file__)); NG = '/usr/bin/ngspice'
def ng(text):
    p = subprocess.run([NG, '-b', '/dev/stdin' if text else 'breakthrough.cir'], input=text, capture_output=True, text=True, cwd=os.path.join(HERE, 'netlists')); return p.stdout + p.stderr

# drive settings: pin source resistances and volts
MODE = {'LV': 'rhi=30 vhi=3.3 rlo=1e8 rsh=30', 'LO': 'rhi=1e8 vhi=0 rlo=30 vlo=3.3 rsh=1e8', 'HI': 'rhi=30 vhi=3.3 rlo=1e8 rsh=1e8'}
DUT = {'open (pad not wetted)': 'Rx pf pr 1g', 'one part, ESD diode': 'D1 pf pr ESD', 'two parts, two diodes': 'D1 pf pr ESD\nD2 pf pr ESD',
       'three parts': 'D1 pf pr ESD\nD2 pf pr ESD\nD3 pf pr ESD', 'red LED': 'D1 pf pr LEDR', 'short 0.05 ohm': 'Rx pf pr 0.05', 'short 10 ohm': 'Rx pf pr 10',
       'leak 200 ohm': 'Rx pf pr 200', '330 ohm resistor': 'Rx pf pr 330', '10 kohm pull-up': 'Rx pf pr 10k', 'bridge to a net with its own diode': 'Rx pf q 0.05\nD1 q pr ESD'}
def op(dut, mode, ron=70):
    t = f"* meter\n.include meter.inc\n.param ron={ron} {MODE[mode]}\n{DUT[dut]}\n.control\nop\nprint v(sa) v(sb) v(d) v(f)\nquit\n.endc\n.end\n"
    v = {k: float(x) for k, x in re.findall(r'^v\((\w+)\) = (\S+)', ng(t), re.M)}
    if len(v) != 4: raise RuntimeError(ng(t))
    return v['sa'] - v['sb'], (v['d'] - v['f']) / C.R_SENSE, v['sa']

def main():
    fail = 0; print('PART PATH, posts F and R, volts between posts and current as the meter reports them (after the muxes)')
    print(f"{'case':38s}{'mux':>4s}  {'0.1 mA range':>18s}  {'1 mA range':>18s}   decision   model-spice mV")
    rows = {}
    for d in DUT:
        for ron in (70, 160):
            v1, i1, _ = op(d, 'LO', ron); v2, i2, _ = op(d, 'HI', ron); k = C.classify(v1, i1, v2, i2); rows[d, ron] = (v1, i1, v2, i2, k); e = ''
            m = {'one part, ESD diode': dut_diodes([2.5e-14]), 'two parts, two diodes': dut_diodes([2.5e-14] * 2), '330 ohm resistor': dut_res(330)}.get(d)
            if m:
                e = '  '.join(f'{(loop(*SRC[q], ron, m)[0] - v) * 1000:+.2f}' for q, v in (('LO', v1), ('HI', v2)))
                fail += any(abs(float(x)) > 6 for x in e.split())
            print(f'{d:38s}{ron:4d}  {v1*1000:8.1f}mV {i1*1e6:6.1f}uA  {v2*1000:8.1f}mV {i2*1e6:6.1f}uA   {k:8s}  {e}')
    want = {'open (pad not wetted)': 'open', 'one part, ESD diode': 'diode', 'two parts, two diodes': 'diode', 'three parts': 'diode', 'red LED': 'led', 'short 0.05 ohm': 'short', '330 ohm resistor': 'res'}
    for d, k in want.items():
        for ron in (70, 160): fail += rows[d, ron][4] != k
    s = [rows[d, 70][0] for d in ('one part, ESD diode', 'two parts, two diodes', 'three parts')]
    print(f'step when an equal second / third part joins the net: {(s[0]-s[1])*1000:.1f} / {(s[1]-s[2])*1000:.1f} mV (pass limit {C.STEP_PASS*1000:.0f} mV)')
    print('\nSHORTS at 0.2 V'); print(f"{'case':38s}{'mux':>4s}  volts mV  current uA   ohms seen")
    for d in ('open (pad not wetted)', 'one part, ESD diode', 'short 0.05 ohm', 'short 10 ohm', 'leak 200 ohm', 'bridge to a net with its own diode'):
        for ron in (70, 160):
            v, i, _ = op(d, 'LV', ron); print(f'{d:38s}{ron:4d}  {v*1000:7.2f}  {i*1e6:9.2f}  {v/i if i > 1e-6 else float("inf"):10.2f}')
            if 'short 0.05' in d: fail += not v / i < 1
            if d.startswith(('open', 'one')): fail += i > 1e-6
    print('\nBREAKTHROUGH, comb post to tip, on minus off (threshold corresponds to %d ohm)' % C.R_CLOSED); vd = 3.3 * 77 / (1230 + 77)
    print('joint     leak pk   mains Hz  mux   dV mV    ohms seen   closed?   if sampled with the heater on, extra mV')
    for l in ng(None).splitlines():
        if l.startswith('ROW'):
            _, r, lk, f, ron, dv, hot = l.split(); dv = float(dv) / 1000; o = 1e9 if dv < 1e-3 else vd * C.R_TIP / dv - C.R_TIP - C.R_SENSE - C.R_MUX; c = o < C.R_CLOSED
            print(f'{r:8s}  {lk:7s}   {f:5s}    {ron:4s} {dv*1000:7.2f}   {o:10.4g}   {str(c):6s}    {float(hot):7.2f}'); fail += c != (r in ('0.5', '200')) and lk != '100u'
    print('\nCLAMPS'); r = subprocess.run([NG, '-b', 'faults.cir'], capture_output=True, text=True, cwd=os.path.join(HERE, 'netlists')).stdout
    print('\n'.join(l for l in r.splitlines() if l.startswith(('ROW rf', 'v(', 'i('))))
    print('\nspice checks failed:', fail); return fail
if __name__ == '__main__': sys.exit(1 if main() else 0)
