"""Second look of padsup_link.py: when is it taken, and what counts in the end? No Klipper, no camera: both are stand-ins.  again_test.py"""
import sys, os; sys.dont_write_bytecode = True; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)) + '/..'); import padsup_link as L
cls = next(v for v in vars(L).values() if isinstance(v, type) and hasattr(v, '_look_once')); fails = 0
class CE(Exception): pass
def run(what, script, reach=lambda v: True):
    """script: one dict per look: the answer to judge, or {'views_err': text}. Returns (answer, looks taken, places flown to)."""
    o = object.__new__(cls); seen = []; flown = []; o.simulate = False; o.t_look = 1; o._settle = lambda: None; o._pos = lambda: (0., 0., 50.)
    o.printer = type('P', (), dict(command_error=CE, lookup_object=lambda s, n: type('G', (), dict(reset_last_position=lambda s: None))()))(); o.gcode = type('G', (), dict(respond_info=lambda s, t: None))()
    def fly(p):
        if not reach(p): raise CE('Move out of range')
        flown.append(tuple(p))
    def remote(method, timeout, step, again, **k):
        if step == 'views': seen.append(again); q = script[again]; return {'ok': False, 'err': q['views_err']} if 'views_err' in q else {'ok': True, 'err': '', 'views': [[again, 0, 30]]}
        return {'ok': True, 'err': ''} if step == 'shot' else dict(script[again])
    o._fly = fly; o._remote = remote; return o._look(dict(what=what, ref='U1', wire=None)), seen, flown
def say(ok, t):
    global fails; fails += not ok; print('PASS' if ok else 'FAIL', t)
no = lambda e: {'ok': False, 'err': e, 'seen': True}; yes = {'ok': True, 'err': '', 'dx': .1}
r, n, f = run('part', [yes]); say(r['ok'] and n == [0], 'a part seen at once is not looked at again')
r, n, f = run('part', [no('a'), yes]); say(r['ok'] and r['dx'] == .1 and n == [0, 1], 'refused once, seen from the second place: accepted, with the position from there'); say(f[-1] == (0., 0., 50.), 'the head goes back to where it started')
r, n, f = run('part', [no('a'), no('b'), no('c')]); say(not r['ok'] and r['err'] == 'c' and n == [0, 1, 2], 'refused three times: refused')
r, n, f = run('part', [{'ok': False, 'err': 'service down'}, yes]); say(not r['ok'] and n == [0], 'a service or camera fault is not looked at again')
r, n, f = run('part', [no('a'), {'views_err': 'x'}, yes]); say(r['ok'] and n == [0, 1, 2], 'a fault during the second look does not stop the third')
r, n, f = run('part', [no('a'), yes, yes], lambda v: v[0] == 0); say(not r['ok'] and r['err'] == 'a', 'other places out of reach: the first refusal stands')
for w in ('tray', 'lid', 'lid_bed', 'bed_clear', 'comb'): r, n, f = run(w, [no('a'), yes]); say(not r['ok'] and n == [0], f'{w}: one look only')
print('second look test:', 'all passed' if not fails else f'{fails} failed'); sys.exit(fails > 0)
