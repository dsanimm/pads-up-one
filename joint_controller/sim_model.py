"""Analytic model of the meter loop, checked against ngspice by run_spice.py and used by sim_test.py."""
import math
VT = 0.025852                 # 300 K
R1 = 1000.0; LV_V = 3.3 * 77 / 1307; LV_R = 1230 * 77 / 1307        # 47R + 30R pin, 1k2 + 30R pin
SRC = {'LV': (LV_V, LV_R), 'LO': (3.3, 22030.0), 'HI': (3.3, 1230.0), 'Z0': (0.0, 72.0)}

def dut_res(r): return lambda i: i * r
def dut_diodes(iss, n=1.05, rs=10.0, t=300.0):
    """Parallel junctions: v(i). Current shares follow the saturation currents, so rs counts with the sum of squared shares."""
    nvt = n * VT * t / 300; tot = sum(iss); r = rs * sum((q / tot) ** 2 for q in iss)
    return lambda i: nvt * math.log1p(i / tot) + i * r
def loop(vs, rsrc, ron, dut):
    """Source, sense resistor, two muxes, part. Returns (volts between posts, current, volts at F post)."""
    r = rsrc + R1 + 2 * ron; lo, hi = 0.0, vs / r
    for _ in range(40):
        i = (lo + hi) / 2
        if i * r + dut(i) > vs: hi = i
        else: lo = i
    v = dut(i); return v, i, v + i * ron
