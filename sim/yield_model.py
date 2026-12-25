"""Unattended yield: a product works only if every step works. Compares open-loop, end-of-line test, and check-each-joint."""
import numpy as np
def product(p, n): return p**n
def loop(p, n, det=0.98, rework=0.9, tries=3, false_alarm=0.01, damage=0.02):
    """p: first-try step success. det: chance a bad joint is caught. rework: chance one retry fixes it."""
    bad=1-p; ship_bad=0; dead=0; attempts=1.0; state=bad
    for t in range(tries):
        caught=state*det; ship_bad+=state*(1-det)
        dead+=caught*damage; attempts+=caught
        state=caught*(1-damage)*(1-rework)
    dead+=state; ok=1-ship_bad-dead
    return ok**n, ship_bad, dead, attempts+false_alarm
if __name__=="__main__":
    print("joints  p_first  open-loop   +verify/rework")
    for n in (30,60,120,250):
        for p in (0.95,0.98,0.99,0.995,0.999):
            print(f"{n:5d}  {p:.3f}   {product(p,n):8.1%}   {loop(p,n)[0]:8.1%}")
    # what detection is needed for 95% units at p=0.97, 100 joints?
    for det in (0.9,0.95,0.98,0.99,0.995,0.999): print('det',det, f"{loop(0.97,100,det=det)[0]:.1%}", 'tries5 rework.95', f"{loop(0.97,100,det=det,rework=.95,tries=5,damage=.005)[0]:.1%}")
