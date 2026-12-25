"""Pico S main program (MicroPython). Untested on hardware. Supply: 24 V of S13 through its own 5 V converter, never USB (cut the USB 5 V line).
Pins, all sense inputs are "24 V = high" through 10k / 1k5 with a 3.3 V zener, so a broken wire reads dead:
 2 tip switch (own switch, low = down)     4 heartbeat from J through 1k     7 start button S03, second contact (low = pressed)
 5 airflow: K3 side of S14                 6 door 1, 21 door 2: NO contact to 0 V (low = door OPEN)
 3 iron, after its MOSFET    11 donor 24 V, after S01    12 bed rail, after K2    13 hotend rail, after K3    14 loop, just ahead of K1
 8 K1 loop relay (Q1)        9 K2 bed (Q2)              10 K3 hotend + iron (Q3). Active high, 10k pull-downs, one driver per coil
 15 buzzer (NPN): press S03 within 2 minutes
 16/17/18 = SPI0 MISO/CS sleeve/SCK, 20 = CS hotend, both MAX31855 with K thermocouples. 25 LED.
Prints one JSON line per change; a USB cable without 5 V reads it."""
import time, json
from machine import Pin, SPI, WDT
from safety_core import Safety

HIGH = {'iron': 3, 'air': 5, 'donor': 11, 'bed': 12, 'hot': 13, 'loop': 14}      # 24 V sense inputs
LOW = {'tip_down': 2, 'door1': 6, 'door2': 21, 'start': 7}                       # contacts to 0 V
RELAYS = (8, 9, 10)
ATTEND_MS = 15 * 60 * 1000      # commissioning: press S03 every 15 minutes while anything may be hot. Set to 0 only after all tests in
                                # bom/safety_chain.md section 5 and 50 supervised hours have passed; never for lithium steps

class In:
    def __init__(s):
        s.hi = {k: Pin(n, Pin.IN, Pin.PULL_DOWN) for k, n in HIGH.items()}; s.lo = {k: Pin(n, Pin.IN, Pin.PULL_UP) for k, n in LOW.items()}; s.hb = Pin(4, Pin.IN, Pin.PULL_DOWN)
        s.spi = SPI(0, 1_000_000, sck=Pin(18), mosi=Pin(19), miso=Pin(16)); s.cs = (Pin(17, Pin.OUT, value=1), Pin(20, Pin.OUT, value=1))
        s.gap = s.beat = False; s.t_off = time.ticks_us(); s.k = 0; s.next = time.ticks_ms()
        s.hi['iron'].irq(s._heat, Pin.IRQ_RISING | Pin.IRQ_FALLING); s.hb.irq(s._beat, Pin.IRQ_RISING | Pin.IRQ_FALLING)
    def _heat(s, p):
        t = time.ticks_us()
        if p(): s.gap = s.gap or time.ticks_diff(t, s.t_off) > 1000      # shorter blips are noise, not a gap
        else: s.t_off = t
    def _beat(s, p): s.beat = True
    def _tc(s, k):
        c = s.cs[k]; c(0); b = s.spi.read(4); c(1); v = b[0] << 8 | b[1]
        if v & 1 or b == b'\x00\x00\x00\x00' or b == b'\xff\xff\xff\xff': return None      # open, shorted or missing chip
        v >>= 2; return (v - 16384 if v & 8192 else v) * 0.25
    def read(s, now):
        i = {k: p() == 1 for k, p in s.hi.items()}
        for k, p in s.lo.items(): i[k] = p() == 0
        i['sleeve'] = i['hotend'] = None
        if time.ticks_diff(time.ticks_ms(), s.next) >= 0: s.next = time.ticks_add(time.ticks_ms(), 110); s.k ^= 1; i[('sleeve', 'hotend')[s.k]] = s._tc(s.k)
        i['iron_gap'], i['beat'] = s.gap, s.beat; s.gap = s.beat = False
        return i

def main():
    rel = [Pin(n, Pin.OUT, value=0) for n in RELAYS]; led = Pin(25, Pin.OUT); inp = In(); t = last = time.ticks_ms(); ms = 0
    core = Safety(0, ATTEND_MS); buz = Pin(15, Pin.OUT, value=0); wdt = WDT(timeout=300); old = None
    while True:
        t = time.ticks_ms(); ms += time.ticks_diff(t, last); last = t
        for p, v in zip(rel, core.step(ms, inp.read(ms))): p(v)
        led(core.st == 'ARMED' or ms // 250 & 1); buz(core.warn(ms) and ms // 500 & 1); wdt.feed(); new = (core.st, core.why, core.wait)
        if new != old: old = (core.st, list(core.why), list(core.wait)); print(json.dumps({'state': core.st, 'why': core.why, 'wait': core.wait, 'ms': ms}))
        time.sleep_ms(2)

if __name__ == '__main__': main()
