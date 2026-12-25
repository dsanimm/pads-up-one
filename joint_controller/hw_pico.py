"""Thin hardware layer for Pico J (MicroPython on RP2040). No decisions here. Untested on hardware."""
import time
from array import array
from machine import Pin, I2C, ADC, SPI, Timer, UART, WDT
import pins as P

FSR = {4.096: 1, 2.048: 2, 1.024: 3, 0.256: 5}   # ADS1115 gain codes
#        address, mux code, range
CH = {'I': (P.ADS_METER, 0, 2.048), 'D': (P.ADS_METER, 4, 4.096), 'S': (P.ADS_METER, 6, 4.096), 'TIP': (P.ADS_METER, 7, 0.256),
      'TC': (P.ADS_IRON, 0, 0.256)}
NEXT_FINER = ((0.24, 0.256), (0.95, 1.024), (1.95, 2.048))

class HW:
    def __init__(s):
        s.heat = Pin(P.HEATER, Pin.OUT, value=0); s.pwr = Pin(P.PWR_EN, Pin.OUT, value=0); s.oe = Pin(P.SR_OE, Pin.OUT, value=1)
        s.hb = Pin(P.HEARTBEAT, Pin.OUT, value=0); s.liftp = Pin(P.LIFT_OUT, Pin.OUT, value=0); s.tip = Pin(P.TIP_SW, Pin.IN, Pin.PULL_UP)
        s.drv = [Pin(n, Pin.IN) for n in (P.DRV_HI, P.DRV_LO, P.DRV_SH)]
        s.spi = SPI(1, 10_000_000, sck=Pin(P.SR_CLK), mosi=Pin(P.SR_DATA)); s.latch = Pin(P.SR_LATCH, Pin.OUT, value=0)
        s.i2c = I2C(0, sda=Pin(P.SDA), scl=Pin(P.SCL), freq=400_000); s.adc = ADC(P.ADC_S); s.timer = Timer()
        s.sel = (None, None, None); s.gnd = (); s.vp = (); s.uart = None; s.off_at = time.ticks_us(); s.on = False
        s._ms = 0; s._last = time.ticks_ms(); s.t_frame = s._last; s._shift(); s.oe(0)
        try: s.i2c.writeto_mem(P.INA, 0, b'\x39\x9f')      # 32 V, +-320 mV (3.2 A in 0.1 ohm), 12 bit, continuous
        except OSError: pass
        s.wdt = WDT(timeout=1000)
    # time
    def now(s):
        t = time.ticks_ms(); s._ms += time.ticks_diff(t, s._last); s._last = t; return s._ms
    def sleep(s, ms): time.sleep_ms(ms)
    def frame_wait(s, ms):
        d = ms - time.ticks_diff(time.ticks_ms(), s.t_frame)
        if d > 0: time.sleep_ms(d)
        s.t_frame = time.ticks_ms()
    def frame_left(s, ms): return ms - time.ticks_diff(time.ticks_ms(), s.t_frame)
    # heartbeat comes from the main loop, never from a timer: a hung loop must look dead. on = the host may be trusted
    def beat(s, on=True):
        if on: s.hb.toggle()
        s.wdt.feed()
    # iron: a one-shot timer ends the pulse even if the main loop stalls; if the whole interpreter hangs, the watchdog and Pico S act
    def _off(s, _=None): s.heat(0); s.off_at = time.ticks_us(); s.on = False
    def heat_ms(s, ms):
        if ms <= 0: return
        s.on = True; s.timer.init(mode=Timer.ONE_SHOT, period=ms, callback=s._off); s.heat(1)
    def gap(s):
        """Wait until the heater has been off for 2 ms."""
        while s.on: time.sleep_us(100)
        d = 2000 - time.ticks_diff(time.ticks_us(), s.off_at)
        if 0 < d <= 2000: time.sleep_us(d)
    def tc(s):
        s.gap()
        try: return (s._ads(*CH['TC']) + s._ads(*CH['TC'])) / 2
        except OSError: return None
    # meter
    def _shift(s):
        s.spi.write(P.sr_word(*s.sel, gnd=s.gnd, pwr=s.vp).to_bytes(P.SR_BYTES, 'big')); s.latch(1); s.latch(0)
    def mux(s, f, snd, r):
        if (f, snd, r) == s.sel: return
        s.sel = (None, None, None); s._shift()                       # break before make
        s.sel = (f, snd, r); s._shift()
    def drive(s, mode):
        for p, v in zip(s.drv, {'OFF': (None, None, None), 'Z0': (0, None, 0), 'LV': (1, None, 0), 'LO': (None, 1, None), 'HI': (1, None, None)}[mode]):
            if v is None: p.init(Pin.IN)
            else: p.init(Pin.OUT, value=v)
        time.sleep_us(200)
    def _ads(s, addr, mux, fsr):
        s.i2c.writeto_mem(addr, 1, bytes((0x81 | mux << 4 | FSR[fsr] << 1, 0xE3)))   # single shot, 860 SPS
        time.sleep_us(1250); b = s.i2c.readfrom_mem(addr, 0, 2); v = b[0] << 8 | b[1]
        return (v - 65536 if v & 0x8000 else v) * fsr / 32768
    def read(s, ch):
        a, m, f = CH[ch]
        if ch == 'TIP': s.gap()
        v = s._ads(a, m, f)
        for lim, r in NEXT_FINER:                                    # re-read small values on a finer range
            if abs(v) < lim and r < f: return s._ads(a, m, r)
        return v
    def cap(s, n, us, drive):
        q = array('H', bytes(2 * n)); rd = s.adc.read_u16; t = time.ticks_us; df = time.ticks_diff
        if drive: s.drive(drive)
        t0 = t()
        for k in range(n):
            while df(t(), t0) < k * us: pass
            q[k] = rd()
        return q
    # product power
    def power(s, v_posts, g_posts): s.gnd = tuple(g_posts); s.vp = tuple(v_posts); s._shift(); s.pwr(1 if v_posts else 0)
    def power_off(s): s.pwr(0); s.vp = (); s._shift(); s.uart_off(); time.sleep_ms(20); s.gnd = (); s._shift()
    def amps_volts(s):
        b = s.i2c.readfrom_mem(P.INA, 1, 2); c = s.i2c.readfrom_mem(P.INA, 2, 2); i = b[0] << 8 | b[1]
        return (i - 65536 if i & 0x8000 else i) * 1e-4, ((c[0] << 8 | c[1]) >> 3) * 0.004
    # flash bridge
    def uart_on(s, baud): s.drive('OFF'); s.uart = UART(0, baud, tx=Pin(P.UART_TX), rx=Pin(P.UART_RX), rxbuf=2048, timeout=0)
    def uart_send(s, b): s.uart.write(b)
    def uart_recv(s): return s.uart.read(s.uart.any()) if s.uart.any() else b''
    def uart_off(s):
        if s.uart: s.uart.deinit(); s.uart = None
        Pin(P.UART_TX, Pin.IN); Pin(P.UART_RX, Pin.IN)
    # digital
    def tip_down(s): return s.tip() == 0
    def lift(s, v): s.liftp(1 if v else 0)
