"""Pin and channel map of the joint controller. Plain data, shared by hw_pico.py and the tests."""
# Pico J, GPIO numbers
UART_TX, UART_RX = 0, 1        # to the product: TX through 330R to the F bus, RX from the S node after its 4k7
HEATER = 2                     # 2N7002 -> high-side P-FET (high = heat). 10k pull-down
HEARTBEAT = 3                  # square wave to Pico S
SDA, SCL = 4, 5
DRV_HI, DRV_LO, DRV_SH = 6, 7, 8   # 1k2, 22k, 47R to drive node D
TIP_SW = 9                     # closed (low) when the iron slide has left its upper stop
SR_CLK, SR_DATA, SR_LATCH, SR_OE = 10, 11, 12, 13   # 11 x 74HCT595 at 5 V; OE and the six mux enables pulled up: all open at reset
PWR_EN = 14                    # 2N7002 -> master P-FET of the product supply. 10k pull-down
LIFT_OUT = 15                  # high = "lift now"; optional wire to a Klipper gcode_button, faster than USB
ADC_S = 26                     # same node as RX: S bus after 4k7
# I2C
ADS_METER, ADS_IRON, INA = 0x48, 0x49, 0x40     # meter: A0 = D, A1 = F, A2 = S, A3 = tip sleeve; iron: A0-A1 = thermocouple
# Shift chain, 88 bits = 11 chips. Bits 0-17 run the muxes: per bus 4 shared select lines plus one active-low enable per 4067
# (posts 0-15, 16-31). The rest are product power switches, because a 4067 cannot carry 0.5 A and jobs may power any post:
# one N-FET to 0 V and one P-FET to the switched 5 V rail per post.
SR_BYTES = 11
BUS = {'f': 0, 's': 6, 'r': 12}                  # first bit of each group: S0 S1 S2 S3 /EN_lo /EN_hi
GND_POSTS = {p: 18 + p for p in range(32)}        # active high. Leave posts out of these maps if their FET is not fitted
PWR_POSTS = {p: 50 + p for p in range(32)}        # active low
IDLE = 0
for _b in BUS.values(): IDLE |= 0b110000 << _b
for _b in PWR_POSTS.values(): IDLE |= 1 << _b

def sr_word(f=None, s=None, r=None, gnd=(), pwr=()):
    """Pattern for the shift chain."""
    w = IDLE
    for name, p in (('f', f), ('s', s), ('r', r)):
        if p is None: continue
        if not 0 <= p < 32: raise ValueError('post')
        b = BUS[name]; w |= (p & 15) << b; w &= ~(1 << (b + (5 if p > 15 else 4)))
    for p in gnd: w |= 1 << GND_POSTS[p]
    for p in pwr: w &= ~(1 << PWR_POSTS[p])
    return w
