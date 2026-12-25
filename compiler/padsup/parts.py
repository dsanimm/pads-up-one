"""Part library, drawn PADS-UP: what the camera sees in the pocket (mirror image of a datasheet view from the working face).
pad = (name, x, y, w, h, exits). exits: 'L','R','LR' or '*' (isolated pad, any direction). Pad rows run along Y so wires leave in +/-X.
Pin orders are checked against published pinouts by padsup/test_pins.py: run it after every edit here.
Sizes are for common modules; clones differ by a few tenths, so measure a batch and edit. z = height below the pad plane."""
from dataclasses import dataclass
@dataclass
class Part:
    name: str; w: float; d: float; h: float; pads: list
    window: tuple | None = None   # (x,y,w,h,'open'|'diffuse') in the front face
    key: bool = False             # push-button: gets a printed flexure key
    port: tuple | None = None     # (side, offset, width, height) opening in a wall
    bit: str = "n08"; last: bool = False; joined: tuple = ()   # pads already joined inside the part
    kind: str = "ic"; ident: str = ""; usd: float = 0.0; value: float | None = None   # ohm or uF
    proud: float = 1.0  # how far it stands above the pad plane
    pcb: float | None = None      # board thickness when the board, not the parts under it, must carry the module: it then rests on printed ledges
    hole: bool = False            # pads are plated through-holes
    hump: float | None = None     # half width (x) of the strip that really stands proud; None = everything between the pad rows. Measure yours
def side(names, x, y0, pitch, ex, pw=1.6, ph=1.5): return [(n, x, y0-i*pitch, pw, ph, ex) for i, n in enumerate(names)]
L = [
 Part("ESP32C3_MINI", 18.0, 22.5, 4.3, side("5V GND 3V3 IO4 IO3 IO2 IO1 IO0".split(), -7.62, 8.0, 2.54, "L")+side("IO5 IO6 IO7 IO8 IO9 IO10 IO20 IO21".split(), 7.62, 8.0, 2.54, "R"),
      port=("+y", 0, 9.6, 3.8), ident="chip id over UART", usd=2.6, proud=.2, pcb=1.0, hole=True),
 Part("RP2040_ZERO", 18.0, 23.5, 4.3, side("5V GND 3V3 IO29 IO28 IO27 IO26 IO15 IO14".split(), 7.62, 9.0, 2.54, "R")+side("IO0 IO1 IO2 IO3 IO4 IO5 IO6 IO7 IO8".split(), -7.62, 9.0, 2.54, "L"),
      port=("+y", 0, 9.6, 3.8), ident="flash id over UART/USB", usd=2.2, proud=.2, pcb=1.0, hole=True),
 Part("SHT31_BRK", 10.5, 13.0, 2.6, side("VIN GND SCL SDA".split(), -4.0, 3.81, 2.54, "L"), window=(1.8, 0, 3, 3, "open"), ident="i2c 0x44", usd=2.2, proud=.2, pcb=1.6, hole=True),
 Part("OLED096", 27.8, 27.3, 4.0, side("SDA SCL VCC GND".split(), 12.4, 3.81, 2.54, "R"), window=(-1.5, 0, 11.8, 22.5, "open"), bit="cup20", ident="i2c 0x3C", usd=2.3, hole=True, hump=8.0),
 Part("WS2812B", 5.0, 5.0, 1.6, [("VDD", 2.45, 1.65, 1.5, 1.0, "R"), ("DOUT", 2.45, -1.65, 1.5, 1.0, "R"), ("DIN", -2.45, 1.65, 1.5, 1.0, "L"), ("GND", -2.45, -1.65, 1.5, 1.0, "L")],
      window=(0, 0, 9, 9, "diffuse"), ident="current step", usd=0.06, proud=0),
 Part("TACT6", 6.2, 6.2, 5.0, [("1", -4.1, 2.25, 1.6, 1.2, "L"), ("1b", 4.1, 2.25, 1.6, 1.2, "R"), ("2", 4.1, -2.25, 1.6, 1.2, "R"), ("2b", -4.1, -2.25, 1.6, 1.2, "L")], key=True, joined=(("1", "1b"), ("2", "2b")), kind="switch", usd=0.05, proud=0),
 Part("AA_CELL", 51.0, 15.0, 5.4, [], last=True, bit="cup10", kind="cell", usd=0.35, proud=9.1),
 Part("CLIP_P", 5.0, 9.0, 5.2, [("1", 0, 0, 4, 4, "LR")], kind="clip", usd=0.06, proud=0),      # nickel-plated leaf, tab pre-bent flat; carries the cell's + end
 Part("CLIP_N", 5.0, 9.0, 5.2, [("1", 0, 0, 4, 4, "LR")], kind="clip", usd=0.06, proud=0),      # same with a coil spring; the - end
 Part("HUB", 3.0, 3.0, 1.5, [("1", 0, 0, 2.6, 2.6, "*")], kind="hub", usd=0.02, proud=0),
]
for n, span, u, k in [("C0805", 1.75, .02, "c")]:
    L.append(Part(n, 1.25, 2.0, .6 if k == "r" else 1.25, [("1", 0, span/2, 1.25, .45, "LR"), ("2", 0, -span/2, 1.25, .45, "LR")], kind=k, usd=u, proud=0, value=330 if k == "r" else 10))
for n, u, k, win in [("R1206", .01, "r", None), ("C1206", .03, "c", None), ("LED1206", .03, "led", (0, 0, 3, 3, "diffuse")), ("PTC1206", .06, "r", None), ("SS14_1206", .04, "d", None)]:
    L.append(Part(n, 1.6, 3.2, .6 if n == "R1206" else 1.1, [("1", 0, 1.3, 1.6, .6, "LR"), ("2", 0, -1.3, 1.6, .6, "LR")], window=win, kind=k, usd=u, proud=0, value={"PTC1206": .5, "R1206": 330, "C1206": 10}.get(n)))
LIB = {p.name: p for p in L}
