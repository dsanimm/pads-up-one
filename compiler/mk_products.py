import json
def P(n, **k): json.dump(dict(name=n, **k), open(f"products/{n}.json", "w"), indent=1)
P("air_node", size=[100, 122, 25], volts=5, up="+X", about="Wi-Fi temperature and humidity monitor: OLED display, button, status light, three AA cells or USB power",
  parts={"BT1": dict(type="AA_CELL", at=[43, 12.5]), "BT2": dict(type="AA_CELL", at=[43, 32.5], rot=180), "BT3": dict(type="AA_CELL", at=[43, 52.5]),
         **{f"J{i+1}{s}": dict(type="CLIP_P" if s == "P" else "CLIP_N", at=[43+(29 if (s == "P") == (i == 1) else -29), 12.5+20*i]) for i in range(3) for s in "PN"},
         "U1": dict(type="ESP32C3_MINI", at=[66, 108.75]), "DS1": dict(type="OLED096", at=[19, 92.0], slack=4), "U2": dict(type="SHT31_BRK", at=[88, 72.0], slack=8),
         "SW1": dict(type="TACT6", at=[50, 80.0], slack=7), "D1": dict(type="LED1206", at=[62, 78.0], slack=10), "R1": dict(type="R1206", at=[72, 78.0], slack=15), "C1": dict(type="C1206", at=[88, 96.0], slack=14), "F1": dict(type="PTC1206", at=[86, 18], slack=8), "D2": dict(type="SS14_1206", at=[86, 36], slack=10)},
  nets=[dict(name="GND", kind="gnd", amps=.5, pins=["U1.GND", "DS1.GND", "U2.GND", "D1.2", "SW1.2", "C1.1", "J3N.1"]),
        dict(name="CELL+", kind="supply", amps=.5, pins=["J1P.1", "F1.1"]), dict(name="CELL12", kind="supply", amps=.5, pins=["J1N.1", "J2P.1"]), dict(name="CELL23", kind="supply", amps=.5, pins=["J2N.1", "J3P.1"]),
        dict(name="FUSED", kind="supply", amps=.5, pins=["F1.2", "D2.1"]), dict(name="5V", kind="supply", amps=.5, pins=["D2.2", "U1.5V"]),
        dict(name="3V3", kind="supply", amps=.2, pins=["U1.3V3", "DS1.VCC", "U2.VIN", "C1.2"]),
        dict(name="SCL", kind="bus", pins=["U1.IO4", "DS1.SCL", "U2.SCL"]), dict(name="SDA", kind="bus", pins=["U1.IO3", "DS1.SDA", "U2.SDA"]),
        dict(name="LEDA", pins=["U1.IO6", "R1.1"]), dict(name="LEDK", pins=["R1.2", "D1.1"]), dict(name="KEY", pins=["U1.IO5", "SW1.1"]),      # IO0 to IO5 can wake an ESP32-C3 from deep sleep, IO6 cannot
        dict(name="TXD", pins=["U1.IO21"]), dict(name="RXD", pins=["U1.IO20"]), dict(name="BOOT", pins=["U1.IO9"])],
  flash=dict(pwr="5V", gnd="GND", tx="TXD", rx="RXD", boot="BOOT", image_mb=1.2), tests=["DS1 i2c 0x3C", "U2 i2c 0x44", "SW1 press", "D1 current step", "Wi-Fi beacon"])
keys = {f"SW{i+1}": dict(type="TACT6", at=[24+26*(i % 3), 20+24*(i//3)]) for i in range(6)}
P("macro_pad", size=[100, 90, 18], volts=5, up="+Y", about="Six-key USB macro pad with a light per row",
  parts={**keys, "U1": dict(type="RP2040_ZERO", at=[50, 76.25]), "D1": dict(type="LED1206", at=[20, 66], slack=4), "R1": dict(type="R1206", at=[30, 66], slack=10), "D2": dict(type="LED1206", at=[82, 66], slack=4), "R2": dict(type="R1206", at=[72, 66], slack=10)},
  nets=[dict(name="GND", kind="gnd", amps=.1, pins=["U1.GND"]+[f"SW{i+1}.2" for i in range(6)]+["D1.2", "D2.2"])]+
       [dict(name=f"K{i+1}", pins=[f"U1.{p}", f"SW{i+1}.1"]) for i, p in enumerate(["IO3", "IO4", "IO27", "IO2", "IO5", "IO26"])]+
       [dict(name="L1", pins=["U1.IO6", "R1.1"]), dict(name="L1K", pins=["R1.2", "D1.1"]), dict(name="L2", pins=["U1.IO15", "R2.1"]), dict(name="L2K", pins=["R2.2", "D2.1"]),
        dict(name="5V", kind="supply", amps=.3, pins=["U1.5V"]), dict(name="TXD", pins=["U1.IO0"]), dict(name="RXD", pins=["U1.IO1"])],
  flash=dict(pwr="5V", gnd="GND", tx="TXD", rx="RXD", boot=None, image_mb=.3), tests=[f"SW{i+1} press" for i in range(6)]+["D1 current step", "D2 current step"])
leds = {f"L{i+1}": dict(type="WS2812B", at=[17+20*(i % 4), 24+26*(i//4)], rot=0 if i < 4 else 180) for i in range(8)}
P("glow_tile", size=[100, 90, 17], volts=5, up="+Y", about="Wi-Fi colour light tile: eight addressable LEDs behind a printed diffuser, one button, USB power",
  parts={**leds, "U1": dict(type="ESP32C3_MINI", at=[50, 76.75]), "SW1": dict(type="TACT6", at=[80, 74], slack=5), "C1": dict(type="C1206", at=[70, 66], slack=12)},
  nets=[dict(name="GND", kind="gnd", amps=.45, pins=["U1.GND", "SW1.2", "C1.1"]+[f"L{i+1}.GND" for i in range(8)]), dict(name="5V", kind="supply", amps=.45, pins=["U1.5V", "C1.2"]+[f"L{i+1}.VDD" for i in range(8)]),
        dict(name="D0", pins=["U1.IO5", "L5.DIN"])]+[dict(name=f"D{i+1}", pins=[f"{a}.DOUT", f"{b}.DIN"]) for i, (a, b) in enumerate([("L5","L6"),("L6","L7"),("L7","L8"),("L8","L4"),("L4","L3"),("L3","L2"),("L2","L1")])]+
       [dict(name="KEY", pins=["U1.IO4", "SW1.1"]), dict(name="TXD", pins=["U1.IO21"]), dict(name="RXD", pins=["U1.IO20"]), dict(name="BOOT", pins=["U1.IO9"])],
  flash=dict(pwr="5V", gnd="GND", tx="TXD", rx="RXD", boot="BOOT", image_mb=1.2), tests=["SW1 press"]+[f"L{i+1} current step" for i in range(8)]+["Wi-Fi beacon"])
