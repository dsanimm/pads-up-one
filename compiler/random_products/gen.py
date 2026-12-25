"""Random but reasonable products for the Pads-Up compiler, and bad ones made by breaking a small good one. Same seed, same file."""
import sys, os, json, random, copy, math; HERE = os.path.dirname(os.path.abspath(__file__)); ROOM = float(os.environ.get("ROOM", 12));  sys.path.insert(0, os.path.dirname(HERE)); JOINT_AREA = float(os.environ.get("JOINT_AREA", 200)); LANE = float(os.environ.get("LANE", 2.0))
from padsup.model import Product; from padsup.parts import LIB; from padsup.erc import erc; from padsup.place import deficits
PINS = {"ESP32C3_MINI": ["IO4", "IO3", "IO2", "IO1", "IO0", "IO5", "IO6", "IO7", "IO8", "IO10"], "RP2040_ZERO": ["IO29", "IO28", "IO27", "IO26", "IO15", "IO14", "IO2", "IO3", "IO4", "IO5", "IO6", "IO7", "IO8"]}
def good(seed, stats=None):
    rnd = random.Random(seed); plan = rnd.choice([0]*7+[2, 3]), rnd.randint(2, 14)      # what is in the product is fixed first, then sizes and layouts are tried
    for tries in range(4000):
        s = one(rnd, seed, *plan)
        if s is None: continue
        if stats is not None: stats["drawn"] = stats.get("drawn", 0)+1
        p = Product(copy.deepcopy(s))
        if any(q.net and q.exits in ("L", "R") and (q.x-4.5 if q.exits == "L" else p.W-q.x-4.5) < ROOM for q in p.pads.values()): stats is not None and stats.update(room=stats.get("room", 0)+1); continue
        W, D, _ = s["size"]; J = sum(len(x["pins"]) for x in s["nets"]); free = W*D-sum(LIB[q["type"]].w*LIB[q["type"]].d for q in s["parts"].values())
        def no(k): stats is not None and stats.update({k: stats.get(k, 0)+1})
        if free/J < JOINT_AREA: no("tight"); continue                                    # at least as much free deck per joint as the densest sample product (glow_tile, 199)
        fx = {r for r, q in s["parts"].items() if not q.get("slack")}; f = copy.deepcopy(s); f["parts"] = {r: f["parts"][r] for r in fx}; f["nets"] = [dict(n, pins=k) for n in f["nets"] for k in [[k for k in n["pins"] if k.split(".")[0] in fx]] if k]
        if max(deficits(Product(f)).values(), default=0) > LANE: no("lanes"); continue    # parts that may not move leave each other the 8 mm (to a side wall 12 mm) that the planner asks for, less 2 as in glow_tile
        assert not erc(s), erc(s)
        s["gen"].update(free_cm2=round(free/100, 1), free_mm2_per_joint=round(free/J), joints=J)
        if p.check(): no("rule check"); continue             # a sensible author fixes what the rule check reports before asking for a build
        s["gen"]["draws"] = tries+1; return s
    raise RuntimeError(f"seed {seed}: no layout")
def one(rnd, seed, cells, n):
    W = rnd.choice(range(90 if cells else 60, 101, 5)); D = rnd.choice([*range(90 if cells else 60, 171, 10), 174]); loose = rnd.random() < .5
    ctl = rnd.choice(list(PINS)); t = LIB[ctl]; P = {}; N = []; io = PINS[ctl][:]; tests = []
    def net(name, *pins, **k): N.append(dict(name=name, **k, pins=list(pins)))
    def put(ref, typ, at, slack=None, rot=0): P[ref] = dict(type=typ, at=at, **({"slack": slack} if slack else {}), **({"rot": rot} if rot else {}))
    def spot(typ, gap, rot, lo=12):
        q = LIB[typ]; k = -1 if rot else 1; one_way = [(k*a[1], a[5] if not rot else {"L": "R", "R": "L"}[a[5]]) for a in q.pads if a[5] in ("L", "R")]
        if ROOM and typ != "TACT6": need_l, need_r = max([ROOM+4.5-x for x, e in one_way if e == "L"], default=0), max([ROOM+4.5+x for x, e in one_way if e == "R"], default=0)
        elif ROOM: need_l = need_r = ROOM+8.6
        else: need_l = need_r = 0
        for _ in range(60):
            a, b = max(4+q.w/2, need_l), W-max(4+q.w/2, need_r)
            if a > b: return None
            x, y = round(2*rnd.uniform(a, b))/2, round(2*rnd.uniform(max(lo, 4+q.d/2), D-4-q.d/2))/2
            if all(abs(x-p["at"][0]) >= (q.w+LIB[p["type"]].w)/2+gap or abs(y-p["at"][1]) >= (q.d+LIB[p["type"]].d)/2+gap for p in P.values()): return [x, y]
    def add(ref, typ, gap, slack=None, rots=(0,)):
        rot = rnd.choice(rots); at = spot(typ, gap, rot)
        if at is None: return False
        put(ref, typ, at, slack, rot); return True
    m = max(6+t.w/2, ROOM+13)
    if m > W/2: return None
    put("U1", ctl, [rnd.choice(range(math.ceil(m), int(W-m)+1)), D-2-t.d/2]); gnd, v5, v3 = ["U1.GND"], ["U1.5V"], ["U1.3V3"]; amps = .3
    if cells:
        cx = rnd.choice([43, 43, W-47]); cx = max(cx, 43)
        for i in range(cells):
            flip = i % 2; y = 12.5+18*i; put(f"BT{i+1}", "AA_CELL", [cx, y], rot=180 if flip else 0); put(f"J{i+1}P", "CLIP_P", [cx+(29 if flip else -29), y]); put(f"J{i+1}N", "CLIP_N", [cx+(-29 if flip else 29), y])
        for i in range(cells-1): net(f"CELL{i+1}{i+2}", f"J{i+1}N.1", f"J{i+2}P.1", kind="supply", amps=.3)
        gnd.append(f"J{cells}N.1")
        if not add("F1", "PTC1206", 2.5, 12): return None
        net("CELL+", "J1P.1", "F1.1", kind="supply", amps=.3)
        if cells == 3:
            if not add("D9", "SS14_1206", 2.5, 12): return None
            net("FUSED", "F1.2", "D9.1", kind="supply", amps=.3); v5.append("D9.2")
        else: v3.append("F1.2")
    n = n if not cells else 14; big = 10 if loose else None; i2c = []
    if rnd.random() < .45 and len(P) < n and add("DS1", "OLED096", 5, big, (0, 180)): i2c.append("DS1"); gnd.append("DS1.GND"); v3.append("DS1.VCC"); tests.append("DS1 i2c 0x3C")
    if rnd.random() < .45 and len(P) < n and add("U2", "SHT31_BRK", 5, big, (0, 180)): i2c.append("U2"); gnd.append("U2.GND"); v3.append("U2.VIN"); tests.append("U2 i2c 0x44")
    if i2c: a, b = io.pop(rnd.randrange(len(io))), io.pop(rnd.randrange(len(io))); net("SCL", f"U1.{a}", *[r+".SCL" for r in i2c], kind="bus"); net("SDA", f"U1.{b}", *[r+".SDA" for r in i2c], kind="bus")
    kinds = rnd.choices(["led", "key", "ws", "cap"], [3, 4, 2, 1], k=20); ws = []; c = dict(led=0, key=0, ws=0, cap=0)
    for k in kinds:
        if len(P) >= n or len(N) >= 11 or len(io) < 2: break
        i = c[k]+1
        if k == "led" and len(P)+2 <= n:
            if not add(f"D{i}", "LED1206", 3, 8 if loose else 5, (0, 180)): continue
            if not add(f"R{i}", "R1206", 3, 15): del P[f"D{i}"]; continue
            net(f"LA{i}", f"U1.{io.pop(rnd.randrange(len(io)))}", f"R{i}.1"); net(f"LK{i}", f"R{i}.2", f"D{i}.1"); gnd.append(f"D{i}.2"); tests.append(f"D{i} current step"); c[k] += 1
        elif k == "key" and add(f"SW{i}", "TACT6", 5, 8 if loose else 5): net(f"KEY{i}", f"U1.{io.pop(rnd.randrange(len(io)))}", f"SW{i}.1"); gnd.append(f"SW{i}.2"); tests.append(f"SW{i} press"); c[k] += 1
        elif k == "ws" and add(f"L{i}", "WS2812B", 6, big): ws.append(f"L{i}"); gnd.append(f"L{i}.GND"); v5.append(f"L{i}.VDD"); tests.append(f"L{i} current step"); amps += .04; c[k] += 1
        elif k == "cap" and c["cap"] < 2 and add(f"C{i}", "C1206", 3, 12): gnd.append(f"C{i}.1"); (v3 if rnd.random() < .5 else v5).append(f"C{i}.2"); c[k] += 1
    if len(P) < 2: 
        if not add("C1", "C1206", 3, 12): return None
        gnd.append("C1.1"); v3.append("C1.2")
    if ws:
        net("WS0", f"U1.{io.pop(rnd.randrange(len(io)))}", ws[0]+".DIN")
        for a, b in zip(ws, ws[1:]): net(f"WS{ws.index(b)}", a+".DOUT", b+".DIN")
    N.insert(0, dict(name="GND", kind="gnd", amps=round(amps, 2), pins=gnd)); N.append(dict(name="5V", kind="supply", amps=round(amps, 2), pins=v5))
    if len(v3) > 1: N.append(dict(name="3V3", kind="supply", amps=.2, pins=v3))
    tx, rx = ("IO21", "IO20") if ctl[0] == "E" else ("IO0", "IO1"); net("TXD", "U1."+tx); net("RXD", "U1."+rx)
    if ctl[0] == "E": net("BOOT", "U1.IO9")
    if len(N) > 16 or len(P) > 14: return None
    if sum(LIB[p["type"]].w*LIB[p["type"]].d for p in P.values()) < float(os.environ.get('FILL', .07))*W*D: return None      # nobody draws a huge case for two parts
    if len(P) < n-1 and len(N) < 11 and not cells: return None
    H = 25 if cells else rnd.choice([17, 18, 20]); area = sum(LIB[p["type"]].w*LIB[p["type"]].d for p in P.values())/(W*D)
    return dict(name=f"g{seed:04d}", size=[W, D, H], volts=5, up="+Y", about=f"fuzz product, seed {seed}", parts=P, nets=N, flash=dict(pwr="5V", gnd="GND", tx="TXD", rx="RXD", boot="BOOT" if ctl[0] == "E" else None, image_mb=1.0), tests=tests,
                gen=dict(seed=seed, loose=loose, cells=cells, fill=round(area, 3), pads=sum(len(x["pins"]) for x in N)))
# ---------- bad products: one break each. want = what a careful compiler should do
def base():
    n = [("GND", ["U1.GND", "D1.2", "SW1.2"], dict(kind="gnd", amps=.2)), ("5V", ["U1.5V", "C1.2"], dict(kind="supply", amps=.2)), ("LA", ["U1.IO5", "R1.1"], {}), ("LK", ["R1.2", "D1.1"], {}), ("KEY", ["U1.IO4", "SW1.1"], {}), ("TXD", ["U1.IO21"], {}), ("RXD", ["U1.IO20"], {}), ("BOOT", ["U1.IO9"], {})]
    s = dict(name="base", size=[70, 70, 18], volts=5, up="+Y", about="small lamp with a button",
        parts=dict(U1=dict(type="ESP32C3_MINI", at=[35, 56.75]), SW1=dict(type="TACT6", at=[52, 20], slack=5), D1=dict(type="LED1206", at=[17, 18], slack=5), R1=dict(type="R1206", at=[17, 30], slack=10), C1=dict(type="C1206", at=[56, 38], slack=10)),
        nets=[dict(name=a, **k, pins=b) for a, b, k in n], flash=dict(pwr="5V", gnd="GND", tx="TXD", rx="RXD", boot="BOOT", image_mb=1.0), tests=["SW1 press", "D1 current step"]); s["nets"][0]["pins"].append("C1.1"); return s
def cellbase():
    s = base(); s["size"] = [90, 100, 25]; s["parts"]["U1"]["at"] = [45, 86.75]; s["parts"]["SW1"]["at"] = [70, 62]; s["parts"]["D1"]["at"] = [20, 62]; s["parts"]["R1"]["at"] = [20, 74]; s["parts"]["C1"]["at"] = [74, 80]
    s["parts"].update(BT1=dict(type="AA_CELL", at=[43, 12.5]), BT2=dict(type="AA_CELL", at=[43, 30.5], rot=180), J1P=dict(type="CLIP_P", at=[14, 12.5]), J1N=dict(type="CLIP_N", at=[72, 12.5]), J2P=dict(type="CLIP_P", at=[72, 30.5]), J2N=dict(type="CLIP_N", at=[14, 30.5]))
    s["nets"][0]["pins"].append("J2N.1"); s["nets"] += [dict(name="CELL12", kind="supply", amps=.2, pins=["J1N.1", "J2P.1"]), dict(name="BAT", kind="supply", amps=.2, pins=["J1P.1", "U1.3V3"])]; return s
def bads():
    out = []; N = lambda s, n: next(q for q in s["nets"] if q["name"] == n)
    def B(name, why, f, b=base): s = b(); s["name"] = "b_"+name; r = f(s); s = r if isinstance(r, dict) else s; s["bad"] = why; out.append(s)
    def rmnet(s, *n): s["nets"] = [q for q in s["nets"] if q["name"] not in n]
    B("overlap_fixed", "two fixed parts share the same place", lambda s: s["parts"]["SW1"].update(at=[35, 50], slack=0))
    B("overlap_slack", "small part drawn on top of the module, slack too small to escape", lambda s: s["parts"]["C1"].update(at=[35, 57], slack=3))
    def two(s): s["size"] = [70, 120, 18]; s["parts"] = dict(U1=dict(type="RP2040_ZERO", at=[35, 106.25]), U2=dict(type="RP2040_ZERO", at=[35, 40])); s["nets"] = [dict(name="GND", kind="gnd", pins=["U1.GND", "U2.GND"])]+[dict(name=f"{u}{q.name}" if False else f"{u}_{q[0]}", pins=[f"{u}.{q[0]}"]) for u in ("U1", "U2") for q in LIB["RP2040_ZERO"].pads if q[0] != "GND"]; s["flash"] = dict(pwr="U1_5V", gnd="GND", tx="U1_IO0", rx="U1_IO1", boot=None); s["tests"] = []
    B("too_many_nets", "35 nets, comb has 32 posts", two)
    def many60(s): s["size"] = [70, 60, 18]; s["parts"] = dict(U1=dict(type="RP2040_ZERO", at=[35, 46.25])); s["nets"] = [dict(name="N_"+q[0], pins=["U1."+q[0]]) for q in LIB["RP2040_ZERO"].pads]; s["flash"] = dict(pwr="N_5V", gnd="N_GND", tx="N_IO0", rx="N_IO1", boot=None); s["tests"] = []
    B("too_many_for_board", "18 nets on a 60 deep tray that only 17-18 posts can reach", many60)
    def posts(s): two(s); s["size"] = [100, 60, 18]; s["parts"] = dict(U1=dict(type="RP2040_ZERO", at=[27, 46.25]), U2=dict(type="RP2040_ZERO", at=[70, 46.25])); s["nets"] = s["nets"][:25]
    B("too_few_posts", "25 nets, but a 60 deep tray faces only 18 comb posts", posts)
    B("pin_two_nets", "U1.IO4 is on KEY and LA", lambda s: N(s, "LA")["pins"].append("U1.IO4"))
    B("pin_twice_same_net", "U1.GND listed twice in GND", lambda s: N(s, "GND")["pins"].append("U1.GND"))
    B("part_too_big", "display wider than the 30 mm board", lambda s: (s.update(size=[30, 70, 18]), s["parts"].update(DS1=dict(type="OLED096", at=[15, 25], slack=5))) and None)
    B("board_too_big", "120 x 200 board, limit 100 x 174", lambda s: s.update(size=[120, 200, 18]))
    B("led_backwards", "LED anode on GND, cathode on the resistor: never lights", lambda s: (N(s, "GND")["pins"].__setitem__(1, "D1.1"), N(s, "LK").update(pins=["R1.2", "D1.2"])) and None)
    B("short_5v_gnd", "U1.5V and U1.GND in one net", lambda s: (N(s, "GND")["pins"].append("U1.5V"), N(s, "5V").update(pins=["C1.2"])) and None)
    B("short_via_switch", "5V on SW1.1b, the leg joined inside the switch to KEY's SW1.1", lambda s: N(s, "5V")["pins"].append("SW1.1b"))
    B("short_key_5v_gnd", "button straight across 5V and GND: a press shorts the supply", lambda s: (N(s, "5V")["pins"].append("SW1.1"), rmnet(s, "KEY")) and None)
    B("missing_flash_net", "flash.tx names a net that does not exist", lambda s: rmnet(s, "TXD"))
    B("no_flash_block", "no flash block at all", lambda s: s.pop("flash") and None)
    B("flash_wrong_pin", "TXD wired to IO7, not to the serial pin", lambda s: N(s, "TXD").update(pins=["U1.IO7"]))
    B("boot_missing", "ESP32 with no BOOT net: cannot be put in flash mode", lambda s: (rmnet(s, "BOOT"), s["flash"].update(boot=None)) and None)
    B("module_no_gnd", "controller GND left unwired", lambda s: (N(s, "GND")["pins"].remove("U1.GND"), None)[1])
    B("switch_half_wired", "SW1 has only one side wired", lambda s: (N(s, "GND")["pins"].remove("SW1.2"), None)[1])
    B("ws_no_vdd", "WS2812B without VDD", lambda s: (s["parts"].update(L1=dict(type="WS2812B", at=[52, 32], slack=4)), N(s, "GND")["pins"].append("L1.GND"), s["nets"].append(dict(name="WS", pins=["U1.IO3", "L1.DIN"])), None)[3])
    B("led_no_resistor", "LED from 5V to GND with no resistor", lambda s: (s["parts"].pop("R1"), rmnet(s, "LA", "LK"), N(s, "5V")["pins"].append("D1.1"), None)[3])
    B("unknown_part", "part type not in the library", lambda s: s["parts"]["C1"].update(type="NE555"))
    B("old_0805", "0805 resistor, taken out of the library in rev C", lambda s: s["parts"]["R1"].update(type="R0805"))
    B("deep_180", "180 deep tray, allowed in rev B, over the 174 limit of rev C", lambda s: (s["size"].__setitem__(1, 180), s["parts"]["U1"].update(at=[35, 166.75])) and None)
    B("unknown_pin", "pin IO99 does not exist", lambda s: N(s, "KEY").update(pins=["U1.IO99", "SW1.1"]))
    B("rot_90", "module turned 90 degrees", lambda s: s["parts"]["U1"].update(rot=90))
    B("lid_too_low", "12 mm high case", lambda s: s["size"].__setitem__(2, 12))
    B("volts_48", "48 V product", lambda s: s.update(volts=48))
    B("front_edge", "fixed button joints 4 mm from the front wall", lambda s: s["parts"]["SW1"].update(at=[52, 8], slack=0))
    B("usb_not_at_wall", "module in the middle of the tray: USB port cannot be reached", lambda s: (s["size"].__setitem__(1, 100), None)[1])
    B("usb_faces_front", "module turned 180: USB points away from the opening", lambda s: s["parts"]["U1"].update(rot=180))
    B("duplicate_net_name", "two nets called KEY", lambda s: s["nets"].append(dict(name="KEY", pins=["U1.IO3"])))
    B("empty_net", "a net with no pins", lambda s: s["nets"].append(dict(name="NC", pins=[])))
    B("newline_in_about", "a line break in the description must not become a machine command", lambda s: s.update(about="lamp\nCOOL_BED T=27"))
    B("cell_reversed", "second AA cell turned round against its clips", lambda s: (s["parts"]["BT2"].pop("rot"), None)[1], cellbase)
    B("cell_no_clip", "one cell clip missing", lambda s: (s["parts"].pop("J1P"), N(s, "BAT").update(pins=["U1.3V3"]), None)[2], cellbase)
    B("cell_low_lid", "AA cells under a 17 mm lid (needs 17.7)", lambda s: s["size"].__setitem__(2, 17), cellbase)
    B("cells_shorted", "both ends of the cell stack on GND", lambda s: (N(s, "GND")["pins"].append("J1P.1"), rmnet(s, "BAT"), None)[2], cellbase)
    def i2c(s, v="3V3", ty="SHT31_BRK"): s["parts"].update(U2=dict(type="SHT31_BRK", at=[14, 60], slack=5)); N(s, "GND")["pins"].append("U2.GND"); s["nets"] += [dict(name="SCL", kind="bus", pins=["U1.IO3", "U2.SCL"]), dict(name="SDA", kind="bus", pins=["U1.IO2", "U2.SDA"])]; s["size"] = [100, 100, 18]; s["parts"]["U1"]["at"] = [60, 86.75]; N(s, "5V")["pins"].append("U2.VIN") if v == "5V" else s["nets"].append(dict(name="3V3", kind="supply", pins=["U1.3V3", "U2.VIN"]))
    B("volts_12", "12 V product: the tester supplies 5 V only", lambda s: s.update(volts=12))
    B("i2c_5v", "sensor fed from 5 V pulls the controller's pins to 5 V", lambda s: i2c(s, "5V"))
    B("i2c_crossed", "SCL and SDA crossed at the sensor", lambda s: (i2c(s), N(s, "SCL").update(pins=["U1.IO3", "U2.SCL"]), s["parts"].update(DS1=dict(type="OLED096", at=[30, 30], slack=5)), N(s, "GND")["pins"].append("DS1.GND"), N(s, "3V3")["pins"].append("DS1.VCC"), N(s, "SCL")["pins"].append("DS1.SDA"), N(s, "SDA")["pins"].append("DS1.SCL"), None)[-1])
    B("i2c_clash", "two sensors with one address on one bus", lambda s: (i2c(s), s["parts"].update(U3=dict(type="SHT31_BRK", at=[14, 40], slack=5)), N(s, "GND")["pins"].append("U3.GND"), N(s, "3V3")["pins"].append("U3.VIN"), N(s, "SCL")["pins"].append("U3.SCL"), N(s, "SDA")["pins"].append("U3.SDA"), None)[-1])
    B("test_nonsense", "a test of a part that is not there", lambda s: s["tests"].append("SW9 press"))
    B("test_wrong_kind", "an I2C test of a button", lambda s: s["tests"].append("SW1 i2c 0x44"))
    # the same breaks again where another fault of the test product hid the planted one
    B("v_board_too_big", "only fault: 120 x 200 board, USB at the back wall", lambda s: (s.update(size=[120, 200, 18]), s["parts"]["U1"].update(at=[35, 186.75])) and None)
    def big(s): s["size"] = [30, 110, 18]; s["parts"]["U1"]["at"] = [15, 96.75]; s["parts"] = dict(U1=s["parts"]["U1"], DS1=dict(type="OLED096", at=[15, 40], slack=5)); s["nets"] = [dict(name="GND", kind="gnd", pins=["U1.GND", "DS1.GND"]), dict(name="5V", kind="supply", pins=["U1.5V"]), dict(name="3V3", kind="supply", pins=["U1.3V3", "DS1.VCC"]), dict(name="SCL", pins=["U1.IO4", "DS1.SCL"]), dict(name="SDA", pins=["U1.IO3", "DS1.SDA"]), dict(name="TXD", pins=["U1.IO21"]), dict(name="RXD", pins=["U1.IO20"]), dict(name="BOOT", pins=["U1.IO9"])]; s["tests"] = []
    B("v_part_too_big", "only fault: a fully wired display 27.8 wide in a tray 26 wide inside", big)
    def many(s): two(s); s["size"] = [100, 170, 18]; s["parts"]["U1"]["at"] = [27, 156.25]; s["parts"]["U2"]["at"] = [72, 156.25]
    B("v_too_many_nets", "only fault: 35 nets, comb has 32 posts", many)
    B("v_rot_90", "only fault: a resistor turned 90 degrees", lambda s: s["parts"]["R1"].update(rot=90))
    B("v_short_5v_gnd", "only fault: C1 across one net, 5V pin joined to GND on a tray without the lamp and button", lambda s: ([s["parts"].pop(k) for k in ("SW1", "D1", "R1")], rmnet(s, "LA", "LK", "KEY"), s["nets"][0].update(pins=["U1.GND", "U1.5V", "C1.1"]), N(s, "5V").update(pins=["C1.2", "U1.3V3"]), s.update(tests=[])) and None)
    for q in (base(), cellbase()): q["name"] = "ctl_"+("cells" if "BT1" in q["parts"] else "base"); q["control"] = True; out.append(q)
    return out
if __name__ == "__main__":
    import collections; os.makedirs(HERE+"/products", exist_ok=True); st = {}; a, b = int(sys.argv[1]), int(sys.argv[2]); G = [good(i, st) for i in range(a, b)]; B_ = bads() if "--bad" in sys.argv else []
    for s in G+B_: json.dump(s, open(f"{HERE}/products/{s['name']}.json", "w"), indent=1)
    q = lambda k: (lambda v: (v[0], v[len(v)//2], v[-1]))(sorted(k)); print(st, "bad", len(B_)); print("parts", q(len(s["parts"]) for s in G), "nets", q(len(s["nets"]) for s in G), "joints", q(s["gen"]["joints"] for s in G), "free % of footprint", q(round(100-100*s["gen"]["fill"]) for s in G), "free cm2", q(s["gen"]["free_cm2"] for s in G), "free mm2 per joint", q(s["gen"]["free_mm2_per_joint"] for s in G), "with cells", sum(s["gen"]["cells"] > 0 for s in G))
