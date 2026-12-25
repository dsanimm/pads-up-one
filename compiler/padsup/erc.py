"""Does the product file make sense? Checked before anything is placed; returns plain-language faults. Knows the parts in today's library only."""
from .parts import LIB
from . import rules as R
NEED = {"ESP32C3_MINI": ["GND", "5V|3V3"], "RP2040_ZERO": ["GND", "5V|3V3"], "OLED096": ["GND", "VCC", "SCL", "SDA"], "SHT31_BRK": ["VIN", "GND", "SCL", "SDA"], "WS2812B": ["VDD", "GND", "DIN"], "TACT6": ["1|1b", "2|2b"], "CLIP_P": ["1"], "CLIP_N": ["1"]}
SERIAL = {"ESP32C3_MINI": ("IO21", "IO20", "IO9"), "RP2040_ZERO": ("IO0", "IO1", None)}
SUPPLY = {"5V", "3V3", "VDD", "VCC", "VIN"}
def erc(s):
    e = []; P, N = s["parts"], s["nets"]; W, D, H = s["size"]
    if any(c in str(s.get(k, "")) for k in ("name", "about") for c in "\n\r") or any("\n" in t for t in s.get("tests", [])): e.append("line break in a text field")
    bad = [f"{r}: unknown part {p['type']}" for r, p in P.items() if p["type"] not in LIB]+[f"{r}: a part name may not contain . or a space" for r in P if "." in r or " " in r]
    if bad: return e+bad
    pads = {f"{r}.{q[0]}" for r, p in P.items() for q in LIB[p["type"]].pads}; names = [n["name"] for n in N]; net = {}
    e += [f"two nets are called {n}" for n in sorted({n for n in names if names.count(n) > 1})]+[f"net {n['name']} has no pins" for n in N if not n["pins"]]
    for n in N:
        for k in n["pins"]:
            if k not in pads: e.append(f"net {n['name']}: no pad {k}")
            elif k in net: e.append(f"{k} is on two nets" if net[k] != n["name"] else f"{k} is listed twice in {n['name']}")
            net[k] = n["name"]
    if e and any("no pad" in q for q in e): return e
    for r, p in P.items():                                 # legs joined inside a part
        for g in LIB[p["type"]].joined:
            q = {net[f"{r}.{a}"] for a in g if f"{r}.{a}" in net}
            if len(q) > 1: e.append(f"{r}: legs {'/'.join(g)} are one piece of metal but sit on nets {sorted(q)}")
        for a in NEED.get(p["type"], [q[0] for q in LIB[p["type"]].pads]):
            if not any(f"{r}.{x}" in net for x in a.split("|")): e.append(f"{r}.{a} is not wired")
    kind = {}
    for k, n in net.items():
        r, a = k.split("."); t = LIB[P[r]["type"]]
        if t.kind == "ic" and a in ("GND",)+tuple(SUPPLY): kind.setdefault(n, {}).setdefault("GND" if a == "GND" else "supply", k)
    gnds = {n for n, v in kind.items() if "GND" in v}; sup = {n for n, v in kind.items() if "supply" in v}
    for n in gnds & sup: e.append(f"net {n} joins {kind[n]['GND']} to {kind[n]['supply']}: short")
    for r, p in P.items():
        t = LIB[p["type"]]; a, b = (net.get(f"{r}.{x}") for x in ("1", "2")); a = a or net.get(f"{r}.1b"); b = b or net.get(f"{r}.2b")
        if t.kind == "switch" and {a, b} & gnds and {a, b} & sup: e.append(f"{r} shorts {a} to {b} when pressed")
        if t.kind == "led":
            if a in gnds or b in sup: e.append(f"{r} is the wrong way round: pad 1 is the anode")
            if not any(k.split(".")[0] != r and LIB[P[k.split('.')[0]]["type"]].kind == "r" and (LIB[P[k.split('.')[0]]["type"]].value or 0) > 10 for k, n in net.items() if n in (a, b)): e.append(f"{r} has no series resistor")
        if t.port and (p.get("rot", 0) or p["at"][1]+t.d/2 < D-R.WALL_T-1.0): e.append(f"{r}: its USB port does not face the back wall opening")
        if R.DECK_Z+t.proud+.3 > H-R.LID_TOP+1e-6: e.append(f"{r} is taller than the inside of the lid")
    ctl = [r for r, p in P.items() if p["type"] in SERIAL]; f = s.get("flash")
    if not f: e.append("no flash block")
    else:
        for k in ("pwr", "gnd", "tx", "rx"):
            if f.get(k) not in names: e.append(f"flash.{k} names no net")
        for r in ctl[:1]:
            for k, pin in zip(("tx", "rx", "boot"), SERIAL[P[r]["type"]]):
                if pin and (f"{r}.{pin}" not in net or net[f"{r}.{pin}"] != f.get(k)): e.append(f"flash.{k} is not on {r}.{pin}")
    clips = {r: p for r, p in P.items() if LIB[p["type"]].kind == "clip"}; V = {}; edges = []
    for r, p in P.items():
        if LIB[p["type"]].kind != "cell": continue
        k = -1 if p.get("rot", 0) else 1; end = {}
        for pole, sx in (("P", -k), ("N", k)):                # rot 0: the + end is on the left, as in products/air_node.json
            x, y = p["at"][0]+sx*25.5, p["at"][1]; c = [c for c, q in clips.items() if abs(q["at"][0]-x) < 5.5 and abs(q["at"][1]-y) < 4]
            if not c: e.append(f"{r}: no clip at its {'+' if pole == 'P' else '-'} end")
            elif P[c[0]]["type"] != "CLIP_"+pole: e.append(f"{r}: its {'+' if pole == 'P' else '-'} end meets {c[0]}, the clip for the other pole")
            else: end[pole] = net.get(c[0]+".1")
        if len(end) == 2 and all(end.values()): edges.append((r, end["P"], end["N"]))
    for r, a, b in edges:                                      # voltage of every net from the cells; a loop that does not add up is a short
        V.setdefault(b, {}); V.setdefault(a, {})
    seen = {}
    for start in V:
        if start in seen: continue
        seen[start] = 0; todo = [start]
        while todo:
            n = todo.pop()
            for r, a, b in edges:
                for x, y, d in ((a, b, -1.5), (b, a, 1.5)):
                    if x == n:
                        if y not in seen: seen[y] = seen[x]+d; todo.append(y)
                        elif abs(seen[y]-seen[x]-d) > .1: e.append(f"{r}: the cells are shorted through net {y}") if f"{r}: the cells are shorted through net {y}" not in e else None
    return e
