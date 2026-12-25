"""Recomputes every total from the csv files and compares with bom.md. Exit 1 on any mismatch. Usage: check_bom.py [folder]"""
import csv, os, re, sys
from decimal import Decimal as D, ROUND_HALF_UP
H = sys.argv[1] if len(sys.argv) > 1 else os.path.dirname(os.path.abspath(__file__)); bad = []
def ck(name, got, want):
    if got != want: bad.append(f"{name}: file says {got}, recomputed {want}")
def cents(x): return x.quantize(D("0.01"), ROUND_HALF_UP)
def load(f): return list(csv.DictReader(open(os.path.join(H, f))))
bom, con, cuts, old, chg = [load(f+".csv") for f in ("bom", "consumables", "cuts", "bom_before_costdown", "changes")]
md = open(os.path.join(H, "bom.md")).read()
def table(tag):
    """rows after the marker, as lists of cell text"""
    if f"<!-- {tag} -->" not in md: bad.append(f"table {tag} missing"); return []
    out = []
    for l in md.split(f"<!-- {tag} -->")[1].strip().splitlines():
        if not l.startswith("|"): break
        out.append([c.strip().replace("**", "") for c in l.strip().strip("|").split("|")])
    return out[2:]
def num(s): return D(re.search(r"-?[\d,]+\.\d\d", s)[0].replace(",", ""))
ids = [r["id"] for r in bom]; ck("duplicate ids", len(ids), len(set(ids)))
for r in bom:
    ck(r["id"]+" ext", D(r["ext_usd"]), cents(D(r["qty"])*D(r["unit_usd"])))
    if r["tier"] not in ("ABC", "AB", "B", "C", "ALT", "B-"): bad.append(f"{r['id']}: tier {r['tier']}")
    if r["price_status"] not in ("seen", "estimate") or (r["price_status"] == "seen") != r["url"].startswith("https://"): bad.append(f"{r['id']}: seen needs a url, estimate must not have one")
    if r["id"][0] == "S" and r["tier"] != "ABC": bad.append(f"{r['id']}: safety part missing from a build")
    if D(r["unit_usd"]) <= 0: bad.append(f"{r['id']}: no price")
for r in con: ck(r["id"]+" ext", D(r["ext_usd"]), cents(D(r["qty"])*D(r["unit_usd"])))
val = {r["id"]: cents(D(r["qty"])*D(r["unit_usd"])) for r in bom}
oval = {r["id"]: cents(D(r["qty"])*D(r["unit_usd"])) for r in old}; T4 = ("A", "B", "B-", "C")
OWN = {"D01", "D03", "D04", "D05"}            # B parts that B- replaces with D07 and your own PC
def inb(r, t):
    if r["tier"] == "ALT": return False
    if t == "B-": return r["id"] == "D07" or (r["tier"] in ("ABC", "AB", "B") and r["id"] not in OWN)
    return r["tier"] != "B-" and t in r["tier"]
def total(t, pick=lambda r: True): return sum(val[r["id"]] for r in bom if inb(r, t) and pick(r))
def formula(f): return sum(((-1 if g == "-" else 1)*(oval[i] if o else val[i] if i in val else D(i)) for g, o, i in re.findall(r"([+-]?)(OLD:)?([A-Z]\d\d|[\d.]+)", f)), D(0))
for r in bom: ck(r["id"]+" b_minus", r["b_minus"], "yes" if inb(r, "B-") else "no")
# what the cost-down may touch, and nothing else
now, was = {r["id"]: r for r in bom}, {r["id"]: r for r in old}; F = ("item", "qty", "unit_usd", "tier", "seller", "url")
CHANGED, REMOVED, ADDED = {"S05", "S06", "S12", "S18", "M07", "X04"}, {"S07"}, {"D07", "S31", "S32", "S33", "S34", "X08", "X09", "H26", "H27", "H28", "H29", "H30", "E15", "E16", "E17", "S35"}
ck("ids removed", set(was)-set(now), REMOVED); ck("ids added", set(now)-set(was), ADDED)
ck("lines changed", {i for i in now if i in was and any(now[i][k] != was[i][k] for k in F)}, CHANGED)
ck("old smoke pair kept as fallback", [val["X08"], val["X09"]], [oval["S06"], oval["S07"]])
for i in ("S01 S02 S03 S04 S08 S09 S10 S11 S13 S14 S15 S16 S17 S19 S20 S21 S22 S23 S24 S25 S26 S27 S28 S29 S30 M01 M05 H03".split()):
    ck(i+" protected", i in now and now[i]["tier"] == "ABC" and val[i] == oval[i], True)
for i, n in (("S05", "2"), ("S12", "2"), ("S32", "2")): ck(i+" quantity", now[i]["qty"], n)
for i in ("S05", "S06", "S12", "S18", "M07", "D07", "D03"): ck(i+" conditions in note", "CONDITIONS" in now[i]["note"], True)
rows = table("totals"); ck("rows in totals table", len(rows), 10)
want = [[total(t, lambda r, s=s: r["id"].startswith(s)) for t in T4] for s in "DMHESK"]
full = [total(t) for t in T4]; ship = [cents(x*15/100) for x in full]
want += [full, ship, [a+b for a, b in zip(full, ship)], [total(t, lambda r: r["price_status"] == "estimate") for t in T4]]
for r, w in zip(rows, want): ck("totals: "+r[0], [num(c) for c in r[1:]], w)
ck("sections add up", [sum(w[i] for w in want[:6]) for i in range(4)], full)
rows = table("consumables"); ck("consumables rows", len(rows), len(con)+1)
cw = [cents(D(r["qty"])*D(r["unit_usd"])) for r in con]
for r, w in zip(rows, cw+[sum(cw)]): ck("consumables: "+r[0], num(r[2]), w)
rows = table("comparison"); ck("comparison rows", len(rows), 3)
for r, w in zip(rows, [val["D01"]+val["X10"]+val["X12"], val["D01"]+val["X11"]+val["X12"], full[3]]): ck("comparison: "+r[0][:40], num(r[1]), w)
rows = table("cuts"); ck("cut rows", len(rows), len(cuts)+1); sv = [formula(k["formula"]) for k in cuts]
for k, s in zip(cuts, sv): ck(f"cut {k['n']}", D(k["saves_usd"]), s)
for r, s in zip(rows, sv): ck("cuts: "+r[1][:40], num(r[2]), s)
if len(rows) == len(cuts)+1: ck("all cuts", [num(rows[-1][2])]+[D(x.replace(",", "")) for x in re.findall(r"[\d,]+\.\d\d", rows[-1][3])], [sum(sv)]+[x-sum(sv) for x in full])
rows = table("changes"); cv = [formula(k["formula"]) for k in chg]; ck("change rows", len(rows), len(chg)+1)
for r, s in zip(rows, cv+[sum(cv)]): ck("changes: "+r[1][:40], num(r[2]), s)
before = [sum(oval[r["id"]] for r in old if r["tier"] != "ALT" and t in r["tier"]) for t in "ABC"]
ck("changes explain the new totals", [b-sum(cv) for b in before], [full[0], full[1], full[3]])
ck("B- explained", full[1]-full[2], sum(val[i] for i in OWN)-val["D07"])
ck("safety headline", num(re.search(r"The safety set costs [\d,.]+", md)[0]), total("A", lambda r: r["id"][0] == "S"))
if bad: print("\n".join("MISMATCH "+b for b in bad)); sys.exit(1)
print(f"OK: {len(bom)} lines, A {full[0]}, B {full[1]}, B- {full[2]}, C {full[3]}, safety {want[4][0]}, consumables {sum(cw)}")
