"""bom.csv + consumables.csv + cuts.csv + changes.csv -> bom.md (compares with *_before_costdown.csv). Edit the csv files, run this, then run check_bom.py."""
import csv, os, re
from decimal import Decimal as D, ROUND_HALF_UP
H = os.path.dirname(os.path.abspath(__file__)); rd = lambda f: list(csv.DictReader(open(os.path.join(H, f))))
B, C, K = rd("bom.csv"), rd("consumables.csv"), rd("cuts.csv"); P = {r["id"]: D(r["ext_usd"]) for r in B}
O, CH = rd("bom_before_costdown.csv"), rd("changes.csv"); PO = {r["id"]: D(r["ext_usd"]) for r in O}
BU = ["A", "B", "B-", "C"]          # B- = b_minus column: B without D01, D03-D05, plus D07
def inb(r, t): return r["b_minus"] == "yes" if t == "B-" else r["tier"] not in ("ALT", "B-") and t in r["tier"]
def fval(f):
    """S26-X04-16.00 style sums; OLD:S06 = value before the cost-down"""
    return sum(((-1 if g == "-" else 1)*(PO[i] if o else P[i] if i in P else D(i)) for g, o, i in re.findall(r"([+-]?)(OLD:)?([A-Z]\d\d|[\d.]+)", f)), D(0))
q2 = lambda x: D(x).quantize(D(".01"), ROUND_HALF_UP); m = lambda x: f"{q2(x):,.2f}"
SEC = {"D": "Donor printer and host", "M": "Motion and frame", "H": "Assembly head", "E": "Electronics and test comb", "S": "Safety set (all of it)", "K": "First wire and solder"}
def tot(t, s=None, st=None): return sum((D(r["ext_usd"]) for r in B if inb(r, t) and (not s or r["id"][0] == s) and (not st or r["price_status"] == st)), D(0))
T = {t: tot(t) for t in BU}; AL = {t: q2(T[t]*D("0.15")) for t in BU}; TO = {t: sum(D(r["ext_usd"]) for r in O if r["tier"] != "ALT" and t in r["tier"]) for t in "ABC"}; con = sum(D(r["ext_usd"]) for r in C)
row = lambda name, f: f"| {name} | " + " | ".join(f(t) for t in BU) + " |"
nest = sum(1 for r in B if r["tier"] != "ALT" and r["price_status"] == "estimate"); nall = sum(1 for r in B if r["tier"] != "ALT")
sK = sum(D(k["saves_usd"]) for k in K); net = sum(fval(k["formula"]) for k in CH); swap = sum(fval(k["formula"]) for k in CH if k["id"] not in ("added", "rev C", "H9")); addd = swap-net; ssw = swap-fval("OLD:M07-M07")
old, bare, basic = P["D01"], P["D01"]+P["X10"]+P["X12"], P["D01"]+P["X11"]+P["X12"]
L = ["# Pads-Up One, rev C: priced bill of materials, after the cost-down", "",
"USD, checked 24 Dec 2026. Nothing has been built, and nothing has been ordered. Parts, sellers, links and the conditions for each substitute are in `bom.csv`. The version before the cost-down is `bom_before_costdown.csv` and `.md`. Safety wiring and tests: `safety_chain.md`.",
"`seen` = the price appeared in a web search result for that seller; shop pages could not be opened, so stock and current price are not confirmed. `EST` = my estimate, no source.",
f"{nest} of {nall} priced lines are EST.", "",
"## Totals", "", "- A: add-on parts for a 220 mm printer you already own that runs Klipper", "- B: cheapest complete new build (Ender-3 V3 SE, Pi Zero 2 W, cheapest suitable parts)",
"- (B-) cheapest if you own a PC and find a used donor: B with your own PC as Klipper host and a refurbished Ender-3 V3 SE. Both are optional and conditional (see D03 and D07 in the csv)", "- C: recommended build (Klipper printer from the factory, metal-gear servos, small rails, hollow pick motor, documented camera, graded wire)", "",
"<!-- totals -->", "| | A | B | (B-) | C |", "|---|---:|---:|---:|---:|"]
L += [row(n, lambda t, s=s: m(tot(t, s))) for s, n in SEC.items()]
L += [row("**Parts total**", lambda t: m(T[t])), row("Allowance for shipping and duty, 15% (EST)", lambda t: m(AL[t])), row("**With allowance**", lambda t: m(T[t]+AL[t])),
row("of the parts total, EST lines", lambda t: m(tot(t, None, "estimate"))), "",
f"**The safety set costs {m(tot('A','S'))} in every build.** It is {tot('A','S')/T['A']*100:.0f}% of A, {tot('B','S')/T['B']*100:.0f}% of B, {tot('B-','S')/T['B-']*100:.0f}% of B- and {tot('C','S')/T['C']*100:.0f}% of C. It is the largest section, and no build here leaves any of it out.",
"Earlier review notes guessed 400 to 590 for the whole machine and 140 to 150 for safety. Priced line by line, the machine is about twice that and safety more than three times: a rigid lined box, ducting and a real alarm chain were undercounted.", "",
"## What the cost-down changed", "",
f"**The parts totals went up, not down: +{m(-net)} in A, B and C.** Accepted substitutes save {m(swap)}. Two safety items that had no price, the parts from the design review (rev C) and the commissioning buzzer add {m(addd)}.",
f"Before: A {m(TO['A'])}, B {m(TO['B'])}, C {m(TO['C'])}. On the old scope, without these additions, the totals would be A {m(T['A']-addd)}, B {m(T['B']-addd)}, C {m(T['C']-addd)}.",
f"B- is {m(T['B']-T['B-'])} below B: {m(P['D01']-P['D07'])} on the donor and {m(P['D03']+P['D04']+P['D05'])} on the host parts ({m(P['D04']+P['D05'])} of that EST).", "",
"<!-- changes -->", "| Ref | Change | Saves | Conditions (short; full text in bom.csv) |", "|---|---|---:|---|"]
L += [f"| {k['id']} | {k['change']} | {m(fval(k['formula']))} | {k['condition']} |" for k in CH]
L += [f"| | **Net saving** | **{m(net)}** | negative = costs more |", "",
f"- P3 is not a saving. With the supervision relay the review requires, it costs {m(-fval('OLD:S06+OLD:S07-S06-S31'))} more than the old pair. What it buys: two mains connections fewer, and a broken detector supply now stops the machine. If a condition fails, or price decides, go back to X08 + X09 ({m(P['X08']+P['X09'])}) and supervise RM4 or test it monthly.",
"- P8 and P11 were accepted as 'buy nothing new': the box and the steel damper are unchanged.",
"- **Rejected and not applied:** P1 plug-in power relay, P2 5 V or 12 V adapter, P7 punched-angle box, P9 100 CFM booster fan, P10 printed airflow vane, P13 steel needles. Also refused: the printed Z plates in P12. S01, S04, S13, S14, S15, S19, S20, S24 to S27, M01, M05 and H03 stay.",
"- Search ran out of quota during this step. New prices found: S31 and S33. The other substitute prices come from the earlier cost review and were not seen again.", "",
"15% may be too low. Several cheap parts carry their own freight (examples: 9.99 on the relay, 3.20 on the ADC), and US duty-free entry for small parcels from China has ended. Sales tax is not included.", "",
"**Not included:** hand tools, a drill, a bench iron and multimeter for building it, a PC for the compiler and vision (in B- the same PC runs Klipper), spare motors, a second relay that would keep the duct fan running after a door or E-stop trip, and your time. If you are not competent with mains wiring, have the contactor box built by someone who is.", "",
"## What decides B and C", "",
f"- B needs a printer you can actually find. The Ender-3 V3 SE is {m(P['D01'])} at two or more shops. The Sovol SV07 has Klipper built in and would save about {m(P['D01']+P['D03']+P['D04']+P['D05']-P['X01'])}, but its price and stock listings contradict each other ({m(P['X01'])} at a marketplace, {m(P['X02'])} at the maker, unavailable at Amazon, 'discontinued' in one database). If you find one, use it.",
f"- The Pi Zero 2 W is sold out at many shops. A 1 GB Pi 4 at {m(P['X03'])} adds {m(P['X03']-P['D03'])}.",
f"- C costs {m(T['C']-T['B'])} more than B. Most of it buys parts that decide whether joints and picks land in the same place twice.",
"- Measure the donor's uprights, nozzle offset and Z drive before buying anything else. If they do not match SPEC section 2, the beam plates change.",
"- The plug-in RCD S18 is a 120 V part. Elsewhere, replace it with a local one and reprice. The new smoke detector runs on 24 V, so it does not depend on the mains voltage.", "",
"## Consumables for one 50-joint sensor", "",
"Based on the `air_node` example: 51 product joints, 2.17 m of wire and 114.7 cm3 of plastic from the router and CAD at the time of writing. Rates are EST.", "",
"<!-- consumables -->", "| Item | Quantity | USD | Basis |", "|---|---:|---:|---|"]
L += [f"| {r['item']} | {r['qty']} {r['unit']} | {m(D(r['ext_usd']))} | {r['basis']} |" for r in C]
L += [f"| **Total per product** | | **{m(con)}** | EST |", "",
f"Plastic is most of it. Wire, solder, tip and nozzle wear together are about {m(sum(D(r['ext_usd']) for r in C if r['id'] in ('C1','C2','C4','C5')))}."
"  Tip life is the weakest number; count joints per tip on the bench.",
"Electronic parts are extra: about 8.72 for `air_node`, using the estimates in the part library. Failed products are also extra.", "",
"## Against separate machines", "",
"<!-- comparison -->", "| Set | USD | What is still missing |", "|---|---:|---|",
f"| Printer {m(old)} + LumenPnP v4 base {m(P['X10'])} + lowest 4-axis soldering robot {m(P['X12'])} | {m(bare)} | feeders (about 95 each), freight, wire laying, electrical test, closing, moving work between machines, fume extraction |",
f"| Same, with the LumenPnP Basic Package {m(P['X11'])} | {m(basic)} | feeders and the rest of the above |",
f"| This design, build C | {m(T['C'])} | unbuilt and unproven |", "",
f"- The soldering robot figure is a wholesale list price for a dip type (2,280 to 3,180); another supplier's sample was 6,800. A NeoDen YY1 pick-and-place was listed at {m(P['X13'])}.",
"- This is not like for like. Those are finished machines with support, they are much faster, and they work on circuit boards. This one makes one-off, low-density, hand-size products.",
f"- The fair rival for most people is a printer ({m(old)}), an ordered assembled board and closing the case by hand. That is far cheaper to start and better for dense or repeated designs. This machine only wins on same-day changes and on hands-off wiring, test and closing, if it works.", "",
"## Further cuts still open", "",
"<!-- cuts -->", "| # | Cut | Saves | What you lose |", "|---|---|---:|---|"]
L += [f"| {k['n']} | {k['cut']} | {m(D(k['saves_usd']))}{' EST' if k['price_status']=='estimate' else ''} | {k['loses']} |" for k in K]
L += [f"| | **All {len(K)}, any build** | **{m(sK)}** | parts total falls to "+", ".join(f"{t} {m(T[t]-sK)}" for t in BU)+" |", "",
"Dropped from the earlier list: the angle-iron frame (rejected as P7) and the single floor sheet (does not cover the floor). The refurbished donor and your own PC are now build B-. None of the cuts above is applied in the totals.", "",
f"Towing carriage B instead of driving it saves only about {m(P['M03']+P['M06']/3)} before the latch, so it is not worth it.", "",
"**Do not save here:**", f"- The soft tent at {m(P['X06'])}. Door switches cannot work on a zip, it has no metal lining, and 700 x 750 leaves no room around a 720 x 700 machine.",
"- A bare gas sensor instead of the smoke alarm, one-pole mains switching, a printed airflow vane, or a carbon pad instead of the outdoor duct.", "- Any of the interlocks, the separate safety board, or the second heater relay.", "",
"## Gaps in the spec found while pricing", "",
"- The safety loop needs 24 V before the main supply is on. Added S13.", "- The two-pole contactor has no spare contact for latching. Added S04.", "- The smoke detector does nothing without power. S31 now drops the loop if its supply fails.", "- The room smoke alarm and the pavers were assumed but not priced. Added S33 and S34.", "- The donor supply may not carry bed, hotend and iron at full power together: about 17 A (EST) is about 400 W at 24 V. Read its label, and do not heat the bed and the iron from cold at the same time.",
"- SPEC does not say how the duct fan is fed. `safety_chain.md` feeds it after the contactor: off on smoke, but also off after every other trip. Keeping it on for other faults needs one more relay (not priced).",
"- Flashing needs three signal posts connected at once, so I counted three 32-way switch buses (six modules). Product power must go through FETs.",
"- `joint_controller/circuit.md` section 8 lists about 10 to 14 of extra meter-board parts (EST) that are not in this BOM.", "- 0.4 mm Sn-Cu-Ni solder is hard to buy in hobby amounts. "+f"A true SN100C spool in 0.38 mm was {m(P['X05'])} for half a pound.", "- The carbide nozzle's bore, the donor clearances and the DC rating of S12 must be checked before ordering.", "",
"## Checking the numbers", "", "`make_md.py` writes this file from the csv files. `check_bom.py` recomputes everything on its own and exits with an error if any line, total or table disagrees, if a protected safety part changed price or vanished, or if a line changed that no accepted substitute covers.", ""]
open(os.path.join(H, "bom.md"), "w").write("\n".join(L))
