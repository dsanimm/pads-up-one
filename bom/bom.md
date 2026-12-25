# Pads-Up One, rev C: priced bill of materials, after the cost-down

USD, checked 24 Dec 2026. Nothing has been built, and nothing has been ordered. Parts, sellers, links and the conditions for each substitute are in `bom.csv`. The version before the cost-down is `bom_before_costdown.csv` and `.md`. Safety wiring and tests: `safety_chain.md`.
`seen` = the price appeared in a web search result for that seller; shop pages could not be opened, so stock and current price are not confirmed. `EST` = my estimate, no source.
48 of 104 priced lines are EST.

## Totals

- A: add-on parts for a 220 mm printer you already own that runs Klipper
- B: cheapest complete new build (Ender-3 V3 SE, Pi Zero 2 W, cheapest suitable parts)
- (B-) cheapest if you own a PC and find a used donor: B with your own PC as Klipper host and a refurbished Ender-3 V3 SE. Both are optional and conditional (see D03 and D07 in the csv)
- C: recommended build (Klipper printer from the factory, metal-gear servos, small rails, hollow pick motor, documented camera, graded wire)

<!-- totals -->
| | A | B | (B-) | C |
|---|---:|---:|---:|---:|
| Donor printer and host | 0.00 | 215.40 | 129.15 | 239.00 |
| Motion and frame | 198.17 | 198.17 | 198.17 | 198.17 |
| Assembly head | 146.36 | 146.36 | 146.36 | 225.94 |
| Electronics and test comb | 105.06 | 105.06 | 105.06 | 105.06 |
| Safety set (all of it) | 565.78 | 565.78 | 565.78 | 565.78 |
| First wire and solder | 20.19 | 20.19 | 20.19 | 31.91 |
| **Parts total** | 1,035.56 | 1,250.96 | 1,164.71 | 1,365.86 |
| Allowance for shipping and duty, 15% (EST) | 155.33 | 187.64 | 174.71 | 204.88 |
| **With allowance** | 1,190.89 | 1,438.60 | 1,339.42 | 1,570.74 |
| of the parts total, EST lines | 305.55 | 314.55 | 305.55 | 297.55 |

**The safety set costs 565.78 in every build.** It is 55% of A, 45% of B, 49% of B- and 41% of C. It is the largest section, and no build here leaves any of it out.
Earlier review notes guessed 400 to 590 for the whole machine and 140 to 150 for safety. Priced line by line, the machine is about twice that and safety more than three times: a rigid lined box, ducting and a real alarm chain were undercounted.

## What the cost-down changed

**The parts totals went up, not down: +50.56 in A, B and C.** Accepted substitutes save 27.46. Two safety items that had no price, the parts from the design review (rev C) and the commissioning buzzer add 78.02.
Before: A 985.00, B 1,200.40, C 1,315.30. On the old scope, without these additions, the totals would be A 957.54, B 1,172.94, C 1,287.84.
B- is 86.25 below B: 60.00 on the donor and 26.25 on the host parts (9.00 of that EST).

<!-- changes -->
| Ref | Change | Saves | Conditions (short; full text in bom.csv) |
|---|---|---:|---|
| P5 | Two plastic-body door switches (S05), 12.00 each | 5.00 | One per door; opening the door pushes the plunger; positive opening confirmed; NO contact cross-checked |
| P6 | Same GFCI from the maker's shop (S18) | 7.95 | Manual-reset version only; must stay off after the plug is pulled |
| P4 | Two automotive relays with terminals (S12, S32) for the single heater relay | 6.00 | Bed alone on one, hotend + iron on the other; 28 V DC rating read first; separate driver from the loop; dead-rail check at every start |
| P3 | 24 V smoke detector (S06) and supervision relay (S31) for the mains alarm pair | -7.49 | Supervised supply, contact that opens on alarm, recent date, under 38 C at the ceiling, room alarm fitted |
| P12 | Cheaper PETG, 2 x 15.99 (M07) | 16.00 | Filament only, plates stay aluminium; dry it, test print; no heater, mains or beam-load parts |
| added | Room smoke alarm (S33), mandatory, was unpriced | -29.97 | Listed, own battery and sounder, on the room ceiling |
| added | Concrete pavers (S34), was unpriced | -20.00 | 300 mm clear of anything combustible |
| rev C | Parts the design review made necessary (needle, idler, knife, chute, strip base, meter board, drivers) | -25.05 | All EST; fixes for 14 review findings |
| H9 | Commissioning buzzer (S35) | -3.00 | A rule, not a saving: press start again every 15 min until all safety tests and 50 supervised hours are done |
| | **Net saving** | **-50.56** | negative = costs more |

- P3 is not a saving. With the supervision relay the review requires, it costs 7.49 more than the old pair. What it buys: two mains connections fewer, and a broken detector supply now stops the machine. If a condition fails, or price decides, go back to X08 + X09 (48.02) and supervise RM4 or test it monthly.
- P8 and P11 were accepted as 'buy nothing new': the box and the steel damper are unchanged.
- **Rejected and not applied:** P1 plug-in power relay, P2 5 V or 12 V adapter, P7 punched-angle box, P9 100 CFM booster fan, P10 printed airflow vane, P13 steel needles. Also refused: the printed Z plates in P12. S01, S04, S13, S14, S15, S19, S20, S24 to S27, M01, M05 and H03 stay.
- Search ran out of quota during this step. New prices found: S31 and S33. The other substitute prices come from the earlier cost review and were not seen again.

15% may be too low. Several cheap parts carry their own freight (examples: 9.99 on the relay, 3.20 on the ADC), and US duty-free entry for small parcels from China has ended. Sales tax is not included.

**Not included:** hand tools, a drill, a bench iron and multimeter for building it, a PC for the compiler and vision (in B- the same PC runs Klipper), spare motors, a second relay that would keep the duct fan running after a door or E-stop trip, and your time. If you are not competent with mains wiring, have the contactor box built by someone who is.

## What decides B and C

- B needs a printer you can actually find. The Ender-3 V3 SE is 169.00 at two or more shops. The Sovol SV07 has Klipper built in and would save about 15.26, but its price and stock listings contradict each other (179.99 at a marketplace, 189.00 at the maker, unavailable at Amazon, 'discontinued' in one database). If you find one, use it.
- The Pi Zero 2 W is sold out at many shops. A 1 GB Pi 4 at 45.00 adds 27.75.
- C costs 114.90 more than B. Most of it buys parts that decide whether joints and picks land in the same place twice.
- Measure the donor's uprights, nozzle offset and Z drive before buying anything else. If they do not match SPEC section 2, the beam plates change.
- The plug-in RCD S18 is a 120 V part. Elsewhere, replace it with a local one and reprice. The new smoke detector runs on 24 V, so it does not depend on the mains voltage.

## Consumables for one 50-joint sensor

Based on the `air_node` example: 51 product joints, 2.17 m of wire and 114.7 cm3 of plastic from the router and CAD at the time of writing. Rates are EST.

<!-- consumables -->
| Item | Quantity | USD | Basis |
|---|---:|---:|---|
| Copper wire 0.2 mm | 2.6 m | 0.21 | 2.17 m routed for air_node + coupon and scrap |
| Solder 0.4 mm | 0.8 g | 0.10 | about 1 mm3 per joint, doubled for posts, wiping and coupon |
| PETG | 115 g | 1.84 | tray + lid are 114.7 cm3 in CAD = 146 g if solid; light infill, plus purge |
| Iron tip wear | 55 joint | 0.10 | 3.80 tip, 2000 joints assumed |
| Wire nozzle wear | 55 joint | 0.08 | 13.77 nozzle, 10000 joints assumed |
| Comb board | 1 job | 0.40 | clip-in strip of 32 posts, one per product because tails stay on it |
| Wiper, blade, cup wear | 1 job | 0.05 | allowance |
| Electricity | 0.7 kWh | 0.13 | about 4 h print, 1.5 h assembly; use your own tariff |
| **Total per product** | | **2.91** | EST |

Plastic is most of it. Wire, solder, tip and nozzle wear together are about 0.49.  Tip life is the weakest number; count joints per tip on the bench.
Electronic parts are extra: about 8.72 for `air_node`, using the estimates in the part library. Failed products are also extra.

## Against separate machines

<!-- comparison -->
| Set | USD | What is still missing |
|---|---:|---|
| Printer 169.00 + LumenPnP v4 base 1,995.00 + lowest 4-axis soldering robot 2,280.00 | 4,444.00 | feeders (about 95 each), freight, wire laying, electrical test, closing, moving work between machines, fume extraction |
| Same, with the LumenPnP Basic Package 2,450.00 | 4,899.00 | feeders and the rest of the above |
| This design, build C | 1,365.86 | unbuilt and unproven |

- The soldering robot figure is a wholesale list price for a dip type (2,280 to 3,180); another supplier's sample was 6,800. A NeoDen YY1 pick-and-place was listed at 2,899.00.
- This is not like for like. Those are finished machines with support, they are much faster, and they work on circuit boards. This one makes one-off, low-density, hand-size products.
- The fair rival for most people is a printer (169.00), an ordered assembled board and closing the case by hand. That is far cheaper to start and better for dense or repeated designs. This machine only wins on same-day changes and on hands-off wiring, test and closing, if it works.

## Further cuts still open

<!-- cuts -->
| # | Cut | Saves | What you lose |
|---|---|---:|---|
| 1 | Two 24 x 36 in steel sheets instead of the lining roll (A, B, B-, C) | 17.74 | Allowed by the safety review only if: steel covers the WHOLE floor, turned up at the edges, with an offcut behind the parked iron and purge cup; every board joint is backed by frame metal and sealed with non-combustible material; frame, steel and door metal are bonded to earth; the box stands on the pavers with 300 mm clear. Walls are bare board: a deviation from SPEC. Cut board outdoors by scoring, silica-rated mask |
| 2 | V-wheels on the 2040 instead of the MGN12 rail (A, B, B-, C) | 28.00 EST | 16 for two wheel plates is EST. Loses stiffness under the iron and adds wheel flats and adjustment; only if tip deflection stays under 0.15 mm at 2 N |
| 3 | iPower 230 CFM fan with aluminium duct instead of S15 (A, B, B-, C) | 7.76 | 32.39 at Zoro was seen by the cost review, link not recorded. Only if safety-listed with the right voltage, at least 20 CFM measured at the tip duct, and S14 closes with the fan on and opens with the duct blocked |
| | **All 3, any build** | **53.50** | parts total falls to A 982.06, B 1,197.46, B- 1,111.21, C 1,312.36 |

Dropped from the earlier list: the angle-iron frame (rejected as P7) and the single floor sheet (does not cover the floor). The refurbished donor and your own PC are now build B-. None of the cuts above is applied in the totals.

Towing carriage B instead of driving it saves only about 5.21 before the latch, so it is not worth it.

**Do not save here:**
- The soft tent at 58.99. Door switches cannot work on a zip, it has no metal lining, and 700 x 750 leaves no room around a 720 x 700 machine.
- A bare gas sensor instead of the smoke alarm, one-pole mains switching, a printed airflow vane, or a carbon pad instead of the outdoor duct.
- Any of the interlocks, the separate safety board, or the second heater relay.

## Gaps in the spec found while pricing

- The safety loop needs 24 V before the main supply is on. Added S13.
- The two-pole contactor has no spare contact for latching. Added S04.
- The smoke detector does nothing without power. S31 now drops the loop if its supply fails.
- The room smoke alarm and the pavers were assumed but not priced. Added S33 and S34.
- The donor supply may not carry bed, hotend and iron at full power together: about 17 A (EST) is about 400 W at 24 V. Read its label, and do not heat the bed and the iron from cold at the same time.
- SPEC does not say how the duct fan is fed. `safety_chain.md` feeds it after the contactor: off on smoke, but also off after every other trip. Keeping it on for other faults needs one more relay (not priced).
- Flashing needs three signal posts connected at once, so I counted three 32-way switch buses (six modules). Product power must go through FETs.
- `joint_controller/circuit.md` section 8 lists about 10 to 14 of extra meter-board parts (EST) that are not in this BOM.
- 0.4 mm Sn-Cu-Ni solder is hard to buy in hobby amounts. A true SN100C spool in 0.38 mm was 62.74 for half a pound.
- The carbide nozzle's bore, the donor clearances and the DC rating of S12 must be checked before ordering.

## Checking the numbers

`make_md.py` writes this file from the csv files. `check_bom.py` recomputes everything on its own and exits with an error if any line, total or table disagrees, if a protected safety part changed price or vanished, or if a line changed that no accepted substitute covers.
