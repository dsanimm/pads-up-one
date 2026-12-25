# Safety chain: wiring and first tests

Paper design, 24 Dec 2026: not built, not tested. Ids are lines in `bom.csv`. 120 V; mains work only by someone competent. **[P]** = my proposal where review and SPEC were silent: have it checked.

## 1. Mains
Earthed outlet -> **S18** GFCI, manual reset -> **S19** fused inlet -> **S20** earthed metal box, then:
- **Always on:** **S13** 24 V supply. Feeds only the loop, the S board and the smoke detector.
- **Switched:** both poles of contactor **S01** -> donor supply and duct fan **S15** [P]. Do not make the Klipper pin `box_fan` the fan's only feed.

Earth bonds (**S21**): box, frame, bed, beam, lining, doors, and both 24 V minus lines, joined there.

## 2. The 24 V loop, one wire, in this order from S13 plus
| # | Block | When healthy | Opened by |
|---|---|---|---|
| 1 | S23 cut-offs under the bed, three in series | closed, one-shot | about 133 C; then replace |
| 2 | S02 E-stop | NC, closed | pressing it, until twisted free |
| 3, 4 | S05 door 1, S05 door 2 | NC, closed | door opening pushes the plunger and forces the contact apart |
| 5 | S06 smoke detector, auxiliary contact | closed in standby | smoke or its heat sensor |
| 6 | S31 relay, coil at the detector's far supply terminals | NO, held closed | detector supply lost or wire broken |
| 7 | S board relay K1 (driver Q1) | NO, held closed | any S board fault, hang or loss of power |
| 8 | S03 start button, parallel with S04 pole 1 | sealed by S04 | any gap in 1 to 7; never reseals by itself |
| 9 | S01 coil and S04 coil in parallel, diode on each -> S13 minus | energised | - |

S23 is first so that a short to the bed wiring bypasses only S23 [P]. Sleeve all loop wires. S03's second contact goes to the S board; hold it one second.

## 3. Heater rails, the second cut-off
- Donor 24 V -> 15 A fuse -> **K2** (S12, NO) -> bed only.
- Donor 24 V -> 7.5 A fuse -> **K3** (S12, NO) -> hotend, and through a 5 A fast fuse -> iron. No motors or boards here.
- Coil feed [P]: S13 plus -> S04 pole 2 -> K2 coil -> driver Q2; and S04 pole 2 -> airflow switch **S14** (closed only with airflow) -> K3 coil -> driver Q3. Q2 and Q3 are not Q1. One driver per coil: a shared one can fake an airflow signal. Mind coil polarity.
- The S board reads S14 at its K3 side (broken wire = no air) and reads both rails after the relays.
- Start: button -> S01 closes, K2 and K3 stay open -> fan, sensors, heartbeat good and both rails dead for 2 s -> K2 and K3 close.

## 4. When power goes
| Lost | Result |
|---|---|
| Mains, or GFCI trip | All off; springs lift the tools. GFCI stays off until Reset, then S03 is still needed. Only room alarm S33 still watches |
| S13 | Loop, S board and detector drop together: S01, K2, K3 open |
| Donor 24 V | Heaters and servos off, tools up, S board trips |
| Detector supply only | S31 opens the loop |
| S board | K1, K2, K3 open |
| PC or USB | Pico J drops the iron after 5 s of silence, Klipper boards stop their heaters. Pico J's heartbeat stops, so the S board trips too |

Smoke also stops the fan and damper S16 closes. So does an E-stop or door trip: keep away from fumes until the iron is cold. After smoke: make safe, GFCI Test, wait 10 s, Reset, S03.

## 5. Fault tests before the first unattended use
Attended, extinguisher at hand, S33 working. **Pass for every line: both rails 0 V, tools up, no restart without S03.** M = repeat monthly.

1. M: GFCI Test. Reset, pull the plug, put it back: must stay off.
2. M: E-stop during a move; release it.
3. M: open each door during a move. Then bridge the NC contact of an open door: start must be refused.
4. M: test smoke. Separately, pull the detector's supply wire at the far end.
5. Unplug S23. Heat one spare cut-off with hot air until it opens.
6. Short the iron MOSFET, then the hotend MOSFET: K3 must break real load current.
7. Short the bed MOSFET, separate thermometer on the bed. The S board has no bed sensor: at 110 C pull S23, K2 must break the load.
8. Bridge K2, then K3: start must be refused.
9. One S01 pole held closed (fitted with mains off): the donor supply must stay dead.
10. Block the duct; pull an S14 wire; stop the fan. Then measure at least 20 CFM at the tip duct, damper fitted.
11. Iron and hotend hot: pull USB, freeze the host, kill Klipper, reboot the PC, one at a time.
12. Hold the S board in reset; stop the heartbeat; unplug each thermocouple.
13. S13 off, USB in: the S board must be dead (USB 5 V line cut).
14. Cut mains with the tip down: springs alone must lift it.
15. Tape S03 down and power up: must not start.
16. Two-hour hot print: box ceiling under 38 C; feel for hot terminals, fuses and relays after unplugging.

Then 50 attended hours. Until both are done, leave `ATTEND_MS` in `main_s.py` at 15 minutes: S03 must be pressed again in time (buzzer S35 warns 2 minutes ahead) or K1, K2 and K3 open. After that, not while people sleep or the building is empty unless every item is fitted. Never unattended lithium steps.

## 6. Close these first
- **Now written, tested in simulation only:** the S board reads both rails, the iron after its MOSFET and the door contacts, and locks out when donor 24 V does not disappear after a stop (welded S01). Pico J stops its heartbeat when the host dies. Tests 5 to 12 above must still prove this on real wiring.
- **Data sheets to read:** S12 at 28 V DC for the exact part; S05 positive opening and 24 V DC rating; S14 set range; S06 contact in standby; S01 and S04 coil currents.
- **Donor supply:** does its label cover bed + iron + hotend? Does the donor board switch the minus side of bed and hotend? Set the S19 fuse from the label. Fan S15: confirm it is a 120 V type.
- **Build C:** bed voltage and power are unknown; no S12 there before they are known.
