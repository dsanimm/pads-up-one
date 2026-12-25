# Pads-Up One: design spec, revision C

A desktop 3D printer that also builds, wires, flashes, tests, closes and ejects the electronics product it prints.
Human jobs: load stock, take products out of the bin. Nothing here has been built yet; every number marked (est) needs a bench test.
Rev A and rev B were attacked by reviewers. Sections 7 and 8 list what changed. REVC.md holds the full wiring contract; JOB_FORMAT.md the commands. This is simulation and calculation only.

## 1. Principles
1. FACE-DOWN, PADS-UP. The front face prints on the bed. Displays, LEDs, keys sit in pockets facing out, so every pad faces up.
2. MEASURE, THEN WIRE. A camera finds the real pads; wire paths are recomputed to them.
3. INSULATED COPPER WIRE IS THE CIRCUIT. 0.2 mm solderable polyurethane wire (2UEW, class 155). Wires may cross. No layers, no vias, no board order.
4. EVERY WIRE STARTS AT THE TEST COMB. A 32-post comb clipped to the bed edge moves with the product. Each net's first joint is its own post.
   So every net stays connected to the meter, the power supply and the flasher, with all tools up. Tails are cut at the very end.
5. PRINT ONCE, THEN BUILD, NEVER BURY. Every joint stays reachable until the lid snaps on.
6. NOTHING HOT AFTER A CELL IS FITTED. Snap hooks, not melted posts.

## 2. Machine geometry (mm)
X right, Y back, Z up. Origin = front-left corner of the 220 x 220 bed, bed surface Z=0. Bed moves in Y; beam moves in Z.
All tools and the print nozzle share ONE Y line (within 1 mm), so no bed travel is lost.

| Item | Value |
|---|---|
| Donor | 220 mm Klipper bed-slinger. Uprights assumed at X = -80..-40 and X = 270..310 (measure yours) |
| Beam | 2040 extrusion, 40 mm side vertical, 620 long, X = -155..+465, mounted in FRONT of the uprights on two new Z-carriage plates |
| Rail | MGN12, 600 long, X = -145..+455, two MGN12H blocks |
| Carriage A (print) | donor hotend, 70 wide. Range X = -122..+220. Parks -122 |
| Carriage B (assembly) | head 100 W x 70 D x 130 H, datum needle/iron point, plate spans datum -48..+52. Datum range X = -36..+430. Parks +430. Mass limit 1.2 kg |
| Min spacing A nozzle to B datum | 90 |
| X motors | X1 at left end (belt in top slot), X2 at right end (belt in bottom slot) |
| Ballast | wire spool, pump, valve and solder reel hang on the beam's left end (about 0.5 kg), which keeps the left Z nut loaded |
| Test comb | 32 posts at 3.0 pitch, PCB strip 16 x 100, clipped to the bed's right edge: posts at X = 230, Y = 62..155 (trays are centred on Y = 108.5), top at Z = 0, level with the bed, so nothing on the print head can hit it. The strip clips into a base with notched rails and is swapped for every product, because the cut tails stay on it. Moves with the bed |
| Stock turntable | FIXED to the frame, disc dia 180, centre X = 412, Y on the tool line, top at Z = 0. One 28BYJ-48 through a printed 4:1 gear, always approached from one direction |
| Turntable sectors | low sector (nothing above Z=+4) sits under the parked head while printing: dry brass-wool wiper, purge cup, coupon/calibration target. Other sectors: pocket trays for modules, passives, displays, cells, tool-bit dock (nozzle, 10 mm bellows cup, 20 mm cup, knife) |
| Eject | bumper on carriage A with two faces, 20 in front of and 18 behind the nozzle: it also breaks the lid loose and centres it front to back; bed as ram: product drops 22 mm onto two slats beside the Y rail, next forward stroke pushes it out the front; 9 g servo gate stays level until the bed has reached the front, then tips to PASS or REJECT for 3 s. A rejected open product goes first; the suction tool then carries its lid to the same place, because the slats only reach under the right half of the bed |
| Envelope | about 720 W x 700 D x 560 H |

### Assembly head
Stowed tips sit 6 above the print nozzle, deployed tips 6 below it. Working stroke 15 for iron and needle (est). At least 65 from deployed tip to beam underside.
Springs hold every tool UP; a 9 g servo pushes it down, so power loss lifts the iron. The iron tip also has a 0.3-0.5 N compliance spring.

| Tool | dX | What |
|---|---|---|
| J iron | 0 | T12 cartridge, small hollow bevel (BC2), leaning 35 deg toward the front, slides along its own axis. 0.4 mm cored Sn-Cu-Ni solder through a rigid 0.6 mm guide ending 5 mm from the tip, on the same slide |
| W needle | -3 or +3 | bent 21G blunt needle, 0.82 mm outside, 0.5 bore; mouth 0.4 above the pads at a joint. Rocks +/-6 deg between two hard stops so it can stand on EITHER side of the joint. The wire crosses the pad because the needle stands opposite the side the wire came from |
| W feeder/snip | on W | small geared motor, servo-lifted, spring-limited idler (open: brake sets 10-20 cN; closed: feeds tails, holds the wire for the pull test and slips under 1 N), blade swings 4 below the mouth and leaves a ready 4 mm tail |
| P pick | -30 | vacuum tube with rotation, stows 16 up, magnetic bit holder: N08 nozzle, 10 and 20 mm cups, sprung rolling knife |
| C camera | +32 | 5 MP USB, focus locked, focus by Z, ring light |

Electronics: donor board (print axes, beds, Z). Three $4 Picos:
 M (Klipper MCU): X2, rotation, wire feed, solder feed, turntable steppers on step/dir modules; servos; pump; valve; lights.
 J (joint controller): owns the iron heater and thermocouple, the meter, comb muxes, product power switch and UART flash bridge.
 S (safety): shares nothing with M and J. Own thermocouples on iron sleeve and hotend, tip-down timer, heartbeat, airflow switch, opens the heater relay.

### Safety (minimum set, all in the base price)
Latching contactor coil loop in series: E-stop, two door switches, smoke alarm relay, S board; manual restart only. Second DC relay on the heater rail.
Tip duct plus whole-box suction, vented OUTDOORS; airflow switch gates the iron (enamel can release isocyanates). 24 V negative bonded to earth; RCD outlet.
Metal lining, metal purge cup, spool outside. Lithium cells: attended step only. Default portable power is AA cells; default otherwise USB. During commissioning someone must press the start button again every 15 minutes or the heat goes off; that rule may be lifted only after the tests in bom/safety_chain.md and 50 supervised hours.

## 3. Process
0 SELF-CHECK coupon joint: spool ohms, tip leakage, tug force, wetting time, tool offsets.
1 PRINT tray (right half) and lid (left half) on one plate. Hold the bed at 45-50 C afterwards so the tray stays put.
2 INSPECT tray. 3 PLACE parts pads-up from the turntable. 4 PRESS into crush ribs / latch. 5 MEASURE pads.
5b CORRECT: the camera measures each part where it landed; ALIGN shifts every joint of that part (refused above 0.40).
6 WIRE net by net: comb post joint (long fixed dwell) -> pegs -> pad joint -> ... -> last pad -> snip.
   Pad joint: iron forms bead on wire, meter sees enamel break through, fixed wet time, lift, freeze, part-side electrical check, 0.8-1.0 N in-plane tug while recording, re-check, photo.
   Order: GND, then supply, buses, signals. Wipe between wires. Up to 12 product joints per wire. Plated holes get 9 mm of solder, flat pads 2.5.
   Failure ladder: reheat without solder -> reheat with little solder -> second wire -> replace part -> reject.
7 SHORTS after every net (32-way matrix, 0.2 V). 8 POWER through the comb, current-limited; flash; device IDs; button press (pick nozzle pushes switch body onto its key); LED/display current steps.
9 CUT tails with the knife bit on the printed anvil bar. 10 repeat self-test over radio/USB. 11 CELLS (AA) into spring contacts. 12 LID on by cup, pressed until hooks snap.
13 COOL to 25-28 C, EJECT to PASS or REJECT. Next job.

## 4. Product rules (the compiler enforces all of these)
| Rule | Value |
|---|---|
| Footprint | tray up to 100 x 174 outside; the lid prints beside it on the same plate, 2.3 larger on every side (the bed width and travel set the limits) |
| Tray | deck (pad plane) at Z = 7.0 above the front face; walls up to 8.0 above deck; nothing placed before wiring stands more than 8 above deck |
| Lid | deep lid printed open side DOWN, ceiling bridged between ribs at most 35 apart. Ribs 1.7 thick bridge at most 40 between feet; a foot has width squared x length of at least 17 mm3; outer rib ends start above the tray walls, where the lid wall carries them; walls between cells carry the lid over batteries. Every tray and lid is checked layer by layer: nothing may start in mid-air, and every loose piece needs 1.5 times the grip it uses (padsup/printcheck.py). Total product height up to 45 |
| Pad exits | wires leave pads in +X or -X: pad rows run along Y. Exception: isolated pads with 6 mm clear on one X side |
| Front clearance | joints at least 10 from the front (-Y) wall, because the iron leans forward |
| Pitch | 1.27 min; parts 1206 or larger; no fitted headers, leads or flex tails |
| Joint surroundings | well 1.0 deep, 1.0 wide, 2.0 on the wire side; 1206 parts lie on a full floor with narrow wells beside them; circuit boards rest on two ledges with the parts under them hanging free |
| Foreign wires | 3.0 from a joint centre; never closer than 1.0 |
| Pegs | only where a wire uses one, 2.0 dia, 2.6 cap on a 45 degree cone, so they print without support |
| Gates | a printed fork 1.6 high in front of each used pad side centres the wire; the needle dips to 0.4 before it and the planner refuses any wire that would lie higher than the slot |
| Wire over wire | needle passes at least 0.25 above every wire already laid, checked at three friction values |
| Front face | button panels, windows and deep pockets at least 1 mm apart |
| Current | 0.7 A per wire, parallel wires above that |
| Comb | one post per net, max 32 nets; tails leave over the right wall in a slotted anvil bar |
| Voltage | 24 max, no mains |
| Lift pad | flat 22 mm dia on every lid |

## 5. Expansion bays
Up-looking front-face camera; paste/glue syringe; second filament; plate changer; tape flip arm; 450 nm laser with its own Class 1 enclosure; ordered boards as "just another part".

## 6. Out of scope (honest)
Moving/hinged multi-body products, press-fit wheels, cable and connector plugging, flex tails, BGA/QFN on bare plastic, anything on mains, unattended lithium.

## 7. Changed from rev A
Sidecar hit the frame upright -> fixed turntable. Iron 22 mm from needle could not hold the wire -> leaning iron + rocking needle. Pick could not reach the left bed -> rail shifted, tools reordered.
Probe head could not test net pairs or see frozen joints -> test comb. 12 mm stroke vs 60 mm walls -> shallow tray, deep lid. Melted posts over a cell -> snap hooks. Cooling released the shell -> hold 45-50 C.
Front bin unreachable -> bed-as-ram. SKR Pico -> plain Picos. Flip arm -> tray loaded pads-up. Pogo block deleted. Independent safety board added.

## 8. Changed from rev B
A hostile review found 14 faults, three of them fatal. All are answered in the design, none on a bench:
module pockets had no seat -> ledges. Wires ran above the gates that should centre them -> height model, dip before every gate, refusal when too high. 0805 parts had no support -> 1206 on a full floor.
Needle too thick for the peg spacing -> 21G and fewer pegs. Pull test could reach 6 N -> slipping idler. Iron pushed the wire down 1 mm -> wire arrives at 0.4. Joints aimed at the drawing -> camera correction and a vision program.
Too little solder for plated holes -> own class. Blind wall slots -> flared mouths. Comb in the print head's path -> level with the bed, new strip per product. Lid 1.5 mm off -> two-sided centring. Knife on an uneven bed -> sprung blade, two passes.
Later finds: PRESS never pressed (a lost minus sign, since rev B). A button's flexing panel could cut into an LED window. A pause during a corrected joint soldered at the wrong place. The battery lid had bars that started in mid-air and a rib with one free end 40 long; the slicer reported neither.
