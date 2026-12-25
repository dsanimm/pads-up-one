# Bench plan: what to test first, and what ends the project

Nothing has been built. Every success so far is a calculation or a simulation. This plan buys the answer to the riskiest question for under 80 USD before the machine costs 1,251.

**The question.** Can a printer-grade gantry lay 0.2 mm enamelled wire round printed pegs and solder it to module pads often enough that a 51-joint product comes out good?

**The strongest alternative.** A stock printer plus an ordered circuit board, closed by hand: about 244 USD, no new machine. Beat that or stop.

## Before spending anything (one evening)

1. **Time the alternative.** Assemble the air_node circuit by hand on perfboard or an ordered board and close a printed case. Write down the minutes. The machine costs about 1,010 more than this route. At 20 USD per hour of your time, 15 saved minutes are worth 5 USD, so it takes about 200 products to pay back; at 60 minutes, about 50. Each new design also saves an ordered board, roughly 25 to 35. If your real number of products and designs is below that, build it for the fun or the learning, not to save money.
2. **Measure the donor printer** if you own one: upright spacing, nozzle offset, lowest point of the probe and duct. If they do not match SPEC section 2, the beam plates change.

## Day 1: the coupon that decides (about 6 hours, under 80 USD)

Buy: 21G bent blunt needles, 0.2 mm solderable enamelled wire, 0.4 mm Sn-Cu cored solder, one T12 cartridge with any temperature-controlled handle, two scrap OLED modules, two scrap ESP32-C3 SuperMini boards, 20 resistors size 1206. Use an ordinary 3D printer: tape the needle to its toolhead. Work at a bench with a fan to the outside, never in an enclosure.

Print one 90 x 60 tray piece with 20 pegs, 12 gates, 6 resistor pockets and one module pocket. The compiler makes this from a normal product file.

| Order | Test | Pass | Stop |
|---|---|---|---|
| 1 | Seat 5 boards in the module pocket, press each corner with 0.5 N | every pad within 0.15 mm of the deck, moves under 0.1 | if 2 of 5 rock after one redesign, module pockets need shims: rethink |
| 2 | Lay wire through peg and gate with the real moves, 60 times, with a 0.25 mm offset added on purpose | wire within 0.2 mm of the pad centre in 60 of 60 | 4 or more misses of 60 |
| 3 | 100 solder joints, iron held at 35 degrees on a printed slide: 50 on resistors, 50 on plated holes with the 9 mm dose | 5 or fewer bad of 100 | 15 or more bad of 100 |
| 4 | Pull every joint with a spring clamp set to 0.8-1.2 N | peak force in range, wire not stretched | clamp cannot hold the range |
| 5 | Same as 3 with the iron 10 C hotter and cooler, 20 joints each | no jump in failures | needs tighter control than a T12 gives |

**What counts as bad:** open or over 1 ohm by meter, moved by the pull, solder not round the wire, or two pads bridged.

**Why these limits.** The meter is assumed to notice 97% of bad joints and each of up to three repairs to work 80% of the time. Then 5% bad joints give about 90% good products and 10% give about 82%. Five bad of 100 still allows a true rate of 10% (95% limit), so a pass here means "worth building", not "proven". Both assumptions must be measured too: solder ten bad joints on purpose and see how many the meter finds.

**Failed test or failed idea?** If the needle tape slips, the printer skips or the iron is not at temperature, that is a broken test: fix it and repeat. If misses repeat at the same place with everything working, that is evidence against the design. Allow one redesign and one repeat per row, then decide.

## Day 2: the rest of the mechanics (still no machine)

| Test | Pass |
|---|---|
| 32 wire tails into 16 plain and 16 flared wall slots with 0.25 mm offset | 16 of 16 flared slots entered; tail lies across the post each time |
| One route run 20 times through a 5 x 5 peg field with the 21G needle and 0.25 mm offset | no broken peg, wire still under the caps |
| 40 pin pricks on paper from four directions, cold and with the bed at 48 C for 20 minutes | 95% within 0.15 mm |
| Deck height map after 60 minutes at 48 C | within 0.15 mm after correction |
| Lid printed 5 times at full speed, bed at 75 C. The slicer still warns of low bed adhesion on some lids: their small rib feet hold a normal nozzle touch about twice over, not a hard knock on a curled edge | no foot moves in 5 of 5; if one does, print the lid at half speed or make the case wider |
| Lid picked, placed and pressed 10 times by hand-guided stops | 10 of 10 snap, gap under 0.3 mm |
| Tray, lid and closed product each pushed 10 times over a mock-up of the slats, the gate (tipped 35 degrees over a second, held 3 s) and both bins. In simulation all of them end in the right bin | 30 of 30 in the right bin, none stuck on the gate |
| 30 real photos through the vision program (vision/PHOTOS.md) | no bad case accepted; note how many good ones it refuses |
| Post strip after 16 cut wires is swapped for a new one | all 32 posts open to each other |

## Only then buy the machine, in this order

1. Safety set first, wired and tested with no heater connected: emergency stop, doors, airflow, smoke, dead-computer test. Limits are in bom/safety_chain.md.
2. Frame and second carriage, tools as dummies. Run a whole job in air with a camera watching.
3. Needle and wire, cold. Ten full wirings of glow_tile, checked through the test comb.
4. Iron, attended, one joint at a time.
5. One glow_tile (USB powered, no cells), then ten in a row. Count every human touch. **The claim "no manual work" is earned only when ten in a row need none.**

## What a good result would still not show

- Life: enamel, solder on 0.2 mm wire and PETG pegs under heat and vibration need months, not days.
- Safety without a person present. Keep the machine attended until an electrician has checked the mains part.
- That lithium cells are acceptable. The design excludes them from unattended use.
- That products may be sold: radio modules, battery transport and patents are separate questions.
