# First 30 real photos

The vision program has only ever seen drawings made by `render.py`. Good numbers in `RESULTS.txt` do not prove that it works on photos. Real plastic, solder, wire enamel and ring light glare will differ from the drawings. These 30 photos show the biggest gaps first, and nearly all can be taken with one printed base, one tray of modules and a hand-held or clamped camera, before the machine exists.

**Set-up.** The camera and ring light you will really use, 70 mm above the tray floor, looking straight down. Lock focus, exposure and white balance, then do not touch them. Save full size (1920x1080 or 1280x720), best JPEG quality. Put a steel ruler or caliper in view, at floor height, in photos 1, 5, 11 and 19. Name each file by its number and write down what is really there, measured with a caliper where a position matters.

| Photos | What | Why it comes this early |
|---|---|---|
| 1-4 | Printed dot grid, flat: centre, moved about 14 x 7 mm, and both again 16 mm lower | Calibration. Gives the true scale, lens bend and camera tilt. Without it nothing else can be judged |
| 5-7 | Empty tray, clean: middle, a corner with walls, the pads side | Real layer lines, peg shadows and glare. False alarms for strings will show up here |
| 8 | Same tray with a real string pulled across a lane | Does a real, thin, clear string show at all? |
| 9 | Same tray with one peg cut off and one pocket filled with a plastic scrap | The two worst tray faults |
| 10 | Tray in a second colour, black if the first was light | Black plastic has the least contrast |
| 11-13 | ESP32-C3 module in its pocket: well seated; pushed 0.3 mm to one side; turned 180 degrees | Main position check. Measure the push with feeler gauges |
| 14 | Same module, pads already tinned and shiny | Highlights move the apparent pad edge |
| 15 | Second board type (display or sensor), different board colour | Checks that the board colour does not matter |
| 16-17 | Small parts in their pockets (1206 and 0805), then exactly the same view with the pockets empty | Small parts are judged by comparing these two |
| 18 | WS2812B LED in its pocket | White body with tin pads: weakest part in the drawings |
| 19-21 | One wire over a pad: centred; about 0.35 mm off; no wire | The 0.25 mm limit is the tightest in the machine |
| 22 | Same pad with 5 or more earlier wires nearby | Wrong wire mistaken for the right one |
| 23 | Wire on the wrong side of one peg | Must be refused |
| 24 | Wire colour close to the plastic colour | Least contrast for wire |
| 25-26 | Lid closed; lid standing 2 mm open at one edge | Height is judged from small shifts of the edge |
| 27 | Lid alone on the print bed | Black or textured bed against the lid edge |
| 28 | Empty print bed from 180 mm | It is out of focus there; is that good enough? |
| 29 | Same bed with a single loose strand and a 3 mm blob | Smallest things that must be found |
| 30 | Comb after about 20 joints, uncleaned | Real flux and burnt residue. The drawings only guess at these |

**What to do with them.** Run each through `look()` with its real position and compare with what you wrote down. Do not change thresholds after the first photo that fails: collect all 30, then adjust on half of them and check on the other half. Thirty photos can show that something is broken; they cannot show that it is safe. For a claim such as "wrongly accepts fewer than 1 in 100" you need about 300 faulty examples of that check without a miss.
