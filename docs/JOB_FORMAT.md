# Assembly job format, revision C (contract between planner, twin and firmware)

A job is Klipper G-code. Everything before `ASSEMBLY_BEGIN` is the ordinary sliced print (separate file). This file covers the assembly.
Nothing here has run on a real machine: jobs are checked by the twin and by Klipper without hardware. Values marked (est) are estimates to be measured.
Units mm, mm/min for F. Read SPEC.md for the machine, `padsup/rules.py` for the planner's numbers, `padsup/parts.py` for part data, `products/*.json` for products. Where SPEC.md differs, this file is right.

## Coordinates in assembly mode
- X = position of the head datum (iron point) in machine X. Tool offsets: iron 0; needle -3 (SIDE=L) or +3 (SIDE=R); pick -30; blade follows the needle; cam +32.
  So "needle at x" means X = x + 3 for SIDE=L and X = x - 3 for SIDE=R.
- Y = bed Y that sits on the tool line. A point (bx, by) on the bed is under the tool when Y = by. The turntable, being fixed, ignores Y.
- Z = height of the deployed tip above the bed surface; for the needle, of its mouth. The deployed iron tip is 0.4 lower than the mouth. A stowed iron or needle tip hangs 12 above its deployed height, a stowed pick 16. The print nozzle is at Z+6.
- Tray local (x, y) -> bed: bx = 113 + (100 - W) + x ; by = 108.5 - D/2 + y ; z = 0 at the front (cosmetic) face. Deck (pad plane) z = 7. Walls to z = 15.
- Lid lies on the bed, printed open side down. It is 2.3 larger than the tray on every side: its centre is at bx = 5 + 2.3 + W/2, by = 108.5. Its height there is H - 7.15.
- Test comb post i (0..31): bx = 230, by = 62 + 3*i, top z = 0 (rules.COMB_TOP).
- "+x" below means x above the deck, so +0.4 is Z 7.4.

### Bed shape
The bed mesh of the print stays active in the assembly, without fade, because the deck copied the bed's shape. The planner writes plain heights.
The firmware looks the mesh up under the tool in use: at the head datum for iron and needle, 30 further left for the pick (this also holds for the knife). The needle's own 3 to either side are ignored: 0.015 on a bed that rises 0.5 per 100.
Outside the probed area the mesh holds its edge value, which is right for the comb. The turntable stands on the frame, so the mesh is taken out between X 240 and 300 and is absent beyond.
`ASSEMBLY_BEGIN` refuses a `[bed_mesh]` with fade. Without a mesh the bed is taken as flat, and a message says so.

## Wire
### Heights of the needle mouth
| Where | Mouth |
|---|---|
| At a joint | +0.4 (Z 7.4) at a pad, Z 0.4 at a comb post. The wire lies on the pad before the iron comes |
| Normal travel and round pegs | +0.8, down to +0.5 over the last 9 before a dip |
| Within 1.0 of a wire laid earlier | at least 0.5 above that wire |
| Over a gate | +2.8, the most there is inside the tray (the cap's underside is at +3.1) |
| Leaving the tray, crossing the wall | Z 17 |

### Pegs, gates, slots
- Needle tip: 21G blunt stainless, 0.82 outside, 0.51 inside for the last 6; above that 1.6. It stays at least 2.15 from peg centres and passes each peg on the side the wire must take.
- Pegs are 2.0 dia, 3.5 tall, cap 2.6 with a 45 degree cone underneath. Only pegs that a wire touches are printed.
- Every wired pad has printed gates, 1.2 thick, centred 4.5 from the pad centre (further on pads whose half width + 2.6 is more than 4.5): a straight slot 0.6 wide up to +1.6, then a V up to +2.4 with half width 0.85 at the top. Half width of the gate 1.65.
- Dip: 2 before a gate, on the wire's own line, the mouth goes down to +0.4. This drags the wire down the last peg. Then up to +2.8, across the gate, down to +0.4, swing level with the pad, joint. After it leaves a pad through a gate it goes down again 2 outside it, as low as earlier wires (its own too) allow.
- A gate holds a wire only if the wire's height there is at most +1.6 when the needle starts to swing level.
- Each tail crosses the right wall in its own slot, 0.6 wide, flared to 2.0 over the top 4. Slots lie only within the stroke of the knife. With the wire at its post, the needle goes up to Z 17 to cross the wall and comes down inside.

### Start of a wire at a comb post
Each post has V-notch rails 4.5 to either side in X, tops at Z -0.1. The needle (SIDE=L, x = needle, not datum) comes down 8 right of the post, `WIRE_FEED LEN=6` beyond the 4 tail, moves left at Z 0.4, dips the mouth to Z -1.0 at 2.3 right of the post so that the wire drops into the right notch, goes back to Z 0.4 and on until the datum is at the post.

### Tension and pull
With the idler closed (`WIRE_LOCK`, `TUG`) the wire is held by the idler's spring alone and slips at 0.8 to 1.0 N. Setting: closed, it holds a weight of 80 g and slips under 100 g. Check it with every new spool.
This limits the force of `TUG`; the distance does not, because 3 of this wire is much too stiff.

## Commands
| Command | Meaning |
|---|---|
| `ASSEMBLY_BEGIN PRODUCT= W= D= H=` / `ASSEMBLY_END` | park carriage A at -122, switch X to carriage B, limit Y accel to 1000, bed 48 C / leave. PRODUCT is the name of the job files. W, D, H = outside of the closed product, all required, at most 100, 174, 45. `LID_FREE` and `EJECT` use them |
| `COMB_CHECK` | all 32 posts open to each other, and seen clean by the camera. First command after `ASSEMBLY_BEGIN`; no post joint without it. Also in the start G-code of the print, see below |
| `G0/G1 X Y Z F` | move. G0 for travel, G1 when wire is attached or a tool is in contact |
| `TOOL_DOWN TOOL=iron|needle|pick` / `TOOL_UP TOOL=...|ALL` | deploy/stow; stowed on power loss. After `TOOL_DOWN` or `TOOL_UP` of the pick the next move must give Z |
| `NEEDLE_SIDE SIDE=L|R` | rock the needle. Iron must be up; needle up too, or still over the joint just made (same X and Y, any Z). See interlocks |
| `ALIGN REF= DX= DY=` / `ALIGN REF=NONE` | shift the following moves by the measured offset of a part at one pad / back to nominal. See below |
| `WIRE_FEED LEN=` | push wire out of the needle (idler closes) |
| `WIRE_FREE` / `WIRE_LOCK` | idler open: brake tension / idler closed: held by its spring |
| `WIRE_SNIP` | cut 4 below the mouth. Leaves a 4 tail in the needle |
| `JOINT ID= CLASS=post|pad|hole|small|big CHK= COMMONED=1 WIRE=` | CLASS, CHK and COMMONED: see below. Iron must be at the joint point, needle down on one side. Iron drops, solder feeds, breakthrough is timed, iron lifts, joint freezes. Iron is UP afterwards |
| `VERIFY ID= POST= WIRE=` | part-side check through the comb, using the CHK of the joint just made. Without a usable CHK the answer is `untested`, not `pass`. Both iron and needle may stay |
| `TUG DX=` | `WIRE_LOCK`, move the needle DX (in plane, at most 0.3) and back while the meter records. DX points away from the joint: negative with SIDE=L, positive with SIDE=R. After every pad joint and every post joint. The planner uses 0.15 at pads with a gate on the far side |
| `TIP_CLEAN` | iron to the brass wool on the turntable (only with no wire attached) |
| `TABLE SLOT=n DEG=d` | turn the turntable to d degrees (0 to 360, required), so that stock slot n sits at the X of its slot comment. 0 = low sector under the parked head. SLOT is only a label. See interlocks |
| `BIT BIT=n08|cup10|cup20|knife` | change the pick bit at the dock |
| `VACUUM S=1|0` | pick / release. The runner checks the vacuum sensor |
| `ROTATE A=` | pick rotation, degrees |
| `LOOK WHAT=tray|part REF=|wire WIRE=|lid|lid_bed|bed_clear` | pictures and check, see below. No tool may be down and no wire attached |
| `COMB_SHORTS EXPECT=net:net:ohm,... WIRES=a,b,...` | 32-way matrix; every listed wire's post must be isolated from the posts of other nets, and joined to posts of the same net. EXPECT names the fuses and resistors under 300 ohm that join two nets on purpose, once both their ends are soldered; the reading may differ by 30 % + 2 ohm. Without it they count as solder bridges. For a part of about 2 ohm or less this also means that a solder bridge across the part itself is not seen |
| `COMB_POWER ON=1|0 V= GND= AMAX=` | power the product through two posts |
| `COMB_FLASH TX= RX= BOOT= GND= PWR= FILE=` | flash through posts. TX and RX are the product's pins. BOOT = strap post of an ESP32-family part, or -1 for an RP2040 with the preloaded bootloader, see below. FILE is looked up in `firmware_dir` on the host. `COMB_POWER ON=1` first |
| `SELFTEST NAME=` | one function test, result read over the serial posts |
| `PRESS FORCE= ` | push down with the pick tool from where it is, FORCE/10 deep (est stiffness 10 N/mm), and back up. At most 60 |
| `KNIFE_CUT X= Y0= Y1=` | roll the blade along the anvil bar from Y0 to Y1 and back, two passes, and switch the iron off. The blade is sprung: 3 to 5 N (est). Y0 and Y1 are 7 inside the front and the back wall. **X is the bed X of the blade**, 209.8 for every product, not the head datum. `BIT BIT=knife` first |
| `HEAT_OFF WAIT=c` | iron off for the rest of the job. With WAIT (45 to 100) the job also waits until the iron reads that temperature or less; it stops after 15 minutes. The jobs use WAIT=55 before cells |
| `LID_FREE` | the bumper on carriage A breaks the lid loose from behind, then pushes it back from the front, then touches it from behind. The lid ends centred at its nominal place within 0.15 (est). `LOOK WHAT=lid_bed` follows |
| `ATTENDED REASON=` | wait for a person (used only for lithium cells) |
| `COOL_BED T=` | bed off, wait until it is that cool |
| `EJECT BIN=pass|reject` | pushes the product off the front edge. The gate stays level until the bed has reached the front, then tips for 3 s. `BIN=pass` comes after `ASSEMBLY_END` and is refused while the lid is not on. To give up on a product, a person sends `COOL_BED T=27`, `EJECT BIN=reject`, then `ASSEMBLY_END`: it cuts the wires at the comb if that is still to do, pushes the open product off, carries the lid to the same place and pushes it off too. After `ASSEMBLY_END` with the lid still on the bed it is refused: take the lid off by hand, then `EJECT BIN=reject LID=none` |

`ID=` is `REF.PAD` or `post<N>`. A checker must work from positions, not labels. The firmware uses the REF only to refuse a joint that is made under another part's `ALIGN`.
Stock slots are declared in comments: `;SLOT n X=<machine x> Z=<top of part> BIT=<bit> REF=<ref> TYPE=<part type> ANGLE=<deg>`; X is where the PICK TOOL must be, so the head datum is X+30. ANGLE is how the part lies in its pocket.

### Wire names
`<net>#<n>`, for example `GND#1` = the second wire of GND. **`WIRE=` must be the last argument on the line, and nothing may follow it:** Klipper cuts a command's parameters at `#`. The macros read the raw line to get the full name.
`COMB_SHORTS WIRES=` takes the same names, separated by commas, and comes last on its line. EXPECT takes net names without `#`.

### ALIGN
- `LOOK WHAT=part REF=` measures how a part lies: (dx, dy) of its centre from the nominal place and dtheta in radians, positive counter-clockwise seen from above, tray axes. The host keeps the last result of each REF until the next `ASSEMBLY_BEGIN`; a failed LOOK deletes it.
- `ALIGN REF= DX= DY=` comes just before the needle swings level at a pad. DX, DY = pad centre minus the part's nominal centre, in tray axes, as the part lies.
- Shift = (dx - dtheta*DY, dy + dtheta*DX). It is always counted from nominal, so two ALIGN never add up. The command moves nothing: the next G0/G1 goes to the shifted place, and only on the axes it names, so that move gives X and Y. A joint on an axis that has not moved since is refused.
- The job stops if the shift is larger than 0.40, if the REF has no measurement, or if dtheta is over 0.35. After such a stop no pad joint is made until an ALIGN works or a person types `ALIGN REF=NONE`. An `ALIGN` typed during the pause stays in force after `RESUME`.
- `ALIGN REF=NONE` before leaving the pad; the next move goes to nominal coordinates. While a shift is active the firmware refuses a joint on another part, post joints, and everything that needs the tools up (`BIT`, `TABLE`, `TIP_CLEAN`, `KNIFE_CUT`, `LID_FREE`, `LOOK`, `COMB_CHECK`).
- A pad joint without ALIGN is made at the nominal place, with a message in the log.

### Joint classes
| CLASS | For | Solder (0.4 wire) | Iron contact: least, longest | Blind dwell | Freeze |
|---|---|---|---|---|---|
| `post` | comb posts | 3 | 2500, 2500 | 2500 | 1500 |
| `pad` | other flat pads | 2.5 | 800, 4000 | 2000 | 1500 |
| `small` | resistors, capacitors, diodes and LEDs | 1.5 | 800, 2650 | 1600 | 2200 |
| `big` | pads larger than 8 square mm | 4 | 2200, 5000 | 3200 | 1500 |
| `hole` | plated through-holes | 3 + 6 | 2500, 4500 | 3700 | 2500 |

Times in ms, all (est) until coupons have been soldered. The iron lifts once the enamel has broken through and the joint has wetted. "Blind" is for `COMMONED=1`, where breakthrough cannot be seen. The controller learns the usual breakthrough time of each class separately and may lengthen the blind dwell up to the limit.
`CLASS=hole` is for plated through-holes (module pads). The first 3 go in at contact. The other 6 go in when breakthrough is confirmed, or at 1600 when it cannot be seen, and need 2100 to be pushed in and flow. Breakthrough later than 2400 therefore counts as `no_break`; the reheat still brings the missing 6.
The limits are for the order to lift. Host and slide add about 0.3 s. The safety board cuts the iron at 6 s.

### CHK: what the meter should find on this pad
| CHK | Expected between the wire's post and ... |
|---|---|
| `d` | 0 V: a protection diode |
| `led:<anode net>:<cathode net>` | the LED's other net |
| `r:<net>:<ohm>:<tol>` | that net: a resistor. tol 0.1 = 10 % |
| `c:<net>:<uF>` | that net: a capacitor, 1 uF or more |
| `none` | nothing can be measured from here; reported as `untested` |

Pad joints always carry CHK, post joints never. `COMMONED=1`: the pad is already joined inside the part to a pad soldered earlier, so breakthrough of the enamel cannot be seen and a long fixed dwell is used.
A `TUG` after a post joint only pulls: the wire leads nowhere yet, so nothing can be measured. If the post joint came off, the first pad joint fails with `no_break`.

### COMB_CHECK and the post strip
The strip (32 posts, one per product) clips in and is changed by a person with the stock. Each post has V-notch guides on both sides, mouth 2.0 wide in Y, slot 0.6, so that the tail falls into line.
- The meter first reads each post against itself, so that a dead meter cannot pass for an empty strip, then all 496 pairs. Then the camera looks at the whole strip.
- **The meter cannot see a strip that is not clipped in, or a used one whose tails do not touch: both read open. Only the camera guards against these.**
- Before a print: put `COMB_CHECK` in the slicer's start G-code after `G28` and the mesh, before the nozzle heats. It parks carriage A, looks with carriage B and gives A back. If it fails, the print does not start.
- After `KNIFE_CUT` it is refused, because tails lie on the strip.

### LOOK
- The camera stands 32 right of the head datum and 41 above it: at Z 36 it is 70 above the deck and sees 64 x 36.
- A refused `part` or `wire` is looked at again, up to twice, from 6 mm beside the first place, so that glare and shadows fall elsewhere. Only when all three looks refuse it does the job stop.
- `tray` comes before the first part: small parts are judged against the pictures of the empty tray. Those are kept until the next `COMB_CHECK` or `LOOK WHAT=tray`, and lost if the service restarts; part looks then stop the job.
- The vision service names the head poses it needs. The firmware drives there, takes the pictures and comes back to where the job stood. So the job only has to give the command, with the head at Z 36 or higher or free to rise.
- `bed_clear` may come after `ASSEMBLY_END`: the firmware brings carriage B over by itself and gives A back. It needs Z up to about 140.
- No camera, no calibration, no service, no answer in 60 s, or a picture the service is not sure of: the job stops. A camera command that delivers the same picture twice counts as frozen, which also stops the job. Nothing passes silently. Only the test configuration has a simulated camera, and it says so on every use.

### BOOT=-1
An RP2040 cannot be flashed over a serial line when blank. A person loads the Katapult bootloader into each module once, by USB, before it goes into the stock tray. The product's program must be linked for flash address 0x10004000. Details: `joint_controller/circuit.md`, section 9.

## When something fails
`on_fail` in `padsup.cfg` decides, for jobs that run as a file:

| | bad part, joint, wire or test, before `KNIFE_CUT` | anything else |
|---|---|---|
| `pause` (as delivered) | waits for a person | waits for a person |
| `scrap` | `PADSUP_SCRAP`: comb power and iron off, wire cut, tools up, bed cooled, product and lid into the reject bin, bed looked at, file ends as finished | waits for a person |

`scrap` waits as well when `scrap_limit` products in a row were given up, when Pico J or the vision service did not answer, and when the bed is not clear afterwards. After `KNIFE_CUT` cells may be on board, so a bad product is never tipped out from then on.

## Interlocks
The macros refuse these and stop the job. They never move something out of the way first. A hand-typed `SET_SERVO` or `MANUAL_STEPPER` goes round them.

| Rule | Why | How it is checked |
|---|---|---|
| Carriage B never left of X = -32 | A parks at -122 and the two need 90 | `position_min` of the second carriage |
| Needle rocks only with the iron up | it hits the iron otherwise | commanded state, and the switch on the iron slide |
| Table turns only with all tools up, and with Z >= 10 or the head datum left of X = 270 | nozzle and stowed tools would hit the trays | commanded state and position |
| No post joint before `COMB_CHECK` has passed in this assembly | a used or bridged strip spoils every test | the host's own record |
| Nothing that needs nominal positions while an `ALIGN` is active | it would run up to 0.4 off its place | the host's own record |

## The companion file `<product>.pegs.json`
Written with the job; the tray CAD is made from it. All positions are tray-local.

| Key | Content |
|---|---|
| `pegs` | `[[x, y], ...]` peg centres |
| `gates` | `[{"x", "y"}, ...]` centres of the pad gates that a wire uses |
| `slots` | `[{"x", "y", "mouth": 2.0}, ...]` wire slots in the right wall, x = W - 1; mouth = width at the rim |
| `posts` | `{"<wire>": n}` comb post of every wire |
| `anvil_x` | x of the anvil bar and the cut, W - 3.2 |

## Tray and lid
- Modules with a USB shell or parts underneath rest on ledges under their two long PCB edges (thickness `pcb` in parts.py), not on the shell. Crush ribs reach +(-0.1).
- Chip parts in the sample products are 1206 or larger, with full floor under the body. There is no 0805 resistor; C0805 stays in the library.
- The lid rim has an inside lead-in, 1.0 wide and 2.0 tall.

## Rules every job must obey
1. `ASSEMBLY_BEGIN`, then `COMB_CHECK`.
2. Wire: snip leaves a 4 tail -> first joint is a comb post -> `TUG` -> pegs -> pads -> snip. No snip without a finished joint before it.
3. The needle stands opposite the side the wire arrives from, so the wire crosses the joint. At least 2 of wire must lie past the joint centre.
4. With wire attached: no TIP_CLEAN, no BIT, no pick, no LOOK, no travel except along the wire path (needle down).
5. Only iron+needle may be down together. All others alone. Every stowed tip and the head plate (Z+18 underside, footprint datum -48..+52 in X, -20..+50 in Y) clears walls and parts. This includes the stowed pick, 30 left of the datum and 16 up, while the needle works at a post with Z 0.4.
6. No joint within 1.6 of a foreign wire already laid. No wire through a peg or within 1.0 of a foreign joint centre.
7. At a pad: `ALIGN`, swing level, `JOINT`, `VERIFY`, `TUG`, `ALIGN REF=NONE`. `NEEDLE_SIDE` may follow `ALIGN REF=NONE`: the joint's place is remembered in machine coordinates.
8. `HEAT_OFF WAIT=55` before any cell is placed. Cells after KNIFE_CUT and after the final self-test on USB/bench power.
9. The `n08` bit is fitted before any wiring starts.
10. X datum within -32..430 always.
11. `LID_FREE`, then `LOOK WHAT=lid_bed`, then pick the lid.
