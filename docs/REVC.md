# Revision C: what changes and the exact numbers (contract; overrides JOB_FORMAT.md and SPEC.md where they differ)
The machine is an ordinary workshop machine: it prints a plastic tray and lid, puts small electronics modules in, wires them with thin enamelled wire, tests them and closes the lid. Nothing has been built. Units mm; heights "+x" are above the deck (deck = Z 7.0).

## Wire laying (planner: main; checks: twin; tool: machine CAD)
1. Needle tip = 21G blunt stainless dispensing tip, 0.82 outside, 0.51 inside, for the last 6 mm; above that 1.6 dia. `NEEDLE_R = 0.41`. The track still keeps 2.15 from peg centres, so the barrel clears the 2.6 cap by 0.44.
2. At a joint the needle MOUTH IS AT +0.4, so the wire lies on the pad before the iron comes. `NEEDLE_Z = 0.4`, `IRON_BELOW = 0.4` (deployed iron tip is 0.4 lower than the deployed mouth).
3. Travel height is no longer constant. Mouth heights: `NEEDLE_WRAP = 0.8` normal travel (down to 0.5 over the last 9 mm before a dip) and round pegs; `NEEDLE_HI = 2.8` over gates; in between, wherever a wire laid earlier runs within 1.0 of the needle track, the mouth is at least 0.5 above that wire. Never above +2.8 inside the tray (cap underside is +3.1), except to leave or to cross the wall (Z 17).
4. DIP: 2 mm before a gate (on the wire's own line) the mouth goes down to +0.4, which drags the wire down the last peg; then up to +2.8, across the gate, down to +0.4, swing level with the pad, JOINT. After leaving a pad through a gate it goes down again 2 mm outside it, as low as earlier wires (its own too) allow.
5. Gates: straight slot 0.6 wide up to +1.6, then a V up to +2.4 with half-width 0.85 at the top. `GATE_H = 2.4`, `GATE_STRAIGHT = 1.6`, `GATE_MOUTH = 0.85`, `GATE_HALF = 1.65` (half width across Y), 1.2 thick, centre 4.5 from the pad centre as before.
6. A wire counts as held by a gate only if its height at the gate is at or below +1.6 when the needle starts to swing level.
7. Wall slots: 0.6 wide, flared in the top 4 mm to 2.0 wide at the rim. pegs.json `slots` entries get `"mouth": 2.0`.
8. Only pegs that a wire touches are printed. Caps have a 45 degree cone underneath.
9. TUG is force-limited: the idler's spring lets the wire slip at 0.8-1.0 N. DX stays <= 0.3. A TUG also follows every post joint.

## Measured positions (firmware: ALIGN; vision: LOOK; planner: emits it)
10. `ALIGN REF=<ref> DX=<x> DY=<y>` just before the needle swings level at a pad: shifts the following moves by the measured offset of that part at that pad. DX, DY = pad centre relative to the part's nominal centre, in tray axes, as the part lies. The host keeps the last LOOK WHAT=part result per REF: (dx, dy, dtheta). Shift = (dx - dtheta*DY, dy + dtheta*DX), dtheta in radians, positive counter-clockwise seen from above. A shift over 0.40 in size stops the job. `ALIGN REF=NONE` before leaving the pad returns to nominal (the next move goes to nominal coordinates).
11. The print's bed mesh stays active during assembly, so the tools follow the same bed shape that the deck copied. No fade.

## Joints
12. New class `CLASS=hole` for plated through-holes (module pads): solder 9 mm of 0.4 wire in two steps (3, then 6), contact limit 4.5 s. `CLASS=pad` stays for flat pads. Classes: post, pad, hole, small, big.

## Comb
13. Post tops at Z 0.0 (level with the bed surface), `COMB_TOP = 0.0`; same X and Y as before. The strip (32 posts) clips in and is swapped by the person when they load stock: one per product, about 0.40 each. Each post has a V-notch guide on both sides (Y +/-, mouth 2.0 wide, slot 0.6) so the wire tail falls into line. At a post the mouth is at Z 0.4.
14. New first command after ASSEMBLY_BEGIN: `COMB_CHECK`: all 32 posts must be open to each other, and the camera must see clean posts, otherwise the job stops. The same check guards the start of a print.

## Tray and lid
15. Modules with a USB shell or parts underneath rest on ledges under the two long PCB edges (PCB thickness in parts.py `pcb`), not on the shell. Crush ribs reach +(-0.1).
16. No 0805 resistor. Chip parts are 1206 minimum in the sample products (C0805 stays in the library); full floor under the body.
17. LID_FREE pushes the lid from both sides so it ends centred at its nominal place (+/-0.15). The lid rim has an inside lead-in 1.0 wide, 2.0 tall. A `LOOK WHAT=lid_bed` follows LID_FREE.
18. KNIFE_CUT: sprung rolling blade, 3-5 N, two passes. Command unchanged.

## Added after the machine CAD and the twin reported
19. Wire start: feed 6 beyond the 4 mm tail (`WIRE_FEED LEN=6`), come down 8 right of the post, move left, dip the mouth to Z -1.0 at 2.3 right of the post (the wire drops into the right notch), back to Z 0.4, on to the post. The notch rails stand 4.5 either side of the posts, tops at Z -0.1.
20. The pick tool stows 16 above its deployed height (was 12). The n08 bit is fitted before any wiring.
21. KNIFE_CUT runs from 7 inside the front wall to 7 inside the back wall; wall slots only within that.
22. TUG is 0.15, not 0.3, at pads with a gate on the far side.
