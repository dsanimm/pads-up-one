#!/usr/bin/env python3
"""Proves the twin on a small hand-written rev C job: the good job passes, every injected fault is caught for the right reason; the rev B jobs fail.
The wire height model is compared with a brute-force solver written another way. All of this is arithmetic: no part of it was checked on hardware.
Run: python test_twin.py"""
import json, math, random, re, sys, time, unittest
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import twin as T, mini_job
HERE = Path(__file__).resolve().parent
PROD, PEGS = (json.loads((HERE/f).read_text()) for f in ("mini_product.json", "mini_pegs.json"))
JOB = mini_job.job(); CMDS, SLOTS = T.parse(JOB)
def run(text=None, pegs=PEGS, prod=PROD): c, s = T.parse(text or JOB); return T.simulate(c, s, prod, pegs)
def codes(t): return {e["code"] for e in t.fail.values()}

WANT = {  # fault: at least one of these codes must appear in every variant
 "no_expect": {"shorts_expect"}, "shift_joint": {"miss", "wire_off", "shorts"}, "wrong_pad": {"wire_off", "open"}, "drop_joint": {"missing", "no_wire", "first_joint"}, "swap_side": {"wire_off"},
 "skip_snip": {"travel_attached", "snip"}, "through_peg": {"peg_cap"}, "through_joint": {"foreign_joint", "hot_wire"}, "wrong_post": {"shorts", "wire_off"},
 "swap_parts": {"wrong_part"}, "power_early": {"power_untested"}, "pick_attached": {"attached_tool"}, "clean_attached": {"attached_tool"},
 "cell_hot": {"cell_hot"}, "cell_early": {"cell_order"}, "no_vacuum": {"pick", "part_missing"}, "rotated_part": {"pose"}, "low_travel": {"collision"},
 "flash_swap": {"post_map"}, "power_swap": {"post_map"}, "short_knife": {"tail_uncut"}, "wrong_bit": {"bit"}, "out_of_range": {"x_range"},
 "wire_locked": {"wire_snap"}, "lid_offset": {"lid_pose"}, "missing_part": {"part_missing"}, "live_joint": {"live_joint"},
 "no_dip": {"no_dip"}, "high_needle": {"joint_z"}, "low_over_wire": {"wire_hit"}, "no_align_none": {"align_stuck"}, "no_align": {"align_missing"}, "wrong_align": {"align_wrong"}, "wrong_class": {"joint_class"},
 "no_comb_check": {"comb_check"}, "no_post_tug": {"tug_missing"}, "no_lid_look": {"lid_look"}}

def relax(path, discs, n=150, it=20000):
    """brute-force check of String: an elastic band pulled tight from the needle path, pushed out of the discs"""
    P = np.array(path, float); s = np.r_[0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]; u = np.linspace(0, s[-1], n)
    P = np.c_[np.interp(u, s, P[:, 0]), np.interp(u, s, P[:, 1])]
    for k in range(it):
        P[1:-1] = (P[:-2]+P[2:])/2 if k % 2 else P[1:-1]*0.2+(P[:-2]+P[2:])*0.4
        for x, y, r in discs:
            d = P[1:-1]-(x, y); h = np.hypot(*d.T); m = h < r; P[1:-1][m] = (x, y)+d[m]/h[m][:, None]*r
    return P

class Mini(unittest.TestCase):
    def test_good_job(self):
        t = run(); self.assertEqual(list(t.fail), [])
        self.assertEqual([[j["hit"] for j in w["joints"]] for w in t.wires], [["post21", "J1N.1", "R2.2"], ["post10", "R2.1", "D1.2"], ["post13", "R1.2", "D1.1"], ["post14", "R1.1", "J1P.1"]])
    def test_labels_are_ignored(self):
        """scrambled joint IDs change nothing; right IDs do not save a wrong position"""
        self.assertFalse(run(re.sub(r"ID=\S+", "ID=X9.9", JOB)).fail)
    def test_every_fault(self):
        base = run(); self.assertEqual(set(WANT), set(T.FAULTS), "each fault needs an expected reason"); n = 0
        for f in T.FAULTS:
            V = T.try_fault(f, CMDS, SLOTS, PROD, PEGS, base); self.assertTrue(V, f"{f}: no variant on the mini job")
            for d, e in V:
                n += 1
                with self.subTest(fault=f, what=d): self.assertTrue(WANT[f] & {x["code"] for x in e}, f"got {[x['code'] for x in e]}")
        print(f"\n{len(T.FAULTS)} faults, {n} variants")

class Special(unittest.TestCase):
    def sub(self, a, b, n=1): self.assertIn(a, JOB); return run(JOB.replace(a, b, n))
    def test_netlist_mismatch(self):
        """the job is untouched but the product wants D1 the other way round: two shorts-by-net, two opens"""
        p = json.loads(json.dumps(PROD)); n = {x["name"]: x for x in p["nets"]}; n["K"]["pins"], n["A"]["pins"] = ["D1.1", "R2.1"], ["R1.2", "D1.2"]
        self.assertTrue({"shorts", "open"} <= codes(run(prod=p)))
    def test_missing_and_extra(self):
        p = json.loads(json.dumps(PROD)); p["nets"] = [n for n in p["nets"] if n["name"] != "A"]; self.assertIn("extra", codes(run(prod=p)))
    def test_joint_beside_laid_wire(self):
        """the K wire of R2.1 led 1.1 below the GND joint R2.2 instead of 2.6"""
        c, s = T.parse(JOB); t = T.Twin(c, s, PROD, PEGS); t.run(); j = next(j for j in t.joints if j["hit"] == "R1.1"); w = t.wires[2]; w["poly"] = [(j["xy"][0]-5, j["xy"][1]-1.3), (j["xy"][0]+5, j["xy"][1]-1.3)]
        t.fail.clear(); t.finish(); self.assertIn("hot_wire", codes(t))
    def test_melted_into_foreign_wire(self):
        """tip straight on a foreign wire: the enamel goes and the nets join"""
        c, s = T.parse(JOB); t = T.Twin(c, s, PROD, PEGS); t.run(); j = t.joints[-1]; j["melts"].append(("wire", 0)); u = t.netlist(); self.assertEqual(u.find("R2.2"), u.find("J1P.1"))
    def test_foreign_wire_near_joint(self):
        p = json.loads(json.dumps(PROD)); p["parts"]["R1"]["at"][1] = 18.4        # part in the wrong place for this job
        self.assertIn("pose", codes(run(prod=p)))
    def test_two_tools(self): self.assertIn("two_tools", codes(self.sub("TOOL_DOWN TOOL=needle", "TOOL_DOWN TOOL=needle\nTOOL_DOWN TOOL=pick")))
    def test_rock_in_the_air(self): self.assertIn("rock", codes(self.sub("TOOL_DOWN TOOL=needle", "TOOL_DOWN TOOL=needle\nNEEDLE_SIDE SIDE=R\nNEEDLE_SIDE SIDE=L")))
    def test_tail_too_short(self): self.assertIn("no_wire", codes(self.sub("TOOL_DOWN TOOL=needle", "TOOL_DOWN TOOL=needle\nWIRE_FEED LEN=-1")))
    def test_joint_height(self): self.assertIn("joint_z", codes(self.sub("G1 Z7.400 F600\nALIGN", "G1 Z8.300 F600\nALIGN")))
    def test_expect_wrong_value(self): self.assertIn("shorts_expect", codes(self.sub("EXPECT=A:VCC:100", "EXPECT=A:VCC:10")))
    def test_expect_nothing_there(self): self.assertIn("shorts_expect", codes(self.sub("EXPECT=A:VCC:100", "EXPECT=A:VCC:100,GND:K:4")))
    def test_wrong_stock(self): self.assertIn("wrong_part", codes(self.sub("REF=D1 TYPE=LED1206", "REF=D1 TYPE=PTC1206")))
    def test_same_type_other_value(self): self.assertIn("wrong_part", codes(run(JOB.replace("REF=R1 ", "REF=Q ").replace("REF=R2 ", "REF=R1 ").replace("REF=Q ", "REF=R2 "))))
    def test_slot_out_of_reach(self): self.assertIn("table_reach", codes(self.sub("SLOT 3 X=350", "SLOT 3 X=320")))
    def test_clip_polarity(self):
        p = json.loads(json.dumps(PROD)); p["parts"]["BT1"]["at"] = [42, 47]; t = JOB.replace("G0 X199.0 Y125.5\nG1 Z16.1", "G0 X195.0 Y125.5\nG1 Z16.1"); self.assertNotEqual(t, JOB); self.assertIn("cell_contact", codes(run(prod=p, text=t)))
    def test_grip_angle(self):
        """without turning the pick back to the stock angle before gripping, the part arrives turned"""
        self.assertIn("pose", codes(self.sub("ROTATE A=90\n", "")))
    def test_lid_turned_after_grip(self): self.assertIn("lid_pose", codes(self.sub("G0 X198\nG1 Z22", "ROTATE A=90\nG0 X198\nG1 Z22")))
    def test_eject_warm(self): self.assertIn("sequence", codes(self.sub("COOL_BED T=27\n", "")))
    def test_unknown_command(self): self.assertIn("unknown", codes(self.sub("LOOK WHAT=tray", "LOKO WHAT=tray")))
    def test_front_clearance(self):
        """R2.1 is 10.7 from the front wall: enough for the rule of 10, not for a rule of 11"""
        self.assertNotIn("front_clear", codes(run())); keep = T.R.FRONT_CLEAR; T.R.FRONT_CLEAR = 11.0
        try: self.assertEqual(codes(run()), {"front_clear"})
        finally: T.R.FRONT_CLEAR = keep
    def test_low_wall(self):
        """needle taken over the right wall too low"""
        self.assertIn("collision", codes(self.sub("G1 Z17 F600", "G1 Z14 F600")))
    def test_amps(self):
        p = json.loads(json.dumps(PROD)); p["nets"][0]["amps"] = 1.0; self.assertIn("amps", codes(run(prod=p)))

class RevC(unittest.TestCase):
    """the checks that rev B did not have"""
    def sub(self, a, b, n=1): self.assertIn(a, JOB); return run(JOB.replace(a, b, n))
    def test_rev_b_jobs_fail(self):
        d = HERE.parent.parent/"forge"/"jobs"; n = 0
        for f in ("air_node", "macro_pad", "glow_tile"):
            if not (d/(f+".gcode")).exists(): continue
            t0 = time.process_time(); t = T.simulate(*T.parse((d/(f+".gcode")).read_text()), json.loads((d/(f+".placed.json")).read_text()), json.loads((d/(f+".pegs.json")).read_text())); dt = time.process_time()-t0; n += 1; c = codes(t); h = t.height_stats()
            with self.subTest(job=f): self.assertTrue({"gate_high", "wire_hit", "joint_z", "align_missing", "comb_check", "slot_mouth", "tug_missing", "lid_look"} <= c, c); self.assertGreater(h["over_straight"], h["gate_entries"]/2); self.assertLess(dt, 15)
            print(f"\nrev B {f}: {h['over_straight']} of {h['gate_entries']} wires above the straight slot at the swing, highest +{h['highest_at_gate']}; checked in {dt:.1f} s CPU", end="")
        if not n: self.skipTest("no rev B jobs here")
    def test_pose(self):
        """parts lie off their pockets and a little turned: the shift brings every joint home, without it joints miss"""
        rnd = random.Random(3)
        for k in range(6): pose = {r: (rnd.uniform(-.07, .07), rnd.uniform(-.2, .2), rnd.uniform(-1, 1)) for r in ("R1", "R2", "D1", "J1P", "J1N")}; self.assertEqual(codes(T.simulate(CMDS, SLOTS, PROD, PEGS, pose)), set())
        far = {"R1": (0.05, 0.36, 0.0)}; self.assertEqual(codes(T.simulate(CMDS, SLOTS, PROD, PEGS, far)), set())
        c = [x for x in CMDS if x.name != "ALIGN"]; self.assertTrue({"miss", "align_missing"} <= codes(T.simulate(c, SLOTS, PROD, PEGS, far)))
    def test_shift_plus_tug_reaches_the_far_gate(self):
        """a part 0.2 off towards the needle, corrected by ALIGN, leaves 0.29 beside the gate on the far side; the 0.3 tug then runs into it"""
        e = [v["msg"] for v in T.simulate(CMDS, SLOTS, PROD, PEGS, {"R1": (-0.2, 0, 0)}).fail.values()]; self.assertTrue(e and all("(tug)" in m for m in e), e)
    def test_pose_beyond_the_limit(self): self.assertIn("align_limit", codes(T.simulate(CMDS, SLOTS, PROD, PEGS, {"D1": (0.3, -0.3, 0)})))
    def test_shift_formula(self):
        """R1.1 is 1.3 up from the middle of R1; R1 turned +2 deg moves it by -1.3*0.0349 in X"""
        t = T.Twin(CMDS, SLOTS, PROD, PEGS, {"R1": (0.05, 0.1, 2.0)}); t.run(); j = next(j for j in t.joints if j["hit"] == "R1.1"); a = math.radians(2)
        self.assertAlmostEqual(j["xy"][0], 123+63+.05-a*1.3, places=6); self.assertAlmostEqual(j["xy"][1], 78.5+20.8+.1, places=6)
    def test_notch_dip_only_at_the_comb(self):
        """contract item 19: Z -1.0 is allowed between post and right rail, nowhere else"""
        a = next(l for l in JOB.splitlines() if l.startswith("G0 X230 Y")); y = a.split("Y")[1]
        good = f"G0 X241 Y{y}\nTOOL_DOWN TOOL=needle\nG1 Z0.4 F600\nG1 X235.3 F600\nG1 Z-1.0 F600\nG1 Z0.4 F600\nG1 X230 F600"; old = a+"\nTOOL_DOWN TOOL=needle\nG1 Z0.4 F600"
        self.assertEqual(codes(self.sub(old, good)), set()); self.assertIn("collision", codes(self.sub(old, good.replace("Z-1.0", "Z-1.3")))); self.assertIn("collision", codes(self.sub(old, good.replace("X235.3", "X238.5"))))
    def test_knife_stays_off_the_walls(self): self.assertIn("knife", codes(self.sub("Y0=88.5", "Y0=84")))
    def test_pick_stow(self):
        """item 20: with 16 up the stowed pick clears a wall that 12 up would hit"""
        self.assertEqual(T.STOW_PICK, 16.0)
    def test_align_without_look(self): self.assertIn("align_look", codes(self.sub("LOOK WHAT=part REF=R1", "LOOK WHAT=tray")))
    def test_missing_dip_is_also_seen_in_the_heights(self):
        """on the way to J1P.1, behind two pegs, the model itself says the wire stays too high; the contract rule is not needed there"""
        e = [x["code"] for d, e in T.try_fault("no_dip", CMDS, SLOTS, PROD, PEGS, run()) if "J1P.1" in d for x in e]; self.assertEqual(e.count("gate_high"), 2)
    def test_no_gate(self): p = json.loads(json.dumps(PEGS)); del p["gates"][5]; self.assertIn("no_gate", codes(run(pegs=p)))
    def test_slots_need_mouths(self): p = json.loads(json.dumps(PEGS)); [g.pop("mouth") for g in p["slots"]]; self.assertIn("slot_mouth", codes(run(pegs=p)))
    def test_beside_the_slot(self): p = json.loads(json.dumps(PEGS)); p["slots"][2]["y"] += 1.6; self.assertIn("slot_miss", codes(run(pegs=p)))
    def test_inside_the_slot_mouth(self): p = json.loads(json.dumps(PEGS)); p["slots"][2]["y"] += 0.7; self.assertNotIn("slot_miss", codes(run(pegs=p)))
    def test_beside_the_gate(self): p = json.loads(json.dumps(PEGS)); p["gates"][5]["y"] += 0.29; self.assertEqual(codes(run(JOB.replace("Y95.200", "Y93.900"), pegs=p)) & {"gate_miss"}, {"gate_miss"})
    def test_needle_rubs_a_cap(self): self.assertIn("peg_cap", codes(self.sub("X210.000 Y96.000", "X209.450 Y96.000")))
    def test_needle_near_a_gate(self): self.assertIn("gate_hit", codes(self.sub("X207.600 Y125.500", "X206.450 Y125.500")))
    def test_tug_can_hit_a_gate(self):
        """a gate 0.3 from the needle on the side it tugs to: at rest it is clear, the tug comes within 0.1"""
        p = json.loads(json.dumps(PEGS)); p["gates"][3]["x"] = 69-.41-.35-.6; e = [v["msg"] for v in run(pegs=p).fail.values() if v["code"] == "gate_hit"]; self.assertTrue(any("(tug)" in m for m in e), e)
    def test_tug_the_wrong_way(self): self.assertIn("tug", codes(self.sub("TUG DX=0.3", "TUG DX=-0.3")))
    def test_led_too_high(self): self.assertIn("high_travel", codes(self.sub("G1 Z8.200 F600", "G1 Z12.000 F600")))
    def test_lid_free(self): self.assertIn("lid_free", codes(self.sub("LID_FREE\n", "")))
    def test_scatter(self):
        r = T.scatter(run(), 4000); a, b, c = (r[k]["joints_land"] for k in ("as planned: V mouths and ALIGN", "without ALIGN", "without V mouths")); self.assertGreater(a, b); self.assertGreater(a, c); self.assertGreater(a, .98)
        z = T.scatter(run(), 50, S={k: 0.0 for k in T.SCATTER}); self.assertEqual(z["as planned: V mouths and ALIGN"]["all_joints_of_a_product"], 1.0); self.assertEqual(z["slots"]["without"]["caught"], 1.0)

L = JOB.splitlines()
def lines(at, *new, drop=0, k=0):
    """the job with new lines in front of the k-th line that starts with at; drop = lines taken out there"""
    i = [n for n, v in enumerate(L) if v.startswith(at)][k]; return "\n".join(L[:i]+list(new)+L[i+drop:])
def more(key, *v): p = json.loads(json.dumps(PEGS)); p[key] += v; return p

class Review(unittest.TestCase):
    """holes found by a second reader: every one of these jobs used to pass"""
    def msgs(self, t, code): return [e["msg"] for e in t.fail.values() if e["code"] == code]
    def test_swing_with_the_wire_lifted_again(self):
        """sinks behind the gate of R1.2, goes back up, and swings level at +2.8"""
        a = "ALIGN REF=R1 DX=0 DY=-1.3"; i = L.index(a); self.assertIn("gate_high", codes(run(lines(a, "G1 Z9.8 F600", a, L[i+1], "G1 Z7.4 F600", drop=2))))
    def test_sinking_in_two_steps_is_fine(self): a = "ALIGN REF=R1 DX=0 DY=-1.3"; i = L.index(a); self.assertEqual(codes(run("\n".join(L[:i-1]+["G1 Z9.2 F600"]+L[i-1:]))), set())
    def test_high_in_the_gate_it_left_by(self):
        """GND leaves J1N and goes to the peg at +2.8: it then lies +1.96 high in the exit gate"""
        t = run(JOB.replace("Z7.700 F600\nG1 Z8.200", "Z9.800 F600\nG1 Z9.800")); self.assertTrue(any("finished wire GND" in m for m in self.msgs(t, "gate_high")))
    def test_no_dip_after_leaving(self): self.assertTrue(any("after leaving R2.1" in m for m in self.msgs(run(lines("G1 X191.500 Y91.200", "G1 X191.500 Y91.200 F3000", drop=2)), "no_dip")))
    def test_over_the_wall_and_on(self): self.assertIn("high_travel", codes(run(lines("G1 X212.300", "G1 X198.000 Y125.500 F3000", drop=1))))
    def test_busy(self):
        for c in ("LOOK WHAT=tray", "TABLE SLOT=1 DEG=50", "ATTENDED REASON=x", "LID_FREE"):
            with self.subTest(command=c): self.assertTrue({"attached_tool", "tool_down"} <= codes(run(lines("VERIFY", c))))
        self.assertIn("tool_down", codes(run(lines("G1 Z1.0", "LOOK WHAT=tray"))))
    def test_look_at_nothing(self): self.assertIn("unknown", codes(run(JOB.replace("WHAT=tray", "WHAT=xyz"))))
    def test_table_needs_degrees(self): self.assertIn("slot", codes(run(JOB.replace(" DEG=50", "")))); self.assertIn("slot", codes(run(JOB.replace("X=380 ", "X=375 ").replace("X410 ", "X405 ").replace("DEG=350", "DEG=290"))))
    def test_tug_somewhere_else(self): i = [n for n, v in enumerate(L) if v.startswith("TUG")][1]; M = L[:i]+L[i+1:]; k = next(n for n in range(i, len(M)) if M[n].startswith("G1 X")); self.assertIn("tug", codes(run("\n".join(M[:k+1]+[L[i]]+M[k+1:]))))
    def test_class_by_pad(self):
        for a, b in (("small", "foo"), ("small", "big"), ("big", "small"), ("big", "pad")):
            with self.subTest(was=a, now=b): self.assertEqual(codes(run(JOB.replace("CLASS="+a, "CLASS="+b))), {"joint_class"})
    def test_commoned(self): self.assertEqual(codes(run(JOB.replace("CLASS=big WIRE", "CLASS=big COMMONED=1 WIRE", 1))), {"commoned"})
    def test_gate_under_the_leaning_iron(self): self.assertTrue(any("leaning iron" in m for m in self.msgs(run(pegs=more("gates", {"x": 63, "y": 15.7})), "gate_hit")))
    def test_slots(self): self.assertIn("slot_miss", codes(run(pegs={**PEGS, "slots": []}))); p = json.loads(json.dumps(PEGS)); p["slots"][0]["x"] = 60; self.assertIn("slot_miss", codes(run(pegs=p)))
    def test_thick_part_of_the_needle(self):
        """mouth +2.8, 0.6 from the right wall: the 0.82 tip clears it, the 1.6 barrel above does not"""
        self.assertIn("needle barrel hits right wall", self.msgs(run(lines("G1 Z9.800", "G1 Z9.800 F600", "G1 X213.400 F600", drop=1)), "collision"))
    def test_align_before_the_gate(self): a = "ALIGN REF=R1 DX=0 DY=-1.3"; i = L.index(a); t = run("\n".join(L[:i-3]+[a]+L[i-3:i]+L[i+1:])); self.assertIn("align_early", {e["code"] for e in t.warn.values()}); self.assertNotIn("align_early", {e["code"] for e in run().warn.values()})
    def test_room_for_align(self): self.assertEqual(sum(e["code"] == "align_room" for e in run().warn.values()), 3)
    def twin(self, *rows): t = T.Twin(CMDS, SLOTS, PROD, PEGS); t.laid[:len(rows)] = rows; t.n_laid = len(rows); return t
    def test_wire_on_wire(self):
        """by hand: new wire level at 0.1, 10 long; an old one crosses its middle at 1.87, also 10 long and in its middle: they meet half way between 0.1 and 1.87+0.23"""
        t = self.twin((5, -5, 5, 5, 1.87, 1.87, 0)); P = [(0, 0, (.1,)*3), (10, 0, (.1,)*3)]; Q = t.rest_on(P); self.assertEqual(len(Q), 3); self.assertAlmostEqual(Q[1][2][0], 1.1, places=6); self.assertAlmostEqual(t.rest_on(P, True)[1][2][0], 2.1, places=6)
        t = self.twin((5, -5, 5, 5, 0, 0, 0)); H = [(0, 0, (1.,)*3), (10, 0, (1.,)*3)]; self.assertEqual(t.rest_on(H), H)                                   # already above: nothing changes
        t = self.twin((2, -1, 2, 9, 2.5, 2.5, 0)); Q = t.rest_on(P); ko, kn = 1/1+1/9, 1/2+1/8; self.assertAlmostEqual(Q[1][2][0], (ko*2.73+kn*.1)/(ko+kn), places=6)
    def test_wire_on_wire_at_a_gate(self):
        """an older wire stretched +2.6 high just outside the gate of R1.2 holds wire A out of the straight slot"""
        c, s = T.parse(JOB); t = T.Twin(c, s, PROD, PEGS); t.wires = []; x, y = 123+68.6, 78.5+18.3; keep = t.lay_down
        def lay(P):
            keep(P)
            if t.n_laid < 40 and not getattr(t, "extra", 0): t.extra = 1; t.laid[t.n_laid] = (x, y-3, x, y+3, 9.6, 9.6, 0); t.n_laid += 1
        t.lay_down = lay; t.run(); self.assertTrue(any("wire A" in m and "R1.2" in m for m in self.msgs(t, "gate_high")))

def brute(X, H, B, mu, Xn, zn, h=1e-3):
    """friction by another road: many small pushes, one node at a time, always the node that is worst off"""
    H = list(H)
    for _ in range(400000):
        e = []
        for i in range(1, len(X)):
            a, z = (X[i+1], H[i+1]) if i+1 < len(X) else (Xn, zn); e.append((z-H[i])/(a-X[i])-(H[i]-H[i-1])/(X[i]-X[i-1]))
        k = max(range(len(e)), key=lambda k: abs(e[k])-mu*B[k+1]); over = abs(e[k])-mu*B[k+1]
        if over < 1e-6: return H
        a = X[k+2] if k+2 < len(X) else Xn; H[k+1] += math.copysign(over/(1/(a-X[k+1])+1/(X[k+1]-X[k])), e[k])
    raise RuntimeError("no rest found")

class Height(unittest.TestCase):
    def test_one_peg_by_hand(self):
        """anchor at 0, peg 10 away with a quarter turn, mouth 10 further. mu*w = 0.55: from rest at 2.0 the wire holds a slope change of 0.4 but not of 0.8"""
        w = math.pi/2; X, B = [0.0, 10.0], [0.0, w]; H = [0.0, 2.0]; T.slide(X, H, B, .35, 20.0, 0.0); self.assertEqual(H, [0.0, 2.0])                     # slopes +0.2, -0.2
        H = [0.0, 4.0]; T.slide(X, H, B, .35, 20.0, 0.0); self.assertAlmostEqual(H[1], .35*w*5, places=9)                                                # slides until h/10+h/10 = mu w
        H = [0.0, 4.0]; T.slide(X, H, B, 0.0, 20.0, 1.0); self.assertAlmostEqual(H[1], .5, places=9)                                                     # no friction: straight line
    def test_against_brute_force(self):
        rnd = random.Random(5)
        for t in range(20):
            n = rnd.randint(1, 4); X, B = [0.0], [0.0]
            for i in range(n): X.append(X[-1]+rnd.uniform(1.5, 12)); B.append(rnd.uniform(.02, 1.2))
            mu = rnd.choice(T.MUS); H = [.1]*(n+1); G = list(H); Xn = X[-1]+4
            for k in range(6): Xn = max(X[-1]+2, Xn+rnd.uniform(-3, 4)); z = rnd.uniform(.3, 2.8); T.slide(X, H, B, mu, Xn, z); G = brute(X, G, B, mu, Xn, z)
            self.assertLess(max(abs(a-b) for a, b in zip(H, G)), 2e-3, f"case {t}: {H} {G}")
    def lead(self, dip, mu_index, wrap=2.8):
        """from a pad, three quarters round a peg at the wrap height, dip or not, over a gate, down: height at the gate, 6 mm after the peg"""
        P = [T.guide(0, 0, T.R_CONTACT, T.PEG_TOP)]; s = T.String((-8, T.R_CONTACT), T.DECK+.115, (-5, T.R_CONTACT), P, 1e9, T.DECK+.4); D = T.DECK
        s.move((-5, 1.2), D+wrap); [s.move(q, D+wrap) for q in ((-5, 2.4), (0, 2.4), (2, 2), (2.4, 0), (2, -2), (0, -2.4))]; s.move((-4, -1.2), D+wrap)
        if dip: s.move((-4, -1.2), D+.4); s.move((-4, -1.2), D+2.8)
        s.move((-4, -1.2), D+2.8); s.move((-13.5, -1.2), D+2.8); s.move((-13.5, -1.2), D+.4); return max(z[1][mu_index]-D for z in T.Twin.cross(s.points()[3:], -6, -1.2, 9)), s
    def test_dip_brings_the_wire_down(self):
        self.assertLess(self.lead(False, 0)[0], .4)                      # slippery: always low
        self.assertGreater(self.lead(False, 2)[0], 1.5)                                # grippy: rides high
        for m in (1, 2): self.assertLess(self.lead(True, m)[0], self.lead(False, m)[0]-.05)     # the dip helps a little: going up again lifts the wire again
        self.assertGreater(self.lead(False, 2)[0], self.lead(False, 1)[0]); self.assertLess(self.lead(False, 2, .8)[0], .8)        # leading the wire low helps much more
    def test_heights_hold_the_friction_rule(self):
        _, s = self.lead(False, 2)
        for H, mu in zip(s.H, T.MUS[1:]):
            Z, X = H+[s.zn], s.X+[s.Xn]; sl = [(b-a)/(y-x) for a, b, x, y in zip(Z, Z[1:], X, X[1:])]
            for i in range(1, len(H)): self.assertLessEqual(abs(sl[i]-sl[i-1]), mu*s.B[i]+1e-6)
        self.assertAlmostEqual(sum(s.B), s.c[-1][2], places=6)
    def test_nodes_follow_the_needle_back(self):
        P = [T.guide(0, 0, T.R_CONTACT, T.PEG_TOP)]; s = T.String((-8, 1), T.DECK, (-5, 2.5), P, 1e9, T.DECK+1); ring = [(2.5*math.sin(a), 2.5*math.cos(a)) for a in np.arange(0, 4, .3)]
        for q in ring: s.move(q, T.DECK+1.5)
        n = len(s.X); self.assertGreater(n, 8)
        for q in ring[::-1]+[(-5, 2.5)]: s.move(q, T.DECK+1.5)
        self.assertEqual((s.c, len(s.X), s.cnt), ([], 1, []))
    def test_segment_distances(self):
        rnd = np.random.default_rng(2); S = rnd.uniform(-5, 5, (300, 4)); a, b = (-3.0, 1.0), (4.0, -2.0); d = T.Twin.seg_segs(a, b, S)
        for r, v in zip(S, d): q = min(T.seg_near((r[0]+(r[2]-r[0])*t, r[1]+(r[3]-r[1])*t), a, b)[0] for t in np.linspace(0, 1, 400)); self.assertLess(abs(q-v), .02); self.assertAlmostEqual(v, min(9, T.seg_segment(a, b, r[:2], r[2:])) if v < 1 else v, places=6)

class Wire(unittest.TestCase):
    def test_wrap_and_unwind(self):
        g = [T.guide(0.0, 0.0, T.R_CONTACT, 99)]; s = T.String((10, -5), 0, (5, -5), g, -1e9)
        for q in ((-6, -5), (-6, 6), (10, 5)): s.move(q, 0)
        r = T.R_CONTACT; a = math.acos(r/math.hypot(10, 5)); th = 2*math.pi-2*(math.atan2(5, 10)+a)     # contact angle, by hand
        self.assertAlmostEqual(T.poly_len(s.poly()), 2*math.sqrt(125-r*r)+r*th, delta=0.02); self.assertEqual(len(s.c), 1)
        for q in ((-6, 6), (-6, -5), (5, -5)): s.move(q, 0)
        self.assertEqual(s.c, []); self.assertAlmostEqual(T.poly_len(s.poly()), 5, places=6)
    def test_against_elastic_band(self):
        rnd = random.Random(7); n = 0
        while n < 4:
            discs = []
            while len(discs) < 7:
                c = (rnd.uniform(5, 35), rnd.uniform(5, 25))
                if all(math.dist(c, d) > 5 for d in discs): discs.append(c)
            path = [(0.0, 15.0)]
            while len(path) < 7:
                q = (rnd.uniform(0, 40), rnd.uniform(0, 30))
                if all(T.seg_near(c, path[-1], q)[0] > 1.8 for c in discs): path.append(q)
            s = T.String(path[0], 0, path[0], [T.guide(*c, T.R_CONTACT, 99) for c in discs], -1e9)
            for q in path[1:]: s.move(q, 0)
            B = relax(path, [(*c, T.R_CONTACT) for c in discs]); L = T.poly_len(s.poly()); LB = T.poly_len([tuple(p) for p in B])
            self.assertLess(abs(L-LB), 0.004*LB+0.1); self.assertLess(max(T.poly_near(tuple(p), s.poly()) for p in B[::10]), 0.35); n += 1
    def test_slips_over_a_peg_when_high(self):
        s = T.String((0, 0), 7, (3, 0), [T.guide(5.0, 2.0, T.R_CONTACT, T.PEG_TOP)], -1e9); s.move((10, 0), 7); s.move((10, 0), 16); s.move((8, 8), 16); s.move((2, 8), 16); self.assertEqual(s.c, [])
    def test_lands_on_a_peg(self):
        s = T.String((0, 0), 7, (3, 0), [T.guide(8.0, 0.0, T.R_CONTACT, T.PEG_TOP)], -1e9); s.zn = 16; s.move((10, 0), 16); s.move((10, 0), 7); self.assertIn(("peg_over", 0), s.events)

    def test_gate_catches_only_inside_its_mouth(self):
        """the needle comes over the gate beside its middle and sinks: inside the V the wire ends in the slot, outside it lies on the teeth"""
        def lay(off, swing=True):
            D = T.DECK; g = [T.guide(20.0, k*(T.R.GATE_GAP/2+T.GATE_R), T.GATE_R+T.WR, D+T.R.GATE_H, -k, T.GATE, T.R.GATE_MOUTH) for k in (1, -1)]
            s = T.String((40, off), D+.115, (37, off), g, -1e9, D+.4); s.move((37, off), D+2.8); s.move((12, off), D+2.8); s.move((12, off), D+.4); s.move((12, 0 if swing else off), D+.4); return abs(T.Twin.cross(s.points(), 20, 0, 9)[0][0])
        self.assertLess(lay(.7), .2); self.assertLess(lay(-.7), .2); self.assertGreater(lay(1.2, False), 1.1)

class Yield(unittest.TestCase):
    def test_against_formula(self):
        for r in T.monte_carlo(40, 12, [.01, .05]): self.assertAlmostEqual(r["good"], r["exact"], delta=0.005); self.assertAlmostEqual(r["good"]+r["reject"]+r["escape"], 1, delta=1e-9)
if __name__ == "__main__": unittest.main()
