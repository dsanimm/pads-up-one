"""All process numbers in one place (mm, s, C). EST = design estimate, tune on coupons."""
WIRE_D = 0.23; WIRE_OHM_M = 0.544; WIRE_MAX_A = 0.7          # 0.2 mm copper over enamel; current EST
PEG_D = 2.0; PEG_H = 3.5; PEG_CAP = 2.6; BEND_MIN_DEG = 6.0
JOINT_KEEP = 3.0       # foreign wire to joint centre (preferred)
HOT_CLEAR = 1.6        # closer than this and the tip itself may touch a wire already laid (EST)
JOINT_HARD = 1.0       # foreign wire to joint centre (never closer)
ESCAPE = 4.5; ESCAPE_STAGGER = 3.0
IRON_BELOW = 0.4       # deployed iron tip is this much lower than the needle mouth
NEEDLE_Z = 0.4; NEEDLE_WRAP = 0.8; NEEDLE_HI = 2.8; NEEDLE_R = 0.41    # mouth above the deck: at a joint, normal travel, over gates; 21G dispensing tip
WIRE_OVER = 0.5; WIRE_NEAR = 1.0; MU = 0.35       # mouth passes at least this far above an earlier wire that runs within WIRE_NEAR; wire on printed plastic (EST)
NEEDLE_OFF = 3.0       # needle stands this far from the joint, on the side opposite the arriving wire
MAX_JOINTS_PER_WIRE = 12     # a net longer than this shares a pad between two wires, and the second needle then lands on the first wire's end
DECK_Z = 7.0; WALL_ABOVE = 8.0; WALL_T = 2.0; FACE_T = 1.6; DIFFUSER_T = 0.8
WELL_DEPTH = 1.0; WELL_W = 1.0; WELL_WIRE = 2.0
POCKET_CLEAR = 0.20; POCKET_LEAD = 0.5
FRONT_CLEAR = 10.0     # joints to the front wall (iron leans 35 deg forward)
PITCH_MIN = 1.27; PLACE_LIMIT = 0.40
MAX_FOOT = (100, 174); MAX_H = 45; MAX_V = 24; TEST_V = 5      # TEST_V: the only voltage the tester can supply
LOW_OHM = 300     # below this a part between two nets needs a wanted value in COMB_SHORTS (the meter calls anything under 200 a leak)
LID_RIB_PITCH = 35.0; RIB_SPAN = 40.0; LID_GAP = 0.3; LID_T = 2.0; LID_TOP = 1.6; LID_RIM_Z = 7.15; SLOT_MOUTH = 2.0; ALIGN_MAX = 0.40; LEDGE = 0.8; NOTCH_DIP = -1.0; KNIFE_END = 7.0   # telescoping cap over the tray walls
KNIFE_IN = 3.2         # tails are cut this far inside the tray's right edge
GATE_GAP = 0.6; GATE_T = 1.2; GATE_H = 2.4; GATE_STRAIGHT = 1.6; GATE_MOUTH = 0.85; GATE_HALF = 1.65      # slotted V-mouth gate beside each pad: centres the wire on the pad
GATE_OFF = 4.5         # gate centre to pad centre: leaves the needle (3.0 past the pad) room in front of the far gate
GATE_SLOPE = 0.70      # steepest arrival at a gate; the needle first aims along the wire's own line, sinks, then swings level with the pad
LEAN_X = 2.4; LEAN_Y = 5.3   # no peg in this box in front of a joint: the iron leans over it
NEEDLE_PEG = 2.15      # needle centre stays this far from peg centres
# machine (SPEC rev B)
BED = 220; TRAY_X1 = 213.0; LID_X0 = 5.0
COMB_X = 230.0; COMB_Y0 = 62.0; COMB_PITCH = 3.0; COMB_N = 32; COMB_TOP = 0.0
B_RANGE = (-32.0, 430.0); A_RANGE = (-122.0, 220.0); AB_MIN = 90.0
TOOL_DX = {"iron": 0.0, "needle_L": -3.0, "needle_R": 3.0, "pick": -30.0, "cam": 32.0}
TABLE = (412.0, 85.0, 90.0)      # turntable centre x, radius usable, disc radius
