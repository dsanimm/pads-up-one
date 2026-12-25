"""Hand-written rev C job for mini_product.json. Every coordinate is typed in by hand; no planner code is used."""
OX, OY = 123.0, 78.5          # tray local -> bed for the 90 x 60 tray
D = 7.0                       # deck
def job():
    o = [";SLOT 1 X=360 Z=1.0 BIT=n08 REF=R1 TYPE=R1206", ";SLOT 2 X=360 Z=1.0 BIT=n08 REF=R2 TYPE=R1206 ANGLE=90",
         ";SLOT 3 X=350 Z=1.5 BIT=n08 REF=D1 TYPE=LED1206", ";SLOT 4 X=345 Z=14.5 BIT=cup10 REF=BT1 TYPE=AA_CELL",
         ";SLOT 5 X=375 Z=5.2 BIT=n08 REF=J1P TYPE=CLIP_P", ";SLOT 6 X=380 Z=5.2 BIT=n08 REF=J1N TYPE=CLIP_N",
         "ASSEMBLY_BEGIN PRODUCT=mini W=90 D=60 H=22", "COMB_CHECK", "TOOL_UP TOOL=ALL", "G0 Z30 F9000", "LOOK WHAT=tray", "BIT BIT=n08"]
    def place(slot, sx, sz, ref, x, y, rot, top, stock=0):
        o.extend([f"TABLE SLOT={slot} DEG={60*slot-10}", "G0 Z30 F9000", f"ROTATE A={stock}", f"G0 X{sx+30} Y108.5", "TOOL_DOWN TOOL=pick", f"G1 Z{sz} F600", "VACUUM S=1", "G0 Z30 F9000",
                  f"ROTATE A={rot}", f"G0 X{OX+x+30} Y{OY+y}", f"G1 Z{top} F600", "VACUUM S=0", "PRESS FORCE=3", "G0 Z30 F9000", "TOOL_UP TOOL=pick", f"LOOK WHAT=part REF={ref}"])
    side = [-3]
    def at(x, y): return f"X{OX+x-side[0]:.3f} Y{OY+y:.3f}"          # datum for a needle at local x,y
    def z(h): o.append(f"G1 Z{D+h:.3f} F600")                          # mouth height above the deck
    def go(*pts): o.extend(f"G1 {at(*p)} F3000" for p in pts)
    def dip(x, y, h=.4): go((x, y)); z(h)                               # 2 mm outside a gate
    def joint(ref, pad, dx, dy, cls, w, x, y):
        """the needle has sunk past the pad: shift, swing level, solder, test, let go, shift off"""
        i = ref+"."+pad; o.append(f"ALIGN REF={ref} DX={dx} DY={dy}"); go((x+side[0], y))
        o.extend([f"JOINT ID={i} CLASS={cls} WIRE={w}", f"VERIFY ID={i} WIRE={w}", f"TUG DX={side[0]/10}", "WIRE_FREE", "ALIGN REF=NONE"])
    def post(n, w, y):                                                  # n = post, then over the wall and down just inside it
        side[0] = -3
        o.extend(["NEEDLE_SIDE SIDE=L", "G0 Z30 F9000", f"G0 X230 Y{62+3*n}", "TOOL_DOWN TOOL=needle", "G1 Z0.4 F600", f"JOINT ID=post{n} CLASS=post WIRE={w}", "TUG DX=-0.3", "WIRE_FREE",
                  "G1 Z17 F600", f"G1 {at(86.3, y)} F3000"]); z(2.8)
    def end(w): z(4.6); o.extend(["WIRE_SNIP", "TOOL_UP TOOL=needle", "G0 Z30 F9000", "TIP_CLEAN", f"COMB_SHORTS {'EXPECT=A:VCC:100 ' if 'VCC' in w else ''}WIRES={w}"])
    place(1, 360, 1.0, "R1", 63, 19.5, 0, 7); place(2, 360, 1.0, "R2", 72, 14, 180, 7, 90); place(3, 350, 1.5, "D1", 48, 16.5, 0, 7)
    place(5, 375, 5.2, "J1P", 17, 47, 0, 7); place(6, 380, 5.2, "J1N", 75, 47, 0, 7)
    # GND: slot y 46.5 -> gate (79.6, 47) -> J1N.1 -> out by the same gate -> round the peg (81.5, 17.5) -> gate (76.5, 15.3) -> R2.2
    post(21, "GND", 46.5); z(.4); z(2.8); go((72, 47.404)); z(.4); joint("J1N", "1", 0, 0, "big", "GND", 75, 47)
    z(2.8); dip(81.6, 47, .7); z(1.2); go((84, 40), (84, 17.5), (83.6, 16), (82.6, 15.2), (81.2, 15.1)); dip(78.5, 15.72); z(2.8); go((69, 13.72)); z(.4); joint("R2", "2", 0, 1.3, "small", "GND", 72, 15.3); end("GND")
    # K: slot y 13.5 -> gate (76.5, 12.7) -> R2.1 -> gate (67.5, 12.7) -> gate (52.5, 15.2) -> D1.2
    post(10, "K", 13.5); dip(78.5, 12.83); z(2.8); go((69, 12.22)); z(.4); joint("R2", "1", 0, -1.3, "small", "K", 72, 12.7)
    z(2.8); dip(65.5, 12.7); z(1.2); dip(54.5, 14.87); z(2.8); go((45, 16.45)); z(.4); joint("D1", "2", 0, -1.3, "small", "K", 48, 15.2); end("GND,K")
    # A: slot y 22.5, over the GND wire, gate (67.5, 18.2) -> R1.2 -> gate (58.5, 18.2) -> gate (52.5, 17.8) -> D1.1
    post(13, "A", 22.5); go((80, 20.7)); dip(69.5, 18.6); z(2.8); go((60, 16.7)); z(.4); joint("R1", "2", 0, -1.3, "small", "A", 63, 18.2)
    z(2.8); dip(56.5, 18.2); z(1.2); dip(54.5, 17.93); z(2.8); go((45, 17.3)); z(.4); joint("D1", "1", 0, 1.3, "small", "A", 48, 17.8); end("GND,K,A")
    # VCC: slot y 25.5, over the GND wire, gate (67.5, 20.8) -> R1.1; rock; gate (58.5, 20.8) -> pegs (14, 33) and (8, 45.885) -> gate (12.4, 47) from the left -> J1P.1
    post(14, "VCC", 25.5); go((80, 23.5)); dip(69.5, 21.24); z(2.8); go((60, 19.16)); z(.4); joint("R1", "1", 0, 1.3, "small", "VCC", 63, 20.8)
    z(2.8); o.append("NEEDLE_SIDE SIDE=R"); side[0] = 3
    dip(56.5, 20.8); z(1.2); go((40, 24.6), (16, 30.1), (13, 30.6), (11.6, 31.8), (11.4, 33.6), (5.4, 45), (5.4, 46.3), (6.2, 48), (8, 48.5)); dip(10.4, 47); z(2.8); go((20, 47)); z(.4)
    joint("J1P", "1", 0, 0, "big", "VCC", 17, 47); end("GND,K,A,VCC")
    o.extend(["COMB_POWER ON=1 V=post14 GND=post21 AMAX=0.2", "COMB_FLASH TX=post13 RX=post10 GND=post21 PWR=post14 FILE=mini.bin", "SELFTEST NAME=D1_current_step", "COMB_POWER ON=0",
              "BIT BIT=knife", "KNIFE_CUT X=209.8 Y0=88.5 Y1=128.5", "SELFTEST NAME=D1_current_step", "_JC_IRON ON=0", "G4 P200000", "BIT BIT=cup10"])
    place(4, 345, 14.5, "BT1", 46, 47, 0, 16.1)
    o.extend(["LID_FREE", "G0 X20.3 Y108.5", "LOOK WHAT=lid_bed", "BIT BIT=cup20", "ROTATE A=0", "G0 X82.3 Y108.5", "TOOL_DOWN TOOL=pick", "G1 Z14.85 F600", "VACUUM S=1", "G0 Z40 F9000", "G0 X198", "G1 Z22 F600", "VACUUM S=0", "PRESS FORCE=30",
              "G0 Z40 F9000", "TOOL_UP TOOL=ALL", "LOOK WHAT=lid", "COOL_BED T=27", "EJECT BIN=pass", "ASSEMBLY_END"])
    return "\n".join(o)+"\n"

if __name__ == "__main__":
    from pathlib import Path
    Path(__file__).with_name("mini_job.gcode").write_text(job())
