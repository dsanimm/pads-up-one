; Uses every command of JOB_FORMAT.md and every macro. A made-up mini job, not a product.
; First the maintenance part and a "print"
TABLE_IS_LOW
G28
BED_MESH_PROFILE LOAD=default
COMB_CHECK                          ; before a print: the carriages change places and back
; CHECK guard X -122 Z 60 AT parked
GET_POSITION
PADSUP_STATUS
G90
M83
SET_GCODE_OFFSET Z=0.05             ; a user's babystep must survive the assembly
G0 X160 Y100 Z0.2 F6000
G1 X170 E0.5 F1200
G0 Z30 F600
; --------------- assembly
ASSEMBLY_BEGIN PRODUCT=glow_tile W=100 D=90 H=17
; CHECK begin Z 60.05 AT -122
GET_POSITION
COMB_CHECK
; CHECK comb X 430 Z 60.05 AT table
GET_POSITION
JC_COUPON
WIRE_PRIME LEN=8
LOOK WHAT=tray
LOOK WHAT=bed_clear
TIP_CLEAN
;SLOT 3 X=342 Z=6 BIT=n08 REF=L1 TYPE=WS2812B
TABLE SLOT=3 DEG=95
G0 X372 Y120 Z20 F9000
TOOL_DOWN TOOL=pick
G0 Z6 F600
VACUUM S=1
G0 Z30 F600
ROTATE A=90
G0 X160 Y100 F9000
G1 Z8 F600
VACUUM S=0
PRESS FORCE=8
G0 Z30
TOOL_UP TOOL=pick
ROTATE A=0
LOOK WHAT=part REF=L1
G0 X-32 F9000                       ; the left limit of carriage B
G0 X100 Y100 Z4 F9000
TABLE SLOT=3 DEG=60                 ; low, but not over the table: allowed
G0 Z20
; wire GND#0 from post 4 (Y=74) to two pads
G0 X230 Y74 Z20 F9000
NEEDLE_SIDE SIDE=R
TOOL_DOWN TOOL=needle
G1 Z0.4 F600
WIRE_FEED LEN=3
JOINT ID=post4 CLASS=post WIRE=GND#0
TUG DX=0.3                          ; right after a post joint
; CHECK post4 X 230 Y 74 Z 6.45 AT 230
GET_POSITION
WIRE_FREE
NEEDLE_SIDE SIDE=L
G1 X218 Y74 Z17 F3000
G1 X200 Y79 Z8.2 F1800
G1 Z7.4
ALIGN REF=L1 DX=5 DY=-10            ; shift = (0.2 + 0.02*10, -0.1 + 0.02*5) = (0.4, 0): the most that is allowed
G1 X200 Y80
; CHECK aligned X 200.4 Y 80 Z 13.45 AT 200.4
GET_POSITION
JOINT ID=L1.GND CLASS=pad CHK=none WIRE=GND#0
VERIFY ID=L1.GND WIRE=GND#0 POST=4
TUG DX=-0.3
; CHECK tugged X 200.4 Y 80 Z 13.45 AT 200.4
GET_POSITION
ALIGN REF=L1 DX=-5 DY=0             ; the next pad of the same part: the shifts must not add up. (0.2, -0.2)
G1 X199 Y80
; CHECK realigned X 199.2 Y 79.8 Z 13.45 AT 199.2
GET_POSITION
ALIGN REF=NONE
G1 X200 Y80
; CHECK nominal X 200 Y 80 Z 13.45 AT 200
GET_POSITION
G1 X190 Y90 Z7.4 F1800
JOINT ID=C1.1 CLASS=small CHK=c:GND:22 WIRE=GND#0
VERIFY ID=C1.1 POST=4 CHK=c:4:22 WIRE=GND#0
WIRE_LOCK
WIRE_FREE
WIRE_SNIP
G0 Z30 F600
TOOL_UP TOOL=ALL
LOOK WHAT=wire WIRE=GND#0
; second wire
G0 X230 Y86 Z20 F9000
TOOL_DOWN TOOL=needle
G1 Z0.4 F600
JOINT ID=post8 CLASS=post WIRE=5V#0
WIRE_FREE
G1 X190 Y95 Z7.4 F1800
JOINT ID=U1.5V CLASS=big CHK=d COMMONED=1 WIRE=5V#0
G1 X180 Y99
JOINT ID=U1.G CLASS=hole CHK=d WIRE=5V#0
WIRE_SNIP
G0 Z30 F600
TOOL_UP TOOL=needle
; electrical
COMB_SHORTS WIRES=GND#0,5V#0
COMB_SHORTS EXPECT=GND:5V:4.7 WIRES=GND#0,5V#0
COMB_POWER ON=1 V=8 GND=4 AMAX=0.5
COMB_FLASH TX=10 RX=11 BOOT=12 GND=GND PWR=5V FILE=/tmp/fw.bin
SELFTEST NAME="SW1 press"
COMB_POWER ON=0
; tails, person, lid
BIT BIT=knife
G0 X239.8 Y60 Z30 F9000
KNIFE_CUT X=209.8 Y0=64 Y1=153
BIT BIT=cup10
G0 X200 Y100 Z40 F9000
ATTENDED REASON="fit three AA cells"
RESUME
SELFTEST NAME="Wi-Fi beacon"
HEAT_OFF WAIT=55
LID_FREE
; CHECK lid_free X 430 Z 60 AT parked
GET_POSITION
LOOK WHAT=lid_bed
LOOK WHAT=lid
BIT BIT=cup20
BIT BIT=n08
; pause with and without a tool down
G0 X200 Y100 Z40 F9000
TOOL_DOWN TOOL=pick
PAUSE
RESUME
TOOL_UP TOOL=pick
COOL_BED T=28
EJECT BIN=reject                    ; open product with a loose lid: two pushes, the lid is carried over in between
ASSEMBLY_END
; CHECK end X -122 Z 60 AT parked
GET_POSITION
EJECT BIN=pass
LOOK WHAT=bed_clear                 ; outside assembly mode the camera head comes over by itself
; CHECK clear X -122 Z 60 AT parked
GET_POSITION
; abort path
ASSEMBLY_BEGIN PRODUCT=custom W=60 D=50 H=20
PADSUP_RESET
G28
PAUSE
RESUME
CANCEL_PRINT
