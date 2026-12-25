* Meter front end, one place for the values. Vhi/Vlo/Vsh are Pico pins; an input (hi-Z) pin is a 100 Meg source resistance.
.param ron=70 rsense=1000 rpin=30 rhi=30 rlo=1e8 rsh=1e8 vhi=3.3 vlo=0 vsh=0
.model BAV99 D(IS=2.5n N=1.8 RS=0.8 BV=75)
.model D5408 D(IS=20n N=1.9 RS=0.02 BV=1000)
.model ESD D(IS=2.5e-14 N=1.05 RS=10)
.model LEDR D(IS=1e-18 N=2.0 RS=5)
Vdd vdd 0 3.3
VPH ph 0 {vhi}
VPL pl 0 {vlo}
VPS ps 0 {vsh}
Rph ph ph1 {rhi}
Rpl pl pl1 {rlo}
Rps ps ps1 {rsh}
R1 ph1 d 1200
R2 pl1 d 22k
R3 ps1 d 47
Rs d f {rsense}
* 32 closed channels of leakage on each bus, 100 nA in all
IlF 0 f 100n
Rmf f pf {ron}
Rmr r pr {ron}
Vr r 0 0
* sense bus after its own mux and 4k7, two copies = the two positions of the sense mux
Rsa pf sa 4770
Rsb pr sb 4770
Da1 sa vdd BAV99
Da2 0 sa BAV99
Db1 sb vdd BAV99
Db2 0 sb BAV99
Rada sa 0 3meg
Radb sb 0 3meg
