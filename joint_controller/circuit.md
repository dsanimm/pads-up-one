# Joint controller: meter, iron and safety circuits

Design only. Nothing here has been built. Checked with ngspice (`spice_results.txt`) and a simulated joint (`sim_results.txt`).
Datasheet figures marked (m) are from memory: check them before ordering. Prices are guesses, not quotes.

## 1. Meter

```
Pico pins (3.3 V)                                                          comb posts 0..31
 GP6 HI --1k2--+
 GP7 LO --22k--+-- D --[1.00k 0.1%]-- F bus --- 2 x 4067 ------------------ post i
 GP8 SH --47R--+   |                   |  \__330R__ GP0 UART TX
                  A0                  A1
                   ADS1115 (0x48)                S bus --- 2 x 4067 ------- post i or j
                  A2 -- SN --4k7------------------+
                        SN: BAV99 to 0/3.3 V, 100 pF, GP26 (fast ADC), GP1 (UART RX)
                                                 0 V ----- 2 x 4067 ------- post j   (R bus)
 iron sleeve --+--1k0-- 0 V
               +--1N5408 both ways-- 0 V
               +--4k7--+-- A3      A3: BAV99 to 0/3.3 V, 10 nF
```

| Drive | Pins | Open volts | Current | Used for |
|---|---|---|---|---|
| LV | HI high, SH low | 0.19 V | up to 0.16 mA | breakthrough, shorts, R, C. Silicon stays off |
| LO | LO high | 3.3 V | 0.12 mA | diode, step when a part joins a shared net |
| HI | HI high | 3.3 V | 1.1 mA | diode, tug recording |
| Z0 | HI and SH low | 0 V | - | zero reading, discharge |

Rules built into the code
- Volts are read at both posts through the S bus, which carries no current. So the 70 ohm (or 160 ohm) of the switches drops out.
- Current is the drop over the 1 k resistor, A0 minus A1 of the same converter.
- Post to tip: LV and Z0 alternate, one 20 ms mains cycle apart, read while the heater is off. The difference cancels offsets,
  thermal volts and 50 Hz hum. On 60 Hz mains set `FRAME_MS` to 50, or keep the hum below 10 uA.
- The sleeve clamp is two power diodes, not a zener or TVS: the working signal is only 0.1 V, and 0.7 V is safe for every chip.
- BAV99, not BAT54S, on the sense node: Schottky leakage of about 0.5 uA (m) in 4k7 is 2 mV. That is as large as the smallest useful step.
- 4067s run at 5 V. 3.3 V select levels are out of spec for HC parts at 5 V, so 74HCT595 chips drive them. Select lines S0-S3 are shared by the two
  4067s of a bus; each 4067 has its own enable. The enables and the 595 output-enable are pulled up, so all is open at reset.
- Do not let a meter bus touch a post above 5 V. The firmware only allows 5 V product power.

## 2. Product power

A 4067 cannot carry 0.5 A, and the jobs may power any post. So each post has an AO3400 to 0 V and an AO3401 to a switched 5 V rail,
driven straight from the shift chain (11 x 74HCT595 in all). 5 V -> 1.1 A resettable fuse -> INA219 -> master P-FET (GP14) -> rail.
The INA219 sits before the master switch, so its bus divider does not load the meter through the P-FET body diodes.
Software trips on a short in about 20 ms, on overload after 50 ms, and on sag. The meter and iron are refused while the product is powered, and power is refused
until a shorts scan has passed since the last joint.
**Cheaper:** if the planner always puts GND and the 5 V net on fixed posts, 2 to 6 transistors and 4 shift chips are enough. Edit `GND_POSTS` / `PWR_POSTS` in `pins.py`.

## 3. Iron

Donor 24 V -> 7.5 A fuse -> K3 (S board, section 7) -> 5 A fast fuse -> high-side P-FET (AO4485 class, 12 V gate zener, 2N7002 driver, 10 k pull-down on GP2) -> T12 heater -> 0 V.
High side matters: with a low-side switch the element sits at +24 V in the gaps, leaks into the sleeve, and the thermocouple cannot be read against ground.
Thermocouple: same two T12 contacts, 10 k in series with each lead, 10 nF, BAV99, second ADS1115 (0x49), A0 minus A1, 0.256 V range. 1 M from A0 to 3.3 V makes an open cartridge read full scale.
Frame of 20 ms: up to 13 ms heat, at least 3 ms off before the next pulse, readings in between. So the gap comes 50 times a second, not once.
24 V minus must be bonded to earth. The coupon check refuses more than 20 mV of hum on the sleeve.

## 4. What the simulation of the circuit shows (ngspice, 70 / 160 ohm switches)

| Between two posts | 0.12 mA | 1.1 mA | Decision |
|---|---|---|---|
| Open: pad not wetted | 3270 / 3270 mV, no current | 3292 mV | open |
| One part (protection diode) | 604.7 / 604.5 mV | 675.7 / 673.0 mV | diode |
| Two equal parts | 585.5 mV | 651.7 mV | diode, 19.2 mV step |
| Three equal parts | 574.5 mV | 639.0 mV | diode, 11.1 mV step |
| Red LED | 1647 mV | 1765 mV | led |
| 330 ohm | 46 mV | 403 mV | resistor |
| 0.05 ohm solder bridge | 0.0 mV | 0.1 mV | short |
| Bridge to a neighbour that has its own diode | 604.7 mV | 675.8 mV | diode: **looks good**. Only the shorts matrix finds it |

| Shorts at 0.19 V | Seen |
|---|---|
| Open, or one diode | under 0.1 uA |
| 0.05 / 10 / 200 ohm | 0.05 / 10.0 / 200 ohm, both switch values |

| Post to iron tip, on minus off | No leak | 10 uA hum, mains 0.5 Hz off | 100 uA hum, 0.5 Hz off |
|---|---|---|---|
| Enamel intact | 0.0 mV | -0.6 mV | -6.2 mV |
| Joint made | 89.9 mV | 89.6 mV | 86.6 mV |
| 200 ohm film | 82.3 mV | 81.9 mV | 78.7 mV |
| 1 kohm pinhole or char | 61.3 mV | 60.9 mV | 57.1 mV |

Threshold: 500 ohm = 76 mV. With 160 ohm switches a made joint gives 86.3 mV. Sampling with the heater on would add up to 24 mV (1 Mohm heater insulation) or up to 75 mV (100 uA hum), so samples are taken in the gaps.
Clamps: a 5 V net on the sense bus puts 0.24 mA into the 3.3 V rail and 3.83 V on the pin. That is over the pin's voltage rating (m), so the firmware refuses serial pins on supply posts.
24 V through 100 ohm of failed heater insulation: sleeve held at 0.80 V. Dead short: 1.2 V until the fuse blows.

## 5. Error budget

| Reading | Needed | Error sources (worst first) | Total (est) |
|---|---|---|---|
| Made or not, post to tip | tell 90 mV from 0-61 mV; threshold 76 mV | switch resistance -3.6 mV at 160 ohm; hum 0.6 mV at 10 uA, 6 mV at 100 uA; 4k7 into the converter -0.6 mV; drive volts +/-1 % after the coupon check (up to +/-25 % before) | 10-14 mV margin when earthed; about 4 mV at 100 uA and 160 ohm together |
| First part on a net | open (3.3 V) or diode (0.6 V) | none that matter | very safe |
| Step when a part joins a shared net | over 4 mV pass, median 19 / 11 / 6 mV with 1 / 2 / 4 parts there | spread between chips (step 0.2x to 3x); parts still cooling, 2 mV/K, up to 8 mV raw, about 1-2 mV after slope correction; drift 0.6 mV; converter noise 0.03 mV | good only for the first two parts |
| Short below 10 ohm | 1.6 mV at 160 uA | noise 0.01 mV = 0.1 ohm; converter loading 0.7 % | +/-0.2 ohm |
| Resistor | +/-10 % | 1 k sense 0.1 %, converter gain 0.15 %, loading 0.7 % | +/-1 % |
| Capacitor 1-100 uF | -60 / +80 % | switch resistance, Pico converter noise | +/-10 %. 100 nF cannot be measured |
| Tug recording | 5 mV for 0.8 ms, 40 mV for 0.2 ms | Pico converter noise 2 mV per sample, 0.7 mV after averaging 8 | 5 mV is about 5 sigma with 1 mV of hum |
| Iron temperature | +/-10 C | slope 22 uV/K is an estimate, +/-10 % = 35 C until calibrated; cold end +/-10 C; converter 0.35 C per step | calibrate on the coupon before trusting it |

The review proposed using the 0.1 / 1 mA pair as a thermometer. It is not used: the pair also sees the series resistance of each protection structure (10 ohm = 9 mV, the same as about 45 K).
Instead the controller reads twice before the joint, one second apart, and corrects for the cooling slope.

## 6. Limits that follow
- **Second and later parts on a net:** from the third part on, a small step proves nothing. The answer is `unsure` and the firmware test decides. In the model 10 % (2 parts there) to 29 % (4 parts) of good joints end up there.
- **GND pads, commoned pads, 100 nF capacitors, MOSFET gates:** no part-side reading exists. The answer is `untested`, never `pass`.
- **Commoned pads:** if the enamel stays whole there, no electrical test can tell. Only dwell time protects them.
- **Cold joints:** a sound-looking weak joint reads perfectly until pulled. Detection is set by tug force and joint strength, not by the meter. The force is set by the spring of the wire idler, which lets the wire slip at 0.8 to 1.0 N (it holds 80 g and slips under 100 g).
- **Comb post joints:** a tug right after a post joint only pulls. The wire leads nowhere yet, so nothing can be measured; if the joint came off, the first pad joint fails with `no_break`.
- **Plated holes (`hole`):** the meter sees that the wire is bare and joined. It cannot see how far the solder has filled the hole.
- **Empty post strip (`shorts` with `"live":1`, for COMB_CHECK):** each post is first read against itself, about 194 mV over 1 k plus two switches, so a dead drive, switch or shift register is found. The loop closes inside the switches: a strip that is not clipped in, or a used one whose tails do not touch, reads open like a new one. Only the camera sees that.
- **Bridge to a pad that has no wire:** invisible to the matrix.

## 7. Safety board (Pico S)

Wiring of the loop and the rails: `../bom/safety_chain.md`. Logic: `safety_core.py`. Pins: `main_s.py`. Tested only against a model of the chain (`sim_test.py`).

**Supply:** S13 (always on) through its own 5 V converter. Cut the 5 V line of the USB cable. Shares no chip, sensor or relay with Pico J or Klipper.

| Output | Drives | Contacts carry |
|---|---|---|
| GP8, Q1 | K1 | the 24 V loop: holds contactor S01 and relay S04 |
| GP9, Q2 | K2 | bed rail |
| GP10, Q3 | K3, its coil fed through S04 pole 2 and airflow switch S14 | hotend and iron rail |

Each driver is a logic N-FET with a 10 k pull-down on the gate: a dead, resetting or unplugged Pico opens all three.

| Input | Taken from | Dead or broken wire reads as |
|---|---|---|
| GP14 loop | just ahead of K1 | loop open: stops |
| GP11 donor | donor 24 V, after S01 | no donor: stops |
| GP12 bed rail | after K2 | rail dead: stops |
| GP13 hotend rail | after K3 | rail dead: stops |
| GP3 iron | **after the iron MOSFET** | never heated: stops once the sleeve is 60 C warmer |
| GP5 air | K3 side of S14 | no air: stops |
| GP6, GP21 doors | second, NO contact of each door switch, to 0 V, closed when the door is open | door shut: **not noticed** |
| GP7 start | second contact of S03, to 0 V | never starts |
| GP2 tip | own switch on the iron slide, to 0 V when down | tip up: **not noticed** |
| GP4 heartbeat | Pico J through 1 k | stops |
| SPI0 | 2 x MAX31855, K thermocouples on sleeve and hotend | stops |

The six 24 V inputs each use 10 k / 1k5 and a 3.3 V zener (24 V gives 3.13 V).

**Start.** Hold S03 for one second.
1. S refuses while a door is open, the loop is dead, a sensor is missing, or the donor 24 V, a rail or the iron is still live. It prints the reason.
2. K1 closes, S01 pulls in, S04 seals the loop. K2 and K3 stay open.
3. Donor 24 V must come within 5 s (est). The fan starts, the boards boot, you send `FIRMWARE_RESTART`, Pico J starts its heartbeat.
4. Heartbeat, airflow and sensors good **and** both rails dead for 2 s without a break: K2 and K3 close. After 2 minutes without that, S gives up.
5. Both rails must then read live within 1.5 s.

**Stop.** Any fault opens all three. Restart needs the button released and pressed again; a taped button does nothing.

| Fault | Limit |
|---|---|
| Door switch, loop | 20 ms |
| Heartbeat lost | 0.5 s |
| No airflow | 1 s |
| Sensor missing | 1.5 s |
| Iron output on without a gap | 2 s |
| Tip down | 6 s |
| Sleeve / hotend | 430 C / 300 C |

**Welded or bridged contacts.** These lock S until it is unplugged:

| Reported | Meaning |
|---|---|
| `contactor_stuck` | donor 24 V still there 5 s after a stop (est; measure the supply's hold-up time first): S01 on both poles, S04 or K1 |
| `k2_welded`, `k3_welded` | a rail is live for 0.1 s while its relay should be open |
| `door1_bypassed`, `door2_bypassed` | the NO contact says open while the loop is live: the NC contact is bridged or stuck |

**Who stops the heartbeat.** Klipper sends `status` with `"run":1` once a second while it is ready. Pico J beats only if the last one is less than 5 s old.
On a Klipper shutdown, restart or stop, J gets `halt` and stops at once. A frozen host: 5 s, then S trips 0.5 s later.
While a product is being flashed J cannot hear Klipper: the bridge ends 7 s after the last byte, or 15 s after the last byte from the host if the product keeps talking, and the beat stops at most 3 s after that. So a host that dies during flashing is noticed after 10 to 18 s; the iron is off meanwhile.
So every Klipper restart also drops the bed heat and needs the button. That is on purpose.

**S does not see:**
- the bed temperature. It has no bed sensor. A bed that runs away is stopped only by the S23 cut-offs in the loop
- one welded pole of S01 (the other still breaks the supply), or an airflow switch stuck closed
- a broken wire to a door NO contact or to the tip switch
- a sleeve thermocouple that reads low but alive

The monthly tests in `safety_chain.md` section 5 are the only check for these.

## 8. Extra parts against the first BOM (est)
Second ADS1115; 11 x 74HCT595; 32 x AO3400 and 32 x AO3401; high-side P-FET for the iron instead of the IRLZ44N; 2 x 1N5408; 5 x BAV99. About $10-14 in all, $5 less with fixed power posts.
Safety board: 6 dividers with zener (12 resistors, 6 zeners), 3 N-FETs, 3 gate resistors, 3 coil diodes. Under $3.
The op-amp for the T12 sensor is no longer needed.

## 9. Flashing the product through the comb

| Product | Method | `COMB_FLASH` |
|---|---|---|
| ESP32 family | ROM bootloader on UART0. J holds the BOOT post low through a power cycle, then becomes a serial bridge for esptool | `BOOT=<post>` |
| RP2040 module | **resident Katapult bootloader**, preloaded once. J holds the module's RX low through a power cycle, then bridges for Katapult's `flashtool.py` | `BOOT=-1` |

The RP2040's ROM bootloader speaks USB and SPI flash only, not UART, so nothing can be sent to a blank module through the comb.

**Once per module, by a person, before it is loaded as stock:** hold BOOT, plug in USB, copy `katapult.uf2` to the drive that appears. Nothing else needs a cable.

Build settings that were compiled here (Katapult commit `3b973a4`, GPLv3, 3196 bytes; never run on a module):
- RP2040, serial on UART0 GPIO0/GPIO1, 115200 baud, application start 0x10004000
- bootloader entry by GPIO: `^!gpio1`; double reset off

How it behaves, from its source:
- RX low at power-up: stays in the bootloader, even if the program in flash is broken. So a bad flash can be repeated.
- No valid program: stays in the bootloader. Otherwise the program starts at once.

Consequences
- **The product's program must be linked for 0x10004000**, not 0x10000100. An ordinary image will not start.
- The program must leave UART0 on GPIO0/1 for the self-test.
- Time: about 2 minutes for 0.3 MB with verification (est, from byte counts).
- At the end J cycles the product's power, so the new program starts from cold on both chip families.

Not chosen: USB (the machine cannot plug a cable, and it would need two more joints on pads the module does not bring to its edge), and SWD (its pads are not on the edge either).

Tested in simulation: Katapult's real `flashtool.py`, klippy, and J's real code wrote and verified 12 kB into a stand-in for the bootloader. The stand-in was written from Katapult's source, so it cannot prove the timing or the entry pin of a real module.

## 10. Files and commands
| File | What |
|---|---|
| `jc_core.py`, `safety_core.py` | logic without hardware |
| `pins.py`, `hw_pico.py`, `main_j.py` | Pico J (copy with `jc_core.py`) |
| `main_s.py` | Pico S (copy with `safety_core.py`) |
| `netlists/`, `run_spice.py` | circuit check: `python run_spice.py` |
| `sim_model.py`, `sim_hw.py`, `sim_test.py` | logic tests and random trials: `python sim_test.py 2000`; `0` = logic tests only |
| `mp_smoke.py` | runs all modules under the MicroPython unix port with fake chips |
