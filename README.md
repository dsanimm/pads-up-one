# Pads-Up One, revision C

A design for a desktop machine that prints a case, places modules in it, wires and solders them with thin enamelled copper wire, tests the result, closes the lid and ejects the product.

**Nothing here has been built.** Everything was checked by calculation and simulation only. Do the one-day bench test in `docs/BENCH_PLAN.md` before you buy machine parts. It costs under 80 USD and can end the project.

![Infographic: the machine, its eight steps, three sample products, cost, safety, simulated results and open risks](docs/infographic.png)

## What is in here

| Folder | Contents |
|---|---|
| `docs/BENCH_PLAN.md` | What to test first, with pass and stop limits. Start here |
| `docs/infographic.png` | One-page overview |
| `docs/SPEC.md`, `docs/REVC.md` | The machine, and the full wiring rules |
| `docs/JOB_FORMAT.md` | The commands in an assembly job |
| `bom/` | Priced parts list (`bom.md` to read, `bom.csv` to use), cost cuts, consumables, `safety_chain.md` with wiring and 16 fault tests |
| `compiler/` | Turns a product file into case, lid, wiring and machine job |
| `compiler/jobs/`, `compiler/out/` | Finished jobs, STEP and STL files and print G-code for three sample products |
| `compiler/random_products/` | Generator for random test products, and a second wiring check that shares only the part table with the compiler |
| `compiler/twin/` | A separate simulator that accepts or refuses a job |
| `compiler/vision/` | Camera checks. Tried on drawn pictures only; `PHOTOS.md` says which real photos it needs |
| `klipper_cfg/` | Printer configuration, macros and the Klipper add-on, with tests |
| `joint_controller/` | Programs for the soldering controller (Pico J) and the separate safety board (Pico S), with tests |
| `sim/` | Solder heating and yield estimates |

The machine's 3D model is a separate page, linked from the design report.

## Make your own product

1. Copy one of `compiler/products/*.json`. Give the case size, the parts with rough positions, and which pins connect.
2. `cd compiler && pip install -r requirements.txt && python3 make_job.py yourname`
3. Check it: `python3 twin/twin.py jobs/yourname.gcode jobs/yourname.placed.json jobs/yourname.pegs.json`. Exit code 0 means no fault was found.

If a layout is refused, the message names the pin or wire. More `slack` on a part, or a slightly larger case, usually helps.

## Run the tests

- `python3 compiler/twin/test_twin.py`
- `python3 compiler/padsup/test_pins.py` (each module's pin order against published footprints; run it after every change to `parts.py`)
- `python3 joint_controller/sim_test.py`
- `bash klipper_cfg/test/run_batch.sh KLIPPER_CHECKOUT WORKDIR PYTHON_WITH_KLIPPY_PACKAGES PYTHON_WITH_NUMPY compiler/jobs`

## Not finished

- **There is no firmware for the products yet.** The jobs ask for `air_node.bin`, `macro_pad.bin` and `glow_tile.bin`, and each self-test needs an answer from the product. Without these files a job stops at `COMB_FLASH`.
- The "current step" tests take the product's own word. The tester does not judge the current yet.
- Small boards differ between sellers. Compare the printed pin names of every module with `compiler/padsup/parts.py` before you load it. The pin order of the SHT31 board has not been checked against any source.

## Before anything gets hot

- Mains wiring only by someone competent. Do every test in `bom/safety_chain.md` section 5.
- Leave `on_fail: pause` in `padsup.cfg` for the same time. After that, `on_fail: scrap` lets the machine reject a bad product by itself: it cuts the wire, switches off, cools, ejects into the reject bin and ends the file. It still waits for a person if the next product fails too, on any machine fault, and from `KNIFE_CUT` on, because cells may be on board.
- Leave `ATTEND_MS` in `joint_controller/main_s.py` at 15 minutes until those tests and 50 supervised hours are done.
- Vent outdoors: heated wire enamel can release isocyanates.
- Never fit lithium cells unattended.
- Pin numbers, dimensions and thermal limits marked EST or [P] are proposals. Measure your own printer.

## License

MIT, see [LICENSE](LICENSE).
