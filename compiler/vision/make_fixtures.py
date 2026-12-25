"""Copies job files to test with. make_fixtures.py: revision B jobs from ../../forge/jobs into fixtures/ (thresholds were set on these).
make_fixtures.py c: whatever is in ../jobs into fixtures_c/ (then VISION_FIXTURES=fixtures_c VISION_CACHE=/some/empty/folder evaluate.py --report-c)."""
import os, shutil, sys
H = os.path.dirname(os.path.abspath(__file__)); c = "c" in sys.argv[1:]; src = os.path.join(H, "..", "jobs") if c else os.path.join(H, "..", "..", "forge", "jobs"); dst = os.path.join(H, "fixtures_c" if c else "fixtures"); os.makedirs(dst, exist_ok=True); E = (".placed.json", ".pegs.json", ".gcode")
for n in ("air_node", "glow_tile", "macro_pad"):
    if all(os.path.exists(os.path.join(src, n+e)) for e in E): [shutil.copy(os.path.join(src, n+e), os.path.join(dst, n+e)) for e in E]; print(n)
