"""python3 -m padsup.test_printcheck (from the compiler folder)"""
import unittest, trimesh
from .printcheck import check, faults
def box(x, y, z, w, d, h): b = trimesh.creation.box((w, d, h)); b.apply_translation((x+w/2, y+d/2, z+h/2)); return b
def join(*b): return trimesh.util.concatenate(b)
class T(unittest.TestCase):
    def test_hand_sum(self): self.assertAlmostEqual(check(box(30, 30, 0, 1.7, 4, 6))[1][0][0], 4*1.7**2/6*.3e6/(98066.5*5.875), 1)       # 1.00
    def test_thin_post_refused(self): self.assertTrue(faults(box(0, 0, 0, 1.7, 4, 6))[0].startswith("WEAK"))
    def test_block_passes(self): self.assertEqual(faults(box(0, 0, 0, 10, 10, 6)), [])
    def test_starts_in_air(self): self.assertTrue(faults(join(box(0, 0, 0, 10, 10, 2), box(20, 0, 5, 5, 5, 5)))[0].startswith("AIR"))
    def test_bridge_passes(self): self.assertEqual(faults(join(box(0, 0, 0, 6, 6, 5), box(26, 0, 0, 6, 6, 5), box(0, 0, 4.9, 32, 6, 2))), [])
    def test_long_overhang_refused(self): self.assertTrue(any(f.startswith("WEAK") for f in faults(join(box(0, 0, 0, 1.7, 4, 5), box(0, 0, 4.9, 1.7, 40, 4)))))
if __name__ == "__main__": unittest.main()
