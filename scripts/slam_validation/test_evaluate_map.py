"""Analytical geometry checks for the offline map evaluator."""

from pathlib import Path
import tempfile
import unittest

import numpy as np
from scipy.ndimage import binary_erosion

from evaluate_map import pixel_coordinates, rasterize, shapes_at_height


class MapEvaluationTests(unittest.TestCase):
    def test_rotated_box_and_translated_reference(self):
        shapes = [("box", np.array([0.0, 0.0]), 0.0, np.array([2.0, 1.0]))]
        raster = rasterize(shapes, np.array([2.0, 3.0, np.pi / 2]), 0.0, 0.0, 100, 100, 0.1)
        y, x = np.where(raster)
        self.assertEqual(len(x), 200)
        self.assertAlmostEqual(np.mean((x + 0.5) * 0.1), 2.0)
        self.assertAlmostEqual(np.mean((y + 0.5) * 0.1), 3.0)
        self.assertEqual((len(np.unique(x)), len(np.unique(y))), (10, 20))

    def test_union_removes_internal_boundaries(self):
        shapes = [
            ("box", np.array([0.0, 0.0]), 0.0, np.array([2.0, 2.0])),
            ("box", np.array([0.0, 0.0]), 0.0, np.array([1.0, 1.0])),
        ]
        union = rasterize(shapes, np.zeros(3), -2.0, -2.0, 80, 80, 0.05)
        outer = rasterize(shapes[:1], np.zeros(3), -2.0, -2.0, 80, 80, 0.05)
        np.testing.assert_array_equal(union, outer)
        boundary = union & ~binary_erosion(union, structure=np.ones((3, 3)))
        self.assertFalse(boundary[40, 40])

    def test_image_y_flip_and_rotated_map_origin(self):
        origin = np.array([2.0, 3.0, np.pi / 2])
        # Local pixel centre (0.05,0.15) transforms to world (1.85,3.05).
        rows, cols = pixel_coordinates(np.array([[1.85, 3.05]]), origin, 0.1, 4)
        self.assertEqual((int(rows[0]), int(cols[0])), (2, 0))

    def test_cylinder_area(self):
        shape = [("cylinder", np.zeros(2), 0.0, np.array([0.5]))]
        raster = rasterize(shape, np.zeros(3), -1.0, -1.0, 200, 200, 0.01)
        self.assertAlmostEqual(raster.sum() * 0.01**2, np.pi * 0.5**2, delta=0.003)

    def test_parent_transforms_and_height_exclusion(self):
        text = """<sdf><world name="test"><model name="m">
          <pose>1 2 0.1 0 0 1.5707963267948966</pose><link name="l">
          <pose>2 0 0.2 0 0 0</pose><visual name="box"><pose>1 0 0.5 0 0 0</pose>
          <geometry><box><size>1 1 0.2</size></box></geometry></visual>
          </link></model></world></sdf>"""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "world.sdf"
            path.write_text(text)
            shapes, _ = shapes_at_height(path, 0.8)
            np.testing.assert_allclose(shapes[0][1], [1.0, 5.0])
            self.assertAlmostEqual(shapes[0][2], np.pi / 2)
            with self.assertRaisesRegex(ValueError, "No world geometry"):
                shapes_at_height(path, 1.0)


if __name__ == "__main__":
    unittest.main()
