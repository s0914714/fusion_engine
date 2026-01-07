import unittest
from src.geometry.coordinates import Point2D, Point3D, Extrinsics


class TestCoordinates(unittest.TestCase):

    def test_point2d(self):
        p = Point2D(10, 20)
        self.assertEqual(p.x, 10)
        self.assertEqual(p.y, 20)

    def test_point3d(self):
        p = Point3D(10, 20, 30)
        self.assertEqual(p.x, 10)
        self.assertEqual(p.y, 20)
        self.assertEqual(p.z, 30)

    def test_extrinsics_defaults(self):
        ext = Extrinsics()
        self.assertEqual(ext.rotation_x, 0.0)
        self.assertEqual(ext.rotation_y, 0.0)
        self.assertEqual(ext.rotation_z, 0.0)
        self.assertEqual(ext.translation_x, 0.0)
        self.assertEqual(ext.translation_y, 0.0)
        self.assertEqual(ext.translation_z, 0.0)

    def test_extrinsics_custom_values(self):
        ext = Extrinsics(
            rotation_x=1.0,
            rotation_y=2.0,
            rotation_z=3.0,
            translation_x=4.0,
            translation_y=5.0,
            translation_z=6.0,
        )
        self.assertEqual(ext.rotation_x, 1.0)
        self.assertEqual(ext.rotation_y, 2.0)
        self.assertEqual(ext.rotation_z, 3.0)
        self.assertEqual(ext.translation_x, 4.0)
        self.assertEqual(ext.translation_y, 5.0)
        self.assertEqual(ext.translation_z, 6.0)
