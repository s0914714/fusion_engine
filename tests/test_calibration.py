import unittest
import numpy as np

from src.calibration.camera_calibration import (
    build_homogeneous_transform_matrix,
    sensor_align_to_camera,
    camera_to_image,
    world_to_image,
)
from src.geometry.coordinates import Extrinsics
from src.sensor.camera import CameraIntrinsics
from src.error.error import CoordinateError


class TestCalibration(unittest.TestCase):

    def test_build_homogeneous_transform_matrix_identity(self):
        # No rotation or translation should result in a near-identity matrix
        ext = Extrinsics()  # All zeros
        M = build_homogeneous_transform_matrix(ext)
        # expected = np.array(
        #    [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0]]
        # )
        # The rotation part is 3x3, translation is 3x1. Let's check the components.
        self.assertTrue(np.allclose(M[:, :3], np.identity(3)))
        self.assertTrue(np.allclose(M[:, 3], np.zeros(3)))

    def test_build_homogeneous_transform_matrix_translation(self):
        ext = Extrinsics(translation_x=1, translation_y=2, translation_z=3)
        M = build_homogeneous_transform_matrix(ext)
        self.assertTrue(np.allclose(M[:, :3], np.identity(3)))
        self.assertTrue(np.allclose(M[:, 3], [1.0, 2.0, 3.0]))

    def test_sensor_align_to_camera(self):
        # Pure translation
        ext = Extrinsics(translation_x=1, translation_y=2, translation_z=3)
        point = (10, 10, 10)
        aligned_point = sensor_align_to_camera(point, ext)
        # Point should be translated
        self.assertTrue(np.allclose(aligned_point, (11.0, 12.0, 13.0)))

    def test_camera_to_image(self):
        intrinsics = CameraIntrinsics(fx=100, fy=100, cx=50, cy=50)
        # A point straight ahead (z=10) and centered on the sensor (x=0, y=0)
        # should project to the principal point (cx, cy)
        point_cam = (0, 0, 10)
        px, py = camera_to_image(point_cam, intrinsics)
        self.assertAlmostEqual(px, 50)
        self.assertAlmostEqual(py, 50)

        # A point off-center
        point_cam_offcenter = (2, 3, 10)
        px_off, py_off = camera_to_image(point_cam_offcenter, intrinsics)
        # Expected: x' = fx * (X/Z) + cx = 100 * (2/10) + 50 = 70
        # Expected: y' = fy * (Y/Z) + cy = 100 * (3/10) + 50 = 80
        self.assertAlmostEqual(px_off, 70)
        self.assertAlmostEqual(py_off, 80)

    def test_camera_to_image_error(self):
        intrinsics = CameraIntrinsics(fx=100, fy=100, cx=50, cy=50)
        point_behind = (1, 1, -10)
        with self.assertRaises(CoordinateError):
            camera_to_image(point_behind, intrinsics)

    def test_world_to_image_no_extrinsics(self):
        intrinsics = CameraIntrinsics(fx=100, fy=100, cx=50, cy=50)
        world_point = (2, 3, 10)
        px, py = world_to_image(world_point, intrinsics, None)
        self.assertAlmostEqual(px, 70)
        self.assertAlmostEqual(py, 80)

    def test_world_to_image_with_extrinsics(self):
        intrinsics = CameraIntrinsics(fx=100, fy=100, cx=50, cy=50)
        # Translate the sensor origin by (1, 2, 0).
        # A point at (1, 1, 10) in the world frame will be at
        # (0, -1, 10) relative to the translated sensor frame.
        # But our function aligns the SENSOR point to the CAMERA frame.
        # So a point (1,1,10) in sensor coord is (2,3,10) in camera coord
        extrinsics = Extrinsics(translation_x=1, translation_y=2, translation_z=0)
        world_point = (1, 1, 10)
        px, py = world_to_image(world_point, intrinsics, extrinsics)
        # Aligned point: (1+1, 1+2, 10+0) = (2, 3, 10)
        # Projected point: x' = 100*(2/10)+50=70, y'=100*(3/10)+50=80
        self.assertAlmostEqual(px, 70)
        self.assertAlmostEqual(py, 80)
