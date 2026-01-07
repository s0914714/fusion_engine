import unittest
from unittest.mock import patch, MagicMock

from src.fusion.fusion import FusionEngine
from src.sensor.camera import Bbox, Camera, CameraIntrinsics
from src.sensor.radar import Radar
from src.geometry.coordinates import Extrinsics


class TestFusionEngine(unittest.TestCase):

    def setUp(self):
        """Set up mock objects for each test."""
        self.mock_intrinsics = CameraIntrinsics(fx=500, fy=500, cx=320, cy=240)
        self.mock_extrinsics = Extrinsics(translation_x=1.0)

        self.mock_camera = Camera(intrinsics=self.mock_intrinsics, id=1)
        self.mock_radar = Radar(extrinsics=self.mock_extrinsics, id=10)
        self.mock_bbox = Bbox(x_min=0, y_min=0, x_max=100, y_max=100)

    def test_check_fusion_match(self):
        # With a bbox
        engine = FusionEngine(self.mock_camera, self.mock_radar, self.mock_bbox)
        self.assertTrue(engine.check_fusion_match(50, 50))
        self.assertFalse(engine.check_fusion_match(101, 50))

    def test_check_fusion_match_no_bbox(self):
        # Without a bbox
        engine = FusionEngine(self.mock_camera, self.mock_radar, None)
        self.assertFalse(engine.check_fusion_match(50, 50))

    @patch("src.fusion.fusion.world_to_image")
    def test_fuse(self, mock_world_to_image):
        # Arrange
        engine = FusionEngine(self.mock_camera, self.mock_radar, self.mock_bbox)
        world_point = (10, 20, 30)
        expected_pixel = (336.66, 273.33)
        mock_world_to_image.return_value = expected_pixel

        # Act
        pixel = engine.fuse(world_point)

        # Assert
        self.assertEqual(pixel, expected_pixel)
        # Check that world_to_image was called correctly
        mock_world_to_image.assert_called_once_with(
            world_point, self.mock_intrinsics, self.mock_extrinsics
        )

    @patch("src.fusion.fusion.world_to_image")
    def test_fuse_no_extrinsics(self, mock_world_to_image):
        # Arrange
        # Create a radar without extrinsics
        radar_no_ext = Radar(extrinsics=None, id=11)
        engine = FusionEngine(self.mock_camera, radar_no_ext, self.mock_bbox)
        world_point = (10, 20, 30)
        expected_pixel = (336.66, 273.33)
        mock_world_to_image.return_value = expected_pixel

        # Act
        pixel = engine.fuse(world_point)

        # Assert
        self.assertEqual(pixel, expected_pixel)
        mock_world_to_image.assert_called_once_with(
            world_point, self.mock_intrinsics, None
        )
