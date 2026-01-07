from __future__ import annotations
from typing import Optional
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from ..sensor.camera import Camera
    from ..sensor.radar import Radar
    from ..sensor.camera import Bbox

from ..calibration.camera_calibration import world_to_image


class FusionEngine:
    def __init__(self, camera: Camera, sensor: Radar, bbox: Optional[Bbox] = None):
        self.sensor = sensor
        self.camera = camera
        self.intrinsics = camera.intrinsics
        self.extrinsics = sensor.extrinsics
        self.bbox = bbox

    def fuse(self, world_point: tuple[float, float, float]) -> tuple[float, float]:
        """
        Convert world point to image pixel.
        1. Align the sensor to the camera perspective if needed.
        2. Convert world point(camera perspective) to image point.
        """
        return world_to_image(world_point, self.intrinsics, self.extrinsics)

    def check_fusion_match(self, x: float, y: float) -> bool:
        if self.bbox is None:
            return False
        return self.bbox.contains_point(x, y)
