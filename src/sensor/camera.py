from dataclasses import dataclass

from typing import NamedTuple


@dataclass
class Bbox:
    """
    x_min is left, y_min is bottom, x_max is right, y_max is top.
    """

    x_min: float
    y_min: float
    x_max: float
    y_max: float

    def contains_point(self, x: float, y: float) -> bool:
        """
        Determine if the point is inside the box.

        Args:
            x: x-coordinate
            y: y-coordinate

        Returns:
            bool: True, if point inside the box.
                  False, if point out of the box.
        """
        return self.x_min <= x <= self.x_max and self.y_min <= y <= self.y_max


class CameraIntrinsics(NamedTuple):
    """
    Represents a camera intrinsics.
    fx and fy are focal lengths, expressed in pixel units.
    cx and cy are the principal point, expressed in pixel units.
    """

    fx: float
    fy: float
    cx: float
    cy: float


@dataclass
class Camera:
    intrinsics: CameraIntrinsics
    id: int = -1
