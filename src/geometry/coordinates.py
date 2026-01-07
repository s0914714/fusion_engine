from collections import namedtuple
from typing import NamedTuple

Point2D = namedtuple("Point2D", ["x", "y"])
Point3D = namedtuple("Point3D", ["x", "y", "z"])


class Extrinsics(NamedTuple):
    """Represents an extrinsics."""

    rotation_x: float = 0.0  # pitch
    rotation_y: float = 0.0  # yaw
    rotation_z: float = 0.0  # roll
    translation_x: float = 0.0
    translation_y: float = 0.0
    translation_z: float = 0.0
