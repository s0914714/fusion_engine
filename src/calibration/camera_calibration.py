from __future__ import annotations
from typing import Optional
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from ..geometry.coordinates import Extrinsics
    from ..sensor.camera import CameraIntrinsics

import math
import numpy as np

from ..error.error import CoordinateError


def build_homogeneous_transform_matrix(extrinsics: Extrinsics) -> np.array:
    """
    build the transformation matrix.

    Args:
        extrinsics: sensor extrinsics

    Returns:
        transformation matrix
    """
    pitch, yaw, roll = map(
        math.radians,
        [extrinsics.rotation_x, extrinsics.rotation_y, extrinsics.rotation_z],
    )
    Rx = np.array(
        [
            [1, 0, 0],
            [0, math.cos(pitch), -math.sin(pitch)],
            [0, math.sin(pitch), math.cos(pitch)],
        ]
    )
    Ry = np.array(
        [
            [math.cos(yaw), 0, math.sin(yaw)],
            [0, 1, 0],
            [-math.sin(yaw), 0, math.cos(yaw)],
        ]
    )
    Rz = np.array(
        [
            [math.cos(roll), -math.sin(roll), 0],
            [math.sin(roll), math.cos(roll), 0],
            [0, 0, 1],
        ]
    )
    Rotation = Rx @ Ry @ Rz
    Translation = np.array(
        [[extrinsics.translation_x, extrinsics.translation_y, extrinsics.translation_z]]
    )
    M = np.concatenate((Rotation, Translation.T), axis=1)
    return M


def sensor_align_to_camera(
    world_point: tuple[float, float, float], extrinsics: Extrinsics
) -> tuple[float, float, float]:
    """Converts world points to camera points."""
    x, y, z = world_point
    M = build_homogeneous_transform_matrix(extrinsics) @ np.array([x, y, z, 1.0]).T

    return M[0], M[1], M[2]


def camera_to_image(
    camera_point: tuple[float, float, float], intrinsics: CameraIntrinsics
) -> tuple[float, float]:
    """Converts camera points to image points."""

    x, y, z = camera_point[0], camera_point[1], camera_point[2]

    if z <= 0:
        raise CoordinateError("Point is behind the camera(z <= 0).")

    M = (
        np.array(
            [
                [intrinsics.fx, 0, intrinsics.cx],
                [0, intrinsics.fy, intrinsics.cy],
                [0, 0, 1],
            ]
        )
        @ np.array([x, y, z]).T
    )

    return M[0] / M[2], M[1] / M[2]


def world_to_image(
    world_point: tuple[float, float, float],
    intrinsics: CameraIntrinsics,
    extrinsics: Optional[Extrinsics] = None,
) -> tuple[float, float]:
    """
    Converts world point to image point.
    If the relative position between the sensor and the camera is 0, extrinsics can be ignored.
    """
    if extrinsics is not None:
        point = camera_to_image(
            sensor_align_to_camera(world_point, extrinsics), intrinsics
        )
    else:
        point = camera_to_image(world_point, intrinsics)

    return point
