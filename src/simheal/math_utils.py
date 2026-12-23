"""Rigid-body spatial transform utilities (SE(3) matrices and MuJoCo wxyz quaternions)."""

from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation


def euler_deg_to_rotmat(euler_deg: tuple[float, float, float]) -> np.ndarray:
    """Convert intrinsic XYZ Euler angles (degrees) to a 3x3 rotation matrix."""
    if euler_deg == (0.0, 0.0, 0.0):
        return np.eye(3, dtype=np.float64)
    return Rotation.from_euler("xyz", euler_deg, degrees=True).as_matrix()


def euler_deg_to_mj_quat(euler_deg: tuple[float, float, float]) -> tuple[float, float, float, float]:
    """Convert XYZ Euler angles (degrees) to MuJoCo quaternion order (w, x, y, z)."""
    if euler_deg == (0.0, 0.0, 0.0):
        return (1.0, 0.0, 0.0, 0.0)
    xyzw = Rotation.from_euler("xyz", euler_deg, degrees=True).as_quat()
    return (float(xyzw[3]), float(xyzw[0]), float(xyzw[1]), float(xyzw[2]))


def make_se3(pos: tuple[float, float, float], euler_deg: tuple[float, float, float]) -> np.ndarray:
    """Construct a 4x4 homogeneous transform matrix from position and XYZ Euler degrees."""
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = euler_deg_to_rotmat(euler_deg)
    mat[:3, 3] = np.asarray(pos, dtype=np.float64)
    return mat
