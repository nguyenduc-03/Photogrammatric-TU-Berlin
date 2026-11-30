#============================================================================
# Name        : Pcv3.py
# Author      : Annamalai Lakshmanan
# Version     : 1.0
# Description : Function stubs for the third PCV assignment
#============================================================================

from __future__ import annotations

from enum import Enum, auto
from typing import List, Sequence

import numpy as np

from Helper import ProjectionMatrixInterpretation


class GeometryType(Enum):
    GEOM_TYPE_POINT = auto()
    GEOM_TYPE_LINE = auto()


def get_condition_2d(points2d: Sequence[np.ndarray]) -> np.ndarray:
    """Get the conditioning matrix for given 2D homogeneous points."""
    pts = np.asarray(points2d, dtype=np.float64)[:, :2]

    tx, ty = pts.mean(axis=0)

    sx = np.mean(np.abs(pts[:, 0] - tx))
    sy = np.mean(np.abs(pts[:, 1] - ty))

    T = np.array([
        [1.0 / sx, 0, -tx / sx],
        [0, 1.0 / sy, -ty / sy],
        [0, 0, 1.0]
    ], dtype=np.float64)

    return T.astype(np.float32)


def get_condition_3d(points3d: Sequence[np.ndarray]) -> np.ndarray:
    """Get the conditioning matrix for given 3D homogeneous points."""
    # TO DO !!!
    return np.eye(4, dtype=np.float32)


def apply_h_2d(geom_objects: Sequence[np.ndarray], H: np.ndarray, geom_type: GeometryType) -> List[np.ndarray]:
    """Apply a 2D transformation to an array of points or lines."""
    result = []

    if geom_type == GeometryType.GEOM_TYPE_POINT:
        for obj in geom_objects:
            result.append((H @ obj).astype(np.float32))

    elif geom_type == GeometryType.GEOM_TYPE_LINE:
        H_inv_T = np.linalg.inv(H).T

        for obj in geom_objects:
            result.append((H_inv_T @ obj).astype(np.float32))

    else:
        raise RuntimeError("Unhandled geometry type!")

    return result


def apply_h_3d_points(points: Sequence[np.ndarray], H: np.ndarray) -> List[np.ndarray]:
    """Apply a 3D transformation to an array of points."""
    # TO DO !!!
    return list(points)


def get_design_matrix_camera(points2d: Sequence[np.ndarray], points3d: Sequence[np.ndarray]) -> np.ndarray:
    """Create the design matrix used for DLT calibration."""
    # TO DO !!!
    return np.zeros((2 * len(points2d), 12), dtype=np.float32)


def solve_dlt_camera(A: np.ndarray) -> np.ndarray:
    """Solve the homogeneous system using SVD."""
    # TO DO !!!
    return np.eye(3, 4, dtype=np.float32)


def decondition_camera(T_2d: np.ndarray, T_3d: np.ndarray, P: np.ndarray) -> np.ndarray:
    """Undo conditioning on the estimated projection matrix."""
    # TO DO !!!
    return np.array(P, copy=True)


def calibrate(points2d: Sequence[np.ndarray], points3d: Sequence[np.ndarray]) -> np.ndarray:
    """Estimate the projection matrix from 2D/3D correspondences."""
    # TO DO !!!
    return np.eye(3, 4, dtype=np.float32)


def interprete(P: np.ndarray, info: ProjectionMatrixInterpretation | None = None) -> tuple[np.ndarray, np.ndarray, ProjectionMatrixInterpretation]:
    """Extract internal/external parameters from P."""
    # TO DO !!!
    if info is None:
        info = ProjectionMatrixInterpretation()
    return np.eye(3, dtype=np.float32), np.eye(3, dtype=np.float32), info


__all__ = [
    "GeometryType",
    "ProjectionMatrixInterpretation",
    "get_condition_2d",
    "get_condition_3d",
    "apply_h_2d",
    "apply_h_3d_points",
    "get_design_matrix_camera",
    "solve_dlt_camera",
    "decondition_camera",
    "calibrate",
    "interprete",
]
