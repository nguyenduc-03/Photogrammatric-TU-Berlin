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

def _condition(points):            # helper: points is (N, d), not homogeneous. N is number of points, d is dimension
    mean = points.mean(axis=0)
    scale = np.abs(points - mean).mean(axis=0)     # mean absolute deviation per axis
    d = points.shape[1]
    T = np.eye(d + 1)
    T[np.arange(d), np.arange(d)] = 1.0 / scale
    T[:d, d] = -mean / scale
    return T

def get_condition_2d(points2d: Sequence[np.ndarray]) -> np.ndarray:
    """Get the conditioning matrix for given 2D homogeneous points."""
    points = np.array([p[:2]/p[2] for p in points2d], dtype=np.float64)  # convert to non-homogeneous coordinates
    return _condition(points)


def get_condition_3d(points3d: Sequence[np.ndarray]) -> np.ndarray:
    """Get the conditioning matrix for given 3D homogeneous points."""
    points = np.array([p[:3]/p[3] for p in points3d], dtype=np.float64)  # convert to non-homogeneous coordinates
    return _condition(points)


def apply_h_2d(geom_objects: Sequence[np.ndarray], H: np.ndarray, geom_type: GeometryType) -> List[np.ndarray]:
    """Apply a 2D transformation to an array of points or lines."""
    # points use H, lines use H^-T
    M = H if geom_type == GeometryType.GEOM_TYPE_POINT else np.linalg.inv(H).T
    return [M @ g for g in geom_objects]


def apply_h_3d_points(points: Sequence[np.ndarray], H: np.ndarray) -> List[np.ndarray]:
    """Apply a 3D transformation to an array of points."""
    return [H @ p for p in points]


def get_design_matrix_camera(points2d: Sequence[np.ndarray], points3d: Sequence[np.ndarray]) -> np.ndarray:
    """Create the design matrix used for DLT calibration."""
    A = np.zeros((2 * len(points2d), 12), dtype=np.float64)
    for i, (x, X) in enumerate(zip(points2d, points3d)):
        u, v, w = x
        A[2*i,   0:4]  = -w * X
        A[2*i,   8:12] =  u * X
        A[2*i+1, 4:8]  = -w * X
        A[2*i+1, 8:12] =  v * X
    return A


def solve_dlt_camera(A: np.ndarray) -> np.ndarray:
    """Solve the homogeneous system using SVD."""
    # U and S are not needed in this case, only Vt is used
    U, S, Vt = np.linalg.svd(A)
    # last row of Vt = direction that makes A @ p closest to 0
    return Vt[-1].reshape(3, 4)


def decondition_camera(T_2d: np.ndarray, T_3d: np.ndarray, P: np.ndarray) -> np.ndarray:
    """Undo conditioning on the estimated projection matrix."""
    return np.linalg.inv(T_2d) @ P @ T_3d


def calibrate(points2d: Sequence[np.ndarray], points3d: Sequence[np.ndarray]) -> np.ndarray:
    """Estimate the projection matrix from 2D/3D correspondences."""
    # Step 1: compute the conditioning matrices (shift + scale recipe)
    T2 = get_condition_2d(points2d)
    T3 = get_condition_3d(points3d)
    # Step 2: apply them to move the points into conditioned space
    p2 = apply_h_2d(points2d, T2, GeometryType.GEOM_TYPE_POINT)
    p3 = apply_h_3d_points(points3d, T3)
    # Step 3: build the design matrix A and solve A @ p = 0 with SVD
    P = solve_dlt_camera(get_design_matrix_camera(p2, p3))
    # Step 4: undo the conditioning so P works on the original points
    return decondition_camera(T2, T3, P)


def interprete(P: np.ndarray, info: ProjectionMatrixInterpretation | None = None) -> tuple[np.ndarray, np.ndarray, ProjectionMatrixInterpretation]:
    """Extract internal/external parameters from P."""
    if info is None:
        info = ProjectionMatrixInterpretation()
    P = np.asarray(P, dtype=np.float64)
    M = P[:, :3]  # left 3x3 block, M = K @ R

    # RQ decomposition (via QR of the flipped matrix): M = K @ R
    flip = np.flipud(np.eye(3))
    Q, Rr = np.linalg.qr((flip @ M).T)
    K = flip @ Rr.T @ flip
    R = flip @ Q.T

    # fix signs: K's diagonal positive, det(R) = +1
    D = np.diag(np.sign(np.diag(K)))
    K, R = K @ D, D @ R
    if np.linalg.det(R) < 0:  # P's overall sign is arbitrary
        K, R, P, M = -K, -R, -P, -M
    K = K / K[2, 2]

    # camera position in the world
    X0 = -np.linalg.inv(M) @ P[:, 3]

    # internal parameters from K
    c = K[0, 0]
    info.principalDistance = c
    info.skew = 90.0 + np.degrees(np.arctan(K[0, 1] / c))
    info.aspectRatio = K[1, 1] / c
    info.principalPoint = np.array([K[0, 2], K[1, 2]])

    # rotation angles from R (in degrees)
    info.omega = np.degrees(np.arctan2(-R[2, 1], R[2, 2]))
    info.phi = np.degrees(np.arcsin(R[2, 0]))
    info.kappa = np.degrees(np.arctan2(-R[1, 0], R[0, 0]))

    info.cameraLocation = X0
    return K, R, info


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
