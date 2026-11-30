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
    pts = np.asarray(points3d, dtype=np.float64)[:, :3]

    tx, ty, tz = pts.mean(axis=0)

    sx = np.mean(np.abs(pts[:, 0] - tx))
    sy = np.mean(np.abs(pts[:, 1] - ty))
    sz = np.mean(np.abs(pts[:, 2] - tz))

    T = np.array([
        [1.0 / sx, 0, 0, -tx / sx],
        [0, 1.0 / sy, 0, -ty / sy],
        [0, 0, 1.0 / sz, -tz / sz],
        [0, 0, 0, 1.0]
    ], dtype=np.float64)

    return T.astype(np.float32)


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
    return [(H @ obj).astype(np.float32) for obj in points]


def get_design_matrix_camera(points2d: Sequence[np.ndarray], points3d: Sequence[np.ndarray]) -> np.ndarray:
    """Create the design matrix used for DLT calibration."""
    n = len(points2d)
    A = np.zeros((2 * n, 12), dtype=np.float64)

    for i, (p2, p3) in enumerate(zip(points2d, points3d)):
        u, v, w = p2

        A[2 * i, 0:4] = -w * p3
        A[2 * i, 8:12] = u * p3

        A[2 * i + 1, 4:8] = -w * p3
        A[2 * i + 1, 8:12] = v * p3

    return A.astype(np.float32)


def solve_dlt_camera(A: np.ndarray) -> np.ndarray:
    """Solve the homogeneous system using SVD."""
    _, _, Vt = np.linalg.svd(A)
    p = Vt[-1, :]
    P = p.reshape(3, 4)
    return P.astype(np.float32)


def decondition_camera(T_2d: np.ndarray, T_3d: np.ndarray, P: np.ndarray) -> np.ndarray:
    """Undo conditioning on the estimated projection matrix."""
    # TO DO !!!
    T2d_inv = np.linalg.inv(T_2d)
    P_decond = T2d_inv @ P @ T_3d
    return P_decond.astype(np.float32)


def calibrate(points2d: Sequence[np.ndarray], points3d: Sequence[np.ndarray]) -> np.ndarray:
    """Estimate the projection matrix from 2D/3D correspondences."""
    # 1. Conditioning
    T_2d = get_condition_2d(points2d)
    T_3d = get_condition_3d(points3d)

    # 2. Apply conditioning
    pts2d_cond = apply_h_2d(
        points2d, T_2d, GeometryType.GEOM_TYPE_POINT
    )

    pts3d_cond = apply_h_3d_points(points3d, T_3d)

    # 3. DLT
    A = get_design_matrix_camera(pts2d_cond, pts3d_cond)
    P_tilde = solve_dlt_camera(A)

    # 4. Decondition
    P = decondition_camera(T_2d, T_3d, P_tilde)

    # 5. Normalize (common convention: last element = 1)
    if abs(P[2, 3]) > 1e-12:
        P = P / P[2, 3]
    else:
        P = P / np.linalg.norm(P)

    return P.astype(np.float32)


def interprete(P: np.ndarray, info: ProjectionMatrixInterpretation | None = None) -> tuple[np.ndarray, np.ndarray, ProjectionMatrixInterpretation]:
    """Extract internal/external parameters from P."""
    if info is None:
        info = ProjectionMatrixInterpretation()

    P = P.astype(np.float64)
    M = P[:, :3]

    # 1. Normalize the projection matrix
    scale = np.sign(np.linalg.det(M)) / np.linalg.norm(M[2, :])
    P = scale * P
    M = P[:, :3]

    # 2. RQ decomposition using QR decomposition
    Q, U = np.linalg.qr(np.flipud(M).T)

    K = np.flipud(U.T)
    K = np.fliplr(K)
    R = np.flipud(Q.T)

    # 3. Ensure positive diagonal entries in K
    signs = np.sign(np.diag(K))
    signs[signs == 0] = 1.0
    D = np.diag(signs)

    K = K @ D
    R = D @ R

    # 4. Normalize calibration matrix
    K = K / K[2, 2]

    # 5. Internal camera parameters
    info.principalDistance = float(K[0, 0])

    info.skew = float(np.degrees(
        np.arctan2(K[0, 0], -K[0, 1])
    ))

    info.aspectRatio = float(K[1, 1] / K[0, 0])

    info.principalPoint = np.array([
        K[0, 2], K[1, 2]
    ], dtype=np.float32)

    # 6. Rotation angles in degrees
    info.omega = float(np.degrees(
        np.arctan2(-R[2, 1], R[2, 2])
    ))

    info.phi = float(np.degrees(
        np.arcsin(np.clip(R[2, 0], -1.0, 1.0))
    ))

    info.kappa = float(np.degrees(
        np.arctan2(-R[1, 0], R[0, 0])
    ))

    # 7. Camera location in object coordinates
    info.cameraLocation = np.linalg.solve(
        M, -P[:, 3]
    ).astype(np.float32)

    return K.astype(np.float32), R.astype(np.float32), info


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
