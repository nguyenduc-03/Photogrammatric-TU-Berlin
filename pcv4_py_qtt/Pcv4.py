#============================================================================
# Name        : Pcv4.py
# Author      : Ronny Haensch, Andreas Ley
# Version     : 2.0
# Copyright   : -
# Description : Estimation of Fundamental Matrix
#============================================================================

from __future__ import annotations

import random
from typing import List, Tuple

import cv2
import numpy as np

# Import from the local Helper module
import sys
import os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from Helper import RawOrbMatches, draw_epi_line, extract_raw_orb_matches


# Geometry type constants
GEOM_TYPE_POINT = 0
GEOM_TYPE_LINE = 1


def apply_h_2d(geom_objects: List[np.ndarray], H: np.ndarray, gtype: int) -> List[np.ndarray]:
    """
    Applies a 2D transformation to an array of points or lines.
    
    @param geom_objects: Array of input objects, each in homogeneous coordinates
    @param H: Matrix representing the transformation (3x3)
    @param gtype: The type of the geometric objects, point or line. All are the same type.
    @return: Array of transformed objects.
    """
    # Points transform with H, lines with H^-T
    M = H if gtype == GEOM_TYPE_POINT else np.linalg.inv(H).T
    return [M @ g for g in geom_objects]


def get_condition_2d(points_2d: List[np.ndarray]) -> np.ndarray:
    """
    Get the conditioning matrix of given points.
    
    @param points_2d: The points as list of homogeneous coordinate arrays
    @return: The condition matrix (3x3)
    """
    points = np.array([p[:2] / p[2] for p in points_2d], dtype=np.float64)
    
    # Translation: centroid. Scale: mean absolute deviation, separately per axis
    t = points.mean(axis=0)
    s = np.abs(points - t).mean(axis=0)
    
    return np.array([[1 / s[0], 0, -t[0] / s[0]],
                     [0, 1 / s[1], -t[1] / s[1]],
                     [0, 0, 1]], dtype=np.float32)


def get_design_matrix_fundamental(p1_conditioned: List[np.ndarray], 
                                   p2_conditioned: List[np.ndarray]) -> np.ndarray:
    """
    Define the design matrix as needed to compute fundamental matrix.
    
    @param p1_conditioned: First set of conditioned points
    @param p2_conditioned: Second set of conditioned points
    @return: The design matrix to be computed
    """
    # One row per pair: kron(x', x) = [x*x', y*x', w*x', x*y', y*y', w*y', x*w', y*w', w*w']
    rows = [np.kron(x2, x1) for x1, x2 in zip(p1_conditioned, p2_conditioned)]
    return np.array(rows, dtype=np.float32)


def solve_dlt_fundamental(A: np.ndarray) -> np.ndarray:
    """
    Solve homogeneous equation system by usage of SVD.
    
    @param A: The design matrix
    @return: The estimated fundamental matrix (3x3)
    """
    U, S, Vt = np.linalg.svd(A)
    return Vt[-1].reshape(3, 3)


def force_singularity(F: np.ndarray) -> np.ndarray:
    """
    Enforce rank of 2 on fundamental matrix.
    
    @param F: The matrix to be changed (3x3)
    @return: The modified fundamental matrix
    """
    U, S, Vt = np.linalg.svd(F)
    S[2] = 0  # Set the smallest singular value to zero
    return U @ np.diag(S) @ Vt


def decondition_fundamental(T1: np.ndarray, T2: np.ndarray, F: np.ndarray) -> np.ndarray:
    """
    Decondition a fundamental matrix that was estimated from conditioned points.
    
    @param T1: Conditioning matrix of set of 2D image points (3x3)
    @param T2: Conditioning matrix of set of 2D image points (3x3)
    @param F: Conditioned fundamental matrix that has to be un-conditioned (3x3)
    @return: Un-conditioned fundamental matrix
    """
    F_pixels = T2.T @ F @ T1
    return F_pixels


def get_fundamental_matrix(p1: List[np.ndarray], p2: List[np.ndarray]) -> np.ndarray:
    """
    Compute the fundamental matrix.
    
    @param p1: First set of points
    @param p2: Second set of points
    @return: The estimated fundamental matrix (3x3)
    """
    # Condition both point sets
    T1 = get_condition_2d(p1)
    T2 = get_condition_2d(p2)
    p1_conditioned = apply_h_2d(p1, T1, GEOM_TYPE_POINT)
    p2_conditioned = apply_h_2d(p2, T2, GEOM_TYPE_POINT)
    
    # Solve, enforce rank 2, decondition
    A = get_design_matrix_fundamental(p1_conditioned, p2_conditioned)
    F = force_singularity(solve_dlt_fundamental(A))
    return decondition_fundamental(T1, T2, F)


def get_error_single(p1: np.ndarray, p2: np.ndarray, F: np.ndarray) -> float:
    """
    Calculate geometric error of estimated fundamental matrix for a single point pair.
    Implement the "Sampson distance".
    
    @param p1: First point
    @param p2: Second point
    @param F: Fundamental matrix (3x3)
    @return: Geometric error (Sampson distance)
    """
    Fx = F @ p1
    Ftx = F.T @ p2
    numerator = np.dot(p2, Fx) ** 2
    denominator = Fx[0] ** 2 + Fx[1] ** 2 + Ftx[0] ** 2 + Ftx[1] ** 2
    return float(numerator / denominator)


def get_error_multiple(p1: List[np.ndarray], p2: List[np.ndarray], F: np.ndarray) -> float:
    """
    Calculate geometric error of estimated fundamental matrix for a set of point pairs.
    Implement the mean "Sampson distance".
    
    @param p1: First set of points
    @param p2: Second set of points
    @param F: Fundamental matrix (3x3)
    @return: Mean geometric error
    """
    return float(np.mean([get_error_single(x1, x2, F) for x1, x2 in zip(p1, p2)]))


def count_inliers(p1: List[np.ndarray], p2: List[np.ndarray], 
                  F: np.ndarray, threshold: float) -> int:
    """
    Count the number of inliers of an estimated fundamental matrix.
    
    @param p1: First set of points
    @param p2: Second set of points
    @param F: Fundamental matrix (3x3)
    @param threshold: Maximal "Sampson distance" to still be counted as an inlier
    @return: Number of inliers
    """
    # Same as get_error_single, but for all pairs at once (much faster inside RANSAC)
    x1 = np.asarray(p1)
    x2 = np.asarray(p2)
    Fx = x1 @ F.T   # rows are F @ x1
    Ftx = x2 @ F    # rows are F.T @ x2
    numerator = np.sum(x2 * Fx, axis=1) ** 2
    denominator = Fx[:, 0] ** 2 + Fx[:, 1] ** 2 + Ftx[:, 0] ** 2 + Ftx[:, 1] ** 2
    return int(np.sum(numerator / denominator < threshold))


def estimate_fundamental_ransac(p1: List[np.ndarray], p2: List[np.ndarray],
                                 num_iterations: int, threshold: float) -> np.ndarray:
    """
    Estimate the fundamental matrix robustly using RANSAC.
    Use the number of inliers as the score.
    
    @param p1: First set of points
    @param p2: Second set of points
    @param num_iterations: How many subsets are to be evaluated
    @param threshold: Maximal "Sampson distance" to still be counted as an inlier
    @return: The fundamental matrix (3x3)
    """
    subset_size = 8
    
    best_F = np.eye(3, dtype=np.float32)
    best_inliers = -1
    
    for _ in range(num_iterations):
        # Pick distinct point pairs
        indices = random.sample(range(len(p1)), subset_size)
        F = get_fundamental_matrix([p1[i] for i in indices], [p2[i] for i in indices])
        
        # Score on all pairs and keep the best model
        inliers = count_inliers(p1, p2, F, threshold)
        if inliers > best_inliers:
            best_F, best_inliers = F, inliers
    
    return best_F


def visualize(img1: np.ndarray, img2: np.ndarray, 
              p1: List[np.ndarray], p2: List[np.ndarray], F: np.ndarray) -> None:
    """
    Draw points and corresponding epipolar lines into both images.
    
    @param img1: Structure containing first image
    @param img2: Structure containing second image
    @param p1: First point set (points in first image)
    @param p2: Second point set (points in second image)
    @param F: Fundamental matrix (mapping from point in img1 to lines in img2)
    """
    # Make a copy to not draw into the original images and destroy them
    img1_copy = img1.copy()
    img2_copy = img2.copy()
    
    for x1, x2 in zip(p1, p2):
        # Line in img2 belongs to the point in img1, and vice versa
        draw_epi_line(img2_copy, *(F @ x1))
        draw_epi_line(img1_copy, *(F.T @ x2))
    
    # Draw points on top of the lines
    for image, points in ((img1_copy, p1), (img2_copy, p2)):
        for p in points:
            cv2.circle(image, (int(p[0] / p[2]), int(p[1] / p[2])), 2, (0, 255, 0), 2)
    
    # Show images
    cv2.imshow("Epilines img1", img1_copy)
    cv2.imshow("Epilines img2", img2_copy)
    
    cv2.waitKey(0)


def filter_matches(raw_orb_matches: RawOrbMatches) -> Tuple[List[np.ndarray], List[np.ndarray]]:
    """
    Filters the raw matches.
    Applies cross consistency check and ratio test (ratio of 0.75) and returns the point pairs that pass both.
    
    @param raw_orb_matches: Structure containing keypoints and raw matches obtained from comparing feature descriptors
    @return: Tuple of (p1, p2) - Points within the first and second image
    
    ******* Small dict cheat sheet ************************************
    
    # This dict stores pairs of ints and floats (key value pairs). 
    # Each float (value) can quickly be looked up with its corresponding int (key).
    example_dict: Dict[int, float] = {}
    
    # Looking up an element:
    key = 5
    if key not in example_dict:
        # no entry with key 5 in the dict
        pass
    else:
        value = example_dict[key]
        # do s.th. with the value
    
    # Iteration over all elements:
    for key, value in example_dict.items():
        pass
    
    **************************************************************************
    """
    p1: List[np.ndarray] = []
    p2: List[np.ndarray] = []
    
    ratio = 0.75
    
    for idx1, match in raw_orb_matches.matches_1_2.items():
        
        # Ratio test: the best match must be clearly better than the second best
        if match.closest_distance >= ratio * match.second_closest_distance:
            continue
        
        # Cross consistency check: the match has to point back to idx1
        back = raw_orb_matches.matches_2_1.get(match.closest)
        if back is None or back.closest != idx1:
            continue
        
        p1.append(raw_orb_matches.keypoints1[idx1])
        p2.append(raw_orb_matches.keypoints2[match.closest])
    
    return p1, p2


def get_points_automatic(img1: np.ndarray, img2: np.ndarray) -> Tuple[List[np.ndarray], List[np.ndarray]]:
    """
    Computes matches automatically.
    Points will be in homogeneous coordinates.
    
    @param img1: The first image
    @param img2: The second image
    @return: Tuple of (p1, p2) - Points within the first and second image
    """
    raw_orb_matches = extract_raw_orb_matches(img1, img2)
    return filter_matches(raw_orb_matches)


# Export all public functions
__all__ = [
    "GEOM_TYPE_POINT",
    "GEOM_TYPE_LINE",
    "apply_h_2d",
    "get_condition_2d",
    "get_design_matrix_fundamental",
    "solve_dlt_fundamental",
    "force_singularity",
    "decondition_fundamental",
    "get_fundamental_matrix",
    "get_error_single",
    "get_error_multiple",
    "count_inliers",
    "estimate_fundamental_ransac",
    "visualize",
    "filter_matches",
    "get_points_automatic",
]
