#!/usr/bin/env python3
"""Synthetic validation of pose-only geometry before OpenVINS integration.

Uses OpenVINS conventions:
  R_GtoC : rotation from global to camera
  p_CinG : camera origin expressed in global
  p_C = R_GtoC @ (p_G - p_CinG)
  residual = measured_normalized_xy - predicted_normalized_xy

The rotation perturbation R <- (I - [dtheta]x) R and additive position
perturbation match the left-multiplicative JPL error-state documented by
OpenVINS JPLQuat/PoseJPL.
"""
from __future__ import annotations

import sys
import numpy as np

np.set_printoptions(precision=6, suppress=True)


def skew(v: np.ndarray) -> np.ndarray:
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def rot_x(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rot_y(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rot_z(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def euler(rx: float, ry: float, rz: float) -> np.ndarray:
    return rot_z(rz) @ rot_y(ry) @ rot_x(rx)


def bearing(p_g: np.ndarray, r_gtoc: np.ndarray, p_cing: np.ndarray) -> tuple[np.ndarray, float]:
    p_c = r_gtoc @ (p_g - p_cing)
    if p_c[2] <= 0.0:
        raise ValueError("point is behind camera")
    return np.array([p_c[0] / p_c[2], p_c[1] / p_c[2], 1.0]), float(p_c[2])


def relative_pose(
    r_gtoci: np.ndarray,
    p_ciing: np.ndarray,
    r_gtocj: np.ndarray,
    p_cjing: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    r_citocj = r_gtocj @ r_gtoci.T
    p_ciincj = r_gtocj @ (p_ciing - p_cjing)
    return r_citocj, p_ciincj


def po_depth(
    x_i: np.ndarray,
    x_j: np.ndarray,
    r_gtoci: np.ndarray,
    p_ciing: np.ndarray,
    r_gtocj: np.ndarray,
    p_cjing: np.ndarray,
    epsilon: float = 1e-12,
) -> tuple[float, float]:
    r_citocj, p_ciincj = relative_pose(r_gtoci, p_ciing, r_gtocj, p_cjing)
    numerator = np.linalg.norm(skew(x_j) @ p_ciincj)
    parallax = np.linalg.norm(skew(x_j) @ r_citocj @ x_i)
    if parallax <= epsilon:
        raise ValueError(f"degenerate pair: parallax={parallax:.3e}")
    return float(numerator / parallax), float(parallax)


def po_predict(
    x_i: np.ndarray,
    depth: float,
    r_gtoci: np.ndarray,
    p_ciing: np.ndarray,
    r_gtocl: np.ndarray,
    p_cling: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    p_f_in_cl = r_gtocl @ (r_gtoci.T @ (depth * x_i) + p_ciing - p_cling)
    if p_f_in_cl[2] <= 0.0:
        raise ValueError("predicted point is behind target camera")
    z_hat = p_f_in_cl[:2] / p_f_in_cl[2]
    return z_hat, p_f_in_cl


def make_scene(baseline: float = 0.30, depth: float = 5.0, pure_rotation: bool = False):
    p_f_g = np.array([0.4, 0.15, depth])
    poses = []
    for k, t in enumerate([0.0, baseline, 2.0 * baseline]):
        r_gtoc = euler(0.01, 0.02, -0.015 + 0.01 * k)
        p_cing = np.zeros(3) if pure_rotation else np.array([t, 0.02 * t, 0.0])
        poses.append((r_gtoc, p_cing))
    return p_f_g, poses


def measure(p_f_g: np.ndarray, poses):
    return [bearing(p_f_g, r, p)[0] for r, p in poses]


def residual(bearings, poses, idx_i: int, idx_j: int, idx_l: int):
    r_i, p_i = poses[idx_i]
    r_j, p_j = poses[idx_j]
    r_l, p_l = poses[idx_l]
    x_i, x_j, x_l = bearings[idx_i], bearings[idx_j], bearings[idx_l]
    depth, parallax = po_depth(x_i, x_j, r_i, p_i, r_j, p_j)
    z_hat, _ = po_predict(x_i, depth, r_i, p_i, r_l, p_l)
    return x_l[:2] - z_hat, depth, parallax


def numerical_jacobian(bearings, poses, idx_i: int, idx_j: int, idx_l: int, which: int, eps: float = 1e-7):
    jacobian = np.zeros((2, 6))
    for column in range(6):
        values = []
        for sign in (+1.0, -1.0):
            modified = [(r.copy(), p.copy()) for r, p in poses]
            r, p = modified[which]
            if column < 3:
                dtheta = np.zeros(3)
                dtheta[column] = sign * eps
                modified[which] = ((np.eye(3) - skew(dtheta)) @ r, p)
            else:
                dp = np.zeros(3)
                dp[column - 3] = sign * eps
                modified[which] = (r, p + dp)
            values.append(residual(bearings, modified, idx_i, idx_j, idx_l)[0])
        jacobian[:, column] = (values[0] - values[1]) / (2.0 * eps)
    return jacobian


def require(condition: bool, message: str) -> None:
    if not condition:
        raise AssertionError(message)


def test_exact_forward_model() -> None:
    p_f_g, poses = make_scene()
    bearings = measure(p_f_g, poses)
    _, true_depth = bearing(p_f_g, *poses[0])
    r, depth, parallax = residual(bearings, poses, 0, 1, 2)
    require(abs(depth - true_depth) < 1e-10, "depth does not reproduce truth")
    require(np.linalg.norm(r) < 1e-10, "noise-free residual is not zero")
    print(f"PASS exact model: depth_error={abs(depth-true_depth):.3e}, residual={np.linalg.norm(r):.3e}, parallax={parallax:.3e}")


def test_numerical_jacobians() -> None:
    p_f_g, poses = make_scene()
    bearings = measure(p_f_g, poses)
    names = ("base_i", "base_j", "target_l")
    for index, name in enumerate(names):
        j = numerical_jacobian(bearings, poses, 0, 1, 2, index)
        require(np.isfinite(j).all(), f"{name} Jacobian contains non-finite values")
        require(np.max(np.abs(j)) > 1e-8, f"{name} Jacobian is unexpectedly zero")
        print(f"PASS Jacobian {name}: max_abs={np.max(np.abs(j)):.6e}")
        print(j)


def test_baseline_sweep() -> None:
    previous = None
    for baseline in (0.30, 0.10, 0.03, 0.01, 3e-3, 1e-3, 1e-4, 1e-6):
        p_f_g, poses = make_scene(baseline=baseline)
        bearings = measure(p_f_g, poses)
        _, true_depth = bearing(p_f_g, *poses[0])
        _, depth, parallax = residual(bearings, poses, 0, 1, 2)
        if previous is not None:
            require(parallax < previous, "parallax did not decrease with baseline")
        previous = parallax
        print(f"SWEEP baseline={baseline:.1e} parallax={parallax:.3e} depth_error={abs(depth-true_depth):.3e}")
    print("PASS baseline sweep")


def test_far_landmark() -> None:
    p_f_g, poses = make_scene(depth=50.0)
    bearings = measure(p_f_g, poses)
    r, _, parallax = residual(bearings, poses, 0, 1, 2)
    require(np.linalg.norm(r) < 1e-9, "far-landmark residual is not zero")
    print(f"PASS far landmark: residual={np.linalg.norm(r):.3e}, parallax={parallax:.3e}")


def test_pure_rotation_rejected() -> None:
    p_f_g, poses = make_scene(pure_rotation=True)
    bearings = measure(p_f_g, poses)
    try:
        residual(bearings, poses, 0, 1, 2)
    except ValueError as exc:
        print(f"PASS pure rotation rejected: {exc}")
        return
    raise AssertionError("pure-rotation pair should be rejected")


def test_base_pair_swap() -> None:
    p_f_g, poses = make_scene()
    bearings = measure(p_f_g, poses)
    r01, _, _ = residual(bearings, poses, 0, 1, 2)
    # Use camera 2 as second base and camera 1 as target.
    r02, _, _ = residual(bearings, poses, 0, 2, 1)
    require(np.linalg.norm(r01) < 1e-10 and np.linalg.norm(r02) < 1e-10, "base-pair swap failed")
    print("PASS base-pair swap")


def main() -> int:
    print("Pose-only forward-model validation")
    print("=" * 72)
    tests = [
        test_exact_forward_model,
        test_numerical_jacobians,
        test_baseline_sweep,
        test_far_landmark,
        test_pure_rotation_rejected,
        test_base_pair_swap,
    ]
    try:
        for test in tests:
            print(f"\n--- {test.__name__} ---")
            test()
    except (AssertionError, ValueError, FloatingPointError) as exc:
        print(f"\nFAIL: {exc}", file=sys.stderr)
        return 1
    print("\nALL TESTS PASSED")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
