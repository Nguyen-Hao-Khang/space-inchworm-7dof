"""Quintic time-scaled SE(3) trajectory interpolation and body-frame pose error."""
from __future__ import annotations

from typing import Tuple

import numpy as np
import pinocchio as pin


def quintic_scaling(t: float, duration: float) -> Tuple[float, float, float]:
    """Return (s, s_dot, s_ddot) for quintic time scaling over [0, duration]."""
    if duration <= 0.0:
        return 1.0, 0.0, 0.0
    if t <= 0.0:
        return 0.0, 0.0, 0.0
    if t >= duration:
        return 1.0, 0.0, 0.0

    tau = t / duration
    tau2 = tau * tau
    tau3 = tau2 * tau
    tau4 = tau3 * tau
    tau5 = tau4 * tau

    s = 10.0 * tau3 - 15.0 * tau4 + 6.0 * tau5
    s_dot = (30.0 * tau2 - 60.0 * tau3 + 30.0 * tau4) / duration
    s_ddot = (60.0 * tau - 180.0 * tau2 + 120.0 * tau3) / (duration * duration)
    return float(s), float(s_dot), float(s_ddot)


def interpolate_se3(
    T_start: np.ndarray,
    T_goal: np.ndarray,
    t: float,
    duration: float,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Interpolate SE(3) pose, body twist, and body acceleration at time t.

    Uses straight-line position interpolation and geodesic SO(3) interpolation
    with quintic time-scaling.

    Returns
    -------
    T_d : np.ndarray (4, 4)
        Desired pose of {B} in {A}.
    nu_d : np.ndarray (6,)
        Desired body twist (v_body; omega_body) in {B_d}.
    dnu_d : np.ndarray (6,)
        Desired body acceleration (dv_body; domega_body) in {B_d}.
    """
    s, s_dot, s_ddot = quintic_scaling(t, duration)

    p0 = T_start[:3, 3]
    p1 = T_goal[:3, 3]
    dp = p1 - p0

    R0 = T_start[:3, :3]
    R1 = T_goal[:3, :3]
    omega_0 = pin.log3(R0.T @ R1)

    p_d = p0 + s * dp
    R_d = R0 @ pin.exp3(s * omega_0)

    T_d = np.eye(4, dtype=float)
    T_d[:3, :3] = R_d
    T_d[:3, 3] = p_d

    v_body = R_d.T @ (s_dot * dp)
    w_body = s_dot * omega_0
    nu_d = np.concatenate([v_body, w_body])

    dv_body = R_d.T @ (s_ddot * dp) - np.cross(w_body, v_body)
    dw_body = s_ddot * omega_0
    dnu_d = np.concatenate([dv_body, dw_body])

    return T_d, nu_d, dnu_d


def body_pose_error(T: np.ndarray, T_d: np.ndarray) -> np.ndarray:
    """Compute body-frame pose error e = log(T^-1 T_d)^v in R^6 (v; omega)."""
    T_rel = pin.SE3(T).inverse() * pin.SE3(T_d)
    return pin.log6(T_rel).vector.copy()


def pose_error_metrics(T: np.ndarray, T_d: np.ndarray) -> Tuple[float, float]:
    """Return (position_error_m, orientation_error_rad) between T and T_d."""
    pos_err = float(np.linalg.norm(T_d[:3, 3] - T[:3, 3]))
    rot_err = float(np.linalg.norm(pin.log3(T[:3, :3].T @ T_d[:3, :3])))
    return pos_err, rot_err
