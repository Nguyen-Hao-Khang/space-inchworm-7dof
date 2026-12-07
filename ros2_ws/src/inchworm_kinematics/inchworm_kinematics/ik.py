"""Closed-form swivel-parameterized analytical IK for the 7-DOF S-R-S inchworm."""
from __future__ import annotations

from typing import Tuple

import numpy as np

D_G: float = 0.10
L1: float = 0.90
L2: float = 0.90


def _rot_to_zyz(R: np.ndarray) -> Tuple[float, float, float]:
    """Extract ZYZ Euler angles (alpha, beta, gamma) with beta >= 0 from R in SO(3)."""
    s_beta = float(np.hypot(R[0, 2], R[1, 2]))
    c_beta = float(R[2, 2])
    beta = float(np.arctan2(s_beta, c_beta))
    if s_beta > 1e-10:
        alpha = float(np.arctan2(R[1, 2], R[0, 2]))
        gamma = float(np.arctan2(R[2, 1], -R[2, 0]))
    else:
        alpha = 0.0
        if c_beta >= 0.0:
            gamma = float(np.arctan2(R[1, 0], R[0, 0]))
        else:
            gamma = float(np.arctan2(-R[1, 0], -R[0, 0]))
    return alpha, beta, gamma


def _wrap_pi(angles: np.ndarray) -> np.ndarray:
    return (angles + np.pi) % (2.0 * np.pi) - np.pi


def analytical_ik(
    T_d: np.ndarray,
    swivel: float = 0.0,
    elbow_branch: int = 1,
) -> np.ndarray:
    """Compute 7-DOF joint angles q for desired tip pose T_d = T_AB (Section 3.4).

    Parameters
    ----------
    T_d : np.ndarray
        4x4 homogeneous target pose of {B} in {A}.
    swivel : float
        Swivel angle phi (rad) of the elbow around the shoulder-wrist axis SW.
    elbow_branch : int
        +1 or -1 selecting the sign of q4.

    Returns
    -------
    np.ndarray
        Joint vector q of shape (7,) in [-pi, pi].
    """
    if elbow_branch not in (1, -1):
        raise ValueError("elbow_branch must be +1 or -1.")

    R_d = T_d[:3, :3]
    p_d = T_d[:3, 3]

    # Shoulder center S and wrist center W in {A}
    S = np.array([0.0, 0.0, D_G], dtype=float)
    W = p_d + D_G * R_d[:, 2]
    u = W - S
    delta = float(np.linalg.norm(u))

    if delta < 1e-9 or delta > L1 + L2 + 1e-9:
        raise ValueError(f"Target pose unreachable: ||W - S|| = {delta:.6f} m.")

    cos_q4 = np.clip((delta**2 - L1**2 - L2**2) / (2.0 * L1 * L2), -1.0, 1.0)
    q4 = float(elbow_branch * np.arccos(cos_q4))

    u_hat = u / delta
    ref = np.array([0.0, 0.0, 1.0]) if abs(u_hat[2]) < 0.99 else np.array([1.0, 0.0, 0.0])
    e1 = ref - np.dot(ref, u_hat) * u_hat
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(u_hat, e1)

    n_phi = np.cos(swivel) * e1 + np.sin(swivel) * e2

    cos_alpha_s = np.clip((delta**2 + L1**2 - L2**2) / (2.0 * delta * L1), -1.0, 1.0)
    sin_alpha_s = float(np.sqrt(max(0.0, 1.0 - cos_alpha_s**2)))

    z3 = cos_alpha_s * u_hat + sin_alpha_s * n_phi
    z3 /= np.linalg.norm(z3)

    sin_q4 = float(np.sin(q4))
    if abs(sin_q4) > 1e-9:
        x3 = (u - (L1 + L2 * np.cos(q4)) * z3) / (L2 * sin_q4)
        x3 = x3 - np.dot(x3, z3) * z3
        x3 /= np.linalg.norm(x3)
    else:
        x3 = n_phi
    y3 = np.cross(z3, x3)

    R_03 = np.column_stack([x3, y3, z3])
    q1, q2, q3 = _rot_to_zyz(R_03)

    # R_07 = R_d @ Rx(pi); R_47 = Ry(-q4) @ R_03^T @ R_07 = Rz(q5) Ry(q6) Rz(q7)
    Rx_pi = np.diag([1.0, -1.0, -1.0])
    c4, s4 = np.cos(-q4), np.sin(-q4)
    Ry_neg_q4 = np.array(
        [
            [c4, 0.0, s4],
            [0.0, 1.0, 0.0],
            [-s4, 0.0, c4],
        ],
        dtype=float,
    )
    R_47 = Ry_neg_q4 @ R_03.T @ (R_d @ Rx_pi)
    q5, q6, q7 = _rot_to_zyz(R_47)

    return _wrap_pi(np.array([q1, q2, q3, q4, q5, q6, q7], dtype=float))
