"""Pinocchio-backed bidirectional kinematics and dynamics for the 7-DOF inchworm."""
from __future__ import annotations

import os
from typing import Optional, Tuple

import numpy as np
import pinocchio as pin


def _default_urdf_path() -> str:
    """Resolve the default URDF path via ament_index or relative workspace fallback."""
    try:
        from ament_index_python.packages import get_package_share_directory

        share_dir = get_package_share_directory("inchworm_description")
        candidate = os.path.join(share_dir, "urdf", "inchworm.urdf")
        if os.path.isfile(candidate):
            return candidate
    except Exception:
        pass

    # Fallback relative to source tree: ros2_ws/src/inchworm_kinematics/inchworm_kinematics/model.py
    here = os.path.dirname(os.path.abspath(__file__))
    candidate = os.path.normpath(
        os.path.join(here, "..", "..", "inchworm_description", "urdf", "inchworm.urdf")
    )
    if os.path.isfile(candidate):
        return candidate

    raise FileNotFoundError(
        "Could not locate inchworm.urdf in inchworm_description share or source tree."
    )


def skew(p: np.ndarray) -> np.ndarray:
    """Return 3x3 skew-symmetric matrix [p]_x."""
    return np.array(
        [
            [0.0, -p[2], p[1]],
            [p[2], 0.0, -p[0]],
            [-p[1], p[0], 0.0],
        ],
        dtype=float,
    )


def adjoint(T: np.ndarray) -> np.ndarray:
    """Return 6x6 SE(3) adjoint matrix Ad_T for twists ordered (v; omega)."""
    R = T[:3, :3]
    p = T[:3, 3]
    adj = np.zeros((6, 6), dtype=float)
    adj[:3, :3] = R
    adj[:3, 3:] = skew(p) @ R
    adj[3:, 3:] = R
    return adj


class InchwormModel:
    """Pinocchio-backed kinematic and dynamic model of the symmetric 7-DOF inchworm."""

    D_G: float = 0.10
    L1: float = 0.90
    L2: float = 0.90
    DQ_MAX: float = 1.133
    TAU_MAX: float = 368.0
    P_REV: np.ndarray = np.eye(7, dtype=float)[::-1].copy()

    def __init__(self, urdf_path: Optional[str] = None) -> None:
        if urdf_path is None:
            urdf_path = _default_urdf_path()
        self.urdf_path = urdf_path
        self.model = pin.buildModelFromUrdf(urdf_path)
        self.model.gravity.linear = np.zeros(3, dtype=float)
        self.data = self.model.createData()

        self.base_frame_id = self.model.getFrameId("base_link")
        self.tip_frame_id = self.model.getFrameId("tip_link")

        self.q_min = self.model.lowerPositionLimit.copy()
        self.q_max = self.model.upperPositionLimit.copy()
        self.dq_max = self.model.velocityLimit.copy()
        self.tau_max = self.model.effortLimit.copy()

    def fk(self, q: np.ndarray) -> np.ndarray:
        """Compute T_AB(q) in SE(3) (4x4 homogeneous matrix)."""
        q_arr = np.asarray(q, dtype=float)
        pin.framesForwardKinematics(self.model, self.data, q_arr)
        return self.data.oMf[self.tip_frame_id].homogeneous.copy()

    def body_jacobian(self, q: np.ndarray) -> np.ndarray:
        """Compute 6x7 body Jacobian J_b(q) in {B} ordered (v; omega)."""
        q_arr = np.asarray(q, dtype=float)
        J_b = pin.computeFrameJacobian(
            self.model, self.data, q_arr, self.tip_frame_id, pin.ReferenceFrame.LOCAL
        )
        return J_b.copy()

    def spatial_jacobian(self, q: np.ndarray) -> np.ndarray:
        """Compute 6x7 spatial Jacobian J_s(q) = Ad_{T_AB} J_b(q) in {A}."""
        T_AB = self.fk(q)
        J_b = self.body_jacobian(q)
        return adjoint(T_AB) @ J_b

    def manipulability(self, q: np.ndarray) -> float:
        """Compute Yoshikawa manipulability w(q) = sqrt(det(J_b J_b^T))."""
        J_b = self.body_jacobian(q)
        det_val = float(np.linalg.det(J_b @ J_b.T))
        return float(np.sqrt(max(0.0, det_val)))

    def manipulability_gradient(self, q: np.ndarray, eps: float = 1e-7) -> np.ndarray:
        """Compute dw/dq (7,) via analytical trace formula with central-difference dJ_b."""
        q_arr = np.asarray(q, dtype=float)
        J_b = self.body_jacobian(q_arr)
        w0 = float(np.sqrt(max(0.0, np.linalg.det(J_b @ J_b.T))))
        if w0 < 1e-12:
            return np.zeros(7, dtype=float)

        JJt_inv = np.linalg.inv(J_b @ J_b.T)
        J_pinv_T = J_b.T @ JJt_inv  # 7x6
        grad = np.zeros(7, dtype=float)
        for k in range(7):
            e_k = np.zeros(7, dtype=float)
            e_k[k] = eps
            dJ_k = (self.body_jacobian(q_arr + e_k) - self.body_jacobian(q_arr - e_k)) / (
                2.0 * eps
            )
            grad[k] = w0 * float(np.trace(J_pinv_T @ dJ_k))
        return grad

    def normalized_min_singular_value(self, q: np.ndarray, ell: float = 1.0) -> float:
        """Compute smallest singular value of diag(I_3/ell, I_3) J_b(q)."""
        J_b = self.body_jacobian(q)
        scale = np.diag([1.0 / ell] * 3 + [1.0] * 3)
        sv = np.linalg.svd(scale @ J_b, compute_uv=False)
        return float(sv[-1])

    @staticmethod
    def swap_base_state(
        q: np.ndarray,
        dq: Optional[np.ndarray] = None,
        ddq: Optional[np.ndarray] = None,
        tau: Optional[np.ndarray] = None,
    ) -> Tuple[
        np.ndarray,
        Optional[np.ndarray],
        Optional[np.ndarray],
        Optional[np.ndarray],
    ]:
        """Apply base-swapping reversal permutation P to state vectors (Eq. 3)."""
        Pq = np.asarray(q, dtype=float)[::-1].copy()
        Pdq = None if dq is None else np.asarray(dq, dtype=float)[::-1].copy()
        Pddq = None if ddq is None else np.asarray(ddq, dtype=float)[::-1].copy()
        Ptau = None if tau is None else np.asarray(tau, dtype=float)[::-1].copy()
        return Pq, Pdq, Pddq, Ptau

    def rnea_torques_and_base_wrench(
        self, q: np.ndarray, dq: np.ndarray, ddq: np.ndarray
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Compute (tau, w_base) via Pinocchio RNEA with g=0 (Eq. 7)."""
        q_arr = np.asarray(q, dtype=float)
        dq_arr = np.asarray(dq, dtype=float)
        ddq_arr = np.asarray(ddq, dtype=float)
        tau = pin.rnea(self.model, self.data, q_arr, dq_arr, ddq_arr).copy()
        # Joint 1 spatial force transported from frame {1} to {A} (liMi[1] == oMi[1])
        w_base = self.data.liMi[1].act(self.data.f[1]).vector.copy()
        return tau, w_base

    def momentum_matrix_and_bias(
        self, q: np.ndarray, dq: np.ndarray
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Compute (A_A, b) such that w_base = A_A @ ddq + b (Proposition 3)."""
        q_arr = np.asarray(q, dtype=float)
        dq_arr = np.asarray(dq, dtype=float)
        zeros = np.zeros(7, dtype=float)
        _, b = self.rnea_torques_and_base_wrench(q_arr, dq_arr, zeros)
        A_A = np.zeros((6, 7), dtype=float)
        for k in range(7):
            e_k = np.zeros(7, dtype=float)
            e_k[k] = 1.0
            _, col_k = self.rnea_torques_and_base_wrench(q_arr, zeros, e_k)
            A_A[:, k] = col_k
        return A_A, b

    def mass_matrix_and_bias(
        self, q: np.ndarray, dq: np.ndarray
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Compute joint-space inertia matrix M(q) and Coriolis/centrifugal bias h(q, dq)."""
        q_arr = np.asarray(q, dtype=float)
        dq_arr = np.asarray(dq, dtype=float)
        M = pin.crba(self.model, self.data, q_arr)
        M = np.triu(M) + np.triu(M, 1).T
        h = pin.nonLinearEffects(self.model, self.data, q_arr, dq_arr).copy()
        return M, h

    def jdot_dq(self, q: np.ndarray, dq: np.ndarray) -> np.ndarray:
        """Compute body-frame Jacobian time-variation product Jdot_b(q, dq) @ dq."""
        q_arr = np.asarray(q, dtype=float)
        dq_arr = np.asarray(dq, dtype=float)
        pin.computeJointJacobiansTimeVariation(self.model, self.data, q_arr, dq_arr)
        pin.updateFramePlacements(self.model, self.data)
        dJ = pin.getFrameJacobianTimeVariation(
            self.model, self.data, self.tip_frame_id, pin.ReferenceFrame.LOCAL
        )
        return (dJ @ dq_arr).copy()
