"""IK and whole-body QP controllers: M1 (DLS), M2 (Null-space), M3 (Reaction-aware QP)."""
from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np
import osqp
import scipy.sparse as sp

from inchworm_kinematics import InchwormModel

from .collision import ContactConstraint
from .trajectory import body_pose_error


@dataclass
class DLSConfig:
    """Configuration for M1 and M2 damped least squares solvers."""

    dt: float = 0.01
    kp: float = 20.0
    lambda_max: float = 0.05
    w0: float = 1e-2
    k0: float = 1.0  # null-space manipulability ascent gain (M2 only)
    dq_max: Optional[float] = None  # defaults to model.DQ_MAX


@dataclass
class DLSStepResult:
    """Output of one control cycle for M1 / M2."""

    q_next: np.ndarray
    dq: np.ndarray
    ddq: np.ndarray
    solve_time_ms: float


class M1Solver:
    """Standard Damped Least Squares (DLS) IK with velocity scaling (Section 5.2)."""

    def __init__(self, model: InchwormModel, config: Optional[DLSConfig] = None) -> None:
        self.model = model
        self.cfg = config or DLSConfig()
        self._prev_dq = np.zeros(7, dtype=float)

    def reset(self) -> None:
        self._prev_dq = np.zeros(7, dtype=float)

    def _damped_pinv(self, J: np.ndarray, w: float) -> np.ndarray:
        if w >= self.cfg.w0:
            lam2 = 0.0
        else:
            lam2 = (self.cfg.lambda_max**2) * (1.0 - (w / self.cfg.w0) ** 2)
        JJt = J @ J.T + lam2 * np.eye(6, dtype=float)
        return J.T @ np.linalg.inv(JJt)

    def _scale_and_integrate(self, q: np.ndarray, dq: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        dq_lim = self.cfg.dq_max if self.cfg.dq_max is not None else self.model.DQ_MAX
        max_ratio = float(np.max(np.abs(dq) / dq_lim))
        if max_ratio > 1.0:
            dq = dq / max_ratio
        q_next = np.clip(q + self.cfg.dt * dq, self.model.q_min, self.model.q_max)
        return q_next, dq

    def step(
        self, q: np.ndarray, T_d: np.ndarray, nu_d: np.ndarray
    ) -> DLSStepResult:
        t0 = time.perf_counter()
        T = self.model.fk(q)
        e = body_pose_error(T, T_d)
        nu_star = nu_d + self.cfg.kp * e

        J_b = self.model.body_jacobian(q)
        w = self.model.manipulability(q)
        J_pinv = self._damped_pinv(J_b, w)
        dq = J_pinv @ nu_star
        q_next, dq = self._scale_and_integrate(q, dq)
        ddq = (dq - self._prev_dq) / self.cfg.dt
        self._prev_dq = dq.copy()
        dt_ms = (time.perf_counter() - t0) * 1e3
        return DLSStepResult(q_next=q_next, dq=dq, ddq=ddq, solve_time_ms=dt_ms)


class M2Solver(M1Solver):
    """DLS IK with null-space Yoshikawa manipulability ascent (Section 5.3)."""

    def step(
        self, q: np.ndarray, T_d: np.ndarray, nu_d: np.ndarray
    ) -> DLSStepResult:
        t0 = time.perf_counter()
        T = self.model.fk(q)
        e = body_pose_error(T, T_d)
        nu_star = nu_d + self.cfg.kp * e

        J_b = self.model.body_jacobian(q)
        w = self.model.manipulability(q)
        J_pinv = self._damped_pinv(J_b, w)
        N_lam = np.eye(7, dtype=float) - J_pinv @ J_b
        grad_w = self.model.manipulability_gradient(q)

        dq = J_pinv @ nu_star + N_lam @ (self.cfg.k0 * grad_w)
        q_next, dq = self._scale_and_integrate(q, dq)
        ddq = (dq - self._prev_dq) / self.cfg.dt
        self._prev_dq = dq.copy()
        dt_ms = (time.perf_counter() - t0) * 1e3
        return DLSStepResult(q_next=q_next, dq=dq, ddq=ddq, solve_time_ms=dt_ms)


@dataclass
class M3Config:
    """Configuration for M3 / M3-R0 reaction-aware QP whole-body IK (Section 6.4)."""

    dt: float = 0.01
    W_T: np.ndarray = field(default_factory=lambda: 1e4 * np.eye(6, dtype=float))
    w_R: float = 1.0  # set to 0.0 for M3-R0
    F_ref: float = 10.0
    M_ref: float = 10.0
    w_D: float = 1e-3
    K_d: float = 2.0
    K_q: float = 0.0
    w_M: float = 1e-1
    rho_c: float = 1e4
    rho_tau: float = 1e4
    xi: float = 0.1
    d_i: float = 0.10
    d_s: float = 0.02
    kp: float = 4.0  # critically damped 2 rad/s -> omega_n^2 = 4.0
    kd: float = 4.0  # 2 * omega_n = 4.0
    ddq_max: Optional[float] = None
    dq_max: Optional[float] = None
    tau_max: Optional[float] = None
    eps_abs: float = 1e-5
    eps_rel: float = 1e-5
    max_iter: int = 2000
    polish: bool = False


@dataclass
class QPStepResult:
    """Output of one control cycle for M3 / M3-R0."""

    q_next: np.ndarray
    dq_next: np.ndarray
    ddq: np.ndarray
    tau: np.ndarray
    s_c: np.ndarray
    s_tau: np.ndarray
    slack_active: bool
    feasible: bool
    solve_time_ms: float


class M3QPSolver:
    """Strict-convex OSQP whole-body IK solver (Section 6.1-6.4)."""

    def __init__(self, model: InchwormModel, config: Optional[M3Config] = None) -> None:
        self.model = model
        self.cfg = config or M3Config()
        self._lambda_mat = np.diag(
            [1.0 / self.cfg.F_ref] * 3 + [1.0 / self.cfg.M_ref] * 3
        )
        self._osqp: Optional[osqp.OSQP] = None
        self._last_nc: int = -1
        self._last_px_nnz: int = -1
        self._last_ax_nnz: int = -1
        self._last_p_indices: Optional[np.ndarray] = None
        self._last_p_indptr: Optional[np.ndarray] = None
        self._last_c_indices: Optional[np.ndarray] = None
        self._last_c_indptr: Optional[np.ndarray] = None
        self._prev_x: Optional[np.ndarray] = None
        self._prev_y: Optional[np.ndarray] = None

    def reset(self) -> None:
        self._osqp = None
        self._last_nc = -1
        self._last_px_nnz = -1
        self._last_ax_nnz = -1
        self._last_p_indices = None
        self._last_p_indptr = None
        self._last_c_indices = None
        self._last_c_indptr = None
        self._prev_x = None
        self._prev_y = None

    def step(
        self,
        q: np.ndarray,
        dq: np.ndarray,
        T_d: np.ndarray,
        nu_d: np.ndarray,
        dnu_d: np.ndarray,
        contacts: Optional[List[ContactConstraint]] = None,
    ) -> QPStepResult:
        t0 = time.perf_counter()
        contacts = contacts or []
        n_c = len(contacts)
        n_vars = 7 + n_c + 7
        dt = self.cfg.dt

        # Kinematics and dynamics data
        T = self.model.fk(q)
        e = body_pose_error(T, T_d)
        J = self.model.body_jacobian(q)
        jdot_dq = self.model.jdot_dq(q, dq)
        M, h = self.model.mass_matrix_and_bias(q, dq)
        A_A, b = self.model.momentum_matrix_and_bias(q, dq)
        grad_w = self.model.manipulability_gradient(q) if self.cfg.w_M != 0.0 else np.zeros(7)

        a_star = dnu_d + self.cfg.kd * (nu_d - J @ dq) + self.cfg.kp * e

        # Cost: 0.5 x^T P x + c^T x
        Lam2 = self._lambda_mat @ self._lambda_mat
        P_ddq = (
            J.T @ self.cfg.W_T @ J
            + self.cfg.w_R * (A_A.T @ Lam2 @ A_A)
            + self.cfg.w_D * np.eye(7, dtype=float)
        )
        P_ddq = 0.5 * (P_ddq + P_ddq.T)

        c_ddq = (
            J.T @ self.cfg.W_T @ (jdot_dq - a_star)
            + self.cfg.w_R * (A_A.T @ Lam2 @ b)
            + self.cfg.w_D * (self.cfg.K_d * dq + self.cfg.K_q * q)
            - self.cfg.w_M * dt * grad_w
        )

        P_dense = np.zeros((n_vars, n_vars), dtype=float)
        P_dense[:7, :7] = P_ddq
        if n_c > 0:
            P_dense[7 : 7 + n_c, 7 : 7 + n_c] = self.cfg.rho_c * np.eye(n_c)
        P_dense[7 + n_c :, 7 + n_c :] = self.cfg.rho_tau * np.eye(7)

        c_vec = np.zeros(n_vars, dtype=float)
        c_vec[:7] = c_ddq

        # Constraints: l <= C x <= u
        dq_lim = self.cfg.dq_max if self.cfg.dq_max is not None else self.model.DQ_MAX
        tau_lim = self.cfg.tau_max if self.cfg.tau_max is not None else self.model.TAU_MAX

        rows: List[np.ndarray] = []
        l_list: List[np.ndarray] = []
        u_list: List[np.ndarray] = []

        # 1. Combined joint position + velocity (+ optional acceleration) box bounds on ddq
        if self.cfg.ddq_max is not None:
            amax = float(self.cfg.ddq_max)
            dq_hi = np.minimum(dq_lim, np.sqrt(2.0 * amax * np.maximum(0.0, self.model.q_max - q)))
            dq_lo = np.maximum(-dq_lim, -np.sqrt(2.0 * amax * np.maximum(0.0, q - self.model.q_min)))
            l_vel = (dq_lo - dq) / dt
            u_vel = (dq_hi - dq) / dt
            l_box = np.maximum(-amax, l_vel)
            u_box = np.minimum(amax, u_vel)
            bad = l_box > u_box
            if np.any(bad):
                l_box[bad] = np.minimum(l_vel[bad], u_vel[bad]) - 1e-2
                u_box[bad] = np.maximum(l_vel[bad], u_vel[bad]) + 1e-2
        else:
            l_pos = (self.model.q_min - q - dt * dq) / (dt**2)
            u_pos = (self.model.q_max - q - dt * dq) / (dt**2)
            l_vel = (-dq_lim - dq) / dt
            u_vel = (dq_lim - dq) / dt
            l_box = np.maximum(l_pos, l_vel)
            u_box = np.minimum(u_pos, u_vel)
            u_box = np.maximum(u_box, l_box + 1e-9)

        C_box = np.zeros((7, n_vars), dtype=float)
        C_box[:, :7] = np.eye(7)
        rows.append(C_box)
        l_list.append(l_box)
        u_list.append(u_box)

        # 3. Torque upper: M ddq - s_tau <= tau_max - h (7 rows)
        C_tau_u = np.zeros((7, n_vars), dtype=float)
        C_tau_u[:, :7] = M
        C_tau_u[:, 7 + n_c :] = -np.eye(7)
        rows.append(C_tau_u)
        l_list.append(np.full(7, -np.inf))
        u_list.append(np.full(7, tau_lim) - h)

        # 4. Torque lower: M ddq + s_tau >= -tau_max - h (7 rows)
        C_tau_l = np.zeros((7, n_vars), dtype=float)
        C_tau_l[:, :7] = M
        C_tau_l[:, 7 + n_c :] = np.eye(7)
        rows.append(C_tau_l)
        l_list.append(np.full(7, -tau_lim) - h)
        u_list.append(np.full(7, np.inf))

        # 5. Obstacle clearance (n_c rows)
        if n_c > 0:
            C_clr = np.zeros((n_c, n_vars), dtype=float)
            l_clr = np.zeros(n_c, dtype=float)
            for idx, ct in enumerate(contacts):
                nJ = ct.normal @ ct.jacobian_p
                C_clr[idx, :7] = dt * nJ
                C_clr[idx, 7 + idx] = 1.0
                damper = -self.cfg.xi * (ct.distance - self.cfg.d_s) / (
                    self.cfg.d_i - self.cfg.d_s
                )
                l_clr[idx] = damper - float(np.dot(nJ, dq))
            rows.append(C_clr)
            l_list.append(l_clr)
            u_list.append(np.full(n_c, np.inf))

        # 6. Slack non-negativity (n_c + 7 rows)
        n_slacks = n_c + 7
        C_slk = np.zeros((n_slacks, n_vars), dtype=float)
        C_slk[:, 7:] = np.eye(n_slacks)
        rows.append(C_slk)
        l_list.append(np.zeros(n_slacks, dtype=float))
        u_list.append(np.full(n_slacks, np.inf))

        C_dense = np.vstack(rows)
        l_vec = np.concatenate(l_list)
        u_vec = np.concatenate(u_list)

        P_csc = sp.triu(sp.csc_matrix(P_dense), format="csc")
        C_csc = sp.csc_matrix(C_dense)

        can_update = (
            self._osqp is not None
            and n_c == self._last_nc
            and P_csc.nnz == self._last_px_nnz
            and C_csc.nnz == self._last_ax_nnz
            and self._last_p_indices is not None
            and self._last_p_indptr is not None
            and self._last_c_indices is not None
            and self._last_c_indptr is not None
            and np.array_equal(P_csc.indices, self._last_p_indices)
            and np.array_equal(P_csc.indptr, self._last_p_indptr)
            and np.array_equal(C_csc.indices, self._last_c_indices)
            and np.array_equal(C_csc.indptr, self._last_c_indptr)
        )

        if can_update:
            self._osqp.update(Px=P_csc.data, q=c_vec, Ax=C_csc.data, l=l_vec, u=u_vec)
            if self._prev_x is not None and self._prev_y is not None:
                self._osqp.warm_start(x=self._prev_x, y=self._prev_y)
        else:
            self._osqp = osqp.OSQP()
            self._osqp.setup(
                P=P_csc,
                q=c_vec,
                A=C_csc,
                l=l_vec,
                u=u_vec,
                eps_abs=self.cfg.eps_abs,
                eps_rel=self.cfg.eps_rel,
                max_iter=self.cfg.max_iter,
                polishing=self.cfg.polish,
                warm_starting=True,
                verbose=False,
            )
            self._last_nc = n_c
            self._last_px_nnz = P_csc.nnz
            self._last_ax_nnz = C_csc.nnz
            self._last_p_indices = P_csc.indices.copy()
            self._last_p_indptr = P_csc.indptr.copy()
            self._last_c_indices = C_csc.indices.copy()
            self._last_c_indptr = C_csc.indptr.copy()

        res = self._osqp.solve()
        if can_update and res.info.status_val not in (1, 2):
            self._osqp = osqp.OSQP()
            self._osqp.setup(
                P=P_csc,
                q=c_vec,
                A=C_csc,
                l=l_vec,
                u=u_vec,
                eps_abs=self.cfg.eps_abs,
                eps_rel=self.cfg.eps_rel,
                max_iter=max(self.cfg.max_iter, 6000),
                polishing=self.cfg.polish,
                warm_starting=True,
                verbose=False,
            )
            res = self._osqp.solve()
        dt_ms = (time.perf_counter() - t0) * 1e3

        feasible = res.info.status_val in (1, 2)  # solved or solved inaccurate
        if not feasible or res.x is None:
            return QPStepResult(
                q_next=q.copy(),
                dq_next=np.zeros(7, dtype=float),
                ddq=np.zeros(7, dtype=float),
                tau=h.copy(),
                s_c=np.zeros(n_c, dtype=float),
                s_tau=np.zeros(7, dtype=float),
                slack_active=False,
                feasible=False,
                solve_time_ms=dt_ms,
            )

        self._prev_x = res.x.copy()
        self._prev_y = res.y.copy()

        ddq = res.x[:7].copy()
        s_c = res.x[7 : 7 + n_c].copy()
        s_tau = res.x[7 + n_c :].copy()

        dq_next = np.clip(dq + dt * ddq, -dq_lim, dq_lim)
        q_next = np.clip(q + dt * dq + 0.5 * (dt**2) * ddq, self.model.q_min, self.model.q_max)
        tau = M @ ddq + h
        slack_active = bool(np.any(s_c > 1e-6) or np.any(s_tau > 1e-6))

        return QPStepResult(
            q_next=q_next,
            dq_next=dq_next,
            ddq=ddq,
            tau=tau,
            s_c=s_c,
            s_tau=s_tau,
            slack_active=slack_active,
            feasible=True,
            solve_time_ms=dt_ms,
        )
