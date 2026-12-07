"""Verification suite for inchworm_kinematics against docs/math-spec.md Section 9."""
from __future__ import annotations

import os
import sys

import numpy as np
import pytest

from inchworm_kinematics import InchwormModel, adjoint, analytical_ik

# Import hand-written reference RNEA from scripts/verify_math_spec.py if available
_REPO_ROOT = os.path.normpath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "..")
)
_SCRIPTS_DIR = os.path.join(_REPO_ROOT, "scripts")
if os.path.isdir(_SCRIPTS_DIR) and _SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, _SCRIPTS_DIR)

import verify_math_spec as ref_math  # noqa: E402


@pytest.fixture(scope="module")
def model() -> InchwormModel:
    return InchwormModel()


def _sample_q(rng: np.random.Generator, model: InchwormModel, n: int) -> np.ndarray:
    return rng.uniform(model.q_min, model.q_max, size=(n, 7))


def test_urdf_limits_and_zero_config(model: InchwormModel) -> None:
    """Zero-config tip distance == 2.0 m (< 1e-12) and symmetric URDF limits."""
    assert np.allclose(model.dq_max, 1.133, atol=1e-12)
    assert np.allclose(model.tau_max, 368.0, atol=1e-12)
    roll_lim = np.deg2rad(170.0)
    pitch_lim = np.deg2rad(160.0)
    expected_lim = np.array(
        [roll_lim, pitch_lim, roll_lim, pitch_lim, roll_lim, pitch_lim, roll_lim]
    )
    assert np.allclose(model.q_max, expected_lim, atol=1e-10)
    assert np.allclose(model.q_min, -expected_lim, atol=1e-10)

    T0 = model.fk(np.zeros(7))
    tip_dist_err = abs(float(np.linalg.norm(T0[:3, 3])) - 2.0)
    assert tip_dist_err < 1e-12
    assert np.allclose(T0[:3, 3], [0.0, 0.0, 2.0], atol=1e-12)
    assert np.allclose(T0[:3, :3], np.diag([1.0, -1.0, -1.0]), atol=1e-12)


def test_proposition_1_base_swap_1000_configs(model: InchwormModel) -> None:
    """Prop. 1 on 1,000 random q in joint limits: max ||T(Pq) T(q) - I|| < 1e-12."""
    rng = np.random.default_rng(42)
    qs = _sample_q(rng, model, 1000)
    max_err = 0.0
    for q in qs:
        Pq, _, _, _ = model.swap_base_state(q)
        err = float(np.max(np.abs(model.fk(Pq) @ model.fk(q) - np.eye(4))))
        if err > max_err:
            max_err = err
    assert max_err < 1e-12


def test_proposition_2_jacobian_and_manipulability(model: InchwormModel) -> None:
    """Prop. 2: ||J_b(Pq) P + Ad(T_AB) J_b(q)|| < 1e-10 and |w(Pq)-w(q)|/w(q) < 1e-10."""
    rng = np.random.default_rng(123)
    qs = _sample_q(rng, model, 50)
    P = model.P_REV
    max_j_res = 0.0
    max_w_rel = 0.0
    for q in qs:
        Pq, _, _, _ = model.swap_base_state(q)
        T_AB = model.fk(q)
        J_b = model.body_jacobian(q)
        J_b_swap = model.body_jacobian(Pq)

        j_res = float(np.max(np.abs(J_b_swap @ P + adjoint(T_AB) @ J_b)))
        max_j_res = max(max_j_res, j_res)

        w = model.manipulability(q)
        w_swap = model.manipulability(Pq)
        if w > 1e-6:
            max_w_rel = max(max_w_rel, abs(w_swap - w) / w)

        # Verify spatial_jacobian == Ad_{T_AB} @ J_b
        assert np.allclose(model.spatial_jacobian(q), adjoint(T_AB) @ J_b, atol=1e-12)

    assert max_j_res < 1e-10
    assert max_w_rel < 1e-10


def test_finite_difference_jacobian_and_grad_w(model: InchwormModel) -> None:
    """Finite-difference body Jacobian check < 1e-5 and grad_w check < 1e-6."""
    rng = np.random.default_rng(7)
    q = rng.uniform(-1.2, 1.2, size=7)
    q[3] = 0.8  # avoid straight-arm singularity

    # Central-difference body Jacobian
    h_j = 1e-7
    T = model.fk(q)
    T_inv = np.linalg.inv(T)
    J_fd = np.zeros((6, 7), dtype=float)
    for i in range(7):
        e = np.zeros(7)
        e[i] = h_j
        M = T_inv @ (model.fk(q + e) - model.fk(q - e)) / (2.0 * h_j)
        J_fd[:, i] = np.r_[M[:3, 3], M[2, 1], M[0, 2], M[1, 0]]

    J_pin = model.body_jacobian(q)
    assert np.max(np.abs(J_pin - J_fd)) < 1e-5

    # Central-difference manipulability gradient
    h_w = 1e-6
    g_fd = np.zeros(7, dtype=float)
    for i in range(7):
        e = np.zeros(7)
        e[i] = h_w
        g_fd[i] = (model.manipulability(q + e) - model.manipulability(q - e)) / (2.0 * h_w)

    g_an = model.manipulability_gradient(q)
    assert np.max(np.abs(g_an - g_fd)) < 1e-6

    # Sanity check normalized_min_singular_value > 0 away from singularity
    assert model.normalized_min_singular_value(q) > 0.0


def test_proposition_3_dynamics_and_rnea(model: InchwormModel) -> None:
    """Prop. 3: Pinocchio RNEA base wrench == A_A ddq + b (< 1e-12) and == ref RNEA (< 1e-9)."""
    rng = np.random.default_rng(99)
    for _ in range(20):
        q = rng.uniform(-1.5, 1.5, size=7)
        dq = rng.uniform(-1.0, 1.0, size=7)
        ddq = rng.uniform(-2.0, 2.0, size=7)

        tau, w_base = model.rnea_torques_and_base_wrench(q, dq, ddq)
        A_A, b = model.momentum_matrix_and_bias(q, dq)

        # Decomposition w_base == A_A @ ddq + b
        assert np.max(np.abs(A_A @ ddq + b - w_base)) < 1e-12

        # Cross-check against hand-written reference RNEA in scripts/verify_math_spec.py
        w_ref = ref_math.rnea_base_wrench(q, dq, ddq)
        assert np.max(np.abs(w_base - w_ref)) < 1e-9

        A_ref = ref_math.momentum_matrix(q)
        assert np.max(np.abs(A_A - A_ref)) < 1e-9

        # Cross-check M(q) ddq + h(q, dq) == tau
        M, h = model.mass_matrix_and_bias(q, dq)
        assert np.max(np.abs(M @ ddq + h - tau)) < 1e-11

    # Check jdot_dq against finite difference of J_b(q(t))
    q = rng.uniform(-1.0, 1.0, size=7)
    dq = rng.uniform(-0.8, 0.8, size=7)
    dt = 1e-7
    dJ_dt_fd = (model.body_jacobian(q + dt * dq) - model.body_jacobian(q - dt * dq)) / (
        2.0 * dt
    )
    assert np.max(np.abs(model.jdot_dq(q, dq) - dJ_dt_fd @ dq)) < 1e-6


def test_analytical_ik_round_trip(model: InchwormModel) -> None:
    """Analytical IK round-trip: FK(IK(T_d)) == T_d (< 1e-10)."""
    rng = np.random.default_rng(2026)
    tested = 0
    for _ in range(30):
        q_rand = rng.uniform(-1.2, 1.2, size=7)
        # Ensure non-singular elbow and shoulder/wrist
        q_rand[1] = rng.uniform(0.3, 1.4)
        q_rand[3] = rng.uniform(0.3, 1.8)
        q_rand[5] = rng.uniform(0.3, 1.4)

        T_d = model.fk(q_rand)
        for branch in (1, -1):
            for swivel in (-1.2, 0.0, 1.1):
                q_ik = analytical_ik(T_d, swivel=swivel, elbow_branch=branch)
                T_rec = model.fk(q_ik)
                err = float(np.max(np.abs(T_rec - T_d)))
                assert err < 1e-10
                tested += 1
    assert tested == 30 * 2 * 3
