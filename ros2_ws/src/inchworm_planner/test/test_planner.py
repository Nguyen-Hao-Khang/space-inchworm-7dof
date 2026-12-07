"""Verification suite for inchworm_planner (Work Items 2.3 and 2.4)."""
from __future__ import annotations

import numpy as np
import pytest

from inchworm_kinematics import InchwormModel
from inchworm_planner import (
    Anchor,
    CylinderObstacle,
    DLSConfig,
    GaitConfig,
    M1Solver,
    M2Solver,
    M3Config,
    M3QPSolver,
    TrussGaitPlanner,
    interpolate_se3,
    pose_error_metrics,
)


@pytest.fixture(scope="module")
def model() -> InchwormModel:
    return InchwormModel()


def _nominal_step_poses(model: InchwormModel):
    q0 = np.array([0.1, 0.5, -0.2, 0.9, 0.2, 0.4, -0.1], dtype=float)
    q_goal = np.array([-0.2, 0.7, 0.1, 1.1, -0.1, 0.3, 0.2], dtype=float)
    T_start = model.fk(q0)
    T_goal = model.fk(q_goal)
    return q0, T_start, T_goal


def test_m1_m2_m3_nominal_step_convergence(model: InchwormModel) -> None:
    """M1, M2, and M3 converge within <= 1.0 mm and <= 0.5 deg on nominal 1-step target."""
    q0, T_start, T_goal = _nominal_step_poses(model)
    dt = 0.01
    duration = 2.5
    settle_steps = 80
    n_steps = int(round(duration / dt)) + settle_steps

    # M1 (DLS)
    m1 = M1Solver(model, DLSConfig(dt=dt, kp=10.0))
    q_m1 = q0.copy()
    for k in range(n_steps):
        T_d, nu_d, _ = interpolate_se3(T_start, T_goal, k * dt, duration)
        q_m1 = m1.step(q_m1, T_d, nu_d).q_next
    pos_err_1, rot_err_1 = pose_error_metrics(model.fk(q_m1), T_goal)
    assert pos_err_1 <= 1e-3
    assert np.rad2deg(rot_err_1) <= 0.5

    # M2 (Null-space manipulability ascent)
    m2 = M2Solver(model, DLSConfig(dt=dt, kp=10.0, k0=1.0))
    q_m2 = q0.copy()
    for k in range(n_steps):
        T_d, nu_d, _ = interpolate_se3(T_start, T_goal, k * dt, duration)
        q_m2 = m2.step(q_m2, T_d, nu_d).q_next
    pos_err_2, rot_err_2 = pose_error_metrics(model.fk(q_m2), T_goal)
    assert pos_err_2 <= 1e-3
    assert np.rad2deg(rot_err_2) <= 0.5

    # M3 (Reaction-aware QP) + solve time benchmark
    m3 = M3QPSolver(model, M3Config(dt=dt, kp=25.0, kd=10.0))
    q_m3 = q0.copy()
    dq_m3 = np.zeros(7, dtype=float)
    solve_times = []
    for k in range(n_steps):
        T_d, nu_d, dnu_d = interpolate_se3(T_start, T_goal, k * dt, duration)
        res = m3.step(q_m3, dq_m3, T_d, nu_d, dnu_d)
        assert res.feasible
        assert np.all(np.abs(res.tau) <= model.TAU_MAX + 1e-4)
        assert np.all(np.abs(res.dq_next) <= model.DQ_MAX + 1e-6)
        q_m3 = res.q_next
        dq_m3 = res.dq_next
        solve_times.append(res.solve_time_ms)

    pos_err_3, rot_err_3 = pose_error_metrics(model.fk(q_m3), T_goal)
    assert pos_err_3 <= 1e-3
    assert np.rad2deg(rot_err_3) <= 0.5

    mean_ms = float(np.mean(solve_times))
    median_ms = float(np.median(solve_times))
    p99_ms = float(np.percentile(solve_times, 99))
    print(
        f"\n[QP Solve Time] mean={mean_ms:.3f} ms, "
        f"median={median_ms:.3f} ms, p99={p99_ms:.3f} ms"
    )
    assert mean_ms < 10.0


def test_proposition_4_qp_limit_case(model: InchwormModel) -> None:
    """Prop. 4 (Eq. 12): unconstrained high-W_T, w_M=0, w_D->0 matches ddq = u_p + mu* n."""
    q = np.array([0.2, 0.7, -0.2, 1.1, 0.1, 0.6, -0.1], dtype=float)
    dq = np.zeros(7, dtype=float)

    T_cur = model.fk(q)
    T_d = T_cur.copy()
    T_d[:3, 3] += np.array([0.0005, -0.0002, 0.0002])
    nu_d = np.zeros(6, dtype=float)
    dnu_d = np.zeros(6, dtype=float)

    cfg = M3Config(
        dt=0.01,
        W_T=1e7 * np.eye(6, dtype=float),
        w_R=1.0,
        w_D=1e-8,
        w_M=0.0,
        kp=4.0,
        kd=4.0,
        dq_max=100.0,
        tau_max=1e6,
        eps_abs=1e-10,
        eps_rel=1e-10,
        max_iter=20000,
        polish=True,
    )
    solver = M3QPSolver(model, cfg)
    res = solver.step(q, dq, T_d, nu_d, dnu_d)
    assert res.feasible

    # Closed-form Proposition 4 solution
    from inchworm_planner.trajectory import body_pose_error

    e = body_pose_error(T_cur, T_d)
    J = model.body_jacobian(q)
    jdot_dq = model.jdot_dq(q, dq)
    a_star = dnu_d + cfg.kd * (nu_d - J @ dq) + cfg.kp * e
    u_p = np.linalg.pinv(J) @ (a_star - jdot_dq)

    n = np.linalg.svd(J)[2][-1]
    A_A, b = model.momentum_matrix_and_bias(q, dq)
    Lam = np.diag([1.0 / cfg.F_ref] * 3 + [1.0 / cfg.M_ref] * 3)
    s = Lam @ (A_A @ n)
    r = Lam @ (A_A @ u_p + b)
    mu_star = -float(np.dot(s, r) / np.dot(s, s))
    ddq_closed = u_p + mu_star * n

    err = float(np.max(np.abs(res.ddq - ddq_closed)))
    assert err < 1e-4


def test_m3_r0_variant_config(model: InchwormModel) -> None:
    """Verify M3-R0 (w_R=0) runs cleanly and produces higher reaction than M3 (w_R>0)."""
    q = np.array([0.1, 0.5, -0.2, 0.9, 0.2, 0.4, -0.1], dtype=float)
    dq = np.zeros(7, dtype=float)
    T_cur = model.fk(q)
    T_d = T_cur.copy()
    T_d[:3, 3] += np.array([0.01, 0.0, 0.0])

    s_m3 = M3QPSolver(model, M3Config(w_R=10.0))
    s_r0 = M3QPSolver(model, M3Config(w_R=0.0))

    res_m3 = s_m3.step(q, dq, T_d, np.zeros(6), np.zeros(6))
    res_r0 = s_r0.step(q, dq, T_d, np.zeros(6), np.zeros(6))
    assert res_m3.feasible and res_r0.feasible

    _, w_m3 = model.rnea_torques_and_base_wrench(q, dq, res_m3.ddq)
    _, w_r0 = model.rnea_torques_and_base_wrench(q, dq, res_r0.ddq)
    assert np.linalg.norm(w_m3) <= np.linalg.norm(w_r0) + 1e-6


def test_gait_planner_90deg_plane_transition(model: InchwormModel) -> None:
    """Verify 3D truss gait planner finds collision-free route across a 90-deg corner."""
    # L-shaped 3D truss: horizontal face (z=0, normal +z) meeting vertical face (x=2.0, normal -x)
    anchors = [
        Anchor("A0", np.array([0.0, 0.0, 0.0]), (np.array([0.0, 0.0, 1.0]),)),
        Anchor("A1", np.array([0.8, 0.5, 0.0]), (np.array([0.0, 0.0, 1.0]),)),
        Anchor("A2", np.array([1.6, 0.0, 0.0]), (np.array([0.0, 0.0, 1.0]),)),
        Anchor("B1", np.array([2.0, 0.5, 0.9]), (np.array([-1.0, 0.0, 0.0]),)),
        Anchor("B2", np.array([2.0, 0.0, 2.0]), (np.array([-1.0, 0.0, 0.0]),)),
    ]
    # Strut obstacle away from the nominal anchor sockets
    obstacles = [
        CylinderObstacle(
            p1=np.array([1.2, -0.5, 0.0]),
            p2=np.array([1.2, -0.5, 1.2]),
            radius=0.02,
        )
    ]

    # Initial state: base at A1, free tip at A0
    from inchworm_kinematics import analytical_ik
    from inchworm_planner.gait_planner import anchor_frame, relative_pose

    T_w_base = anchor_frame(anchors[1].position, anchors[1].approach_axes[0])
    T_w_tip = anchor_frame(anchors[0].position, anchors[0].approach_axes[0])
    q_init = analytical_ik(relative_pose(T_w_base, T_w_tip), swivel=0.0, elbow_branch=1)

    # M3 gait planner
    planner_m3 = TrussGaitPlanner(model, GaitConfig(n_phi=6, n_samples=12, shortest_hop=False))
    route_m3 = planner_m3.plan(
        anchors=anchors,
        start_base_id="A1",
        start_tip_id="A0",
        goal_anchor_id="B2",
        q_init=q_init,
        obstacles_world=obstacles,
    )
    assert len(route_m3) >= 2
    assert route_m3[-1].to_anchor_id == "B2"
    assert all(step.d_min > 0.02 for step in route_m3)

    # M3-SH (shortest-hop baseline)
    planner_sh = TrussGaitPlanner(model, GaitConfig(n_phi=6, n_samples=12, shortest_hop=True))
    route_sh = planner_sh.plan(
        anchors=anchors,
        start_base_id="A1",
        start_tip_id="A0",
        goal_anchor_id="B2",
        q_init=q_init,
        obstacles_world=obstacles,
    )
    assert len(route_sh) >= 2
    assert route_sh[-1].to_anchor_id == "B2"
