#!/usr/bin/env python3
"""Automated benchmark runner for E1, E2 (300 runs), and E3 (10 Gazebo runs)."""
from __future__ import annotations

import argparse
import csv
import glob
import json
import multiprocessing as mp
import os
import sys
from typing import Dict, List, Tuple

import numpy as np
import yaml

from inchworm_kinematics import InchwormModel, adjoint
from inchworm_planner import (
    Anchor,
    BoxObstacle,
    CollisionChecker,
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
from inchworm_planner.gait_planner import anchor_frame, _transform_obstacles

_REPO_ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
SCENARIOS_DIR = os.path.join(_REPO_ROOT, "experiments", "scenarios")
RESULTS_DIR = os.path.join(_REPO_ROOT, "experiments", "results")
JSONL_DIR = os.path.join(RESULTS_DIR, "jsonl")
WEIGHTS_PATH = os.path.join(_REPO_ROOT, "configs", "planner_weights.yaml")


def _load_weights() -> Dict:
    with open(WEIGHTS_PATH, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def _parse_scenario(scen: Dict):
    anchors = [
        Anchor(
            id=a["id"],
            position=np.array(a["position"], dtype=float),
            approach_axes=tuple(np.array(ax, dtype=float) for ax in a["approach_axes"]),
        )
        for a in scen["anchors"]
    ]
    obstacles = []
    for o in scen["obstacles"]:
        if o["type"] == "cylinder":
            obstacles.append(
                CylinderObstacle(
                    p1=np.array(o["p1"], dtype=float),
                    p2=np.array(o["p2"], dtype=float),
                    radius=float(o["radius"]),
                )
            )
        elif o["type"] == "box":
            obstacles.append(
                BoxObstacle(
                    center=np.array(o["center"], dtype=float),
                    half_extents=np.array(o["half_extents"], dtype=float),
                )
            )
    return anchors, obstacles


def run_e1(n_samples: int = 10000) -> Dict:
    """E1: Base-swapping accuracy & continuity on 10^4 random configurations."""
    model = InchwormModel()
    rng = np.random.default_rng(2026)
    qs = rng.uniform(model.q_min, model.q_max, size=(n_samples, 7))
    P = model.P_REV

    max_pose_err = 0.0
    max_tip_pos_err = 0.0
    max_jac_res = 0.0
    max_w_rel = 0.0

    for q in qs:
        Pq, _, _, _ = model.swap_base_state(q)
        T_AB = model.fk(q)
        T_BA = model.fk(Pq)
        prod = T_BA @ T_AB
        max_pose_err = max(max_pose_err, float(np.max(np.abs(prod - np.eye(4)))))
        max_tip_pos_err = max(max_tip_pos_err, float(np.linalg.norm(prod[:3, 3])))

        J_b = model.body_jacobian(q)
        J_b_swap = model.body_jacobian(Pq)
        max_jac_res = max(max_jac_res, float(np.max(np.abs(J_b_swap @ P + adjoint(T_AB) @ J_b))))

        w = model.manipulability(q)
        w_swap = model.manipulability(Pq)
        if w > 1e-6:
            max_w_rel = max(max_w_rel, abs(w_swap - w) / w)

    out = {
        "n_samples": n_samples,
        "max_T_prod_err": max_pose_err,
        "max_tip_pos_err_m": max_tip_pos_err,
        "max_jacobian_res": max_jac_res,
        "max_w_rel_err": max_w_rel,
        "pass": bool(max_tip_pos_err < 1e-6 and max_jac_res < 1e-5),
    }
    os.makedirs(RESULTS_DIR, exist_ok=True)
    with open(os.path.join(RESULTS_DIR, "e1_kinematics.json"), "w", encoding="utf-8") as f:
        json.dump(out, f, indent=2)
    print(f"[E1] {out}")
    return out


def _run_single_e2(task: Tuple[str, str, Dict, List]) -> List:
    fpath, method, weights, preplanned_route = task
    with open(fpath, "r", encoding="utf-8") as f:
        scen = json.load(f)

    model = InchwormModel()
    checker = CollisionChecker(model)
    anchors, obstacles_world = _parse_scenario(scen)
    anc_map = {a.id: a for a in anchors}

    route = preplanned_route

    dt = float(weights["dt"])
    dls_cfg = weights["dls"]
    qp_cfg = weights["qp"]

    if method == "M1":
        solver = M1Solver(
            model,
            DLSConfig(
                dt=dt,
                kp=float(dls_cfg["kp"]),
                lambda_max=float(dls_cfg["lambda_max"]),
                w0=float(dls_cfg["w0"]),
            ),
        )
    elif method == "M2":
        solver = M2Solver(
            model,
            DLSConfig(
                dt=dt,
                kp=float(dls_cfg["kp"]),
                lambda_max=float(dls_cfg["lambda_max"]),
                w0=float(dls_cfg["w0"]),
                k0=float(dls_cfg["k0"]),
            ),
        )
    else:
        w_R = 0.0 if method == "M3-R0" else float(qp_cfg["w_R"])
        solver = M3QPSolver(
            model,
            M3Config(
                dt=dt,
                W_T=float(qp_cfg["W_T_diag"]) * np.eye(6, dtype=float),
                w_R=w_R,
                F_ref=float(qp_cfg["F_ref"]),
                M_ref=float(qp_cfg["M_ref"]),
                w_D=float(qp_cfg["w_D"]),
                K_d=float(qp_cfg["K_d"]),
                K_q=float(qp_cfg.get("K_q", 0.0)),
                w_M=float(qp_cfg["w_M"]),
                rho_c=float(qp_cfg["rho_c"]),
                rho_tau=float(qp_cfg["rho_tau"]),
                xi=float(qp_cfg["xi"]),
                d_i=float(qp_cfg["d_i"]),
                d_s=float(qp_cfg["d_s"]),
                kp=float(qp_cfg["kp"]),
                kd=float(qp_cfg["kd"]),
                ddq_max=(
                    float(qp_cfg["ddq_max"])
                    if qp_cfg.get("ddq_max") is not None
                    else None
                ),
            ),
        )

    step_dur = 4.5
    settle_steps = 80
    n_cycles = int(round(step_dur / dt)) + settle_steps

    os.makedirs(JSONL_DIR, exist_ok=True)
    jsonl_path = os.path.join(JSONL_DIR, f"{scen['scenario_id']}__{method}.jsonl")

    all_feasible = True
    docking_ok = True
    max_pos_err_mm = 0.0
    max_rot_err_deg = 0.0
    peak_f = 0.0
    peak_m = 0.0
    min_w = float("inf")
    min_sig = float("inf")
    min_d_mm = float("inf")
    imp_f = 0.0
    imp_m = 0.0
    max_tau_util = 0.0
    solve_times: List[float] = []
    slack_count = 0
    total_cycles = 0
    max_swap_disc = 0.0
    active_base = "A"

    with open(jsonl_path, "w", encoding="utf-8") as jf:
        for s_idx, step in enumerate(route):
            solver.reset()
            q_cur = step.q_start.copy()
            dq_cur = np.zeros(7, dtype=float)

            base_anc = anc_map[step.base_anchor_id]
            T_w_base = anchor_frame(base_anc.position, step.base_axis)
            obs_local = _transform_obstacles(obstacles_world, np.linalg.inv(T_w_base))

            for k in range(n_cycles):
                t_local = k * dt
                T_d, nu_d, dnu_d = interpolate_se3(step.T_start, step.T_goal, t_local, step_dur)
                if method in ("M1", "M2"):
                    res = solver.step(q_cur, T_d, nu_d)
                    q_next, dq_next, ddq = res.q_next, res.dq, res.ddq
                    tau, w_base = model.rnea_torques_and_base_wrench(q_cur, dq_next, ddq)
                    slack_act = False
                    feasible = True
                else:
                    contacts = checker.compute_contacts(
                        q_cur, obs_local, influence_distance=float(qp_cfg["d_i"])
                    )
                    res = solver.step(q_cur, dq_cur, T_d, nu_d, dnu_d, contacts)
                    q_next, dq_next, ddq = res.q_next, res.dq_next, res.ddq
                    tau = res.tau
                    _, w_base = model.rnea_torques_and_base_wrench(q_cur, dq_cur, ddq)
                    slack_act = res.slack_active
                    feasible = res.feasible

                if not feasible:
                    all_feasible = False

                f_norm = float(np.linalg.norm(w_base[:3]))
                m_norm = float(np.linalg.norm(w_base[3:]))
                peak_f = max(peak_f, f_norm)
                peak_m = max(peak_m, m_norm)
                imp_f += f_norm * dt
                imp_m += m_norm * dt

                tau_util = float(np.max(np.abs(tau)) / model.TAU_MAX)
                max_tau_util = max(max_tau_util, tau_util)

                w_val = model.manipulability(q_next)
                sig_val = model.normalized_min_singular_value(q_next)
                min_w = min(min_w, w_val)
                min_sig = min(min_sig, sig_val)

                d_val_m = checker.min_distance(q_next, obs_local)
                d_val_mm = d_val_m * 1e3 if np.isfinite(d_val_m) else 9999.0
                min_d_mm = min(min_d_mm, d_val_mm)

                p_err_m, r_err_rad = pose_error_metrics(model.fk(q_next), T_d)
                solve_times.append(res.solve_time_ms)
                if slack_act:
                    slack_count += 1
                total_cycles += 1

                # Log decimated (every 5th cycle + final) to keep JSONL compact (~120 MB total)
                if k % 5 == 0 or k == n_cycles - 1:
                    jf.write(
                        json.dumps(
                            {
                                "s": s_idx,
                                "t": round(t_local, 3),
                                "base": active_base,
                                "f": round(f_norm, 4),
                                "m": round(m_norm, 4),
                                "w": round(w_val, 5),
                                "sig": round(sig_val, 5),
                                "d_mm": round(d_val_mm, 2),
                                "tau_u": round(tau_util, 4),
                                "ms": round(res.solve_time_ms, 3),
                                "slk": slack_act,
                            }
                        )
                        + "\n"
                    )

                q_cur = q_next
                dq_cur = dq_next

            # End-of-step docking accuracy check
            end_pos_m, end_rot_rad = pose_error_metrics(model.fk(q_cur), step.T_goal)
            end_pos_mm = end_pos_m * 1e3
            end_rot_deg = float(np.rad2deg(end_rot_rad))
            max_pos_err_mm = max(max_pos_err_mm, end_pos_mm)
            max_rot_err_deg = max(max_rot_err_deg, end_rot_deg)
            if end_pos_mm > 1.0 or end_rot_deg > 0.5:
                docking_ok = False

            # Swap continuity check (Proposition 1)
            Pq, _, _, _ = model.swap_base_state(q_cur)
            swap_disc = float(np.linalg.norm((model.fk(Pq) @ model.fk(q_cur))[:3, 3]))
            max_swap_disc = max(max_swap_disc, swap_disc)
            active_base = "B" if active_base == "A" else "A"

    collision_free = min_d_mm > 0.0
    success = bool(all_feasible and docking_ok and collision_free)

    return [
        scen["scenario_id"],
        scen["seed"],
        scen["scenario_class"],
        method,
        int(success),
        len(route),
        round(len(route) * n_cycles * dt, 3),
        round(max_pos_err_mm, 4),
        round(max_rot_err_deg, 4),
        round(peak_f, 4),
        round(peak_m, 4),
        round(min_w, 6),
        round(min_sig, 6),
        round(min_d_mm, 3),
        round(imp_f, 4),
        round(imp_m, 4),
        round(max_tau_util, 4),
        round(float(np.mean(solve_times)), 4),
        round(float(np.median(solve_times)), 4),
        round(float(np.percentile(solve_times, 99)), 4),
        round(float(slack_count / max(1, total_cycles)) * 100.0, 3),
        f"{max_swap_disc:.3e}",
    ]


def _plan_route(plan_task: Tuple[str, bool, Dict]):
    fpath, shortest_hop, weights = plan_task
    with open(fpath, "r", encoding="utf-8") as f:
        scen = json.load(f)
    model = InchwormModel()
    anchors, obstacles_world = _parse_scenario(scen)
    q_init = np.array(scen["q_init"], dtype=float)
    g_cfg = weights["gait"]
    planner = TrussGaitPlanner(
        model,
        GaitConfig(
            n_phi=4,
            n_samples=6,
            c0=float(g_cfg["c0"]),
            alpha_L=float(g_cfg["alpha_L"]),
            alpha_w=float(g_cfg["alpha_w"]),
            alpha_q=float(g_cfg["alpha_q"]),
            alpha_c=float(g_cfg["alpha_c"]),
            d_i=float(g_cfg["d_i"]),
            d_s=float(g_cfg["d_s"]),
            shortest_hop=shortest_hop,
        ),
    )
    route = planner.plan(
        anchors=anchors,
        start_base_id=scen["start_base_id"],
        start_tip_id=scen["start_tip_id"],
        goal_anchor_id=scen["goal_anchor_id"],
        q_init=q_init,
        obstacles_world=obstacles_world,
    )
    return (fpath, shortest_hop), route


def run_e2(workers: int = 8) -> None:
    """E2: Run all 5 methods across all 60 benchmark scenarios (300 runs)."""
    weights = _load_weights()
    bench_files = sorted(
        glob.glob(os.path.join(SCENARIOS_DIR, "planar_seed_*.json"))
        + glob.glob(os.path.join(SCENARIOS_DIR, "transition_90_seed_*.json"))
        + glob.glob(os.path.join(SCENARIOS_DIR, "cluttered_seed_*.json"))
    )
    assert len(bench_files) == 60, f"Expected 60 benchmark scenarios, found {len(bench_files)}"

    plan_tasks = [(f, sh, weights) for f in bench_files for sh in (False, True)]
    print(f"[E2] Pre-planning {len(plan_tasks)} routes across {workers} workers...")
    with mp.Pool(processes=workers) as pool:
        route_results = pool.map(_plan_route, plan_tasks)
    route_cache = dict(route_results)

    methods = ["M1", "M2", "M3", "M3-R0", "M3-SH"]
    tasks = [
        (f, m, weights, route_cache[(f, m in ("M1", "M2", "M3-SH"))])
        for f in bench_files
        for m in methods
    ]
    print(f"[E2] Running {len(tasks)} benchmark tasks across {workers} workers...")

    with mp.Pool(processes=workers) as pool:
        rows = pool.map(_run_single_e2, tasks)

    os.makedirs(RESULTS_DIR, exist_ok=True)
    out_csv = os.path.join(RESULTS_DIR, "e2_summary.csv")
    header = [
        "scenario_id",
        "seed",
        "scenario_class",
        "method",
        "success",
        "n_steps",
        "traversal_time_s",
        "max_pos_err_mm",
        "max_rot_err_deg",
        "peak_f_base_N",
        "peak_m_base_Nm",
        "min_w",
        "min_sigma_min",
        "min_d_min_mm",
        "impulse_f_Ns",
        "impulse_m_Nms",
        "max_torque_util",
        "mean_solve_ms",
        "median_solve_ms",
        "p99_solve_ms",
        "slack_activation_rate",
        "swap_pos_disc_m",
    ]
    with open(out_csv, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(header)
        writer.writerows(rows)
    print(f"[E2] Saved {len(rows)} rows to {out_csv}")


def run_e3() -> None:
    """E3: Stratified 10-scenario Gazebo Harmonic physics validation."""
    from validate_dynamics import run_gazebo_validation_suite

    rows = run_gazebo_validation_suite()
    print(f"[E3] Completed {len(rows)} distinct Gazebo validation scenarios.")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--only", choices=["e1", "e2", "e3", "all"], default="all")
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()

    if args.only in ("e1", "all"):
        run_e1()
    if args.only in ("e2", "all"):
        run_e2(workers=args.workers)
    if args.only in ("e3", "all"):
        run_e3()


if __name__ == "__main__":
    main()
