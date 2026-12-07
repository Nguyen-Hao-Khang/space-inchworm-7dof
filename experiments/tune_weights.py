#!/usr/bin/env python3
"""Tune M3 QP weights strictly on tuning seeds 100..119."""
from __future__ import annotations

import glob
import json
import multiprocessing as mp
import os
import time
from typing import Dict, List, Tuple

import numpy as np
import yaml

from inchworm_kinematics import InchwormModel
from inchworm_planner import (
    Anchor,
    BoxObstacle,
    CollisionChecker,
    CylinderObstacle,
    GaitConfig,
    M3Config,
    M3QPSolver,
    TrussGaitPlanner,
    interpolate_se3,
    pose_error_metrics,
)
from inchworm_planner.gait_planner import anchor_frame, _transform_obstacles

_REPO_ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
SCENARIOS_DIR = os.path.join(_REPO_ROOT, "experiments", "scenarios")
WEIGHTS_PATH = os.path.join(_REPO_ROOT, "configs", "planner_weights.yaml")


def load_scenario(path: str) -> Dict:
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def parse_anchors_and_obstacles(scen: Dict):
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


def _plan_tuning_route(fpath: str):
    scen = load_scenario(fpath)
    model = InchwormModel()
    anchors, obstacles_world = parse_anchors_and_obstacles(scen)
    planner = TrussGaitPlanner(
        model,
        GaitConfig(
            n_phi=4,
            n_samples=6,
            c0=1.0,
            alpha_L=1.0,
            alpha_w=0.5,
            alpha_q=0.1,
            alpha_c=5.0,
            d_i=0.10,
            d_s=0.02,
            shortest_hop=False,
        ),
    )
    route = planner.plan(
        anchors=anchors,
        start_base_id=scen["start_base_id"],
        start_tip_id=scen["start_tip_id"],
        goal_anchor_id=scen["goal_anchor_id"],
        q_init=np.array(scen["q_init"], dtype=float),
        obstacles_world=obstacles_world,
    )
    return fpath, route


def _eval_single_tuning(task: Tuple[str, List, Dict]) -> Tuple[bool, float, float]:
    fpath, route, cand = task
    scen = load_scenario(fpath)
    model = InchwormModel()
    checker = CollisionChecker(model)
    anchors, obstacles_world = parse_anchors_and_obstacles(scen)
    anc_map = {a.id: a for a in anchors}

    dt = 0.01
    step_dur = 4.5
    settle_steps = 80
    n_cycles = int(round(step_dur / dt)) + settle_steps

    qp = M3QPSolver(
        model,
        M3Config(
            dt=dt,
            W_T=float(cand["W_T_diag"]) * np.eye(6, dtype=float),
            w_R=float(cand["w_R"]),
            F_ref=10.0,
            M_ref=10.0,
            w_D=float(cand["w_D"]),
            K_d=float(cand["K_d"]),
            K_q=float(cand.get("K_q", 0.0)),
            w_M=float(cand["w_M"]),
            rho_c=10000.0,
            rho_tau=10000.0,
            xi=0.1,
            d_i=0.10,
            d_s=0.02,
            kp=float(cand["kp"]),
            kd=float(cand["kd"]),
            ddq_max=float(cand["ddq_max"]),
        ),
    )

    ok_all = True
    max_f = 0.0
    max_m = 0.0
    min_d = float("inf")

    for step in route:
        qp.reset()
        q_cur = step.q_start.copy()
        dq_cur = np.zeros(7, dtype=float)
        base_anc = anc_map[step.base_anchor_id]
        T_w_base = anchor_frame(base_anc.position, step.base_axis)
        obs_local = _transform_obstacles(obstacles_world, np.linalg.inv(T_w_base))

        for k in range(n_cycles):
            T_d, nu_d, dnu_d = interpolate_se3(step.T_start, step.T_goal, k * dt, step_dur)
            contacts = checker.compute_contacts(q_cur, obs_local, influence_distance=0.10)
            res = qp.step(q_cur, dq_cur, T_d, nu_d, dnu_d, contacts)
            if not res.feasible:
                ok_all = False
            _, w_base = model.rnea_torques_and_base_wrench(q_cur, dq_cur, res.ddq)
            max_f = max(max_f, float(np.linalg.norm(w_base[:3])))
            max_m = max(max_m, float(np.linalg.norm(w_base[3:])))
            d_val = checker.min_distance(res.q_next, obs_local)
            if np.isfinite(d_val):
                min_d = min(min_d, float(d_val))
            q_cur, dq_cur = res.q_next, res.dq_next

        pos_e, rot_e = pose_error_metrics(model.fk(q_cur), step.T_goal)
        if pos_e > 1e-3 or np.rad2deg(rot_e) > 0.5:
            ok_all = False

    if min_d <= 0.0:
        ok_all = False
    return ok_all, max_f, max_m


def _build_candidates() -> List[Dict]:
    return [
        {"ddq_max": 6.0, "W_T_diag": 10000.0, "w_R": 2.0, "w_D": 1.5, "K_d": 4.0, "K_q": 0.5, "w_M": 0.1, "kp": 64.0, "kd": 16.0},
        {"ddq_max": 6.0, "W_T_diag": 10000.0, "w_R": 4.0, "w_D": 2.0, "K_d": 4.0, "K_q": 0.8, "w_M": 0.1, "kp": 64.0, "kd": 16.0},
        {"ddq_max": 6.0, "W_T_diag": 10000.0, "w_R": 6.0, "w_D": 2.5, "K_d": 5.0, "K_q": 1.0, "w_M": 0.1, "kp": 64.0, "kd": 16.0},
        {"ddq_max": 5.0, "W_T_diag": 10000.0, "w_R": 3.0, "w_D": 1.5, "K_d": 4.0, "K_q": 0.8, "w_M": 0.1, "kp": 64.0, "kd": 16.0},
    ]


def tune(workers: int = 8) -> Dict:
    tuning_files = sorted(glob.glob(os.path.join(SCENARIOS_DIR, "tuning_seed_*.json")))
    assert len(tuning_files) == 20, f"Expected 20 tuning scenarios, found {len(tuning_files)}"

    print(f"[Tune] Pre-planning {len(tuning_files)} tuning routes (seeds 100..119)...")
    with mp.Pool(processes=workers) as pool:
        route_cache = dict(pool.map(_plan_tuning_route, tuning_files))

    # Reference M3-R0 baseline on tuning seeds with matching null-space stabilization
    r0_ref = {
        "ddq_max": 6.0,
        "W_T_diag": 10000.0,
        "w_R": 0.0,
        "w_D": 1.5,
        "K_d": 4.0,
        "K_q": 0.5,
        "w_M": 0.1,
        "kp": 64.0,
        "kd": 16.0,
    }
    with mp.Pool(processes=workers) as pool:
        r0_res = pool.map(_eval_single_tuning, [(f, route_cache[f], r0_ref) for f in tuning_files])
    r0_ok = sum(1 for ok, _, _ in r0_res if ok)
    r0_med_f = float(np.median([f for _, f, _ in r0_res]))
    r0_med_m = float(np.median([m for _, _, m in r0_res]))
    print(f"[Tune] Ref M3-R0 (w_R=0): ok={r0_ok}/20, med_F={r0_med_f:.2f} N, med_M={r0_med_m:.2f} Nm")

    candidates = _build_candidates()
    best_cfg = None
    best_key = (0, float("-inf"))  # maximize (ok_count, -(med_F + 2*med_M))

    print(f"[Tune] Evaluating {len(candidates)} candidates across 20 tuning scenarios...")
    with mp.Pool(processes=workers) as pool:
        for idx, cand in enumerate(candidates, start=1):
            t0 = time.perf_counter()
            res_list = pool.map(
                _eval_single_tuning, [(f, route_cache[f], cand) for f in tuning_files]
            )
            ok_cnt = sum(1 for ok, _, _ in res_list if ok)
            med_f = float(np.median([f for _, f, _ in res_list]))
            med_m = float(np.median([m for _, _, m in res_list]))
            elapsed = time.perf_counter() - t0
            print(
                f"[{idx:02d}/{len(candidates)}] ddq={cand['ddq_max']} W_T={cand['W_T_diag']:.0f} "
                f"w_R={cand['w_R']:.1f} kp={cand['kp']:.0f}/{cand['kd']:.0f} -> "
                f"ok={ok_cnt}/20 med_F={med_f:.2f}N med_M={med_m:.2f}Nm ({elapsed:.1f}s)"
            )
            key = (ok_cnt, -(med_f + 2.0 * med_m))
            if best_cfg is None or key > best_key:
                best_key = key
                best_cfg = (cand, ok_cnt, med_f, med_m)

    assert best_cfg is not None
    winner, w_ok, w_f, w_m = best_cfg
    print(
        f"[Tune] Selected winner: {winner} | ok={w_ok}/20 med_F={w_f:.2f}N med_M={w_m:.2f}Nm"
    )

    with open(WEIGHTS_PATH, "r", encoding="utf-8") as f:
        existing = yaml.safe_load(f) or {}

    frozen = {
        "tuned_on_seeds": "100-119",
        "dt": 0.01,
        "qp": {
            "W_T_diag": float(winner["W_T_diag"]),
            "w_R": float(winner["w_R"]),
            "F_ref": 10.0,
            "M_ref": 10.0,
            "w_D": float(winner["w_D"]),
            "K_d": float(winner["K_d"]),
            "K_q": float(winner["K_q"]),
            "w_M": float(winner["w_M"]),
            "rho_c": 10000.0,
            "rho_tau": 10000.0,
            "xi": 0.1,
            "d_i": 0.10,
            "d_s": 0.02,
            "kp": float(winner["kp"]),
            "kd": float(winner["kd"]),
            "ddq_max": float(winner["ddq_max"]),
        },
        "dls": existing.get(
            "dls",
            {"kp": 20.0, "lambda_max": 0.05, "w0": 0.01, "k0": 1.0},
        ),
        "gait": existing.get(
            "gait",
            {
                "n_phi": 12,
                "n_samples": 20,
                "c0": 1.0,
                "alpha_L": 1.0,
                "alpha_w": 0.5,
                "alpha_q": 0.1,
                "alpha_c": 5.0,
                "d_i": 0.10,
                "d_s": 0.02,
            },
        ),
    }

    os.makedirs(os.path.dirname(WEIGHTS_PATH), exist_ok=True)
    with open(WEIGHTS_PATH, "w", encoding="utf-8") as f:
        yaml.safe_dump(frozen, f, sort_keys=False)
    print(f"Saved frozen weights to {WEIGHTS_PATH}")
    return frozen


if __name__ == "__main__":
    tune()
