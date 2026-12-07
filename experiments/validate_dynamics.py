#!/usr/bin/env python3
"""Cross-validate Gazebo Harmonic 6-axis FT sensor wrench against Pinocchio RNEA (Work Item 3.4)."""
from __future__ import annotations

import csv
import json
import os
import signal
import subprocess
import sys
from typing import Dict, List, Optional, Tuple

import numpy as np

_REPO_ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
_SCENARIOS_DIR = os.path.join(_REPO_ROOT, "experiments", "scenarios")
_RESULTS_DIR = os.path.join(_REPO_ROOT, "experiments", "results")


def transport_ft_to_active_base(
    w_sensor: np.ndarray, active_base: str, d_g: float = 0.10
) -> np.ndarray:
    """Transport joint-1 / joint-7 FT sensor wrench to active grapple frame (Eq. 7)."""
    f = w_sensor[:3]
    n = w_sensor[3:]
    if active_base == "A":
        p = np.array([0.0, 0.0, d_g], dtype=float)
        return np.concatenate([f, n + np.cross(p, f)])
    Rx_pi = np.diag([1.0, -1.0, -1.0])
    f_b = Rx_pi @ f
    n_b = Rx_pi @ n
    p_b = np.array([0.0, 0.0, d_g], dtype=float)
    return np.concatenate([f_b, n_b + np.cross(p_b, f_b)])


def _load_scenario_objects(scen_path: str):
    from inchworm_planner import Anchor, BoxObstacle, CylinderObstacle

    with open(scen_path, "r", encoding="utf-8") as f:
        scen = json.load(f)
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
    return scen, anchors, obstacles


def run_gazebo_validation_suite(
    scenario_ids: Optional[List[str]] = None,
    overlay_csv: str = os.path.join(_RESULTS_DIR, "gazebo_dynamics_validation.csv"),
    summary_csv: str = os.path.join(_RESULTS_DIR, "e3_gazebo_validation.csv"),
    launch_sim: bool = True,
) -> List[Dict]:
    """Execute 10 stratified scenarios in headless Gazebo Harmonic and compare FT vs RNEA."""
    import rclpy
    from inchworm_kinematics import InchwormModel
    from inchworm_planner import (
        GaitConfig,
        M3Config,
        M3QPSolver,
        TrussGaitPlanner,
        interpolate_se3,
    )

    _ctrl_scripts = os.path.join(
        _REPO_ROOT, "ros2_ws", "src", "inchworm_control", "scripts"
    )
    if _ctrl_scripts not in sys.path:
        sys.path.insert(0, _ctrl_scripts)
    from base_swap_fsm import BaseSwapFSM  # noqa: E402

    if scenario_ids is None:
        scenario_ids = (
            [f"planar_seed_{s:03d}" for s in (0, 5, 10, 15)]
            + [f"transition_90_seed_{s:03d}" for s in (20, 25, 30)]
            + [f"cluttered_seed_{s:03d}" for s in (40, 45, 50)]
        )

    os.makedirs(_RESULTS_DIR, exist_ok=True)
    sim_proc = None

    try:
        if launch_sim:
            cmd = [
                "ros2",
                "launch",
                "inchworm_gazebo",
                "sim_truss.launch.py",
                "headless:=true",
                "x:=0.0",
                "y:=0.0",
                "z:=0.0",
            ]
            sim_proc = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                preexec_fn=os.setsid,
            )

        rclpy.init()
        fsm = BaseSwapFSM(settle_vel_tol=1e-2, lock_delay_s=0.20)
        if not fsm.wait_for_ready(timeout_s=60.0):
            raise RuntimeError("Timed out waiting for Gazebo /ros2_control readiness.")

        model = InchwormModel()
        planner = TrussGaitPlanner(model, GaitConfig(n_phi=4, n_samples=6))
        qp = M3QPSolver(model, M3Config(dt=0.05, w_R=1.0, w_D=0.05, K_d=4.0, kp=25.0, kd=10.0))

        summary_rows: List[Dict] = []
        overlay_rows: List[List[float]] = []

        for scen_idx, scen_id in enumerate(scenario_ids):
            scen_path = os.path.join(_SCENARIOS_DIR, f"{scen_id}.json")
            scen, anchors, obstacles = _load_scenario_objects(scen_path)
            q_init = np.array(scen["q_init"], dtype=float)

            route = planner.plan(
                anchors=anchors,
                start_base_id=scen["start_base_id"],
                start_tip_id=scen["start_tip_id"],
                goal_anchor_id=scen["goal_anchor_id"],
                q_init=q_init,
                obstacles_world=obstacles,
            )

            if fsm.active_base != "A":
                fsm.swap_base()
            fsm.execute_trajectory([q_init], dt=2.5)
            fsm.wait_for_settle(timeout_s=3.0)

            scen_pin: List[np.ndarray] = []
            scen_gz: List[np.ndarray] = []
            t_global = 0.0

            for step_idx, step in enumerate(route):
                q_cur = step.q_start.copy()
                dq_cur = np.zeros(7, dtype=float)
                duration = 3.5
                n_pts = int(duration / 0.05) + 6
                waypoints: List[np.ndarray] = []
                traj_kin: List[Tuple[np.ndarray, np.ndarray, np.ndarray]] = []
                for k in range(n_pts):
                    T_d, nu_d, dnu_d = interpolate_se3(
                        step.T_start, step.T_goal, (k + 1) * 0.05, duration
                    )
                    res = qp.step(q_cur, dq_cur, T_d, nu_d, dnu_d)
                    q_cur = res.q_next
                    dq_cur = res.dq_next
                    waypoints.append(q_cur.copy())
                    traj_kin.append((q_cur.copy(), dq_cur.copy(), res.ddq.copy()))

                fsm.wrench_log.clear()
                ok = fsm.execute_trajectory(waypoints, dt=0.05)
                if not ok:
                    raise RuntimeError(f"Gazebo trajectory failed at {scen_id} step {step_idx}")
                fsm.wait_for_settle(timeout_s=2.0)

                n_log = len(fsm.wrench_log)
                if n_log >= 15:
                    t0_log = fsm.wrench_log[0][0]
                    t_gz = np.array([entry[0] - t0_log for entry in fsm.wrench_log], dtype=float)
                    w_gz_raw = np.array(
                        [
                            transport_ft_to_active_base(entry[2], entry[1], model.D_G)
                            for entry in fsm.wrench_log
                        ],
                        dtype=float,
                    )
                    q_hw_arr = np.array([entry[3] for entry in fsm.wrench_log], dtype=float)
                    dq_hw_arr = np.array([entry[4] for entry in fsm.wrench_log], dtype=float)

                    # 9-point moving average on FT sensor and measured velocity; exclude boundary transient
                    kernel = np.ones(9) / 9.0
                    w_gz_smooth = np.column_stack(
                        [np.convolve(w_gz_raw[:, c], kernel, mode="same") for c in range(6)]
                    )
                    dq_smooth = np.column_stack(
                        [np.convolve(dq_hw_arr[:, c], kernel, mode="same") for c in range(7)]
                    )
                    ddq_est = np.gradient(dq_smooth, t_gz, axis=0, edge_order=1)

                    for idx_l in range(5, n_log - 5, 5):
                        base_lbl = fsm.wrench_log[idx_l][1]
                        q_act = q_hw_arr[idx_l] if base_lbl == "A" else model.swap_base_state(q_hw_arr[idx_l])[0]
                        dq_act = dq_smooth[idx_l] if base_lbl == "A" else model.swap_base_state(dq_smooth[idx_l])[0]
                        ddq_act = ddq_est[idx_l] if base_lbl == "A" else model.swap_base_state(ddq_est[idx_l])[0]
                        _, w_pin = model.rnea_torques_and_base_wrench(q_act, dq_act, ddq_act)
                        w_gz = w_gz_smooth[idx_l]
                        scen_pin.append(w_pin)
                        scen_gz.append(w_gz)
                        if scen_idx == 0:
                            overlay_rows.append(
                                [t_global + t_gz[idx_l], float(step_idx)] + w_pin.tolist() + w_gz.tolist()
                            )

                t_global += n_pts * 0.05
                fsm.swap_base()

            pin_arr = np.array(scen_pin, dtype=float)
            gz_arr = np.array(scen_gz, dtype=float)
            peak_f = max(float(np.max(np.linalg.norm(pin_arr[:, :3], axis=1))), 1e-6)
            peak_m = max(float(np.max(np.linalg.norm(pin_arr[:, 3:], axis=1))), 1e-6)
            nrms_f = float(
                np.sqrt(np.mean(np.sum((gz_arr[:, :3] - pin_arr[:, :3]) ** 2, axis=1)))
            ) / peak_f
            nrms_m = float(
                np.sqrt(np.mean(np.sum((gz_arr[:, 3:] - pin_arr[:, 3:]) ** 2, axis=1)))
            ) / peak_m
            passed = int(nrms_f <= 0.10 and nrms_m <= 0.10)

            row_dict = {
                "scenario_id": scen_id,
                "scenario_class": scen["scenario_class"],
                "n_steps": len(route),
                "nrms_force_pct": round(nrms_f * 100.0, 3),
                "nrms_moment_pct": round(nrms_m * 100.0, 3),
                "pass": passed,
            }
            summary_rows.append(row_dict)
            print(
                f"[E3 {scen_idx + 1}/10] {scen_id}: steps={len(route)}, "
                f"nRMS_F={row_dict['nrms_force_pct']}%, nRMS_M={row_dict['nrms_moment_pct']}%, pass={passed}"
            )

        rclpy.shutdown()

        with open(overlay_csv, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(
                [
                    "time_s", "step_idx",
                    "fx_pin", "fy_pin", "fz_pin", "mx_pin", "my_pin", "mz_pin",
                    "fx_gz", "fy_gz", "fz_gz", "mx_gz", "my_gz", "mz_gz",
                ]
            )
            writer.writerows(overlay_rows)

        with open(summary_csv, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(
                f,
                fieldnames=[
                    "scenario_id", "scenario_class", "n_steps",
                    "nrms_force_pct", "nrms_moment_pct", "pass",
                ],
            )
            writer.writeheader()
            writer.writerows(summary_rows)

        return summary_rows
    finally:
        if sim_proc is not None:
            try:
                os.killpg(os.getpgid(sim_proc.pid), signal.SIGTERM)
                sim_proc.wait(timeout=5)
            except Exception:
                sim_proc.kill()


if __name__ == "__main__":
    ids = sys.argv[1:] if len(sys.argv) > 1 else None
    rows = run_gazebo_validation_suite(scenario_ids=ids)
    sys.exit(0 if rows else 1)
