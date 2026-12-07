#!/usr/bin/env python3
"""Deterministic 3D truss scenario generator (Work Item 4.1).

Generates:
- 20 tuning scenarios: seeds 100..119 (excluded from benchmark)
- 60 benchmark scenarios:
  * Class 1 (planar): seeds 0..19
  * Class 2 (transition_90): seeds 20..39
  * Class 3 (cluttered): seeds 40..59
"""
from __future__ import annotations

import json
import os
from typing import Dict, List

import numpy as np

from inchworm_kinematics import InchwormModel, analytical_ik
from inchworm_planner.gait_planner import anchor_frame, relative_pose

SCENARIOS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "scenarios")


def _make_scenario(seed: int, s_class: str) -> Dict:
    rng = np.random.default_rng(seed)
    pitch = float(rng.uniform(0.85, 1.10))
    step_duration = 2.5

    anchors: List[Dict] = []
    obstacles: List[Dict] = []

    if s_class in ("planar", "cluttered", "tuning"):
        # 2x4 planar truss grid on z=0 (normal +z) requiring >= 4 inchworm steps
        y_off = float(rng.uniform(0.75, 0.90))
        for i in range(8):
            y = 0.0 if (i % 2 == 0) else y_off
            x = float(i * 0.50 * pitch)
            anchors.append(
                {
                    "id": f"P{i}",
                    "position": [round(x, 6), round(y, 6), 0.0],
                    "approach_axes": [[0.0, 0.0, 1.0]],
                }
            )
        start_base_id, start_tip_id, goal_id = "P0", "P1", "P7"

        n_obs = int(rng.integers(1, 5)) if s_class == "planar" else int(rng.integers(4, 9))
        for k in range(n_obs):
            ox = float(rng.uniform(0.4 * pitch, 3.2 * pitch))
            # Place obstacles off the direct socket line so valid routes exist
            side = 1.0 if (k % 2 == 0) else -1.0
            oy = y_off * 0.5 + side * float(rng.uniform(0.85, 1.15))
            if k % 3 == 0:
                obstacles.append(
                    {
                        "type": "box",
                        "center": [round(ox, 6), round(oy, 6), 0.35],
                        "half_extents": [0.08, 0.08, 0.35],
                    }
                )
            else:
                obstacles.append(
                    {
                        "type": "cylinder",
                        "p1": [round(ox, 6), round(oy, 6), 0.0],
                        "p2": [round(ox, 6), round(oy, 6), round(float(rng.uniform(0.6, 1.2)), 6)],
                        "radius": 0.02,
                    }
                )

    elif s_class == "transition_90":
        # L-shaped 3D truss: horizontal z=0 (+z normal) -> vertical x=X_wall (-x normal)
        y_off = float(rng.uniform(0.75, 0.90))
        x_wall = round(1.8 * pitch, 6)
        anchors = [
            {"id": "H0", "position": [0.0, 0.0, 0.0], "approach_axes": [[0.0, 0.0, 1.0]]},
            {"id": "H1", "position": [round(0.55 * pitch, 6), round(y_off, 6), 0.0], "approach_axes": [[0.0, 0.0, 1.0]]},
            {"id": "H2", "position": [round(1.10 * pitch, 6), 0.0, 0.0], "approach_axes": [[0.0, 0.0, 1.0]]},
            {"id": "V1", "position": [x_wall, round(y_off, 6), round(0.55 * pitch, 6)], "approach_axes": [[-1.0, 0.0, 0.0]]},
            {"id": "V2", "position": [x_wall, 0.0, round(1.10 * pitch, 6)], "approach_axes": [[-1.0, 0.0, 0.0]]},
            {"id": "V3", "position": [x_wall, round(y_off, 6), round(1.65 * pitch, 6)], "approach_axes": [[-1.0, 0.0, 0.0]]},
        ]
        start_base_id, start_tip_id, goal_id = "H0", "H1", "V3"

        n_obs = int(rng.integers(1, 5))
        for k in range(n_obs):
            side = 1.0 if (k % 2 == 0) else -1.0
            ox = float(rng.uniform(0.5 * pitch, 1.5 * pitch))
            oy = y_off * 0.5 + side * float(rng.uniform(0.85, 1.15))
            obstacles.append(
                {
                    "type": "cylinder",
                    "p1": [round(ox, 6), round(oy, 6), 0.0],
                    "p2": [round(ox, 6), round(oy, 6), 1.0],
                    "radius": 0.02,
                }
            )
    else:
        raise ValueError(f"Unknown scenario class: {s_class}")

    # Compute deterministic initial joint configuration q_init via analytical_ik
    anc_map = {a["id"]: a for a in anchors}
    a_base = anc_map[start_base_id]
    a_tip = anc_map[start_tip_id]
    T_w_base = anchor_frame(np.array(a_base["position"]), np.array(a_base["approach_axes"][0]))
    T_w_tip = anchor_frame(np.array(a_tip["position"]), np.array(a_tip["approach_axes"][0]))
    q_init = analytical_ik(relative_pose(T_w_base, T_w_tip), swivel=0.0, elbow_branch=1)

    return {
        "scenario_id": f"{s_class}_seed_{seed:03d}",
        "seed": seed,
        "scenario_class": s_class,
        "pitch_m": round(pitch, 6),
        "step_duration_s": step_duration,
        "start_base_id": start_base_id,
        "start_tip_id": start_tip_id,
        "goal_anchor_id": goal_id,
        "q_init": [round(float(v), 10) for v in q_init],
        "anchors": anchors,
        "obstacles": obstacles,
    }


def generate_all(output_dir: str = SCENARIOS_DIR) -> List[str]:
    os.makedirs(output_dir, exist_ok=True)
    # Initialize InchwormModel once to confirm URDF availability
    _ = InchwormModel()

    written: List[str] = []
    specs = (
        [(s, "planar") for s in range(0, 20)]
        + [(s, "transition_90") for s in range(20, 40)]
        + [(s, "cluttered") for s in range(40, 60)]
        + [(s, "tuning") for s in range(100, 120)]
    )

    for seed, s_class in specs:
        data = _make_scenario(seed, s_class)
        fname = f"{s_class}_seed_{seed:03d}.json"
        fpath = os.path.join(output_dir, fname)
        with open(fpath, "w", encoding="utf-8", newline="\n") as f:
            json.dump(data, f, indent=2, sort_keys=True)
            f.write("\n")
        written.append(fpath)

    return written


if __name__ == "__main__":
    files = generate_all()
    print(f"Generated {len(files)} deterministic scenarios in {SCENARIOS_DIR}")

