"""3D truss anchor graph and Dijkstra gait planner (Section 7)."""
from __future__ import annotations

import heapq
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np

from inchworm_kinematics import InchwormModel, analytical_ik

from .collision import CollisionChecker, Obstacle
from .trajectory import interpolate_se3


@dataclass(frozen=True)
class Anchor:
    """Truss grapple socket with world position and allowed approach axes."""

    id: str
    position: np.ndarray
    approach_axes: Tuple[np.ndarray, ...]


@dataclass
class GaitConfig:
    """Parameters for Dijkstra 3D truss gait planning (Eq. 13)."""

    n_phi: int = 12
    n_samples: int = 20
    c0: float = 1.0
    alpha_L: float = 1.0
    alpha_w: float = 0.5
    alpha_q: float = 0.1
    alpha_c: float = 5.0
    d_i: float = 0.10
    d_s: float = 0.02
    eps_w: float = 1e-6
    shortest_hop: bool = False  # True for M1, M2, M3-SH


@dataclass
class GaitStep:
    """Single inchworm step in a planned multi-step truss traversal."""

    base_anchor_id: str
    base_axis: np.ndarray
    from_anchor_id: str
    from_axis: np.ndarray
    to_anchor_id: str
    to_axis: np.ndarray
    T_start: np.ndarray
    T_goal: np.ndarray
    q_start: np.ndarray
    q_goal: np.ndarray
    swivel_goal: float
    w_min: float
    d_min: float
    cost: float


def anchor_frame(position: np.ndarray, z_axis: np.ndarray) -> np.ndarray:
    """Build a right-handed SE(3) frame at `position` with z along `z_axis`."""
    z = np.asarray(z_axis, dtype=float)
    z = z / np.linalg.norm(z)
    ref = np.array([0.0, 0.0, 1.0]) if abs(z[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    x = np.cross(ref, z)
    x = x / np.linalg.norm(x)
    y = np.cross(z, x)
    T = np.eye(4, dtype=float)
    T[:3, 0] = x
    T[:3, 1] = y
    T[:3, 2] = z
    T[:3, 3] = np.asarray(position, dtype=float)
    return T


def relative_pose(T_world_base: np.ndarray, T_world_tip: np.ndarray) -> np.ndarray:
    """Compute T_{base, tip} = T_{world, base}^{-1} T_{world, tip}."""
    return np.linalg.inv(T_world_base) @ T_world_tip


class TrussGaitPlanner:
    """Manipulability- and clearance-aware Dijkstra planner on a 3D truss graph."""

    def __init__(
        self,
        model: InchwormModel,
        config: Optional[GaitConfig] = None,
    ) -> None:
        self.model = model
        self.cfg = config or GaitConfig()
        self.checker = CollisionChecker(model)
        # Order swivel bins starting at 0.0 (nominal elbow-up) so tie-breaking in SH is well-conditioned
        raw_bins = np.linspace(-np.pi, np.pi, self.cfg.n_phi, endpoint=False, dtype=float)
        self.phi_bins = np.array(sorted(raw_bins, key=lambda a: (abs(a), a)), dtype=float)

    def _in_limits(self, q: np.ndarray) -> bool:
        return bool(np.all(q >= self.model.q_min - 1e-9) and np.all(q <= self.model.q_max + 1e-9))

    def _evaluate_edge(
        self,
        T_world_base: np.ndarray,
        T_world_from: np.ndarray,
        T_world_to: np.ndarray,
        swivel_goal: float,
        q_start: np.ndarray,
        obstacles_world: List[Obstacle],
    ) -> Optional[Tuple[np.ndarray, float, float, float]]:
        """Sample K poses along edge; return (q_goal, w_min, d_min, dq_l1) or None."""
        # Transform world obstacles into base frame {A} for CollisionChecker
        T_base_world = np.linalg.inv(T_world_base)
        obs_local = _transform_obstacles(obstacles_world, T_base_world)

        T_start = relative_pose(T_world_base, T_world_from)
        T_goal = relative_pose(T_world_base, T_world_to)

        # Quick reachability check on goal wrist center
        W_goal = T_goal[:3, 3] + self.model.D_G * T_goal[:3, 2]
        S = np.array([0.0, 0.0, self.model.D_G])
        delta_goal = float(np.linalg.norm(W_goal - S))
        if delta_goal > self.model.L1 + self.model.L2 - 1e-4 or delta_goal < 1e-4:
            return None

        w_min = float("inf")
        d_min = float("inf")
        dq_l1 = 0.0
        q_prev = q_start.copy()

        for k in range(self.cfg.n_samples):
            s = float(k) / float(self.cfg.n_samples - 1)
            T_k, _, _ = interpolate_se3(T_start, T_goal, s, 1.0)
            W_k = T_k[:3, 3] + self.model.D_G * T_k[:3, 2]
            if float(np.linalg.norm(W_k - S)) < 0.45:
                return None
            # Continuation: pick branch (+1/-1) closest to q_prev
            best_q = None
            best_dist = float("inf")
            for branch in (1, -1):
                try:
                    q_cand = analytical_ik(T_k, swivel=swivel_goal, elbow_branch=branch)
                except ValueError:
                    continue
                if not self._in_limits(q_cand):
                    continue
                dist = float(np.linalg.norm(q_cand - q_prev, ord=1))
                if dist < best_dist:
                    best_dist = dist
                    best_q = q_cand

            if best_q is None:
                return None

            d_k = self.checker.min_distance(best_q, obs_local)
            if d_k <= self.cfg.d_s:
                return None

            w_k = self.model.manipulability(best_q)
            w_min = min(w_min, w_k)
            d_min = min(d_min, d_k)
            if k > 0:
                dq_l1 += float(np.linalg.norm(best_q - q_prev, ord=1))
            q_prev = best_q

        return q_prev, w_min, d_min, dq_l1

    def _edge_cost(
        self, p_from: np.ndarray, p_to: np.ndarray, w_min: float, d_min: float, dq_l1: float
    ) -> float:
        dist = float(np.linalg.norm(p_to - p_from))
        if self.cfg.shortest_hop:
            return self.cfg.c0 + self.cfg.alpha_L * dist + 1e-3 * dq_l1
        cost_w = self.cfg.alpha_w * (-np.log(max(w_min, self.cfg.eps_w)))
        cost_q = self.cfg.alpha_q * dq_l1
        cost_c = self.cfg.alpha_c * max(0.0, self.cfg.d_i - d_min)
        return float(self.cfg.c0 + self.cfg.alpha_L * dist + cost_w + cost_q + cost_c)

    def plan(
        self,
        anchors: List[Anchor],
        start_base_id: str,
        start_tip_id: str,
        goal_anchor_id: str,
        q_init: np.ndarray,
        obstacles_world: Optional[List[Obstacle]] = None,
        start_base_axis_idx: int = 0,
        start_tip_axis_idx: int = 0,
    ) -> List[GaitStep]:
        """Find optimal multi-step inchworm route to `goal_anchor_id` via Dijkstra."""
        obstacles_world = obstacles_world or []
        anchor_map: Dict[str, Anchor] = {a.id: a for a in anchors}

        if start_base_id == goal_anchor_id or start_tip_id == goal_anchor_id:
            return []

        # State: (base_id, base_ax, tip_id, tip_ax, phi_idx)
        start_state = (start_base_id, start_base_axis_idx, start_tip_id, start_tip_axis_idx, 0)
        dist_map: Dict[Tuple[str, int, str, int, int], float] = {start_state: 0.0}
        q_map: Dict[Tuple[str, int, str, int, int], np.ndarray] = {start_state: q_init.copy()}
        parent: Dict[Tuple[str, int, str, int, int], Tuple[Tuple[str, int, str, int, int], GaitStep]] = {}

        pq: List[Tuple[float, Tuple[str, int, str, int, int]]] = [(0.0, start_state)]
        visited = set()
        edge_cache: Dict[Tuple[str, int, str, int, str, int, int], Optional[Tuple[np.ndarray, float, float, float]]] = {}

        goal_state: Optional[Tuple[str, int, str, int, int]] = None

        while pq:
            cur_cost, state = heapq.heappop(pq)
            if state in visited:
                continue
            visited.add(state)

            b_id, b_ax, t_id, t_ax, _ = state
            if b_id == goal_anchor_id or t_id == goal_anchor_id:
                goal_state = state
                break

            base_anc = anchor_map[b_id]
            tip_anc = anchor_map[t_id]
            T_w_base = anchor_frame(base_anc.position, base_anc.approach_axes[b_ax])
            T_w_from = anchor_frame(tip_anc.position, tip_anc.approach_axes[t_ax])
            q_cur = q_map[state]

            # Expand to all reachable next anchors `nxt_id` != b_id, t_id
            for nxt_anc in anchors:
                if nxt_anc.id in (b_id, t_id):
                    continue
                if float(np.linalg.norm(nxt_anc.position - base_anc.position)) > (
                    self.model.L1 + self.model.L2 + 2.0 * self.model.D_G
                ):
                    continue

                for nxt_ax in range(len(nxt_anc.approach_axes)):
                    T_w_to = anchor_frame(nxt_anc.position, nxt_anc.approach_axes[nxt_ax])
                    for phi_idx, phi in enumerate(self.phi_bins):
                        cache_key = (b_id, b_ax, t_id, t_ax, nxt_anc.id, nxt_ax, phi_idx)
                        if cache_key in edge_cache:
                            res = edge_cache[cache_key]
                        else:
                            res = self._evaluate_edge(
                                T_w_base, T_w_from, T_w_to, float(phi), q_cur, obstacles_world
                            )
                            edge_cache[cache_key] = res
                        if res is None:
                            continue
                        q_goal, w_min, d_min, dq_l1 = res
                        step_cost = self._edge_cost(
                            tip_anc.position, nxt_anc.position, w_min, d_min, dq_l1
                        )
                        new_cost = cur_cost + step_cost

                        # After docking at nxt_anc, base swaps to nxt_anc, tip becomes old base_anc
                        nxt_state = (nxt_anc.id, nxt_ax, b_id, b_ax, phi_idx)
                        if new_cost < dist_map.get(nxt_state, float("inf")):
                            dist_map[nxt_state] = new_cost
                            q_next_swapped, _, _, _ = self.model.swap_base_state(q_goal)
                            q_map[nxt_state] = q_next_swapped
                            step_obj = GaitStep(
                                base_anchor_id=b_id,
                                base_axis=base_anc.approach_axes[b_ax],
                                from_anchor_id=t_id,
                                from_axis=tip_anc.approach_axes[t_ax],
                                to_anchor_id=nxt_anc.id,
                                to_axis=nxt_anc.approach_axes[nxt_ax],
                                T_start=relative_pose(T_w_base, T_w_from),
                                T_goal=relative_pose(T_w_base, T_w_to),
                                q_start=q_cur.copy(),
                                q_goal=q_goal.copy(),
                                swivel_goal=float(phi),
                                w_min=w_min,
                                d_min=d_min,
                                cost=step_cost,
                            )
                            parent[nxt_state] = (state, step_obj)
                            heapq.heappush(pq, (new_cost, nxt_state))

        if goal_state is None:
            raise RuntimeError(f"No feasible gait path found to goal anchor '{goal_anchor_id}'.")

        route: List[GaitStep] = []
        cur = goal_state
        while cur in parent:
            prev, step_obj = parent[cur]
            route.append(step_obj)
            cur = prev
        route.reverse()
        return route


def _transform_obstacles(obstacles: List[Obstacle], T: np.ndarray) -> List[Obstacle]:
    """Transform obstacles by homogeneous transform T (4x4)."""
    from .collision import BoxObstacle, CylinderObstacle

    R = T[:3, :3]
    p = T[:3, 3]
    out: List[Obstacle] = []
    for obs in obstacles:
        if isinstance(obs, CylinderObstacle):
            out.append(
                CylinderObstacle(
                    p1=R @ obs.p1 + p,
                    p2=R @ obs.p2 + p,
                    radius=obs.radius,
                )
            )
        elif isinstance(obs, BoxObstacle):
            out.append(
                BoxObstacle(
                    center=R @ obs.center + p,
                    half_extents=obs.half_extents.copy(),
                    rotation=R @ obs.rotation,
                )
            )
    return out
