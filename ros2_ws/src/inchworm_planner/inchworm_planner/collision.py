"""Capsule-to-obstacle signed distance, normals, and closest-point Jacobians."""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Tuple, Union

import numpy as np
import pinocchio as pin

from inchworm_kinematics import InchwormModel, skew


@dataclass(frozen=True)
class CylinderObstacle:
    """Finite cylindrical obstacle (e.g., truss strut) between p1 and p2."""

    p1: np.ndarray
    p2: np.ndarray
    radius: float


@dataclass(frozen=True)
class BoxObstacle:
    """Oriented bounding box obstacle centered at `center`."""

    center: np.ndarray
    half_extents: np.ndarray
    rotation: np.ndarray = None  # type: ignore[assignment]

    def __post_init__(self) -> None:
        if self.rotation is None:
            object.__setattr__(self, "rotation", np.eye(3, dtype=float))


Obstacle = Union[CylinderObstacle, BoxObstacle]


@dataclass
class ContactConstraint:
    """Active obstacle clearance constraint for QP and gait feasibility."""

    distance: float
    normal: np.ndarray  # unit vector from obstacle to robot in {A}
    jacobian_p: np.ndarray  # (3, 7) linear Jacobian of robot closest point in {A}


def closest_points_segments(
    p1: np.ndarray, q1: np.ndarray, p2: np.ndarray, q2: np.ndarray
) -> Tuple[np.ndarray, np.ndarray]:
    """Return closest points (c1, c2) between segments [p1, q1] and [p2, q2]."""
    d1 = q1 - p1
    d2 = q2 - p2
    r = p1 - p2
    a = float(np.dot(d1, d1))
    e = float(np.dot(d2, d2))
    f = float(np.dot(d2, r))

    eps = 1e-12
    if a <= eps and e <= eps:
        return p1.copy(), p2.copy()
    if a <= eps:
        s = 0.0
        t = float(np.clip(f / e, 0.0, 1.0))
    else:
        c = float(np.dot(d1, r))
        if e <= eps:
            t = 0.0
            s = float(np.clip(-c / a, 0.0, 1.0))
        else:
            b = float(np.dot(d1, d2))
            denom = a * e - b * b
            s = float(np.clip((b * f - c * e) / denom, 0.0, 1.0)) if denom > eps else 0.0
            t = (b * s + f) / e
            if t < 0.0:
                t = 0.0
                s = float(np.clip(-c / a, 0.0, 1.0))
            elif t > 1.0:
                t = 1.0
                s = float(np.clip((b - c) / a, 0.0, 1.0))
    return p1 + s * d1, p2 + t * d2


def closest_point_segment_box(
    p1: np.ndarray, q1: np.ndarray, box: BoxObstacle
) -> Tuple[np.ndarray, np.ndarray]:
    """Return closest points (c_seg, c_box) between segment [p1, q1] and OBB."""
    R = box.rotation
    c = box.center
    h = box.half_extents

    # Sample candidate parameters on segment and refine with projected closest point
    best_dist2 = float("inf")
    best_seg = p1.copy()
    best_box = c.copy()

    for s in np.linspace(0.0, 1.0, 11):
        pt = p1 + s * (q1 - p1)
        local = R.T @ (pt - c)
        clamped = np.clip(local, -h, h)
        b_pt = c + R @ clamped
        d2 = float(np.sum((pt - b_pt) ** 2))
        if d2 < best_dist2:
            best_dist2 = d2
            best_seg = pt
            best_box = b_pt

    # Local alternating projection refinement (3 iterations)
    d = q1 - p1
    d_len2 = float(np.dot(d, d))
    if d_len2 > 1e-12:
        for _ in range(3):
            s = float(np.clip(np.dot(best_box - p1, d) / d_len2, 0.0, 1.0))
            best_seg = p1 + s * d
            local = R.T @ (best_seg - c)
            best_box = c + R @ np.clip(local, -h, h)

    return best_seg, best_box


class CollisionChecker:
    """Computes capsule-to-obstacle distances and closest-point Jacobians."""

    LINK_RADIUS: float = 0.07

    def __init__(self, model: InchwormModel) -> None:
        self.model = model
        self.link3_id = model.model.getFrameId("link_3")
        self.link5_id = model.model.getFrameId("link_5")
        self.tip_id = model.tip_frame_id

    def compute_contacts(
        self,
        q: np.ndarray,
        obstacles: List[Obstacle],
        influence_distance: float = 0.10,
        include_all: bool = False,
        need_jacobian: bool = True,
    ) -> List[ContactConstraint]:
        """Compute active capsule-obstacle contacts in base frame {A}."""
        if not obstacles:
            return []

        q_arr = np.asarray(q, dtype=float)
        pin.framesForwardKinematics(self.model.model, self.model.data, q_arr)
        if need_jacobian:
            pin.computeJointJacobians(self.model.model, self.model.data, q_arr)

        # Link capsules: (frame_id, local_p1, local_p2)
        capsules = [
            (self.link3_id, np.array([0.0, 0.0, -self.model.L1]), np.zeros(3)),
            (self.link5_id, np.array([0.0, 0.0, -self.model.L2]), np.zeros(3)),
            (self.tip_id, np.zeros(3), np.zeros(3)),
        ]

        contacts: List[ContactConstraint] = []
        for frame_id, lp1, lp2 in capsules:
            oMf = self.model.data.oMf[frame_id]
            p1 = oMf.act(lp1)
            p2 = oMf.act(lp2)

            if need_jacobian:
                J_frame = pin.getFrameJacobian(
                    self.model.model,
                    self.model.data,
                    frame_id,
                    pin.ReferenceFrame.LOCAL_WORLD_ALIGNED,
                )
                Jv = J_frame[:3, :]
                Jw = J_frame[3:, :]
                p_origin = oMf.translation

            for obs in obstacles:
                if isinstance(obs, CylinderObstacle):
                    c_rob, c_obs = closest_points_segments(p1, p2, obs.p1, obs.p2)
                    obs_r = obs.radius
                elif isinstance(obs, BoxObstacle):
                    c_rob, c_obs = closest_point_segment_box(p1, p2, obs)
                    obs_r = 0.0
                else:
                    raise TypeError(f"Unsupported obstacle type: {type(obs)}")

                diff = c_rob - c_obs
                dist_center = float(np.linalg.norm(diff))
                signed_dist = dist_center - self.LINK_RADIUS - obs_r

                if include_all or signed_dist < influence_distance:
                    if dist_center > 1e-9:
                        normal = diff / dist_center
                    else:
                        normal = np.array([0.0, 0.0, 1.0], dtype=float)
                    if need_jacobian:
                        r_offset = c_rob - p_origin
                        J_p = Jv - skew(r_offset) @ Jw
                    else:
                        J_p = np.zeros((3, 7), dtype=float)
                    contacts.append(
                        ContactConstraint(
                            distance=signed_dist,
                            normal=normal,
                            jacobian_p=J_p,
                        )
                    )

        return contacts

    def min_distance(self, q: np.ndarray, obstacles: List[Obstacle]) -> float:
        """Return minimum signed distance (m) across all link capsules and obstacles."""
        contacts = self.compute_contacts(q, obstacles, include_all=True, need_jacobian=False)
        if not contacts:
            return float("inf")
        return min(c.distance for c in contacts)
