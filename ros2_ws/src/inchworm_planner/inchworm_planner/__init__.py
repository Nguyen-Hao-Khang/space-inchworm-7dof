"""IK and 3D truss gait planners (M1, M2, M3)."""

from .collision import BoxObstacle, CollisionChecker, ContactConstraint, CylinderObstacle
from .gait_planner import Anchor, GaitConfig, GaitStep, TrussGaitPlanner, anchor_frame
from .solvers import DLSConfig, DLSStepResult, M1Solver, M2Solver, M3Config, M3QPSolver, QPStepResult
from .trajectory import body_pose_error, interpolate_se3, pose_error_metrics, quintic_scaling

__all__ = [
    "Anchor",
    "BoxObstacle",
    "CollisionChecker",
    "ContactConstraint",
    "CylinderObstacle",
    "DLSConfig",
    "DLSStepResult",
    "GaitConfig",
    "GaitStep",
    "M1Solver",
    "M2Solver",
    "M3Config",
    "M3QPSolver",
    "QPStepResult",
    "TrussGaitPlanner",
    "anchor_frame",
    "body_pose_error",
    "interpolate_se3",
    "pose_error_metrics",
    "quintic_scaling",
]
