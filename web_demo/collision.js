// Unified 3D Solid-Body Collision Engine, Scene Specs & Verified Signature Jobs
// Runs identically in browser (app.js) and headless Node.js (verify_collisions.mjs)

import {
  analyticalIK,
  fk,
  fkDetailed,
  mat4Inverse,
  mat4Mul,
  solveIK,
  swapBaseState,
} from "./kinematics.js";

export const GRASP_PROXIMITY_M = 0.080; // 80 mm docking / capture envelope

// =============================================================================
// 1. Pure Vector & Matrix Helpers (Row-Major 16-element Float64Array)
// =============================================================================
function vSub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
function vAdd(a, b) { return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]; }
function vScale(a, s) { return [a[0] * s, a[1] * s, a[2] * s]; }
function vLerp(a, b, t) {
  return [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2])];
}
function vDot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
function vCross(a, b) {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}
function vLen(a) { return Math.hypot(a[0], a[1], a[2]); }
function vNorm(a) {
  const l = vLen(a);
  return l > 1e-12 ? [a[0] / l, a[1] / l, a[2] / l] : [0, 0, 1];
}

export function translationArr(pos) {
  return new Float64Array([
    1, 0, 0, pos[0],
    0, 1, 0, pos[1],
    0, 0, 1, pos[2],
    0, 0, 0, 1,
  ]);
}

export function anchorFrameArr(pos, zAxis) {
  const z = vNorm(zAxis);
  const ref = Math.abs(z[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0];
  const x = vNorm(vCross(ref, z));
  const y = vNorm(vCross(z, x));
  return new Float64Array([
    x[0], y[0], z[0], pos[0],
    x[1], y[1], z[1], pos[1],
    x[2], y[2], z[2], pos[2],
    0, 0, 0, 1,
  ]);
}

function mat4Pos(T) {
  return [T[3], T[7], T[11]];
}

function mat4TransformPoint(T, p) {
  return [
    T[0] * p[0] + T[1] * p[1] + T[2] * p[2] + T[3],
    T[4] * p[0] + T[5] * p[1] + T[6] * p[2] + T[7],
    T[8] * p[0] + T[9] * p[1] + T[10] * p[2] + T[11],
  ];
}

function clamp(v, lo, hi) {
  return Math.max(lo, Math.min(hi, v));
}

// =============================================================================
// 2. Exact 3D Distance & Overlap Primitives
// =============================================================================
export function distSegSeg(p1, q1, p2, q2) {
  const d1 = vSub(q1, p1);
  const d2 = vSub(q2, p2);
  const r = vSub(p1, p2);
  const a = vDot(d1, d1);
  const e = vDot(d2, d2);
  const f = vDot(d2, r);
  const EPS = 1e-12;
  let s = 0, t = 0;

  if (a <= EPS && e <= EPS) {
    return vLen(vSub(p1, p2));
  }
  if (a <= EPS) {
    t = clamp(f / e, 0, 1);
  } else {
    const c = vDot(d1, r);
    if (e <= EPS) {
      s = clamp(-c / a, 0, 1);
    } else {
      const b = vDot(d1, d2);
      const denom = a * e - b * b;
      s = denom !== 0 ? clamp((b * f - c * e) / denom, 0, 1) : 0;
      t = (b * s + f) / e;
      if (t < 0) {
        t = 0;
        s = clamp(-c / a, 0, 1);
      } else if (t > 1) {
        t = 1;
        s = clamp((b - c) / a, 0, 1);
      }
    }
  }
  const c1 = vAdd(p1, vScale(d1, s));
  const c2 = vAdd(p2, vScale(d2, t));
  return vLen(vSub(c1, c2));
}

export function distPointAABB(p, bMin, bMax) {
  let d2 = 0;
  for (let i = 0; i < 3; i++) {
    if (p[i] < bMin[i]) d2 += (bMin[i] - p[i]) ** 2;
    else if (p[i] > bMax[i]) d2 += (p[i] - bMax[i]) ** 2;
  }
  return Math.sqrt(d2);
}

// Exact minimum distance from segment [p0, p1] to AABB [bMin, bMax]
// Returns negative signed depth if penetrating, 0 on surface, positive outside
export function distSegAABB(p0, p1, bMin, bMax) {
  const f = (t) => distPointAABB(vLerp(p0, p1, t), bMin, bMax);
  // Multi-sample bracket + golden-section search (d^2 is convex on segment)
  const N = 12;
  let bestT = 0;
  let bestD = f(0);
  for (let i = 1; i <= N; i++) {
    const t = i / N;
    const d = f(t);
    if (d < bestD) { bestD = d; bestT = t; }
  }
  let lo = Math.max(0, bestT - 1 / N);
  let hi = Math.min(1, bestT + 1 / N);
  const phi = 0.6180339887498949;
  let c = hi - phi * (hi - lo);
  let d = lo + phi * (hi - lo);
  let fc = f(c), fd = f(d);
  for (let k = 0; k < 22; k++) {
    if (fc < fd) {
      hi = d; d = c; fd = fc;
      c = hi - phi * (hi - lo); fc = f(c);
    } else {
      lo = c; c = d; fc = fd;
      d = lo + phi * (hi - lo); fd = f(d);
    }
  }
  const dMin = Math.min(bestD, fc, fd);
  if (dMin > 0) return dMin;
  // Penetrating: return negative penetration magnitude of deepest point
  let maxPen = 0;
  for (let i = 0; i <= N; i++) {
    const p = vLerp(p0, p1, i / N);
    if (
      p[0] >= bMin[0] && p[0] <= bMax[0] &&
      p[1] >= bMin[1] && p[1] <= bMax[1] &&
      p[2] >= bMin[2] && p[2] <= bMax[2]
    ) {
      const pen = Math.min(
        p[0] - bMin[0], bMax[0] - p[0],
        p[1] - bMin[1], bMax[1] - p[1],
        p[2] - bMin[2], bMax[2] - p[2]
      );
      maxPen = Math.max(maxPen, pen);
    }
  }
  return -Math.max(1e-4, maxPen);
}

// 15-axis Separating Axis Theorem for OBB vs AABB
function obbFromWorldAndSpec(T_obj, spec) {
  const c = mat4TransformPoint(T_obj, spec.centerLocal);
  const axes = [
    [T_obj[0], T_obj[4], T_obj[8]],
    [T_obj[1], T_obj[5], T_obj[9]],
    [T_obj[2], T_obj[6], T_obj[10]],
  ];
  return { center: c, axes, half: spec.halfExtents, T_obj };
}

function obbCorners(obb) {
  const pts = [];
  for (const sx of [-1, 1]) {
    for (const sy of [-1, 1]) {
      for (const sz of [-1, 1]) {
        pts.push([
          obb.center[0] + sx * obb.half[0] * obb.axes[0][0] + sy * obb.half[1] * obb.axes[1][0] + sz * obb.half[2] * obb.axes[2][0],
          obb.center[1] + sx * obb.half[0] * obb.axes[0][1] + sy * obb.half[1] * obb.axes[1][1] + sz * obb.half[2] * obb.axes[2][1],
          obb.center[2] + sx * obb.half[0] * obb.axes[0][2] + sy * obb.half[1] * obb.axes[1][2] + sz * obb.half[2] * obb.axes[2][2],
        ]);
      }
    }
  }
  return pts;
}

export function distOBBPlaneZ(obb, zFloor) {
  let minZ = Infinity;
  for (const pt of obbCorners(obb)) {
    if (pt[2] < minZ) minZ = pt[2];
  }
  return minZ - zFloor;
}

export function distOBBAABB(obb, bMin, bMax) {
  const aCenter = [
    0.5 * (bMin[0] + bMax[0]),
    0.5 * (bMin[1] + bMax[1]),
    0.5 * (bMin[2] + bMax[2]),
  ];
  const aHalf = [
    0.5 * (bMax[0] - bMin[0]),
    0.5 * (bMax[1] - bMin[1]),
    0.5 * (bMax[2] - bMin[2]),
  ];
  const aAxes = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  const T = vSub(aCenter, obb.center);

  // Test all 15 SAT axes
  const testAxes = [...obb.axes, ...aAxes];
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      const cr = vCross(obb.axes[i], aAxes[j]);
      if (vLen(cr) > 1e-8) testAxes.push(vNorm(cr));
    }
  }
  let minGap = -Infinity;
  let separated = false;
  for (const L of testAxes) {
    const rO =
      obb.half[0] * Math.abs(vDot(obb.axes[0], L)) +
      obb.half[1] * Math.abs(vDot(obb.axes[1], L)) +
      obb.half[2] * Math.abs(vDot(obb.axes[2], L));
    const rA =
      aHalf[0] * Math.abs(vDot(aAxes[0], L)) +
      aHalf[1] * Math.abs(vDot(aAxes[1], L)) +
      aHalf[2] * Math.abs(vDot(aAxes[2], L));
    const gap = Math.abs(vDot(T, L)) - (rO + rA);
    if (gap > 0) {
      separated = true;
      if (gap > minGap) minGap = gap;
    } else if (!separated && gap > minGap) {
      minGap = gap;
    }
  }
  return minGap;
}

export function distOBBCapsule(obb, p0, p1, radius) {
  const invT = mat4Inverse(obb.T_obj);
  const q0 = mat4TransformPoint(invT, p0);
  const q1 = mat4TransformPoint(invT, p1);
  // Shift into OBB centered coordinates if centerLocal != 0
  const bMin = [
    obb._centerLocal[0] - obb.half[0],
    obb._centerLocal[1] - obb.half[1],
    obb._centerLocal[2] - obb.half[2],
  ];
  const bMax = [
    obb._centerLocal[0] + obb.half[0],
    obb._centerLocal[1] + obb.half[1],
    obb._centerLocal[2] + obb.half[2],
  ];
  return distSegAABB(q0, q1, bMin, bMax) - radius;
}

// =============================================================================
// 3. Scene Specifications (Colliders, Anchors, Graspables, Signature Jobs)
// =============================================================================
export const SCENE_SPECS = {
  scene1: {
    id: "scene1",
    envBadge: "ENV: ORBITAL 0-G",
    gravity: 0.0,
    label: "Climb Solar Tower -> Grasp Cube -> Mount Bay 5",
    defaultAnchorId: "TD0",
    homeQ: [-0.25, 0.45, 0.0, 1.65, 0.0, 0.85, 0.0],
    anchors: [
      { id: "TD0", pos: [-0.08, 0.68, 0.0], axis: [0, 0, 1], supportId: "floor" },
      { id: "TL1", pos: [0.61, 0.15, 0.55], axis: [-1, 0, 0], supportId: "solar_tower" },
      { id: "TL2", pos: [0.61, 0.15, 1.30], axis: [-1, 0, 0], supportId: "solar_tower" },
      { id: "TR1", pos: [1.19, 0.15, 0.55], axis: [1, 0, 0], supportId: "solar_tower" },
      { id: "TR2", pos: [1.19, 0.15, 1.30], axis: [1, 0, 0], supportId: "solar_tower" },
    ],
    colliders: [
      { id: "floor", name: "Floor", type: "planeZ", z: -0.005 },
      { id: "solar_tower", name: "Solar Tower", type: "aabb", min: [0.63, -0.06, 0.0], max: [1.17, 0.36, 1.88] },
      { id: "leg_fl", name: "Tower Outrigger Leg", type: "cyl", p1: [0.63, -0.06, 0.26], p2: [0.18, -0.30, 0.0], r: 0.022 },
      { id: "leg_fr", name: "Tower Outrigger Leg", type: "cyl", p1: [1.17, -0.06, 0.26], p2: [1.62, -0.30, 0.0], r: 0.022 },
      { id: "leg_bl", name: "Tower Outrigger Leg", type: "cyl", p1: [0.63, 0.36, 0.26], p2: [0.18, 0.48, 0.0], r: 0.022 },
      { id: "leg_br", name: "Tower Outrigger Leg", type: "cyl", p1: [1.17, 0.36, 0.26], p2: [1.62, 0.48, 0.0], r: 0.022 },
      { id: "staging_post", name: "Staging Pedestal", type: "cyl", p1: [0.10, -0.58, 0.0], p2: [0.10, -0.58, 0.59], r: 0.038 },
      { id: "staging_cradle", name: "Staging Cradle", type: "aabb", min: [-0.11, -0.75, 0.575], max: [0.31, -0.41, 0.605] },
    ],
    graspables: [
      {
        id: "SOLAR_CUBE",
        name: "Solar-Panel Cube",
        homeCenter: [0.10, -0.58, 0.815],
        centerLocal: [0, 0, 0],
        halfExtents: [0.24, 0.19, 0.19],
        portLocalPos: [-0.24, 0, 0],
        portLocalAxis: [-1, 0, 0],
        targetReceptacleId: "TOWER_TOP",
      },
    ],
    receptacles: [
      {
        id: "TOWER_TOP",
        name: "Tower Top Bay",
        objectCenter: [0.90, 0.15, 2.085],
        portPos: [0.66, 0.15, 2.085],
      },
    ],
    signatureJob: [
      { cmd: "MOVE_WORLD", pos: [0.20, 0.15, 0.65], axis: [-1, 0, 0], swivel: -0.35, label: "Step 0: Clear Pedestal Toward Tower" },
      { cmd: "MOVE_ANCHOR", target: "TL1", swivel: -0.55, label: "Step 1: Dock Tip onto Lower Tower Port TL1" },
      { cmd: "SWAP_BASE", label: "Step 2: Swap Base -> TL1 (Climb onto Tower)" },
      { cmd: "MOVE_WORLD", pos: [-0.08, 0.68, 0.75], axis: [-1, 0, 0], swivel: 0.0, label: "Step 3: Lift Free Tip Clear Off Deck" },
      { cmd: "MOVE_ANCHOR", target: "TL2", swivel: 0.3, label: "Step 4: Dock Tip onto Upper Tower Port TL2" },
      { cmd: "SWAP_BASE", label: "Step 5: Swap Base -> TL2 (Upper Assembly Station)" },
      { cmd: "MOVE_WORLD", pos: [-0.25, -0.10, 1.35], axis: [-1, 0, 0], swivel: 0.35, label: "Step 6: Pull Clear Left of Tower" },
      { cmd: "MOVE_WORLD", pos: [-0.38, -0.58, 1.10], axis: [-1, 0, 0], swivel: 0.45, label: "Step 7: Swing Left of Staging Pedestal" },
      { cmd: "MOVE_WORLD", pos: [-0.30, -0.58, 0.815], axis: [-1, 0, 0], swivel: 0.45, label: "Step 8: Approach Staged Solar Cube (-X Side)" },
      { cmd: "MOVE_WORLD", pos: [-0.15, -0.58, 0.815], axis: [-1, 0, 0], swivel: 0.45, label: "Step 9: Align Grapple with Cube Port (<80 mm)" },
      { cmd: "GRASP", objectId: "SOLAR_CUBE", label: "Step 10: Physical Grasp & Latch Solar-Panel Cube" },
      { cmd: "MOVE_WORLD", pos: [-0.15, -0.58, 0.98], axis: [-1, 0, 0], swivel: 0.45, label: "Step 11a: Clear Cube Off Staging Cradle" },
      { cmd: "MOVE_WORLD", pos: [-0.24, -0.58, 2.15], axis: [-1, 0, 0], swivel: 0.35, label: "Step 11b: Lift Solar Cube Clear Above Tower Top" },
      { cmd: "MOVE_WORLD", pos: [0.42, -0.15, 2.25], axis: [-1, 0, 0], swivel: 0.15, label: "Step 13: Arc Over Top Bay (Collision-Free)" },
      { cmd: "MOVE_WORLD", pos: [0.66, 0.15, 2.085], axis: [-1, 0, 0], swivel: 0.0, label: "Step 14: Seat Cube onto Tower Top Bay" },
      { cmd: "RELEASE", label: "Step 15: Release & Lock Bay 5 onto Solar Tower" },
      { cmd: "MOVE_WORLD", pos: [0.35, -0.25, 2.10], axis: [-1, 0, 0], swivel: 0.0, label: "Step 16: Retract Clear Above Assembly" },
    ],
  },

  scene2: {
    id: "scene2",
    envBadge: "ENV: ORBITAL 0-G",
    gravity: 0.0,
    label: "Grasp Nut-Runner -> Service Panel -> Change to Camera",
    defaultAnchorId: "S0",
    homeQ: [1.15, 0.48, 0.0, 1.55, 0.0, 0.85, 0.0],
    anchors: [
      { id: "S0", pos: [0.0, 0.0, 0.0], axis: [0, 0, 1], supportId: "floor" },
      { id: "S1", pos: [0.75, 0.65, 0.0], axis: [0, 0, 1], supportId: "floor" },
      { id: "S2", pos: [1.45, 0.0, 0.0], axis: [0, 0, 1], supportId: "floor" },
      { id: "S3", pos: [2.05, 0.65, 0.85], axis: [-1, 0, 0], supportId: "avionics_wall" },
    ],
    colliders: [
      { id: "floor", name: "Truss Deck", type: "planeZ", z: -0.005 },
      { id: "avionics_wall", name: "Avionics Wall", type: "aabb", min: [2.04, -0.08, 0.0], max: [2.16, 0.74, 1.85] },
      { id: "tool_rack", name: "Tool Rack Base", type: "aabb", min: [0.52, -0.54, 0.0], max: [1.28, -0.36, 0.09] },
    ],
    graspables: [
      {
        id: "TOOL_DRIVER",
        name: "Nut-Runner Driver",
        colorHex: 0xf59e0b,
        kind: "driver",
        homeCenter: [0.65, -0.45, 0.32],
        centerLocal: [0, 0, -0.105],
        halfExtents: [0.036, 0.036, 0.090],
        portLocalPos: [0, 0, 0],
        portLocalAxis: [0, 0, 1],
        targetReceptacleId: "RACK_TOOL_DRIVER",
      },
      {
        id: "TOOL_GRIPPER",
        name: "Parallel Gripper",
        colorHex: 0x3b82f6,
        kind: "gripper",
        homeCenter: [0.90, -0.45, 0.32],
        centerLocal: [0, 0, -0.105],
        halfExtents: [0.036, 0.036, 0.090],
        portLocalPos: [0, 0, 0],
        portLocalAxis: [0, 0, 1],
        targetReceptacleId: "RACK_TOOL_GRIPPER",
      },
      {
        id: "TOOL_CAMERA",
        name: "Inspection Camera",
        colorHex: 0x06b6d4,
        kind: "camera",
        homeCenter: [1.15, -0.45, 0.32],
        centerLocal: [0, 0, -0.105],
        halfExtents: [0.036, 0.036, 0.090],
        portLocalPos: [0, 0, 0],
        portLocalAxis: [0, 0, 1],
        targetReceptacleId: "RACK_TOOL_CAMERA",
      },
    ],
    receptacles: [
      { id: "RACK_TOOL_DRIVER", name: "Nut-Runner Bay 1", objectCenter: [0.65, -0.45, 0.32], portPos: [0.65, -0.45, 0.32] },
      { id: "RACK_TOOL_GRIPPER", name: "Parallel Gripper Bay 2", objectCenter: [0.90, -0.45, 0.32], portPos: [0.90, -0.45, 0.32] },
      { id: "RACK_TOOL_CAMERA", name: "Camera Pod Bay 3", objectCenter: [1.15, -0.45, 0.32], portPos: [1.15, -0.45, 0.32] },
    ],
    bolts: [
      { id: "BOLT-1", pos: [2.02, 0.16, 0.48], done: false },
      { id: "BOLT-2", pos: [2.02, 0.48, 0.48], done: false },
      { id: "BOLT-3", pos: [2.02, 0.16, 0.95], done: false },
      { id: "BOLT-4", pos: [2.02, 0.48, 0.95], done: false },
    ],
    signatureJob: [
      { cmd: "MOVE_WORLD", pos: [0.75, 0.65, 0.35], axis: [0, 0, 1], swivel: 0.15, label: "Step 0: Elevate Clear Over Truss Toward S1" },
      { cmd: "MOVE_ANCHOR", target: "S1", swivel: 0.15, label: "Step 1: Dock Tip onto Socket S1" },
      { cmd: "SWAP_BASE", label: "Step 2: Swap Base -> S1" },
      { cmd: "MOVE_WORLD", pos: [0.65, -0.45, 0.56], axis: [0, 0, 1], swivel: 0.2, label: "Step 3: Approach Tool Bay 1 (Nut-Runner)" },
      { cmd: "MOVE_WORLD", pos: [0.65, -0.45, 0.33], axis: [0, 0, 1], swivel: 0.2, label: "Step 4: Align Grapple on Nut-Runner (<80 mm)" },
      { cmd: "GRASP", objectId: "TOOL_DRIVER", label: "Step 5: Grasp Rotary Nut-Runner Driver" },
      { cmd: "MOVE_WORLD", pos: [0.65, -0.45, 0.62], axis: [0, 0, 1], swivel: 0.2, label: "Step 6: Lift Nut-Runner Clear of Rack" },
      { cmd: "MOVE_WORLD", pos: [1.05, 0.05, 0.68], axis: [0, 0, 1], swivel: 0.25, label: "Step 7: Transit Toward Avionics Bay" },
      { cmd: "MOVE_WORLD", pos: [1.72, 0.16, 0.48], axis: [-1, 0, 0], swivel: -0.25, label: "Step 8: Engage Fastener BOLT-1" },
      { cmd: "SERVICE_BOLT", boltIdx: 0, label: "Step 9: Drive BOLT-1 to Torque Spec" },
      { cmd: "MOVE_WORLD", pos: [1.56, 0.32, 0.48], axis: [-1, 0, 0], swivel: 0.0, label: "Step 10: Pull Back Clear of Avionics Wall" },
      { cmd: "MOVE_WORLD", pos: [1.72, 0.48, 0.48], axis: [-1, 0, 0], swivel: 0.25, label: "Step 11: Engage Fastener BOLT-2" },
      { cmd: "SERVICE_BOLT", boltIdx: 1, label: "Step 11: Drive BOLT-2 to Torque Spec" },
      { cmd: "MOVE_WORLD", pos: [1.05, 0.05, 0.68], axis: [0, 0, 1], swivel: 0.25, label: "Step 12: Retract Clear of Avionics Wall" },
      { cmd: "MOVE_WORLD", pos: [0.65, -0.45, 0.58], axis: [0, 0, 1], swivel: 0.2, label: "Step 13: Position Over Bay 1" },
      { cmd: "MOVE_WORLD", pos: [0.65, -0.45, 0.33], axis: [0, 0, 1], swivel: 0.2, label: "Step 14: Seat Nut-Runner in Bay 1" },
      { cmd: "RELEASE", label: "Step 15: Release Nut-Runner into Bay 1" },
      { cmd: "MOVE_WORLD", pos: [0.65, -0.45, 0.52], axis: [0, 0, 1], swivel: 0.2, label: "Step 16: Clear Bay 1" },
      { cmd: "MOVE_WORLD", pos: [1.15, -0.45, 0.52], axis: [0, 0, 1], swivel: 0.2, label: "Step 17: Move Over Inspection Camera Bay 3" },
      { cmd: "MOVE_WORLD", pos: [1.15, -0.45, 0.33], axis: [0, 0, 1], swivel: 0.2, label: "Step 18: Align Grapple on Inspection Camera" },
      { cmd: "GRASP", objectId: "TOOL_CAMERA", label: "Step 19: Grasp Optical Inspection Camera" },
      { cmd: "MOVE_WORLD", pos: [1.15, -0.45, 0.62], axis: [0, 0, 1], swivel: 0.2, label: "Step 20: Lift Camera Clear of Rack" },
      { cmd: "MOVE_WORLD", pos: [1.62, 0.32, 0.72], axis: [-1, 0, 0], swivel: 0.2, label: "Step 21: Scan Serviced Avionics Panel" },
    ],
  },

  scene3: {
    id: "scene3",
    envBadge: "ENV: EARTH LAB 1-G",
    gravity: 9.81,
    label: "Grasp Calibration Block -> Clear Strut -> Datum Place",
    defaultAnchorId: "C1",
    homeQ: [0.0, 0.62, 0.0, 1.88, 0.0, 0.64, 0.0],
    anchors: [
      { id: "C0", pos: [0.05, 0.0, 0.0], axis: [0, 0, 1], supportId: "floor" },
      { id: "C1", pos: [0.85, 0.0, 0.0], axis: [0, 0, 1], supportId: "floor" },
      { id: "C2", pos: [1.65, 0.0, 0.0], axis: [0, 0, 1], supportId: "floor" },
    ],
    colliders: [
      { id: "floor", name: "Optical Bench", type: "planeZ", z: -0.005 },
      { id: "obstacle_post", name: "Obstacle Strut", type: "cyl", p1: [0.89, -0.52, 0.0], p2: [0.89, -0.52, 0.48], r: 0.036 },
      { id: "cone_1", name: "Datum Cone 1", type: "cyl", p1: [0.45, 0.48, 0.0], p2: [0.45, 0.48, 0.11], r: 0.040 },
      { id: "cone_2", name: "Datum Cone 2", type: "cyl", p1: [0.85, 0.48, 0.0], p2: [0.85, 0.48, 0.11], r: 0.040 },
      { id: "cone_3", name: "Datum Cone 3", type: "cyl", p1: [1.25, 0.48, 0.0], p2: [1.25, 0.48, 0.11], r: 0.040 },
    ],
    graspables: [
      {
        id: "CAL_CUBE",
        name: "Calibration Block",
        homeCenter: [0.50, -0.52, 0.205],
        centerLocal: [0, 0, -0.10],
        halfExtents: [0.08, 0.08, 0.08],
        portLocalPos: [0, 0, 0],
        portLocalAxis: [0, 0, 1],
        targetReceptacleId: "DATUM_PAD",
      },
    ],
    receptacles: [
      {
        id: "DATUM_PAD",
        name: "Target Datum Pad",
        objectCenter: [1.28, -0.52, 0.205],
        portPos: [1.28, -0.52, 0.205],
      },
    ],
    signatureJob: [
      { cmd: "MOVE_WORLD", pos: [0.50, -0.52, 0.44], axis: [0, 0, 1], swivel: -0.35, label: "Step 1: Approach Start Pad Above Block" },
      { cmd: "MOVE_WORLD", pos: [0.50, -0.52, 0.215], axis: [0, 0, 1], swivel: -0.35, label: "Step 2: Descend Within 80 mm Capture Envelope" },
      { cmd: "GRASP", objectId: "CAL_CUBE", label: "Step 3: Grasp & Lock Calibration Block" },
      { cmd: "MOVE_WORLD", pos: [0.50, -0.52, 0.44], axis: [0, 0, 1], swivel: -0.35, label: "Step 4a: Vertical Lift Off Start Pad" },
      { cmd: "MOVE_WORLD", pos: [0.50, -0.52, 0.74], axis: [0, 0, 1], swivel: -0.35, label: "Step 4b: Lift Clear Above Safety Obstacle Strut" },
      { cmd: "SWIVEL_SWEEP", fromDeg: -20.05, toDeg: -105, label: "Step 5a: 7-DOF Null-Space Swivel Out (-20° -> -105°, 0 mm Drift)" },
      { cmd: "SWIVEL_SWEEP", fromDeg: -105, toDeg: -20.05, label: "Step 5b: 7-DOF Null-Space Swivel Return (-105° -> -20°)" },
      { cmd: "MOVE_WORLD", pos: [1.28, -0.52, 0.74], axis: [0, 0, 1], swivel: -0.35, label: "Step 6: Transit Above Obstacle to Target Datum" },
      { cmd: "MOVE_WORLD", pos: [1.28, -0.52, 0.44], axis: [0, 0, 1], swivel: -0.20, label: "Step 7a: Descend Above Target Datum Pad" },
      { cmd: "MOVE_WORLD", pos: [1.28, -0.52, 0.215], axis: [0, 0, 1], swivel: -0.20, label: "Step 7b: Seat Calibration Block on Datum Pad" },
      { cmd: "RELEASE", label: "Step 8: Release Block onto Target Datum Pad" },
      { cmd: "MOVE_WORLD", pos: [1.28, -0.52, 0.55], axis: [0, 0, 1], swivel: 0.0, label: "Step 9: Retract to Standby Pose" },
    ],
  },
};

// =============================================================================
// 4. Robot Solid Capsules & Unified World Collision Checker
// =============================================================================
export function buildRobotColliders(q, baseMatArr) {
  const d = fkDetailed(q);
  const pBase = mat4Pos(mat4Mul(baseMatArr, d.base));
  const pSh = mat4Pos(mat4Mul(baseMatArr, d.linkEnd[0]));
  const pEl = mat4Pos(mat4Mul(baseMatArr, d.linkEnd[2]));
  const pWr = mat4Pos(mat4Mul(baseMatArr, d.linkEnd[4]));
  const pTip = mat4Pos(mat4Mul(baseMatArr, d.tip));

  return {
    pBase, pSh, pEl, pWr, pTip,
    links: [
      { key: "base", name: "Base Collar", p0: vLerp(pBase, pSh, 0.28), p1: pSh, r: 0.048 },
      { key: "upper", name: "Upper Arm", p0: pSh, p1: pEl, r: 0.050 },
      { key: "forearm", name: "Forearm", p0: pEl, p1: pWr, r: 0.050 },
      { key: "tip", name: "Free Tip", p0: pWr, p1: vLerp(pWr, pTip, 0.58), r: 0.042 },
    ],
  };
}

function distCapsuleToObstacle(cap, obs) {
  if (obs.type === "planeZ") {
    return Math.min(cap.p0[2], cap.p1[2]) - cap.r - obs.z;
  }
  if (obs.type === "aabb") {
    return distSegAABB(cap.p0, cap.p1, obs.min, obs.max) - cap.r;
  }
  if (obs.type === "cyl") {
    return distSegSeg(cap.p0, cap.p1, obs.p1, obs.p2) - (cap.r + obs.r);
  }
  return Infinity;
}

function distOBBToObstacle(obb, obs) {
  if (obs.type === "planeZ") {
    return distOBBPlaneZ(obb, obs.z);
  }
  if (obs.type === "aabb") {
    return distOBBAABB(obb, obs.min, obs.max);
  }
  if (obs.type === "cyl") {
    return distOBBCapsule(obb, obs.p1, obs.p2, obs.r);
  }
  return Infinity;
}

/**
 * Check full 3D solid-body collisions:
 *  - Robot link capsules vs floor/bench, scene structures, and unheld objects
 *  - Free Tip outer face vs floor/bench & structures (with 80 mm port/socket dock allowance)
 *  - Self-collision between non-adjacent robot links & extreme elbow folding
 *  - Currently held object OBB vs scene structures & proximal robot links
 */
export function checkWorldCollision({
  sceneId,
  q,
  baseMatArr,
  activeAnchorId,
  heldObjectId = null,
  unheldObjects = [], // [{ id, name, worldMatrixArr, centerLocal, halfExtents, portWorldPos }]
}) {
  const spec = SCENE_SPECS[sceneId];
  const rc = buildRobotColliders(q, baseMatArr);
  const activeAnchor = spec.anchors.find((a) => a.id === activeAnchorId);
  const baseSupportId = activeAnchor ? activeAnchor.supportId : null;

  // Check if Free Tip is within 80 mm docking/grasping allowance of a non-base socket or object port
  let tipNearSocketSupportId = null;
  for (const a of spec.anchors) {
    if (a.id === activeAnchorId) continue;
    if (vLen(vSub(rc.pTip, a.pos)) <= GRASP_PROXIMITY_M + 0.005) {
      tipNearSocketSupportId = a.supportId;
      break;
    }
  }
  const tipNearObjIds = new Set();
  for (const obj of unheldObjects) {
    if (vLen(vSub(rc.pTip, obj.portWorldPos)) <= GRASP_PROXIMITY_M + 0.005) {
      tipNearObjIds.add(obj.id);
    }
  }

  let bestClearance = Infinity;
  let worstHit = null;
  const record = (clr, robotPart, obstacleName, obstacleId) => {
    if (clr < bestClearance) bestClearance = clr;
    if (clr < 0 && (!worstHit || clr < worstHit.clearance)) {
      worstHit = { clearance: clr, robotPart, obstacleName, obstacleId };
    }
  };

  // 1. Robot links vs static scene colliders
  for (const link of rc.links) {
    for (const obs of spec.colliders) {
      if (link.key === "base" && obs.id === baseSupportId) continue;
      if (link.key === "tip" && obs.id === tipNearSocketSupportId) continue;
      const clr = distCapsuleToObstacle(link, obs);
      record(clr, link.name, obs.name, obs.id);
    }
  }

  // Additional Free Tip mating-face check against floor/non-docked structures
  const floorObs = spec.colliders.find((c) => c.type === "planeZ");
  if (floorObs && tipNearSocketSupportId !== floorObs.id) {
    const clrTipFloor = rc.pTip[2] - 0.003 - floorObs.z;
    record(clrTipFloor, "Free Tip", floorObs.name, floorObs.id);
  }

  // 2. Robot links vs unheld graspable objects (dynamic OBBs)
  for (const uo of unheldObjects) {
    const obb = obbFromWorldAndSpec(uo.worldMatrixArr, uo);
    obb._centerLocal = uo.centerLocal;
    for (const link of rc.links) {
      if (link.key === "tip" && tipNearObjIds.has(uo.id)) continue;
      const clr = distOBBCapsule(obb, link.p0, link.p1, link.r);
      record(clr, link.name, uo.name, uo.id);
    }
  }

  // 3. Self-collision checks (non-adjacent links + extreme elbow folding)
  record(distSegSeg(rc.links[0].p0, rc.links[0].p1, rc.links[2].p0, rc.links[2].p1) - (0.048 + 0.050), "Base Collar", "Forearm (Self)", "self");
  record(distSegSeg(rc.links[0].p0, rc.links[0].p1, rc.links[3].p0, rc.links[3].p1) - (0.048 + 0.042), "Base Collar", "Free Tip (Self)", "self");
  record(distSegSeg(rc.links[1].p0, rc.links[1].p1, rc.links[3].p0, rc.links[3].p1) - (0.050 + 0.042), "Upper Arm", "Free Tip (Self)", "self");
  const upTrimEnd = vLerp(rc.pSh, rc.pEl, 0.78);
  const foreTrimStart = vLerp(rc.pEl, rc.pWr, 0.22);
  record(distSegSeg(rc.pSh, upTrimEnd, foreTrimStart, rc.pWr) - 0.092, "Upper Arm", "Forearm Fold (Self)", "self");

  // 4. Currently HELD object OBB vs scene structures & proximal robot links
  if (heldObjectId) {
    const hSpec = spec.graspables.find((g) => g.id === heldObjectId);
    if (hSpec) {
      const tipWorld = mat4Mul(baseMatArr, fk(q));
      const portLocal = anchorFrameArr(hSpec.portLocalPos, hSpec.portLocalAxis);
      const T_obj = mat4Mul(tipWorld, mat4Inverse(portLocal));
      const obb = obbFromWorldAndSpec(T_obj, hSpec);
      obb._centerLocal = hSpec.centerLocal;

      // Held object touches its own support pedestal when docked/released at receptacle or staging
      const objPortWorld = mat4Pos(tipWorld);
      const nearOwnDock =
        vLen(vSub(objPortWorld, hSpec.homeCenter)) < 0.30 ||
        spec.receptacles.some((r) => r.id === hSpec.targetReceptacleId && vLen(vSub(objPortWorld, r.portPos)) <= GRASP_PROXIMITY_M + 0.01);

      for (const obs of spec.colliders) {
        if (nearOwnDock && (obs.id === "staging_cradle" || obs.id === "solar_tower" || obs.id === "tool_rack")) {
          // Allow millimeter-flush seating inside target/staging dock while still catching deep penetration (>12 mm)
          const clr = distOBBToObstacle(obb, obs);
          record(clr + 0.012, hSpec.name, obs.name, obs.id);
          continue;
        }
        const clr = distOBBToObstacle(obb, obs);
        record(clr, hSpec.name, obs.name, obs.id);
      }
      // Held object vs proximal robot Base Collar & Upper Arm
      for (const idx of [0, 1]) {
        const link = rc.links[idx];
        const clr = distOBBCapsule(obb, link.p0, link.p1, link.r);
        record(clr, hSpec.name, `${link.name} (Self)`, "self");
      }
    }
  }

  return {
    collided: worstHit !== null,
    minClearance: bestClearance,
    robotPart: worstHit ? worstHit.robotPart : "",
    obstacleName: worstHit ? worstHit.obstacleName : "",
    obstacleId: worstHit ? worstHit.obstacleId : "",
  };
}

// =============================================================================
// 5. Collision-Aware Pure-JS IK Solver Helper (Shared by App & Verification)
// =============================================================================
export function ikToWorldPose(pos, axis, baseMatArr, swivelRad = 0, fallbackSeed = [0, 0, 0, 0, 0, 0, 0], collisionOpts = null) {
  const T_w_target = anchorFrameArr(pos, axis);
  const T_rel = mat4Mul(mat4Inverse(baseMatArr), T_w_target);
  const swivels = [swivelRad, 0, 0.35, -0.35, 0.75, -0.75, 1.2, -1.2, 1.6, -1.6, 2.2, -2.2, 2.8, -2.8];

  const jointDist = (q) => q.reduce((acc, v, i) => acc + (v - fallbackSeed[i]) ** 2, 0);
  let bestSafe = null;
  let bestSafeCost = Infinity;
  let bestAny = null;
  let bestAnyCost = Infinity;

  for (const sw of swivels) {
    for (const branch of [1, -1]) {
      const qAn = analyticalIK(T_rel, sw, branch);
      if (!qAn) continue;
      const distCost = jointDist(qAn) + (sw === swivelRad ? 0 : 0.25);
      if (distCost < bestAnyCost) {
        bestAnyCost = distCost;
        bestAny = qAn;
      }
      if (!collisionOpts) continue;
      let pathSafe = true;
      for (let k = 1; k <= 10; k++) {
        const u = k / 10;
        const qi = fallbackSeed.map((v, j) => v + u * (qAn[j] - v));
        if (checkWorldCollision({ ...collisionOpts, q: qi, baseMatArr }).collided) {
          pathSafe = false;
          break;
        }
      }
      if (pathSafe && distCost < bestSafeCost) {
        bestSafeCost = distCost;
        bestSafe = qAn;
      }
    }
  }
  if (bestSafe) return bestSafe;
  if (bestAny) return bestAny;
  const sol = solveIK(T_rel, fallbackSeed, 100);
  return sol.converged ? sol.q : null;
}

export function runSignatureVerificationForScene(sceneId, samplesPerSegment = 50) {
  const spec = SCENE_SPECS[sceneId];
  let anchorId = spec.defaultAnchorId;
  let baseMatArr = anchorFrameArr(
    spec.anchors.find((a) => a.id === anchorId).pos,
    spec.anchors.find((a) => a.id === anchorId).axis
  );
  let q = [...spec.homeQ];
  let heldObjectId = null;

  // Dynamic unheld object poses (unrotated world frames)
  const objPoses = {};
  spec.graspables.forEach((g) => {
    objPoses[g.id] = translationArr(g.homeCenter);
  });

  const getUnheld = () =>
    spec.graspables
      .filter((g) => g.id !== heldObjectId)
      .map((g) => ({
        id: g.id,
        name: g.name,
        worldMatrixArr: objPoses[g.id],
        centerLocal: g.centerLocal,
        halfExtents: g.halfExtents,
        portWorldPos: mat4Pos(mat4Mul(objPoses[g.id], anchorFrameArr(g.portLocalPos, g.portLocalAxis))),
      }));

  let collisions = 0;
  let minClearance = Infinity;
  let samplesChecked = 0;
  const failures = [];

  for (let idx = 0; idx < spec.signatureJob.length; idx++) {
    const step = spec.signatureJob[idx];
    const colBaseOpts = {
      sceneId,
      activeAnchorId: anchorId,
      heldObjectId,
      unheldObjects: getUnheld(),
    };

    if (step.cmd === "MOVE_ANCHOR" || step.cmd === "MOVE_WORLD") {
      const targetAnc = step.cmd === "MOVE_ANCHOR" ? spec.anchors.find((a) => a.id === step.target) : null;
      const pos = targetAnc ? targetAnc.pos : step.pos;
      const axis = targetAnc ? targetAnc.axis : step.axis;
      const qGoal = ikToWorldPose(pos, axis, baseMatArr, step.swivel || 0, q, colBaseOpts);
      if (!qGoal) {
        failures.push(`Step ${idx + 1} (${step.label}): Unreachable IK`);
        collisions++;
        continue;
      }
      for (let s = 1; s <= samplesPerSegment; s++) {
        const u = s / samplesPerSegment;
        const qi = q.map((v, j) => v + u * (qGoal[j] - v));
        const res = checkWorldCollision({ ...colBaseOpts, q: qi, baseMatArr });
        samplesChecked++;
        minClearance = Math.min(minClearance, res.minClearance);
        if (res.collided) {
          collisions++;
          failures.push(`Step ${idx + 1} sample ${s}: ${res.robotPart} vs ${res.obstacleName} (${(res.minClearance * 1000).toFixed(1)} mm)`);
        }
      }
      q = qGoal;
    } else if (step.cmd === "SWIVEL_SWEEP") {
      const T_lock = fk(q);
      const br = q[3] >= 0 ? 1 : -1;
      for (let s = 1; s <= samplesPerSegment; s++) {
        const deg = step.fromDeg + (s / samplesPerSegment) * (step.toDeg - step.fromDeg);
        const qi = analyticalIK(T_lock, (deg * Math.PI) / 180.0, br) || analyticalIK(T_lock, (deg * Math.PI) / 180.0, -br);
        if (!qi) {
          failures.push(`Step ${idx + 1} swivel ${deg.toFixed(1)} deg: Unreachable`);
          collisions++;
          continue;
        }
        const maxJumpDeg = Math.max(...qi.map((v, j) => (Math.abs(v - q[j]) * 180) / Math.PI));
        if (maxJumpDeg > 10.0) {
          failures.push(`Step ${idx + 1} sample ${s}: Joint jump ${maxJumpDeg.toFixed(1)} deg > 10 deg`);
          collisions++;
        }
        const res = checkWorldCollision({ ...colBaseOpts, q: qi, baseMatArr });
        samplesChecked++;
        minClearance = Math.min(minClearance, res.minClearance);
        if (res.collided) {
          collisions++;
          failures.push(`Step ${idx + 1} swivel ${deg.toFixed(1)} deg: ${res.robotPart} vs ${res.obstacleName}`);
        }
        q = qi;
      }
    } else if (step.cmd === "SWAP_BASE") {
      if (heldObjectId) {
        failures.push(`Step ${idx + 1} SWAP_BASE: Still holding ${heldObjectId}`);
        collisions++;
        continue;
      }
      const pTip = mat4Pos(mat4Mul(baseMatArr, fk(q)));
      let best = null, bd = Infinity;
      for (const a of spec.anchors) {
        if (a.id === anchorId) continue;
        const d = vLen(vSub(pTip, a.pos));
        if (d < bd) { bd = d; best = a; }
      }
      if (!best || bd > GRASP_PROXIMITY_M) {
        failures.push(`Step ${idx + 1} SWAP_BASE: Tip distance ${(bd * 1000).toFixed(1)} mm > 80 mm`);
        collisions++;
      } else {
        anchorId = best.id;
        baseMatArr = anchorFrameArr(best.pos, best.axis);
        q = swapBaseState(q);
      }
    } else if (step.cmd === "GRASP") {
      const pTip = mat4Pos(mat4Mul(baseMatArr, fk(q)));
      const target = getUnheld().find((u) => !step.objectId || u.id === step.objectId);
      const d = target ? vLen(vSub(pTip, target.portWorldPos)) : Infinity;
      if (!target || d >= GRASP_PROXIMITY_M) {
        failures.push(`Step ${idx + 1} GRASP: Distance ${(d * 1000).toFixed(1)} mm >= 80 mm`);
        collisions++;
      } else {
        heldObjectId = target.id;
      }
    } else if (step.cmd === "RELEASE") {
      if (!heldObjectId) {
        failures.push(`Step ${idx + 1} RELEASE: Nothing held`);
        collisions++;
      } else {
        const hSpec = spec.graspables.find((g) => g.id === heldObjectId);
        const rec = spec.receptacles.find((r) => r.id === hSpec.targetReceptacleId);
        const pTip = mat4Pos(mat4Mul(baseMatArr, fk(q)));
        const dRec = rec ? vLen(vSub(pTip, rec.portPos)) : Infinity;
        if (!rec || dRec >= GRASP_PROXIMITY_M) {
          failures.push(`Step ${idx + 1} RELEASE: Receptacle distance ${(dRec * 1000).toFixed(1)} mm >= 80 mm`);
          collisions++;
        } else {
          objPoses[heldObjectId] = translationArr(rec.objectCenter);
          heldObjectId = null;
        }
      }
    }
  }

  return {
    sceneId,
    stepsTested: spec.signatureJob.length,
    samplesChecked,
    minClearanceMm: Number((minClearance * 1000).toFixed(1)),
    collisions,
    failures,
  };
}
