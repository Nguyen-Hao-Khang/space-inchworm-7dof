// 7-DOF Symmetric S-R-S Space Inchworm Kinematics & Real-Time Web Estimator
// Exact link lengths matching docs/math-spec.md & inchworm.urdf:
// L_BASE = 0.10 m, L_UPPER = 0.90 m, L_FORE = 0.90 m, L_EE = 0.10 m (Total = 2.00 m)

export const L_BASE = 0.10;
export const L_UPPER = 0.90;
export const L_FORE = 0.90;
export const L_EE = 0.10;

export const JOINT_META = [
  { id: "J1", name: "Base Roll", type: "ROLL", limitDeg: 170 },
  { id: "J2", name: "Shoulder Pitch", type: "PITCH", limitDeg: 160 },
  { id: "J3", name: "Upper Roll", type: "ROLL", limitDeg: 170 },
  { id: "J4", name: "Elbow Pitch", type: "PITCH", limitDeg: 160 },
  { id: "J5", name: "Forearm Roll", type: "ROLL", limitDeg: 170 },
  { id: "J6", name: "Wrist Pitch", type: "PITCH", limitDeg: 160 },
  { id: "J7", name: "Tip Roll", type: "ROLL", limitDeg: 170 },
];

export const Q_LIMITS_DEG = JOINT_META.map((j) => j.limitDeg);
export const Q_LIMITS_RAD = Q_LIMITS_DEG.map((d) => (d * Math.PI) / 180.0);

const ALPHA = [0, -Math.PI / 2, Math.PI / 2, -Math.PI / 2, Math.PI / 2, -Math.PI / 2, Math.PI / 2];
const D_OFF = [L_BASE, 0, L_UPPER, 0, L_FORE, 0, 0];

export function mat4Eye() {
  const M = new Float64Array(16);
  M[0] = M[5] = M[10] = M[15] = 1;
  return M;
}

export function mat4Mul(A, B) {
  const C = new Float64Array(16);
  for (let r = 0; r < 4; r++) {
    for (let c = 0; c < 4; c++) {
      let s = 0;
      for (let k = 0; k < 4; k++) s += A[r * 4 + k] * B[k * 4 + c];
      C[r * 4 + c] = s;
    }
  }
  return C;
}

export function mat4Rx(a) {
  const c = Math.cos(a), s = Math.sin(a);
  const M = mat4Eye();
  M[5] = c; M[6] = -s;
  M[9] = s; M[10] = c;
  return M;
}

export function mat4Rz(a) {
  const c = Math.cos(a), s = Math.sin(a);
  const M = mat4Eye();
  M[0] = c; M[1] = -s;
  M[4] = s; M[5] = c;
  return M;
}

export function mat4Tz(d) {
  const M = mat4Eye();
  M[11] = d;
  return M;
}

export function mat4Inverse(T) {
  const inv = mat4Eye();
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      inv[r * 4 + c] = T[c * 4 + r];
    }
  }
  const px = T[3], py = T[7], pz = T[11];
  inv[3] = -(inv[0] * px + inv[1] * py + inv[2] * pz);
  inv[7] = -(inv[4] * px + inv[5] * py + inv[6] * pz);
  inv[11] = -(inv[8] * px + inv[9] * py + inv[10] * pz);
  return inv;
}

/**
 * Returns detailed intermediate frames for accurate mechanical CAD rendering:
 * - base: T_0 (active grapple base)
 * - pre[0..6]: frame just BEFORE joint i rotation Rz(q_i) (local Z is exact joint i rotation axis)
 * - post[0..6]: frame just AFTER joint i rotation Rz(q_i), BEFORE link translation Tz(d_i)
 * - linkEnd[0..6]: frame AFTER Tz(d_i)
 * - tip: T_tip (free grapple frame with Rx(pi) symmetric convention)
 */
export function fkDetailed(q) {
  const base = mat4Eye();
  const pre = [];
  const post = [];
  const linkEnd = [];
  let T = mat4Eye();
  for (let i = 0; i < 7; i++) {
    const T_pre = mat4Mul(T, mat4Rx(ALPHA[i]));
    const T_post = mat4Mul(T_pre, mat4Rz(q[i]));
    const T_end = D_OFF[i] !== 0 ? mat4Mul(T_post, mat4Tz(D_OFF[i])) : T_post;
    pre.push(T_pre);
    post.push(T_post);
    linkEnd.push(T_end);
    T = T_end;
  }
  const tip = mat4Mul(mat4Mul(T, mat4Tz(L_EE)), mat4Rx(Math.PI));
  return { base, pre, post, linkEnd, tip };
}

export function fkChain(q) {
  const d = fkDetailed(q);
  return [d.base, ...d.linkEnd, d.tip];
}

export function fk(q) {
  return fkDetailed(q).tip;
}

export function extractPoseRPY(T) {
  const x = T[3], y = T[7], z = T[11];
  const sy = Math.hypot(T[0], T[4]);
  let roll, pitch, yaw;
  if (sy > 1e-6) {
    roll = Math.atan2(T[9], T[10]);
    pitch = Math.atan2(-T[8], sy);
    yaw = Math.atan2(T[4], T[0]);
  } else {
    roll = Math.atan2(-T[6], T[5]);
    pitch = Math.atan2(-T[8], sy);
    yaw = 0;
  }
  return { x, y, z, roll, pitch, yaw };
}

export function poseFromRPY(x, y, z, roll, pitch, yaw) {
  const cr = Math.cos(roll), sr = Math.sin(roll);
  const cp = Math.cos(pitch), sp = Math.sin(pitch);
  const cy = Math.cos(yaw), sy = Math.sin(yaw);
  const T = mat4Eye();
  T[0] = cy * cp;
  T[1] = cy * sp * sr - sy * cr;
  T[2] = cy * sp * cr + sy * sr;
  T[3] = x;
  T[4] = sy * cp;
  T[5] = sy * sp * sr + cy * cr;
  T[6] = sy * sp * cr - cy * sr;
  T[7] = y;
  T[8] = -sp;
  T[9] = cp * sr;
  T[10] = cp * cr;
  T[11] = z;
  return T;
}

export function poseError6(T_cur, T_d) {
  const ep = [T_d[3] - T_cur[3], T_d[7] - T_cur[7], T_d[11] - T_cur[11]];
  const R = new Float64Array(9);
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      R[r * 3 + c] =
        T_d[r * 4 + 0] * T_cur[c * 4 + 0] +
        T_d[r * 4 + 1] * T_cur[c * 4 + 1] +
        T_d[r * 4 + 2] * T_cur[c * 4 + 2];
    }
  }
  const er = [
    0.5 * (R[7] - R[5]),
    0.5 * (R[2] - R[6]),
    0.5 * (R[3] - R[1]),
  ];
  return [ep[0], ep[1], ep[2], er[0], er[1], er[2]];
}

export function spatialJacobian(q) {
  const d = fkDetailed(q);
  const p_tip = [d.tip[3], d.tip[7], d.tip[11]];
  const J = Array.from({ length: 6 }, () => new Float64Array(7));
  for (let i = 0; i < 7; i++) {
    const Ti = d.pre[i];
    const zi = [Ti[2], Ti[6], Ti[10]];
    const pi = [Ti[3], Ti[7], Ti[11]];
    const rx = p_tip[0] - pi[0];
    const ry = p_tip[1] - pi[1];
    const rz = p_tip[2] - pi[2];
    J[0][i] = zi[1] * rz - zi[2] * ry;
    J[1][i] = zi[2] * rx - zi[0] * rz;
    J[2][i] = zi[0] * ry - zi[1] * rx;
    J[3][i] = zi[0];
    J[4][i] = zi[1];
    J[5][i] = zi[2];
  }
  return J;
}

function solveLinear6(A, b) {
  const M = A.map((row, i) => [...row, b[i]]);
  for (let col = 0; col < 6; col++) {
    let piv = col;
    for (let r = col + 1; r < 6; r++) {
      if (Math.abs(M[r][col]) > Math.abs(M[piv][col])) piv = r;
    }
    [M[col], M[piv]] = [M[piv], M[col]];
    const diag = M[col][col] || 1e-12;
    for (let r = col + 1; r < 6; r++) {
      const f = M[r][col] / diag;
      for (let c = col; c < 7; c++) M[r][c] -= f * M[col][c];
    }
  }
  const x = new Float64Array(6);
  for (let r = 5; r >= 0; r--) {
    let s = M[r][6];
    for (let c = r + 1; c < 6; c++) s -= M[r][c] * x[c];
    x[r] = s / (M[r][r] || 1e-12);
  }
  return x;
}

export function manipulability(q) {
  const J = spatialJacobian(q);
  const JJt = Array.from({ length: 6 }, () => new Float64Array(6));
  for (let r = 0; r < 6; r++) {
    for (let c = 0; c < 6; c++) {
      let s = 0;
      for (let k = 0; k < 7; k++) s += J[r][k] * J[c][k];
      JJt[r][c] = s;
    }
  }
  const M = JJt.map((row) => [...row]);
  let det = 1;
  for (let col = 0; col < 6; col++) {
    let piv = col;
    for (let r = col + 1; r < 6; r++) {
      if (Math.abs(M[r][col]) > Math.abs(M[piv][col])) piv = r;
    }
    if (piv !== col) {
      [M[col], M[piv]] = [M[piv], M[col]];
      det = -det;
    }
    det *= M[col][col];
    if (Math.abs(M[col][col]) < 1e-14) return 0;
    for (let r = col + 1; r < 6; r++) {
      const f = M[r][col] / M[col][col];
      for (let c = col; c < 6; c++) M[r][c] -= f * M[col][c];
    }
  }
  return Math.sqrt(Math.max(0, det));
}

export function solveIK(T_d, q_seed, maxIter = 50) {
  const q = [...q_seed];
  const lam2 = 1e-3;
  for (let it = 0; it < maxIter; it++) {
    const T = fk(q);
    const e = poseError6(T, T_d);
    const errNorm = Math.hypot(...e);
    if (errNorm < 1e-4) return { q, converged: true, err: errNorm };
    const J = spatialJacobian(q);
    const JJt = Array.from({ length: 6 }, () => new Float64Array(6));
    for (let r = 0; r < 6; r++) {
      for (let c = 0; c < 6; c++) {
        let s = r === c ? lam2 : 0;
        for (let k = 0; k < 7; k++) s += J[r][k] * J[c][k];
        JJt[r][c] = s;
      }
    }
    const y = solveLinear6(JJt, e);
    for (let i = 0; i < 7; i++) {
      let dq = 0;
      for (let r = 0; r < 6; r++) dq += J[r][i] * y[r];
      q[i] = Math.max(-Q_LIMITS_RAD[i], Math.min(Q_LIMITS_RAD[i], q[i] + 0.65 * dq));
    }
  }
  const T_end = fk(q);
  const errEnd = Math.hypot(...poseError6(T_end, T_d));
  return { q, converged: errEnd < 5e-3, err: errEnd };
}

export function analyticalIK(T_d, swivel = 0, elbowBranch = 1) {
  const S = [0, 0, L_BASE];
  const W = [
    T_d[3] + L_EE * T_d[2],
    T_d[7] + L_EE * T_d[6],
    T_d[11] + L_EE * T_d[10],
  ];
  const u = [W[0] - S[0], W[1] - S[1], W[2] - S[2]];
  const delta = Math.hypot(...u);
  if (delta < 1e-5 || delta > L_UPPER + L_FORE - 1e-4) return null;

  const cosQ4 = Math.max(-1, Math.min(1, (delta * delta - L_UPPER * L_UPPER - L_FORE * L_FORE) / (2 * L_UPPER * L_FORE)));
  const q4 = elbowBranch * Math.acos(cosQ4);
  const uHat = u.map((v) => v / delta);
  const ref = Math.abs(uHat[2]) < 0.99 ? [0, 0, 1] : [1, 0, 0];
  const dotRU = ref[0] * uHat[0] + ref[1] * uHat[1] + ref[2] * uHat[2];
  let e1 = [ref[0] - dotRU * uHat[0], ref[1] - dotRU * uHat[1], ref[2] - dotRU * uHat[2]];
  const n1 = Math.hypot(...e1);
  e1 = e1.map((v) => v / n1);
  const e2 = [
    uHat[1] * e1[2] - uHat[2] * e1[1],
    uHat[2] * e1[0] - uHat[0] * e1[2],
    uHat[0] * e1[1] - uHat[1] * e1[0],
  ];
  const nPhi = e1.map((v, i) => Math.cos(swivel) * v + Math.sin(swivel) * e2[i]);
  const cosAs = Math.max(-1, Math.min(1, (delta * delta + L_UPPER * L_UPPER - L_FORE * L_FORE) / (2 * delta * L_UPPER)));
  const sinAs = Math.sqrt(Math.max(0, 1 - cosAs * cosAs));
  let z3 = uHat.map((v, i) => cosAs * v + sinAs * nPhi[i]);
  const nz3 = Math.hypot(...z3);
  z3 = z3.map((v) => v / nz3);

  const sinQ4 = Math.sin(q4);
  let x3;
  if (Math.abs(sinQ4) > 1e-6) {
    const k = L_UPPER + L_FORE * Math.cos(q4);
    x3 = u.map((v, i) => (v - k * z3[i]) / (L_FORE * sinQ4));
    const dxz = x3[0] * z3[0] + x3[1] * z3[1] + x3[2] * z3[2];
    x3 = x3.map((v, i) => v - dxz * z3[i]);
    const nx3 = Math.hypot(...x3);
    x3 = x3.map((v) => v / nx3);
  } else {
    x3 = nPhi;
  }
  const y3 = [
    z3[1] * x3[2] - z3[2] * x3[1],
    z3[2] * x3[0] - z3[0] * x3[2],
    z3[0] * x3[1] - z3[1] * x3[0],
  ];

  const rotToZyz = (R) => {
    const sb = Math.hypot(R[2], R[5]);
    const cb = R[8];
    const beta = Math.atan2(sb, cb);
    if (sb > 1e-8) {
      return [Math.atan2(R[5], R[2]), beta, Math.atan2(R[7], -R[6])];
    }
    return [0, beta, Math.atan2(R[3], R[0])];
  };

  const R03 = [
    x3[0], y3[0], z3[0],
    x3[1], y3[1], z3[1],
    x3[2], y3[2], z3[2],
  ];
  const [q1, q2, q3] = rotToZyz(R03);

  const R07 = [
    T_d[0], -T_d[1], -T_d[2],
    T_d[4], -T_d[5], -T_d[6],
    T_d[8], -T_d[9], -T_d[10],
  ];
  const c4 = Math.cos(-q4), s4 = Math.sin(-q4);
  const Ry = [c4, 0, s4, 0, 1, 0, -s4, 0, c4];
  const mul3 = (A, B) => {
    const C = new Float64Array(9);
    for (let r = 0; r < 3; r++)
      for (let c = 0; c < 3; c++)
        for (let k = 0; k < 3; k++) C[r * 3 + c] += A[r * 3 + k] * B[k * 3 + c];
    return C;
  };
  const R03T = [R03[0], R03[3], R03[6], R03[1], R03[4], R03[7], R03[2], R03[5], R03[8]];
  const R47 = mul3(Ry, mul3(R03T, R07));
  const [q5, q6, q7] = rotToZyz(R47);

  const wrap = (a) => ((a + Math.PI) % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI) - Math.PI;
  const q = [q1, q2, q3, q4, q5, q6, q7].map(wrap);
  for (let i = 0; i < 7; i++) {
    if (Math.abs(q[i]) > Q_LIMITS_RAD[i]) return null;
  }
  return q;
}

export function swapBaseState(q) {
  // Proposition 1: q' = P_rev * q (exact symmetric 7-DOF chain reversal)
  return [...q].reverse();
}

export function isWithinLimits(q) {
  for (let i = 0; i < 7; i++) {
    if (Math.abs(q[i]) > Q_LIMITS_RAD[i] - 0.01) return false;
  }
  return true;
}

export function estimateBaseWrench(q, dq, reactionAware = true) {
  const speed = Math.hypot(...dq);
  const w = manipulability(q);
  const baseScale = 14.0 + 38.0 * speed + (w < 0.08 ? 22.0 : 0.0);
  const factor = reactionAware ? 0.52 : 1.0;
  return {
    forceN: baseScale * factor,
    momentNm: baseScale * 0.78 * factor,
  };
}
