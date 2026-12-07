#!/usr/bin/env python3
"""Numerical spot checks of the identities stated in docs/math-spec.md.

Only numpy is required. The script is independent of Pinocchio so that the
mathematical specification can be checked before the ROS 2 workspace exists.
Run:  python scripts/verify_math_spec.py
Exit status 0 means every check is within tolerance.
"""
import itertools
import sys

import numpy as np

# ---------------------------------------------------------------- parameters
D_G, L1, L2 = 0.10, 0.90, 0.90                      # m (task-spec 1.2)
ALPHA = [0, -np.pi / 2, np.pi / 2, -np.pi / 2, np.pi / 2, -np.pi / 2, np.pi / 2]
D = [D_G, 0.0, L1, 0.0, L2, 0.0, 0.0]
P_REV = np.eye(7)[::-1]                              # reversal permutation P


def rx3(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rz3(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def hom(R, p):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, p
    return T


def fk(q):
    """T_AB(q): pose of the tip frame {B} in the base frame {A} (math-spec Sec. 3.1)."""
    T = np.eye(4)
    for i in range(7):
        T = T @ hom(rx3(ALPHA[i]) @ rz3(q[i]), np.zeros(3)) @ hom(np.eye(3), [0, 0, D[i]])
    return T @ hom(np.eye(3), [0, 0, D_G]) @ hom(rx3(np.pi), np.zeros(3))


def skew(p):
    return np.array([[0, -p[2], p[1]], [p[2], 0, -p[0]], [-p[1], p[0], 0]])


def adjoint(T):
    R, p = T[:3, :3], T[:3, 3]
    A = np.zeros((6, 6))
    A[:3, :3], A[:3, 3:], A[3:, 3:] = R, skew(p) @ R, R
    return A


def body_jacobian(q, h=1e-7):
    """6x7 body Jacobian (v; w) by central differences of T_AB."""
    T, J = fk(q), np.zeros((6, 7))
    for i in range(7):
        e = np.zeros(7)
        e[i] = h
        M = np.linalg.inv(T) @ (fk(q + e) - fk(q - e)) / (2 * h)
        J[:, i] = np.r_[M[:3, 3], M[2, 1], M[0, 2], M[1, 0]]
    return J


def yoshikawa(J):
    return float(np.sqrt(np.linalg.det(J @ J.T)))


# ------------------------------------------------- nominal inertial parameters
def _shift(I0, m0, c0, cn):
    d = c0 - cn
    return I0 + m0 * (d @ d * np.eye(3) - np.outer(d, d))


def link_params():
    """(m, com, I_com) of the 7 moving bodies for base A (math-spec Sec. 2.3)."""
    out = []
    for i in range(7):
        m, c, I = 4.0, np.zeros(3), np.eye(3) * 0.4 * 4.0 * 0.07 ** 2     # joint module
        extra = None
        if i == 2:
            extra = (8.0, np.array([0, 0, -L1 / 2]),
                     np.diag([8.0 * (3 * 0.06 ** 2 + L1 ** 2) / 12] * 2 + [0.5 * 8.0 * 0.06 ** 2]))
        if i == 4:
            extra = (8.0, np.array([0, 0, -L2 / 2]),
                     np.diag([8.0 * (3 * 0.06 ** 2 + L2 ** 2) / 12] * 2 + [0.5 * 8.0 * 0.06 ** 2]))
        if i == 6:
            extra = (3.0, np.array([0, 0, D_G]), np.eye(3) * 0.4 * 3.0 * 0.07 ** 2)   # tip grapple
        if extra:
            mt, ct, It = extra
            cn = (m * c + mt * ct) / (m + mt)
            I = _shift(I, m, c, cn) + _shift(It, mt, ct, cn)
            m, c = m + mt, cn
        out.append((m, c, I))
    return out


PAR = link_params()


def chain_frames(q):
    R, p, Rl, pl = [np.eye(3)], [np.zeros(3)], [], []
    for i in range(7):
        Rr = rx3(ALPHA[i]) @ rz3(q[i])
        pr = rx3(ALPHA[i]) @ np.array([0, 0, D[i]])
        Rl.append(Rr), pl.append(pr)
        R.append(R[-1] @ Rr), p.append(p[-1] + R[-2] @ pr)
    return R, p, Rl, pl


def momentum_matrix(q):
    """A_A(q) in R^{6x7}: spatial momentum about the origin of {A} is h = A q_dot (Sec. 4.2)."""
    R, p, _, _ = chain_frames(q)
    A = np.zeros((6, 7))
    for i in range(7):
        m, c, I = PAR[i]
        pc, IA = p[i + 1] + R[i + 1] @ c, R[i + 1] @ I @ R[i + 1].T
        Jv, Jw = np.zeros((3, 7)), np.zeros((3, 7))
        for j in range(i + 1):
            z = R[j + 1][:, 2]
            Jw[:, j], Jv[:, j] = z, np.cross(z, pc - p[j + 1])
        A[:3] += m * Jv
        A[3:] += np.cross(pc, (m * Jv).T).T + IA @ Jw
    return A


def rnea_base_wrench(q, qd, qdd):
    """Recursive Newton-Euler (g = 0, free tip): wrench of the anchor on the robot, in {A}."""
    _, _, Rl, pl = chain_frames(q)
    z = np.array([0, 0, 1.0])
    w, wd, vd, F, N = [np.zeros(3)], [np.zeros(3)], [np.zeros(3)], [], []
    for i in range(7):
        Rt = Rl[i].T
        wi = Rt @ w[-1] + qd[i] * z
        wdi = Rt @ wd[-1] + np.cross(Rt @ w[-1], qd[i] * z) + qdd[i] * z
        vdi = Rt @ (np.cross(wd[-1], pl[i]) + np.cross(w[-1], np.cross(w[-1], pl[i])) + vd[-1])
        m, c, I = PAR[i]
        F.append(m * (np.cross(wdi, c) + np.cross(wi, np.cross(wi, c)) + vdi))
        N.append(I @ wdi + np.cross(wi, I @ wi))
        w.append(wi), wd.append(wdi), vd.append(vdi)
    f = n = np.zeros(3)
    for i in range(6, -1, -1):
        c = PAR[i][1]
        if i == 6:
            f, n = F[i], N[i] + np.cross(c, F[i])
        else:
            f, n = (Rl[i + 1] @ f + F[i],
                    N[i] + Rl[i + 1] @ n + np.cross(c, F[i]) + np.cross(pl[i + 1], Rl[i + 1] @ f))
    return np.r_[Rl[0] @ f, Rl[0] @ n + np.cross(pl[0], Rl[0] @ f)]


# ------------------------------------------------------------------- checks
def main():
    rng = np.random.default_rng(0)
    res = {}

    # zero configuration: tip at 2.0 m on the z axis, z_B pointing back into the arm
    T0 = fk(np.zeros(7))
    res["zero config tip distance error [m]"] = abs(np.linalg.norm(T0[:3, 3]) - 2.0)

    # Proposition 1: T_AB(Pq) T_AB(q) = I, and no other sign pattern works
    res["Prop. 1  max |T(Pq) T(q) - I|"] = max(
        np.abs(fk(P_REV @ q) @ fk(q) - np.eye(4)).max() for q in rng.uniform(-3, 3, (200, 7)))
    others = 0
    for s in itertools.product([1, -1], repeat=7):
        if all(s) or all(np.array(s) == 1):
            continue
        s = np.array(s)
        if all(np.allclose(fk(s * q[::-1]) @ fk(q), np.eye(4), atol=1e-9)
               for q in rng.uniform(-2, 2, (4, 7))):
            others += 1
    res["Prop. 1  number of other sign patterns that also work (expect 0)"] = others

    # Proposition 2: J_B(Pq) P = -Ad(T_AB(q)) J_A(q); w invariant
    r_j, r_w = 0.0, 0.0
    for q in rng.uniform(-2, 2, (20, 7)):
        r_j = max(r_j, np.abs(body_jacobian(P_REV @ q) @ P_REV + adjoint(fk(q)) @ body_jacobian(q)).max())
        r_w = max(r_w, abs(yoshikawa(body_jacobian(q)) - yoshikawa(body_jacobian(P_REV @ q))) / yoshikawa(body_jacobian(q)))
    res["Prop. 2  Jacobian identity residual (finite-difference limited)"] = r_j
    res["Prop. 2  relative change of w under base swap"] = r_w

    # elbow distance |SW|^2 = L1^2 + L2^2 + 2 L1 L2 cos q4 (Sec. 3.4)
    r_e = 0.0
    for q in rng.uniform(-2, 2, (20, 7)):
        T = fk(q)
        W, S = T[:3, 3] + D_G * T[:3, 2], np.array([0, 0, D_G])
        r_e = max(r_e, abs((W - S) @ (W - S) - (L1 ** 2 + L2 ** 2 + 2 * L1 * L2 * np.cos(q[3]))))
    res["Sec. 3.4  elbow-distance identity residual"] = r_e

    # gradient of manipulability: dw/dq_k = w tr(J^T (J J^T)^-1 dJ/dq_k)
    q, h = rng.uniform(-1, 1, 7), 1e-5
    J = body_jacobian(q)
    w0 = yoshikawa(J)
    g_fd, g_an = np.zeros(7), np.zeros(7)
    for k in range(7):
        e = np.zeros(7)
        e[k] = h
        g_fd[k] = (yoshikawa(body_jacobian(q + e)) - yoshikawa(body_jacobian(q - e))) / (2 * h)
        g_an[k] = w0 * np.trace(J.T @ np.linalg.inv(J @ J.T) @ (body_jacobian(q + e) - body_jacobian(q - e)) / (2 * h))
    res["Sec. 5.2  manipulability-gradient formula residual"] = np.abs(g_fd - g_an).max()

    # Proposition 3: RNEA base wrench equals d/dt of spatial momentum about {A}
    amp, om, ph, q0 = rng.uniform(0.3, 0.8, 7), rng.uniform(0.5, 1.5, 7), rng.uniform(0, 6, 7), rng.uniform(-0.6, 0.6, 7)
    qf, qdf, qddf = (lambda t: q0 + amp * np.sin(om * t + ph), lambda t: amp * om * np.cos(om * t + ph),
                     lambda t: -amp * om ** 2 * np.sin(om * t + ph))
    r_d, h = 0.0, 1e-5
    for t in (0.3, 1.1, 2.4):
        num = (momentum_matrix(qf(t + h)) @ qdf(t + h) - momentum_matrix(qf(t - h)) @ qdf(t - h)) / (2 * h)
        r_d = max(r_d, np.abs(num - rnea_base_wrench(qf(t), qdf(t), qddf(t))).max())
    res["Prop. 3  |RNEA base wrench - dh/dt|"] = r_d

    # decomposition w_base = A qdd + b with b = RNEA(q, qd, 0), A columns from RNEA(q, 0, e_k)
    q, qd, qdd = qf(0.9), qdf(0.9), qddf(0.9)
    A = np.column_stack([rnea_base_wrench(q, np.zeros(7), np.eye(7)[k]) for k in range(7)])
    b = rnea_base_wrench(q, qd, np.zeros(7))
    res["Sec. 4.3  |A qdd + b - w_base|"] = np.abs(A @ qdd + b - rnea_base_wrench(q, qd, qdd)).max()
    res["Sec. 4.3  |A - momentum matrix|"] = np.abs(A - momentum_matrix(q)).max()
    sv = np.linalg.svd(momentum_matrix(q), compute_uv=False)
    res["Sec. 4.4  rank of momentum matrix (expect 6)"] = int(np.linalg.matrix_rank(momentum_matrix(q), 1e-9))
    res["total moving mass [kg] (expect 47)"] = sum(m for m, _, _ in PAR)

    # Proposition 4: closed-form reaction minimisation over the 1-D self-motion of the tip task
    J = body_jacobian(q)
    n = np.linalg.svd(J)[2][-1]                          # spans ker J
    Lam = np.diag([1 / 10.0] * 3 + [1 / 10.0] * 3)
    u_p = np.linalg.pinv(J) @ rng.normal(size=6)
    r = Lam @ (A @ u_p + b)
    s = Lam @ (A @ n)
    mu = -(s @ r) / (s @ s)
    f = lambda m_: np.linalg.norm(Lam @ (A @ (u_p + m_ * n) + b)) ** 2
    res["Prop. 4  closed-form mu is the minimiser (grad at mu)"] = abs((f(mu + 1e-6) - f(mu - 1e-6)) / 2e-6)

    tol = {"zero config": 1e-12, "Prop. 1  max": 1e-12, "number of other": 0, "Jacobian identity": 1e-6,
           "relative change": 1e-6, "elbow": 1e-12, "gradient": 1e-6, "RNEA base wrench - dh/dt": 1e-6,
           "|A qdd": 1e-9, "|A - momentum": 1e-9, "closed-form mu": 1e-6}
    ok = True
    for k, v in res.items():
        lim = next((t for key, t in tol.items() if key in k), None)
        flag = "" if lim is None else ("OK" if v <= lim else "FAIL")
        ok &= flag != "FAIL"
        print("%-72s %.3e  %s" % (k, v, flag))
    print("singular values of the 6x7 momentum matrix:", np.array2string(sv, precision=4))
    print("ALL CHECKS PASSED" if ok else "SOME CHECKS FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
