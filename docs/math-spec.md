# Mathematical specification

Status: `v1.0` (Work Item `1.4`, 2026-12-04). Depends on the frozen `docs/task-spec.md` (v1.0). Numerical spot checks of every identity marked *verified* are in `scripts/verify_math_spec.py` (all pass; residuals in Section 9).

## 1. Notation and conventions

| Symbol | Meaning |
|---|---|
| $\{A\}$, $\{B\}$ | Grapple interface frames at End-A and End-B. $z$ points from the grapple into the arm at zero configuration |
| $\mathbf{q}\in\mathbb{R}^7$ | Joint vector with joint 1 nearest the base. All joints are revolute |
| $\mathbf{P}\in\mathbb{R}^{7\times7}$ | Reversal permutation, $(\mathbf{P}\mathbf{q})_i = q_{8-i}$; $\mathbf{P}=\mathbf{P}^{-1}=\mathbf{P}^T$ |
| $\mathbf{T}_{AB}(\mathbf{q})\in SE(3)$ | Pose of $\{B\}$ in $\{A\}$ when End-A is the base |
| $\mathrm{Ad}_{\mathbf{T}}$ | Adjoint of $\mathbf{T}=(\mathbf{R},\mathbf{p})$ for twists ordered $(\mathbf{v};\boldsymbol{\omega})$: $\begin{bmatrix}\mathbf{R} & [\mathbf{p}]_\times\mathbf{R}\\ \mathbf{0}&\mathbf{R}\end{bmatrix}$ |
| $\mathbf{J}_b(\mathbf{q})\in\mathbb{R}^{6\times7}$ | Body Jacobian: tip twist $(\mathbf{v};\boldsymbol{\omega})$ expressed in the tip frame, $\mathbf{V}_b = \mathbf{J}_b\dot{\mathbf{q}}$ |
| $\mathbf{J}_s = \mathrm{Ad}_{\mathbf{T}_{AB}}\mathbf{J}_b$ | Spatial Jacobian: twist of the tip body expressed in $\{A\}$ (velocity of the body point coinciding with the origin of $\{A\}$) |
| $\mathbf{w}=(\mathbf{F};\mathbf{M})$ | Wrench: force and moment about the origin of the stated frame, expressed in that frame |
| $\mathbf{w}_{\text{base}}$ | Wrench applied by the anchor (truss socket) on the robot, in the active base frame. The load on the truss is $-\mathbf{w}_{\text{base}}$ |
| $w(\mathbf{q})$ | Yoshikawa manipulability $\sqrt{\det(\mathbf{J}_b\mathbf{J}_b^T)}$ |
| $\Delta t$ | Control period, $10\text{ ms}$ |

All frames are right-handed. Rotations $R_x(\alpha)$, $R_z(\theta)$ are about the stated axis; $\mathrm{Tr}_z(d)$ is a translation of $d$ along $z$.

## 2. Symmetric 7-DOF model

### 2.1 Geometry

The robot is an S-R-S chain: a spherical shoulder (joints 1 to 3, axes intersecting at a point $S$), one elbow (joint 4, point $E$), and a spherical wrist (joints 5 to 7, axes intersecting at a point $W$). With the reference parameters of `task-spec.md`, Section 1.2:

$$ d_g = 0.10\text{ m},\qquad L_1 = |SE| = 0.90\text{ m},\qquad L_2 = |EW| = 0.90\text{ m},\qquad 2d_g + L_1 + L_2 = 2.0\text{ m}. $$

At zero configuration the arm is straight along $z_A$, the tip origin is at $(0,0,2.0)$ in $\{A\}$, and $\mathbf{R}_{AB}=\mathrm{diag}(1,-1,-1)$ (the $z$ axis of $\{B\}$ points back into the arm, by the definition of the tool transform in Section 2.2). Joint axes at zero configuration, expressed in $\{A\}$: $z, y, z, y, z, y, z$ for joints 1 to 7 (roll, pitch, roll, pitch, roll, pitch, roll). The straight configuration is singular, so nominal postures use a bent elbow.

### 2.2 Modified Denavit-Hartenberg parameters

Convention (Craig): ${}^{i-1}\mathbf{T}_i = R_x(\alpha_{i-1})\,\mathrm{Tr}_x(a_{i-1})\,R_z(\theta_i)\,\mathrm{Tr}_z(d_i)$ with $\theta_i = q_i$, $a_{i-1}=0$ for all $i$.

| $i$ | $\alpha_{i-1}$ | $a_{i-1}$ | $d_i$ | $\theta_i$ | Axis at zero config. | Frame origin |
|---|---|---|---|---|---|---|
| 1 | $0$ | 0 | $d_g$ | $q_1$ | $z_A$ | $S$ |
| 2 | $-\pi/2$ | 0 | $0$ | $q_2$ | $y_A$ | $S$ |
| 3 | $+\pi/2$ | 0 | $L_1$ | $q_3$ | $z_A$ | $E$ |
| 4 | $-\pi/2$ | 0 | $0$ | $q_4$ | $y_A$ | $E$ |
| 5 | $+\pi/2$ | 0 | $L_2$ | $q_5$ | $z_A$ | $W$ |
| 6 | $-\pi/2$ | 0 | $0$ | $q_6$ | $y_A$ | $W$ |
| 7 | $+\pi/2$ | 0 | $0$ | $q_7$ | $z_A$ | $W$ |

Tool transform: ${}^{7}\mathbf{T}_B = \mathrm{Tr}_z(d_g)\,R_x(\pi)$. Hence

$$ \mathbf{T}_{AB}(\mathbf{q}) = \Big[\prod_{i=1}^{7} R_x(\alpha_{i-1})\,R_z(q_i)\,\mathrm{Tr}_z(d_i)\Big]\,\mathrm{Tr}_z(d_g)\,R_x(\pi). \tag{1} $$

**URDF mapping.** Because $\mathrm{Tr}_z(d)$ commutes with $R_z(q)$, each joint maps to a URDF `revolute` joint with `axis="0 0 1"`, `origin rpy="`$\alpha_{i-1}$` 0 0"` and `origin xyz="0 `$-d_i\sin\alpha_{i-1}$` `$d_i\cos\alpha_{i-1}$`"`:

| Joint | `xyz` (m) | `rpy` (rad) |
|---|---|---|
| 1 | $(0,\,0,\,0.10)$ | $(0,0,0)$ |
| 2 | $(0,\,0,\,0)$ | $(-\pi/2,0,0)$ |
| 3 | $(0,\,-0.90,\,0)$ | $(+\pi/2,0,0)$ |
| 4 | $(0,\,0,\,0)$ | $(-\pi/2,0,0)$ |
| 5 | $(0,\,-0.90,\,0)$ | $(+\pi/2,0,0)$ |
| 6 | $(0,\,0,\,0)$ | $(-\pi/2,0,0)$ |
| 7 | $(0,\,0,\,0)$ | $(+\pi/2,0,0)$ |
| tool (fixed) | $(0,\,0,\,0.10)$ | $(\pi,0,0)$ |

Joint limits, velocity limit ($1.133\text{ rad/s}$), and effort limit ($368\text{ Nm}$) are those of `task-spec.md`; they are invariant under $\mathbf{q}\mapsto\mathbf{P}\mathbf{q}$ because the limit table is symmetric.

### 2.3 Inertial parameters (nominal, for dynamics and for 2.1)

The datasheet gives only the total mass ($50\text{ kg}$). The distribution below is a mass-allocation assumption fixed for the benchmark and mirror-symmetric about the elbow; it is replaced by CAD-derived values only through a change-log entry in `task-spec.md`.

| Body | Content | Mass (kg) | COM in own frame | Principal inertia (kg m$^2$) |
|---|---|---|---|---|
| Link 1, 2, 4, 6 | Joint module (sphere, $r=0.07\text{ m}$) | 4.0 | origin | $0.00784\,\mathbf{I}_3$ |
| Link 3 | Module + upper-arm tube (solid cylinder, $r=0.06\text{ m}$, $8\text{ kg}$, spanning $z\in[-L_1,0]$) | 12.0 | $(0,0,-0.30)$ | $\mathrm{diag}(1.095,\,1.095,\,0.0222)$ (parallel-axis sum) |
| Link 5 | Module + forearm tube (same tube) | 12.0 | $(0,0,-0.30)$ | $\mathrm{diag}(1.095,\,1.095,\,0.0222)$ |
| Link 7 | Module + tip grapple ($3\text{ kg}$, sphere $r=0.07\text{ m}$ at $z=d_g$) | 7.0 | $(0,0,0.0429)$ | $\mathrm{diag}(0.0309,\,0.0309,\,0.0137)$ |
| Fixed grapple (base side) | Rigidly attached to the anchor | 3.0 | n/a | n/a |

Moving mass is $47\text{ kg}$; with the fixed grapple the total is $50\text{ kg}$. When the base is End-B the same table applies to the reversed chain (Section 3.3), because each end carries one grapple that is fixed when that end is the base and moving when it is the tip.

## 3. Kinematics and base swapping

### 3.1 Forward kinematics

Equation (1) gives the tip pose for base A. The chain from base B is the same function of the reversed joint vector.

### 3.2 Proposition 1 (base-swap kinematics)

**Statement.** If $L_1 = L_2$ and both ends have the same offset $d_g$, then for all $\mathbf{q}$

$$ \mathbf{T}_{AB}(\mathbf{P}\mathbf{q})\;\mathbf{T}_{AB}(\mathbf{q}) = \mathbf{I}_4, \qquad\text{i.e.}\qquad \mathbf{T}_{BA}(\mathbf{q}) \equiv \mathbf{T}_{AB}(\mathbf{q})^{-1} = \mathbf{T}_{AB}(\mathbf{P}\mathbf{q}). \tag{2} $$

So the chain seen from End-B, with joint vector $\mathbf{q}' = \mathbf{P}\mathbf{q}$, has exactly the forward map of the chain seen from End-A. One kinematic function, one parameter table, and one URDF serve both bases.

**Proof.** Write (1) as a product of elementary transforms
$R_z(q_1)\mathrm{Tr}_z(d_g)\;R_x(-\tfrac{\pi}{2})R_z(q_2)\;R_x(\tfrac{\pi}{2})R_z(q_3)\mathrm{Tr}_z(L_1)\;R_x(-\tfrac{\pi}{2})R_z(q_4)\;R_x(\tfrac{\pi}{2})R_z(q_5)\mathrm{Tr}_z(L_2)\;R_x(-\tfrac{\pi}{2})R_z(q_6)\;R_x(\tfrac{\pi}{2})R_z(q_7)\;\mathrm{Tr}_z(d_g)\,C$, with $C=R_x(\pi)$.
Inverting reverses the order and negates each rotation angle and translation, leaving
$\mathbf{T}^{-1} = C^{-1}\mathrm{Tr}_z(-d_g)R_z(-q_7)\,R_x(-\tfrac{\pi}{2})R_z(-q_6)\,R_x(\tfrac{\pi}{2})\mathrm{Tr}_z(-L_2)R_z(-q_5)\cdots\mathrm{Tr}_z(-d_g)R_z(-q_1)$.
The conjugation identities $C^{-1}R_z(\theta)C = R_z(-\theta)$, $C^{-1}\mathrm{Tr}_z(d)C = \mathrm{Tr}_z(-d)$, $C^{-1}R_x(\alpha)C = R_x(\alpha)$ allow moving $C^{-1}$ to the right end, which flips the sign of every $R_z$ and $\mathrm{Tr}_z$ factor and leaves $R_x$ factors unchanged:
$\mathbf{T}^{-1} = \mathrm{Tr}_z(d_g)R_z(q_7)\,R_x(-\tfrac{\pi}{2})R_z(q_6)\,R_x(\tfrac{\pi}{2})\mathrm{Tr}_z(L_2)R_z(q_5)\cdots\mathrm{Tr}_z(d_g)R_z(q_1)\,C^{-1}$.
Since $R_z$ and $\mathrm{Tr}_z$ commute and $C^{-1}=C$, this is (1) evaluated at $q'_i=q_{8-i}$ with $L_1$ and $L_2$ exchanged. If $L_1=L_2$ the two expressions coincide. $\square$

*Verified:* $\max\|\mathbf{T}(\mathbf{P}\mathbf{q})\mathbf{T}(\mathbf{q})-\mathbf{I}\|\approx 7\times10^{-16}$ on 200 random $\mathbf{q}$; among the $2^7$ sign patterns $\mathbf{s}$ in $\mathbf{q}'=\mathbf{s}\odot(\mathbf{P}\mathbf{q})$ only $\mathbf{s}=\mathbf{1}$ works.

### 3.3 The base-swapping transform

A base swap occurs while both grapples are locked (overlap phase), the arm is at rest, and the old base is then released. The state map is

$$ \mathbf{q}' = \mathbf{P}\mathbf{q},\qquad \dot{\mathbf{q}}' = \mathbf{P}\dot{\mathbf{q}},\qquad \ddot{\mathbf{q}}'=\mathbf{P}\ddot{\mathbf{q}},\qquad \boldsymbol{\tau}'=\mathbf{P}\boldsymbol{\tau}. \tag{3} $$

The anchor frame moves from $\{A\}$ to $\{B\}$, and the pose of the new tip $\{A\}$ in the new base $\{B\}$ is $\mathbf{T}_{BA}=\mathbf{T}_{AB}^{-1}$. Loop closure at the overlap requires $\mathbf{T}_{\text{truss}}(a_A\to a_B)=\mathbf{T}_{AB}(\mathbf{q})$ where $a_A,a_B$ are the occupied sockets. The kinematic continuity requirement of E1 is that $\mathbf{T}_{AB}(\mathbf{q})\cdot\mathbf{T}_{AB}(\mathbf{P}\mathbf{q})=\mathbf{I}$ holds to $10^{-6}\text{ m}$ at every swap.

### 3.4 Closed-form structure of inverse kinematics

Let $\mathbf{T}_d=(\mathbf{R}_d,\mathbf{p}_d)$ be the desired tip pose in the base frame. The wrist centre is $W = \mathbf{p}_d + d_g\,\mathbf{R}_d\mathbf{e}_z$ (the axis of $\{B\}$ points back into the arm) and the shoulder centre is $S=(0,0,d_g)^T$. Define $\delta=\|W-S\|$. The elbow angle satisfies

$$ \delta^2 = L_1^2 + L_2^2 + 2L_1L_2\cos q_4, \qquad q_4 = \pm\arccos\frac{\delta^2-L_1^2-L_2^2}{2L_1L_2}, \tag{4} $$

so the tip pose is reachable only if $\delta\le L_1+L_2=1.8\text{ m}$ (and $q_4$ respects its limit). For given $q_4$, the remaining 1-parameter family (the swivel angle $\phi$ of the elbow about the axis $SW$) is the 1-D self-motion manifold of the 7-DOF chain; the shoulder and wrist angles follow from the spherical-joint decompositions. The gait planner (Section 7) and the numerical IK seeds use $(q_4\text{ branch},\phi)$ as the pose-compatible parameterisation. *Verified* for (4): residual $9\times10^{-16}$.

### 3.5 Jacobians and Proposition 2

Differential kinematics: $\mathbf{V}_b=\mathbf{J}_b(\mathbf{q})\dot{\mathbf{q}}$, $\mathbf{J}_s=\mathrm{Ad}_{\mathbf{T}_{AB}}\mathbf{J}_b$. Column $i$ of $\mathbf{J}_s$ is the screw of joint $i$ in $\{A\}$: $(\mathbf{p}_i\times\mathbf{z}_i;\ \mathbf{z}_i)$ with $\mathbf{z}_i$ the axis of frame $i$ and $\mathbf{p}_i$ a point on it.

**Proposition 2 (Jacobian under base swap).** For all $\mathbf{q}$,

$$ \mathbf{J}_b(\mathbf{P}\mathbf{q})\,\mathbf{P} = -\,\mathrm{Ad}_{\mathbf{T}_{AB}(\mathbf{q})}\,\mathbf{J}_b(\mathbf{q}). \tag{5} $$

Consequently (i) the kernels of the two Jacobians are related by $\ker\mathbf{J}_b(\mathbf{P}\mathbf{q}) = \mathbf{P}\,\ker\mathbf{J}_b(\mathbf{q})$, so the 1-D self-motion direction maps by $\mathbf{P}$; (ii) $w(\mathbf{P}\mathbf{q}) = w(\mathbf{q})$; (iii) $\mathbf{J}_b$ has the same rank before and after a swap.

**Proof.** Let $\mathbf{S}(t)=\mathbf{T}(t)^{-1}$. Its body twist is $\mathbf{S}^{-1}\dot{\mathbf{S}} = -\dot{\mathbf{T}}\mathbf{T}^{-1} = -\mathrm{Ad}_{\mathbf{T}}(\mathbf{T}^{-1}\dot{\mathbf{T}})$ as elements of $\mathfrak{se}(3)$. By (2), $\mathbf{S}(\mathbf{q}) = \mathbf{T}_{AB}(\mathbf{P}\mathbf{q})$, and $\dot{\mathbf{q}}'=\mathbf{P}\dot{\mathbf{q}}$, so the body twist of the reversed chain is $\mathbf{J}_b(\mathbf{P}\mathbf{q})\mathbf{P}\dot{\mathbf{q}}$, which equals $-\mathrm{Ad}_{\mathbf{T}_{AB}}\mathbf{J}_b(\mathbf{q})\dot{\mathbf{q}}$ for every $\dot{\mathbf{q}}$. Statement (i) follows because $\mathrm{Ad}$ and $\mathbf{P}$ are invertible. For (ii), $\det(\mathrm{Ad}_{\mathbf{T}})=1$ and $\mathbf{P}\mathbf{P}^T=\mathbf{I}$ give $\det(\mathbf{J}'\mathbf{J}'^T) = \det(\mathrm{Ad})^2\det(\mathbf{J}\mathbf{P}\mathbf{P}^T\mathbf{J}^T)=\det(\mathbf{J}\mathbf{J}^T)$. Statement (iii) is immediate. $\square$

*Verified:* residual of (5) $3\times10^{-9}$ (finite-difference limited), relative change of $w$ $4\times10^{-8}$.

*Caveat.* $\mathbf{J}_b$ mixes metres and radians, so $w$ depends on the choice of length unit through the linear rows; only $w$ (which has determinant 1 under $\mathrm{Ad}$) is invariant under swapping. The smallest singular value is not, which is why `task-spec.md` reports $\sigma_{\min}$ of the unit-normalised Jacobian as a separate secondary metric and does not claim its invariance.

## 4. Dynamics and base reaction wrench in microgravity

### 4.1 Rigid-body model

With the base fixed in the inertial frame $\{A\}$ and $g=0$, the equation of motion is

$$ \mathbf{M}(\mathbf{q})\ddot{\mathbf{q}} + \mathbf{h}(\mathbf{q},\dot{\mathbf{q}}) = \boldsymbol{\tau} + \mathbf{J}_s^T(\mathbf{q})\,{}^{A}\mathbf{w}_{\text{tip}}, \tag{6} $$

where $\mathbf{h}$ collects Coriolis and centrifugal terms (no gravity term), and ${}^{A}\mathbf{w}_{\text{tip}}$ is the wrench of the environment on the tip, about the origin of $\{A\}$, expressed in $\{A\}$ (zero in free motion). Then $\boldsymbol{\tau} = \mathrm{RNEA}(\mathbf{q},\dot{\mathbf{q}},\ddot{\mathbf{q}})$ in free motion.

### 4.2 Recursive Newton-Euler and base wrench

For $i=1,\dots,7$ with $\boldsymbol{\omega}_0=\dot{\boldsymbol{\omega}}_0=\dot{\mathbf{v}}_0=\mathbf{0}$ (fixed base, $g=0$), expressed in frame $i$ with ${}^{i-1}\mathbf{R}_i$, ${}^{i-1}\mathbf{p}_i$ the relative rotation and position:

$$\begin{aligned}
\boldsymbol{\omega}_i &= {}^{i-1}\mathbf{R}_i^T\boldsymbol{\omega}_{i-1} + \dot q_i\mathbf{e}_z,\\
\dot{\boldsymbol{\omega}}_i &= {}^{i-1}\mathbf{R}_i^T\dot{\boldsymbol{\omega}}_{i-1} + ({}^{i-1}\mathbf{R}_i^T\boldsymbol{\omega}_{i-1})\times\dot q_i\mathbf{e}_z + \ddot q_i\mathbf{e}_z,\\
\dot{\mathbf{v}}_i &= {}^{i-1}\mathbf{R}_i^T\big(\dot{\boldsymbol{\omega}}_{i-1}\times\mathbf{p} + \boldsymbol{\omega}_{i-1}\times(\boldsymbol{\omega}_{i-1}\times\mathbf{p}) + \dot{\mathbf{v}}_{i-1}\big),\quad \mathbf{p}={}^{i-1}\mathbf{p}_i,\\
\mathbf{F}_i &= m_i\big(\dot{\boldsymbol{\omega}}_i\times\mathbf{c}_i + \boldsymbol{\omega}_i\times(\boldsymbol{\omega}_i\times\mathbf{c}_i) + \dot{\mathbf{v}}_i\big),\qquad
\mathbf{N}_i = \mathbf{I}_i\dot{\boldsymbol{\omega}}_i + \boldsymbol{\omega}_i\times\mathbf{I}_i\boldsymbol{\omega}_i,
\end{aligned}$$

and backwards from $\mathbf{f}_8=\mathbf{n}_8=\mathbf{0}$ (free tip):

$$ \mathbf{f}_i = {}^{i}\mathbf{R}_{i+1}\mathbf{f}_{i+1} + \mathbf{F}_i,\qquad \mathbf{n}_i = \mathbf{N}_i + {}^{i}\mathbf{R}_{i+1}\mathbf{n}_{i+1} + \mathbf{c}_i\times\mathbf{F}_i + {}^{i}\mathbf{p}_{i+1}\times({}^{i}\mathbf{R}_{i+1}\mathbf{f}_{i+1}),\qquad \tau_i = \mathbf{e}_z^T\mathbf{n}_i. $$

$(\mathbf{f}_i,\mathbf{n}_i)$ is the wrench exerted on link $i$ by link $i-1$, at the origin of frame $i$. The anchor wrench is that of link 1 transported to the origin of $\{A\}$:

$$ \mathbf{F}_{\text{base}} = {}^{0}\mathbf{R}_1\mathbf{f}_1,\qquad \mathbf{M}_{\text{base}} = {}^{0}\mathbf{R}_1\mathbf{n}_1 + {}^{0}\mathbf{p}_1\times{}^{0}\mathbf{R}_1\mathbf{f}_1,\qquad \mathbf{w}_{\text{base}}=(\mathbf{F}_{\text{base}};\mathbf{M}_{\text{base}}). \tag{7} $$

In Pinocchio this is the spatial force of joint 1 after `rnea` (with `g=0`) expressed in $\{A\}$; the quantities $\mathbf{c}_i$, $m_i$, $\mathbf{I}_i$ come from the URDF inertial tags of Section 2.3.

### 4.3 Proposition 3 (base wrench = momentum rate)

Let $\mathbf{h}_A(\mathbf{q},\dot{\mathbf{q}}) = \mathbf{A}_A(\mathbf{q})\dot{\mathbf{q}}$ be the spatial momentum of the moving bodies about the origin of $\{A\}$, with the momentum matrix

$$ \mathbf{A}_A(\mathbf{q}) = \sum_{i=1}^{7}\begin{bmatrix} m_i\mathbf{J}_{v,i}\\ \mathbf{p}_{c,i}\times m_i\mathbf{J}_{v,i} + \mathbf{I}_i^{A}\mathbf{J}_{\omega,i}\end{bmatrix}\in\mathbb{R}^{6\times7}, $$

where $\mathbf{J}_{v,i},\mathbf{J}_{\omega,i}$ are the linear and angular Jacobians of the COM of link $i$ in $\{A\}$ and $\mathbf{I}_i^A=\mathbf{R}_i\mathbf{I}_i\mathbf{R}_i^T$. Then for any motion

$$ \mathbf{w}_{\text{base}} + {}^{A}\mathbf{w}_{\text{tip}} = \dot{\mathbf{h}}_A = \mathbf{A}_A\ddot{\mathbf{q}} + \dot{\mathbf{A}}_A\dot{\mathbf{q}}, \tag{8} $$

and in free motion $\mathbf{w}_{\text{base}} = \mathbf{A}_A\ddot{\mathbf{q}}+\mathbf{b}$, with the **velocity-only term** $\mathbf{b}=\dot{\mathbf{A}}_A\dot{\mathbf{q}} = \mathbf{w}_{\text{base}}(\mathbf{q},\dot{\mathbf{q}},\mathbf{0})$ and $\mathbf{A}_A\mathbf{e}_k=\mathbf{w}_{\text{base}}(\mathbf{q},\mathbf{0},\mathbf{e}_k)$.

**Proof.** The inertial frame $\{A\}$ is fixed, so Newton-Euler for the system of moving bodies states that the sum of external wrenches about the origin of $\{A\}$ equals the rate of change of momentum about that origin. External wrenches are the anchor wrench and the tip contact wrench (no gravity). The decomposition into $\mathbf{A}_A\ddot{\mathbf{q}}$ and $\dot{\mathbf{A}}_A\dot{\mathbf{q}}$ is the product rule applied to $\mathbf{A}_A(\mathbf{q})\dot{\mathbf{q}}$. Since the RNEA output is affine in $\ddot{\mathbf{q}}$ and vanishes at $\dot{\mathbf{q}}=\ddot{\mathbf{q}}=\mathbf{0}$, evaluating it at the stated arguments identifies $\mathbf{b}$ and the columns of $\mathbf{A}_A$. $\square$

*Verified:* $|\mathbf{w}_{\text{base}}^{\text{RNEA}} - \dot{\mathbf{h}}_A| = 4\times10^{-9}$ on a sinusoidal trajectory; $|\mathbf{A}\ddot{\mathbf{q}}+\mathbf{b}-\mathbf{w}_{\text{base}}|\sim10^{-14}$; the $\mathbf{A}$ built from RNEA columns equals the momentum matrix to $10^{-14}$.

### 4.4 Reaction null space for an anchored base

For a floating base the *reaction null space* (RNS) is the kernel of the base-coupling inertia matrix (`nenchev2013reaction`). For the anchored chain the analogous object is $\ker\mathbf{A}_A\subset\mathbb{R}^7$: joint accelerations in it produce no anchor wrench (at $\dot{\mathbf{q}}=\mathbf{0}$). For generic $\mathbf{q}$, $\mathrm{rank}\,\mathbf{A}_A=6$ (*verified*, singular values $9.6\times10^{1},\,7.3\times10^{1},\,3.7,\,0.74,\,0.044,\,0.014$ at a test configuration; the matrix mixes force and moment units and is poorly conditioned, so the reaction term is always normalised, Section 6), so $\dim\ker\mathbf{A}_A=1$. The tip task has $\ker\mathbf{J}_b$ of dimension 1 as well (Section 3.5). A tip task of 6 constraints together with zero reaction would give 12 equations in 7 unknowns; exact zero reaction and exact tracking are therefore generally incompatible. Reaction is minimised in a weighted sense (Section 6), not eliminated.

## 5. Task-space errors and the reference solvers (M1, M2)

### 5.1 Pose error and reference

Given the current tip pose $\mathbf{T}$ and desired pose $\mathbf{T}_d(t)$ from a quintic time-scaled interpolation (duration $T_s$, a scenario parameter identical for all methods), the body-frame error is $\mathbf{e} = \log(\mathbf{T}^{-1}\mathbf{T}_d)^{\vee}\in\mathbb{R}^6$. The velocity reference is $\boldsymbol{\nu}^* = \boldsymbol{\nu}_d + \mathbf{K}_P\mathbf{e}$ with $\boldsymbol{\nu}_d$ the desired body twist.

### 5.2 M1: damped least squares

$$ \dot{\mathbf{q}} = \mathbf{J}_b^T\big(\mathbf{J}_b\mathbf{J}_b^T + \lambda^2\mathbf{I}_6\big)^{-1}\boldsymbol{\nu}^*,\qquad \lambda^2 = \begin{cases}0 & w\ge w_0\\ \lambda_{\max}^2\big(1-(w/w_0)^2\big) & w<w_0\end{cases} \tag{9} $$

(`wampler1986manipulator`, `nakamura1986inverse`, `chiaverini1997singularity`). Joint limits and the velocity limit are enforced by scaling the whole $\dot{\mathbf{q}}$ so that $\max_i|\dot q_i|/\dot q_{\max}\le1$ (preserves the task direction) and by clipping positions at their limits.

### 5.3 M2: null-space manipulability ascent

$$ \dot{\mathbf{q}} = \mathbf{J}_b^T(\mathbf{J}_b\mathbf{J}_b^T+\lambda^2\mathbf{I})^{-1}\boldsymbol{\nu}^* + \mathbf{N}_\lambda\,k_0\,\nabla w(\mathbf{q}),\qquad \mathbf{N}_\lambda = \mathbf{I}_7 - \mathbf{J}_b^T(\mathbf{J}_b\mathbf{J}_b^T+\lambda^2\mathbf{I})^{-1}\mathbf{J}_b, \tag{10} $$

with $\partial w/\partial q_k = w\,\mathrm{tr}\big(\mathbf{J}_b^T(\mathbf{J}_b\mathbf{J}_b^T)^{-1}\,\partial\mathbf{J}_b/\partial q_k\big)$ (*verified*, residual $6\times10^{-10}$; origin: `yoshikawa1985manipulability`, `liegeois1977automatic`, `nakamura1987task`). Because $\dim\ker\mathbf{J}_b=1$, the projection $\mathbf{N}_\lambda$ approximates the projector onto a single direction $\mathbf{n}$ and (10) moves the arm along the self-motion at a rate set by $k_0$.

For both methods, accelerations needed for RNEA are $\ddot{\mathbf{q}}_k=(\dot{\mathbf{q}}_k-\dot{\mathbf{q}}_{k-1})/\Delta t$ on the commanded velocities; wrench and torque are evaluated from (7) and (6) after the run, and torque utilisation above 1 is reported (it is not enforced in M1 and M2).

## 6. M3: reaction-aware QP whole-body IK

### 6.1 Decision variables and data

At each control cycle $k$ the QP is posed at the current state $(\mathbf{q},\dot{\mathbf{q}})$ in the active-base chain, with unknowns

$$ \mathbf{x} = \big[\ddot{\mathbf{q}}\in\mathbb{R}^7,\ \mathbf{s}_c\in\mathbb{R}^{n_c}_{\ge0},\ \mathbf{s}_\tau\in\mathbb{R}^7_{\ge0}\big], $$

where $\mathbf{s}_c$ are clearance slacks (one per active obstacle pair) and $\mathbf{s}_\tau$ are torque slacks. Data from the kinematic-dynamic library: $\mathbf{J}=\mathbf{J}_b$, $\dot{\mathbf{J}}\dot{\mathbf{q}}$, $\mathbf{M}$, $\mathbf{h}$, $\mathbf{A}=\mathbf{A}_A$, $\mathbf{b}$ (Proposition 3), $\nabla w$, and for each active obstacle $k$ the signed distance $d_k$, unit normal $\mathbf{n}_k$ and the Jacobian $\mathbf{J}_{p,k}$ of the robot-side closest point.

### 6.2 Cost

$$\begin{aligned}
\min_{\mathbf{x}}\ \ &\tfrac12\big\|\mathbf{J}\ddot{\mathbf{q}}+\dot{\mathbf{J}}\dot{\mathbf{q}}-\mathbf{a}^*\big\|^2_{\mathbf{W}_T}
+\tfrac{w_R}{2}\big\|\boldsymbol{\Lambda}(\mathbf{A}\ddot{\mathbf{q}}+\mathbf{b})\big\|^2
+\tfrac{w_D}{2}\big\|\ddot{\mathbf{q}}+\mathbf{K}_d\dot{\mathbf{q}}\big\|^2\\
&-\,w_M\,\nabla w(\mathbf{q})^T(\dot{\mathbf{q}}+\Delta t\,\ddot{\mathbf{q}})
+\tfrac{\rho_c}{2}\|\mathbf{s}_c\|^2+\tfrac{\rho_\tau}{2}\|\mathbf{s}_\tau\|^2,
\end{aligned}\tag{11}$$

with the tracking acceleration $\mathbf{a}^*=\dot{\boldsymbol{\nu}}_d+\mathbf{K}_D(\boldsymbol{\nu}_d-\mathbf{J}\dot{\mathbf{q}})+\mathbf{K}_P\mathbf{e}$ and the unit-normalising matrix $\boldsymbol{\Lambda}=\mathrm{diag}(F_{\mathrm{ref}}^{-1}\mathbf{I}_3,\,M_{\mathrm{ref}}^{-1}\mathbf{I}_3)$.

The terms are: tracking of the tip, **reaction** (anchor wrench norm), damping/regularisation, manipulability ascent (the linear term is the first-order change of $w$ over one period), and slack penalties.

### 6.3 Constraints

| Constraint | Expression | Type |
|---|---|---|
| Joint position (one-step prediction) | $\mathbf{q}_{\min}\le\mathbf{q}+\Delta t\,\dot{\mathbf{q}}+\tfrac12\Delta t^2\ddot{\mathbf{q}}\le\mathbf{q}_{\max}$ | hard |
| Joint velocity | $-\dot{\mathbf{q}}_{\max}\le\dot{\mathbf{q}}+\Delta t\,\ddot{\mathbf{q}}\le\dot{\mathbf{q}}_{\max}$, $\dot q_{\max}=1.133\text{ rad/s}$ ($0.569$ in docking mode) | hard |
| Torque | $-\tau_{\max}\mathbf{1}-\mathbf{s}_\tau\le\mathbf{M}\ddot{\mathbf{q}}+\mathbf{h}\le\tau_{\max}\mathbf{1}+\mathbf{s}_\tau$, $\tau_{\max}=368\text{ Nm}$ | soft |
| Clearance (velocity damper) | $\mathbf{n}_k^T\mathbf{J}_{p,k}(\dot{\mathbf{q}}+\Delta t\,\ddot{\mathbf{q}}) + s_{c,k}\ge-\xi\,\dfrac{d_k-d_s}{d_i-d_s}$ for all $d_k<d_i$ | soft |
| Slack sign | $\mathbf{s}_c\ge\mathbf{0}$, $\mathbf{s}_\tau\ge\mathbf{0}$ | hard |

Here $d_i$ is the influence distance and $d_s$ the safety distance (initial values below); at $d_k=d_s$ the right-hand side is zero (no approach), and for $d_k<d_s$ it is positive (the point must retreat) (`kanoun2011kinematic`). Joint limits are those of `task-spec.md`; the CP2 fallback replaces capsule distances by link-midpoint spheres without changing the constraint form. The constraints are affine in $\mathbf{x}$ and, with (11), define a QP

$$ \min\ \tfrac12\mathbf{x}^T\mathbf{P}\mathbf{x}+\mathbf{c}^T\mathbf{x}\quad\text{s.t.}\quad \mathbf{l}\le\mathbf{C}\mathbf{x}\le\mathbf{u}, $$

with $\mathbf{P}=\mathrm{blkdiag}\big(\mathbf{J}^T\mathbf{W}_T\mathbf{J}+w_R\mathbf{A}^T\boldsymbol{\Lambda}^2\mathbf{A}+w_D\mathbf{I}_7,\ \rho_c\mathbf{I},\ \rho_\tau\mathbf{I}\big)$ and $\mathbf{c}$ collecting the linear terms. Since $w_D>0$, $\mathbf{P}\succ0$: the QP is strictly convex, so the minimiser is unique when feasible. Because the torque and clearance rows carry slacks, they cannot make the QP infeasible; infeasibility can only come from a conflict between the two hard joint rows (a joint at its limit moving toward it faster than it can brake). In that case the solver reports infeasible, the previous command is held with velocity zeroed, and the event is logged as a failure of the scenario. The solver is OSQP (ADR 0001), warm-started from the previous solution; ProxQP is the documented alternative.

### 6.4 Variants and initial weights

| Variant | Setting |
|---|---|
| M3 | all terms of (11) on; gait planner of Section 7 |
| M3-R0 | $w_R=0$ |
| M3-SH | M3 with the shortest-hop gait (Section 7.4) |

Initial values (tuned on seeds $100$ to $119$ before E2 and then frozen): $\mathbf{W}_T=10^{4}\,\mathbf{I}_6$ (rows scaled with $\ell=1\text{ m}$); $w_R=1$ with $F_{\mathrm{ref}}=10\text{ N}$, $M_{\mathrm{ref}}=10\text{ Nm}$; $w_D=10^{-3}$, $\mathbf{K}_d=2\,\mathbf{I}_7$; $w_M=10^{-1}$; $\rho_c=\rho_\tau=10^{4}$; $\xi=0.1\text{ m/s}$; $d_i=0.10\text{ m}$, $d_s=0.02\text{ m}$; $\mathbf{K}_P,\mathbf{K}_D$ critically damped with bandwidth $2\text{ rad/s}$.

### 6.5 Proposition 4 (limit case: reaction minimisation in the self-motion)

Suppose $\mathrm{rank}\,\mathbf{J}=6$, all inequality constraints are inactive, $w_D\to0$, $w_M=0$, and $\mathbf{W}_T\to\infty$. Then the minimiser of (11) reduces to $\ddot{\mathbf{q}}=\mathbf{u}_p+\mu^*\mathbf{n}$ where $\mathbf{u}_p=\mathbf{J}^\dagger(\mathbf{a}^*-\dot{\mathbf{J}}\dot{\mathbf{q}})$, $\mathbf{n}$ is a unit vector spanning $\ker\mathbf{J}$, and

$$ \mu^* = -\,\frac{\big(\boldsymbol{\Lambda}\mathbf{A}\mathbf{n}\big)^T\boldsymbol{\Lambda}(\mathbf{A}\mathbf{u}_p+\mathbf{b})}{\|\boldsymbol{\Lambda}\mathbf{A}\mathbf{n}\|^2}, \tag{12} $$

provided $\mathbf{A}\mathbf{n}\neq\mathbf{0}$ (generic).

**Proof.** The task rows $\mathbf{J}\ddot{\mathbf{q}}=\mathbf{a}^*-\dot{\mathbf{J}}\dot{\mathbf{q}}$ hold exactly in the limit, so $\ddot{\mathbf{q}}=\mathbf{u}_p+\mu\mathbf{n}$. Minimising $\|\boldsymbol{\Lambda}(\mathbf{A}\mathbf{u}_p+\mathbf{b}+\mu\mathbf{A}\mathbf{n})\|^2$ over the scalar $\mu$ gives (12) by setting the derivative to zero; the second derivative is $2\|\boldsymbol{\Lambda}\mathbf{A}\mathbf{n}\|^2>0$. $\square$

*Verified* (gradient at $\mu^*$ is $2\times10^{-8}$). Proposition 4 gives the exact strict-priority counterpart of the soft-weighted QP, is the reference for checking the QP solver in unit tests (item 2.4), and shows that in the strict version the reaction has exactly one scalar degree of freedom, the property exploited by reaction-aware null-space motion; the soft QP (11) relaxes tracking so that the reaction can be reduced further when tracking tolerance allows.

## 7. Truss gait planner

### 7.1 Graph

Anchors $\mathcal{A}$ are the sockets of the truss with positions $\mathbf{p}_a$ and allowed docking approach axes $\mathbf{f}\in\{\pm\mathbf{e}_x,\pm\mathbf{e}_y,\pm\mathbf{e}_z\}$ (the face on which the grapple seats). A node is $(a,\mathbf{f},\phi)$ with $\phi$ a swivel bin (Section 3.4, $N_\phi=12$ bins on $[-\pi,\pi)$). A directed edge $(a,\mathbf{f},\phi)\to(b,\mathbf{f}',\phi')$ exists if there is a collision-free tip path from the pose at $a$ to the docking pose at $b$ under joint limits (feasibility test in 7.2). By Proposition 1 the arrival configuration $\mathbf{q}_{\text{arr}}$ at $b$ becomes $\mathbf{P}\mathbf{q}_{\text{arr}}$ as the start configuration of the next step, so $\phi'$ at $b$ determines the new start swivel exactly; no separate swap logic is needed in the graph.

### 7.2 Edge feasibility and manipulability

For a candidate edge sample $K=20$ tip poses along the interpolated path (straight tip line, geodesic orientation). For each sample compute IK by continuation from the start swivel (Section 3.4). The edge is feasible if all samples satisfy the joint limits and $d_k>d_s$. The edge manipulability is $w_{\min}(e)=\min_{s}w(\mathbf{q}_s)$ over the samples (the maximum over the arrival bins is taken per node pair).

### 7.3 Edge cost

$$ c(e) = c_0 + \alpha_L\|\mathbf{p}_b-\mathbf{p}_a\| + \alpha_w\big(-\ln\max(w_{\min}(e),\epsilon)\big) + \alpha_q\|\Delta\mathbf{q}\|_1 + \alpha_c\,\max\!\big(0,\,d_i-d_{\min}(e)\big), \tag{13} $$

with $c_0>0$ a per-step cost. All terms are nonnegative, so Dijkstra's algorithm returns a globally optimal route in the finite graph. Weights are tuned on seeds $100$ to $119$ alongside Section 6.4.

### 7.4 Shortest-hop baseline (SH)

SH uses (13) with $\alpha_w=\alpha_q=\alpha_c=0$ and the same feasibility test: shortest Euclidean hop sequence subject only to reachability and non-collision (used by M1, M2, and M3-SH).

## 8. Interfaces to later work items

| Item | Uses |
|---|---|
| 2.1 URDF | Sections 2.1 to 2.3 (tables are the URDF values) |
| 2.2 kinematics library | Eq. (1), (2), (3), (5), (7), (8); unit tests mirror Section 9 |
| 2.3 and 2.4 solvers | Section 5 (M1, M2), Section 6 (M3), Section 7 (gait) |
| 3.4 validation | Eq. (7) compared with the Gazebo force/torque sensor (note: the sensor reports the wrench at the sensor frame; the transport to $\{A\}$ of Eq. (7) must be applied) |
| 4.5 Chapter 4 | The equations of Sections 3 to 7 with the same numbering |

## 9. Verification record

`python scripts/verify_math_spec.py` (numpy only), run on 2026-12-04:

| Check | Residual | Tolerance |
|---|---|---|
| Zero-configuration tip distance $=2.0\text{ m}$ | $0$ | $10^{-12}$ |
| Proposition 1, $\max\|\mathbf{T}(\mathbf{P}\mathbf{q})\mathbf{T}(\mathbf{q})-\mathbf{I}\|$ (200 configurations) | $6.7\times10^{-16}$ | $10^{-12}$ |
| Proposition 1, other sign patterns that also work | 0 | 0 |
| Proposition 2, Jacobian identity (finite-difference Jacobians) | $3.3\times10^{-9}$ | $10^{-6}$ |
| Proposition 2, relative change of $w$ | $4.4\times10^{-8}$ | $10^{-6}$ |
| Eq. (4), elbow-distance identity | $8.9\times10^{-16}$ | $10^{-12}$ |
| $\nabla w$ formula (Section 5.3) | $5.8\times10^{-10}$ | $10^{-6}$ |
| Proposition 3, RNEA base wrench vs. $\dot{\mathbf{h}}_A$ | $4.5\times10^{-9}$ | $10^{-6}$ |
| $\mathbf{A}\ddot{\mathbf{q}}+\mathbf{b}$ vs. RNEA; $\mathbf{A}$ vs. momentum matrix | $1\times10^{-14}$ | $10^{-9}$ |
| Rank of $\mathbf{A}_A$ | 6 | 6 |
| Proposition 4, gradient at $\mu^*$ | $1.8\times10^{-8}$ | $10^{-6}$ |

The Pinocchio implementation (item 2.2) re-checks the same identities against the library, which is independent of the hand-written recursion above.

## 10. Assumptions and limits

- Rigid links and joints; no harmonic-drive compliance, backlash, or friction (out of scope in `project-plan.md`).
- Rigid, fixed anchor; the truss does not move under the reaction wrench. The reported wrench is the load that a real socket would have to carry.
- Inertial values are nominal (Section 2.3). Results are valid for that allocation; the sensitivity to $\pm20\%$ mass variation is reserved as an optional analysis.
- The QP of Section 6 is posed for free-motion segments. Tip contact during docking is handled by the grapple controller and logged separately; Eq. (8) includes ${}^{A}\mathbf{w}_{\text{tip}}$ for the Gazebo validation of E3.
- Initial weights in Section 6.4 are initial values and are fixed only after tuning on the separate tuning seeds.
