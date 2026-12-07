# Literature matrix

Status: `v1.0` (Work Item 1.2). Retrieval and verification date: 2026-12-04. Bibliography source: `report/references.bib`.

## 1. Review protocol

**Review type.** Systematic literature survey with a documented search and selection procedure (single-pass screening on title, venue, and abstract-level metadata).

**Research questions.**

- RQ-L1: Which locomotion and base-swapping kinematic formulations exist for inchworm-type or truss-walking manipulators?
- RQ-L2: How is base reaction (disturbance) treated in redundant space-manipulator control, and does any formulation target a structure-anchored base?
- RQ-L3: Which QP-based or null-space kinematic-control frameworks provide constraint handling suitable for a reaction-aware whole-body solver?
- RQ-L4: How are 3-D truss climbing paths and grip sequences planned, and which objectives do they optimise?

**Sources searched.** Crossref REST API (bibliographic queries and DOI resolution), arXiv API (title and keyword queries), and general web search for discovery. All three were queried on 2026-12-04.

**Search strings (combined with Boolean AND within a group).**

| Group | Terms |
|---|---|
| Inchworm / truss walking | inchworm robot; self-mobile space manipulator; walking space manipulator; truss climbing robot; biped climbing robot spatial truss; relocatable manipulator; space truss locomotion; end-over-end walking |
| Reaction control | reaction null space; free-floating space manipulator; base disturbance minimisation; zero reaction manoeuvre; generalized Jacobian; dual-arm base reaction |
| Kinematic control | manipulability; damped least squares; task-priority redundancy; gradient projection; hierarchical quadratic programming; whole-body QP; inequality tasks |
| Dynamics and tools | recursive Newton-Euler; rigid-body dynamics algorithms; Pinocchio; OSQP; ProxQP; ROS 2; Gazebo; OMPL |
| Planning | truss path planning; grip sequence planning; collision-free single-step trajectory; RRT-Connect |
| Extension / statistics | AprilTag; visual servoing; Wilcoxon signed-rank |

**Inclusion criteria.** (I1) Peer-reviewed journal or conference record with a resolvable DOI, a book with a DOI, or an arXiv preprint with a resolvable identifier; (I2) addresses at least one of RQ-L1 to RQ-L4 or is the primary reference of a tool fixed in ADR 0001; (I3) bibliographic metadata returned by Crossref/arXiv matches the record. No lower date bound (foundational work dates from 1977); upper bound is the retrieval date.

**Exclusion criteria.** (E1) Vendor brochures, press releases, patents, and theses as evidence of scientific claims (the GITAI datasheet is kept only as the source of robot parameters); (E2) records whose identifier could not be confirmed; (E3) items on inchworm soft robots or micro-scale crawlers without relevance to rigid truss manipulators.

**Selection outcome.** 62 records included: 58 with DOI and 4 arXiv preprints, plus one manufacturer datasheet cited only for robot parameters. The breakdown by cluster is given in Section 2. Records for which no identifier could be confirmed are listed in Section 5 and excluded.

**Verification.** For every included record the identifier was resolved against Crossref (DOI) or the arXiv API, and the returned title, first author, year, and venue were compared with the bibliography entry. Four conference records returned a publication-system date later than the conference year; the conference year was used. One Crossref record lacks author data (Liégeois, 1977) and was completed manually. Reading depth: identifier and bibliographic metadata are verified for all entries; a full-text check of each statement taken from a source is required before the statement is kept in the final report.

## 2. Matrix

Columns: *Key* = BibTeX key; *Takeaway* = how the source is used in this project.

### A. Space robotics context and surveys

| Key | Reference | Identifier | Takeaway |
|---|---|---|---|
| `moosavian2007free` | S. Ali A. Moosavian, Evangelos Papadopoulos (2007). Free-flying robots in space: an overview of dynamics modeling, planning and control. *Robotica* | doi:10.1017/s0263574707003438 | Overview of dynamics, planning and control of free-flying space robots; taxonomy (fixed-, free-floating, free-flying) used to place the anchored inchworm case. |
| `yoshida2009achievements` | Kazuya Yoshida (2009). Achievements in space robotics. *IEEE Robotics & Automation Magazine* | doi:10.1109/mra.2009.934818 | Overview of flight-proven space manipulators (e.g. ETS-VII, ISS arms); sets the operational context for on-orbit manipulators. |
| `floresabad2014review` | Angel Flores-Abad, Ou Ma, Khanh Pham et al. (2014). A review of space robotics technologies for on-orbit servicing. *Progress in Aerospace Sciences* | doi:10.1016/j.paerosci.2014.03.002 | Review of robotics for on-orbit servicing; motivates dexterous long-reach arms and positions relocatable/walking arms among servicing options. |

### B. Space-manipulator dynamics and reaction (null-space) control

| Key | Reference | Identifier | Takeaway |
|---|---|---|---|
| `umetani1989resolved` | Y. Umetani, K. Yoshida (1989). Resolved motion rate control of space manipulators with generalized Jacobian matrix. *IEEE Transactions on Robotics and Automation* | doi:10.1109/70.34766 | Generalized Jacobian for base-coupled space manipulators; for an anchored base it reduces to the ordinary geometric Jacobian (limit case used in M1/M2). |
| `papadopoulos1991nature` | E. Papadopoulos, S. Dubowsky (1991). On the nature of control algorithms for free-floating space manipulators. *IEEE Transactions on Robotics and Automation* | doi:10.1109/70.105384 | Control algorithms for free-floating manipulators and their dependence on base-manipulator coupling; reference for coupling terms we deliberately drop (anchored base). |
| `nenchev1992analysis` | D. Nenchev, Y. Umetani, K. Yoshida (1992). Analysis of a redundant free-flying spacecraft/manipulator system. *IEEE Transactions on Robotics and Automation* | doi:10.1109/70.127234 | Redundant free-flying spacecraft/manipulator: using redundancy to shape base disturbance; direct precedent for spending the 7th DOF on reaction. |
| `dubowsky1993kinematics` | S. Dubowsky, E. Papadopoulos (1993). The kinematics, dynamics, and control of free-flying and free-floating space robotic systems. *IEEE Transactions on Robotics and Automation* | doi:10.1109/70.258046 | Unified kinematics, dynamics and control of free-flying/free-floating systems; background for momentum-based modelling of base reaction. |
| `nenchev1999impact` | D.N. Nenchev, K. Yoshida (1999). Impact analysis and post-impact motion control issues of a free-floating Space robot subject to a force impulse. *IEEE Transactions on Robotics and Automation* | doi:10.1109/70.768186 | Impact analysis and post-impact motion for free-floating robots; informs the dock/undock transient (impulse) analysis in E3. |
| `nenchev1999reaction` | D.N. Nenchev, K. Yoshida, P. Vichitkulsawat et al. (1999). Reaction null-space control of flexible structure mounted manipulator systems. *IEEE Transactions on Robotics and Automation* | doi:10.1109/70.817666 | Reaction null-space control for manipulators mounted on a flexible structure; closest control-level precedent for reaction-aware motion on a structure-mounted base. |
| `yoshida2001zero` | K. Yoshida, K. Hashizume, S. Abiko (2001). Zero reaction maneuver: flight validation with ETS-VII space robot and extension to kinematically redundant arm. *Proceedings 2001 ICRA. IEEE International Conference on Robotics and Automation (Cat. No.01CH37164)* | doi:10.1109/robot.2001.932590 | Zero-reaction manoeuvre with flight validation on ETS-VII; evidence that reaction-minimising motion is flight-relevant. |
| `aghili2009coordination` | Farhad Aghili (2009). Coordination control of a free-flying manipulator and its base attitude to capture and detumble a noncooperative satellite. *2009 IEEE/RSJ International Conference on Intelligent Robots and Systems* | doi:10.1109/iros.2009.5353968 | Coordinated arm/base-attitude control for capture and detumbling; reference for treating contact wrenches at the tip (f_tip) in space dynamics. |
| `nenchev2013reaction` | D. N. Nenchev (2013). Reaction Null Space of a multibody system with applications in robotics. *Mechanical Sciences* | doi:10.5194/ms-4-97-2013 | Overview of the Reaction Null Space (RNS) concept and applications; source of the definition we adapt to an anchored base (kernel of the 6x7 momentum matrix). |
| `wei2016optimal` | Xiao-Peng Wei, Jian-Xia Zhang, Dong-Sheng Zhou et al. (2016). Optimal Path Planning for Minimizing Base Disturbance of Space Robot. *International Journal of Advanced Robotic Systems* | doi:10.5772/62126 | Optimal path planning for minimising base disturbance; offline counterpart to our per-step reaction cost. |
| `jin2017reaction` | Ming-He Jin, Cheng Zhou, Ye-Chao Liu et al. (2017). Reaction torque control of redundant free-floating space robot. *International Journal of Automation and Computing* | doi:10.1007/s11633-017-1067-x | Reaction-torque-based control of a redundant free-floating robot under strict and non-strict task priority; compared against our soft-weighted QP formulation. |
| `xie2019compensation` | Yaen Xie, Xiande Wu, Takaya Inamori et al. (2019). Compensation of base disturbance using optimal trajectory planning of dual-manipulators in a space robot. *Advances in Space Research* | doi:10.1016/j.asr.2018.10.034 | Dual-manipulator trajectory optimisation to compensate base disturbance; shows reaction objectives in optimisation-based planning. |
| `zhou2026base` | Shixiang Zhou, Jinguo Liu, Hongwei Gao et al. (2026). Base-reaction-aware trajectory planning and safe execution for a free-floating dual-arm space robot. *Advances in Space Research* | doi:10.1016/j.asr.2026.08.112 | Recent base-reaction-aware trajectory planning for a free-floating dual-arm robot; closest recent work, but floating-base rather than truss-anchored. |

### C. Inchworm, truss-walking and truss-climbing locomotion and planning

| Key | Reference | Identifier | Takeaway |
|---|---|---|---|
| `xu1992control` | Y. Xu, B. Brown, M. Friedman et al. (1992). Control system of Self-Mobile Space Manipulator. *Proceedings 1992 IEEE International Conference on Robotics and Automation* | doi:10.1109/robot.1992.220187 | Control system of the self-mobile space manipulator; early base-swapping control architecture. |
| `nechyba1994sm` | M.C. Nechyba, Yangsheng Xu (1994). SM/sup 2/ for new space station structure: autonomous locomotion and teleoperation control. *Proceedings of the 1994 IEEE International Conference on Robotics and Automation* | doi:10.1109/robot.1994.351337 | SM2 locomotion on space-station truss with autonomous and teleoperated control; precedent for truss gait execution. |
| `xu1994modeling` | Yangsheng Xu, Hiroshi Ueno (1994). Modeling and configuration-independent control of a self-mobile space manipulator. *Journal of Intelligent & Robotic Systems* | doi:10.1007/bf01276704 | Self-mobile (walking) space manipulator on trusswork: 5-DOF laboratory robot with kinematic/dynamic modelling and configuration-independent control; historical anchor for base swapping. |
| `nechyba1995human` | M.C. Nechyba, Yangsheng Xu (1995). Human-robot cooperation in space: SM/sup 2/ for new space station structure. *IEEE Robotics & Automation Magazine* | doi:10.1109/100.476624 | SM2 human-robot cooperation on the station truss; application context for truss walkers. |
| `peidro2015inverse` | Adrian Peidro, Arturo Gil, Jose Maria Marin et al. (2015). Inverse Kinematic Analysis of a Redundant Hybrid Climbing Robot. *International Journal of Advanced Robotic Systems* | doi:10.5772/61748 | Inverse kinematics of a redundant hybrid climbing robot; precedent for closed-form/redundancy handling in symmetric climbers. |
| `chen2016multi` | Weinan Chen, Shichao Gu, Yisheng Guan et al. (2016). A multi-layered path planning algorithm for truss climbing with a biped robot. *2016 IEEE International Conference on Information and Automation (ICIA)* | doi:10.1109/icinfa.2016.7832002 | Multi-layered path planning for biped truss climbing (global route + local step planning); basis for our two-layer gait planner structure. |
| `zhu2016single` | Haifei Zhu, Yisheng Guan, Shengjun Chen et al. (2016). Single-step collision-free trajectory planning of biped climbing robots in spatial trusses. *Robotics and Biomimetics* | doi:10.1186/s40638-016-0033-3 | Single-step collision-free trajectory planning for biped climbing in spatial trusses (sampling-based plus smoothing); baseline style for the single-step layer. |
| `gu2018optimal` | Shichao Gu, Haifei Zhu, Hui Li et al. (2018). Optimal Collision-Free Grip Planning for Biped Climbing Robots in Complex Truss Environment. *Applied Sciences* | doi:10.3390/app8122533 | Collision-free grip planning that minimises climbing steps with kinematic and transition-grip manipulability considerations; direct precedent for the manipulability-aware gait cost. |
| `dai2020spatial` | Ye Dai, Zhaoxu Liu, Yunshan Qi et al. (2020). Spatial cellular robot in orbital truss collision-free path planning. *Mechanical Sciences* | doi:10.5194/ms-11-233-2020 | Cellular-robot path planning in an orbital truss with ant-colony optimisation; geometric global planner baseline. |
| `liu2021motion` | Chao Liu, Sencheng Yu, Mark Yim (2021). Motion Planning for Variable Topology Trusses: Reconfiguration and Locomotion. *arXiv preprint (IEEE Transactions on Robotics, vol. 39, no. 3, pp. 2020-2039, June 2023)* | arXiv:2108.00309 | Motion planning for variable-topology trusses covering reconfiguration and locomotion; truss locomotion from the structure side. |
| `schneider2021reachbot` | Stephanie Schneider, Andrew Bylard, Tony G. Chen et al. (2021). ReachBot: A Small Robot for Large Mobile Manipulation Tasks. *arXiv preprint* | arXiv:2110.10829 | ReachBot: a small robot with extendable booms for large mobile-manipulation tasks; microgravity-relevant grasp-based mobility concept. |
| `zhu2021planning` | Haifei Zhu, Junhua Lu, Shichao Gu et al. (2021). Planning Three-Dimensional Collision-Free Optimized Climbing Path for Biped Wall-Climbing Robots. *IEEE/ASME Transactions on Mechatronics* | doi:10.1109/tmech.2020.3045089 | 3-D collision-free optimised climbing path for biped wall-climbing robots; reference for path-level optimisation beyond truss structures. |
| `chen2022modelling` | T. Chen, Q. Wang, H. Wen et al. (2022). Modelling and path planning of biped robot climbing on space truss. *IET Conference Proceedings* | doi:10.1049/icp.2022.2018 | Modelling and path planning of a biped robot climbing a space truss; closest recent truss-climbing planning record. |
| `dai2023three` | Ye Dai, Shikun Li, Xinda Chen et al. (2023). Three-dimensional truss path planning of cellular robots based on improved sparrow algorithm. *Robotica* | doi:10.1017/s0263574723001480 | 3-D truss path planning of cellular robots with an improved sparrow search algorithm; recent metaheuristic baseline for global route search. |
| `hoffman2023design` | Enrico Mingo Hoffman, Arturo Laurenzi, Francesco Ruscelli et al. (2023). Design and Validation of a Multi-Arm Relocatable Manipulator for Space Applications. *arXiv preprint* | arXiv:2301.09863 | Multi-arm relocatable manipulator for space: design and validation with a sample-based planner constrained to the contact manifold; relocation reference. |
| `chen2024locomotion` | Tony G. Chen, Stephanie Newdick, Julia Di et al. (2024). Locomotion as Manipulation with ReachBot. *arXiv preprint (Science Robotics 2024)* | arXiv:2407.00973 | Locomotion as manipulation with ReachBot; reasoning about anchor sequences and force closure for grasp-based locomotion. |
| `rodriguez2024hybrid` | Ismael Rodríguez, Sergio Quintero, Jean-Pascal Lutze et al. (2024). Hybrid Motion Planner for a Multi-Armed Robot Performing On-orbit Loco-manipulation Tasks. *2024 IEEE Aerospace Conference* | doi:10.1109/aero58975.2024.10521183 | Hybrid motion planner for a multi-armed robot performing on-orbit loco-manipulation; contact-sequence plus joint-level planning layering. |
| `merila2026climbing` | John R. Merila, Jeremiah Neubert (2026). The Climbing Collaborative Mobile Manipulator for Outfitting Truss Structures. *AIAA SCITECH 2026 Forum* | doi:10.2514/6.2026-0168 | Climbing collaborative mobile manipulator for outfitting truss structures; recent platform-level work on truss operation. |

### D. Redundancy resolution, null-space and QP-based kinematic control

| Key | Reference | Identifier | Takeaway |
|---|---|---|---|
| `liegeois1977automatic` | Alain Liégeois (1977). Automatic Supervisory Control of the Configuration and Behavior of Multibody Mechanisms. *IEEE Transactions on Systems, Man, and Cybernetics* | doi:10.1109/tsmc.1977.4309644 | Gradient projection onto the Jacobian null space for configuration optimisation; origin of the M2 null-space term. |
| `maciejewski1985obstacle` | Anthony A. Maciejewski, Charles A. Klein (1985). Obstacle Avoidance for Kinematically Redundant Manipulators in Dynamically Varying Environments. *The International Journal of Robotics Research* | doi:10.1177/027836498500400308 | Obstacle avoidance by redundancy exploitation (gradient projection); basis of the clearance term in M2/M3. |
| `yoshikawa1985manipulability` | Tsuneo Yoshikawa (1985). Manipulability of Robotic Mechanisms. *The International Journal of Robotics Research* | doi:10.1177/027836498500400201 | Definition of the manipulability measure w = sqrt(det(J J^T)); used in M2/M3 and in the gait cost. |
| `nakamura1986inverse` | Yoshihiko Nakamura, Hideo Hanafusa (1986). Inverse Kinematic Solutions With Singularity Robustness for Robot Manipulator Control. *Journal of Dynamic Systems, Measurement, and Control* | doi:10.1115/1.3143764 | Singularity-robust inverse kinematics (damped pseudo-inverse); companion reference for M1 damping. |
| `wampler1986manipulator` | Charles Wampler (1986). Manipulator Inverse Kinematic Solutions Based on Vector Formulations and Damped Least-Squares Methods. *IEEE Transactions on Systems, Man, and Cybernetics* | doi:10.1109/tsmc.1986.289285 | Damped least-squares inverse kinematics; the M1 solver. |
| `khatib1987unified` | O. Khatib (1987). A unified approach for motion and force control of robot manipulators: The operational space formulation. *IEEE Journal on Robotics and Automation* | doi:10.1109/jra.1987.1087068 | Operational-space formulation; background for task-space dynamics and wrench mapping. |
| `nakamura1987task` | Yoshihiko Nakamura, Hideo Hanafusa, Tsuneo Yoshikawa (1987). Task-Priority Based Redundancy Control of Robot Manipulators. *The International Journal of Robotics Research* | doi:10.1177/027836498700600201 | Task-priority redundancy control with null-space projection; the structure of M2. |
| `siciliano1991general` | B. Siciliano, J.-J.E. Slotine (1991). A general framework for managing multiple tasks in highly redundant robotic systems. *Fifth International Conference on Advanced Robotics 'Robots in Unstructured Environments* | doi:10.1109/icar.1991.240390 | General framework for multiple prioritised tasks in redundant robots; reference for strict priority vs. our weighted QP. |
| `chiaverini1997singularity` | S. Chiaverini (1997). Singularity-robust task-priority redundancy resolution for real-time kinematic control of robot manipulators. *IEEE Transactions on Robotics and Automation* | doi:10.1109/70.585902 | Singularity-robust task-priority resolution for real-time kinematic control; stability near singularities for M1/M2. |
| `mansard2009unified` | N. Mansard, O. Khatib, A. Kheddar (2009). A Unified Approach to Integrate Unilateral Constraints in the Stack of Tasks. *IEEE Transactions on Robotics* | doi:10.1109/tro.2009.2020345 | Unilateral constraints in the stack of tasks; handling of inequality constraints in prioritised control. |
| `kanoun2011kinematic` | Oussama Kanoun, Florent Lamiraux, Pierre-Brice Wieber (2011). Kinematic Control of Redundant Manipulators: Generalizing the Task-Priority Framework to Inequality Task. *IEEE Transactions on Robotics* | doi:10.1109/tro.2011.2142450 | Task-priority framework generalised to inequality tasks; justification for joint-limit and clearance inequalities in M3. |
| `saab2013dynamic` | Layale Saab, Oscar E. Ramos, Francois Keith et al. (2013). Dynamic Whole-Body Motion Generation Under Rigid Contacts and Other Unilateral Constraints. *IEEE Transactions on Robotics* | doi:10.1109/tro.2012.2234351 | Whole-body motion generation under rigid contacts and unilateral constraints with QP; template for contact-wrench-aware QP with joint and torque bounds. |
| `escande2014hierarchical` | Adrien Escande, Nicolas Mansard, Pierre-Brice Wieber (2014). Hierarchical quadratic programming: Fast online humanoid-robot motion generation. *The International Journal of Robotics Research* | doi:10.1177/0278364914521306 | Hierarchical quadratic programming for fast online motion generation; reference for QP-based prioritised IK and warm-started solving. |
| `bouyarmane2018weight` | Karim Bouyarmane, Abderrahmane Kheddar (2018). On Weight-Prioritized Multitask Control of Humanoid Robots. *IEEE Transactions on Automatic Control* | doi:10.1109/tac.2017.2752085 | Weight-prioritised multi-task control formulated as QP; supports the soft-weighted objective of M3. |

### E. Dynamics, solvers, middleware and planning tools

| Key | Reference | Identifier | Takeaway |
|---|---|---|---|
| `luh1980line` | J. Y. S. Luh, M. W. Walker, R. P. C. Paul (1980). On-Line Computational Scheme for Mechanical Manipulators. *Journal of Dynamic Systems, Measurement, and Control* | doi:10.1115/1.3149599 | Recursive Newton-Euler algorithm; origin of the RNEA used for base wrench and torque computation. |
| `kuffner2000rrt` | J.J. Kuffner, S.M. LaValle (2000). RRT-connect: An efficient approach to single-query path planning. *Proceedings 2000 ICRA. Millennium Conference. IEEE International Conference on Robotics and Automation. Symposia Proceedings (Cat. No.00CH37065)* | doi:10.1109/robot.2000.844730 | RRT-Connect planner; single-query planner used in the sampling-based baselines cited above. |
| `koenig2004design` | N. Koenig, A. Howard (2004). Design and use paradigms for gazebo, an open-source multi-robot simulator. *2004 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS) (IEEE Cat. No.04CH37566)* | doi:10.1109/iros.2004.1389727 | Gazebo simulator design; physics-simulation reference for Chapter 3. |
| `featherstone2008rigid` | Roy Featherstone (2008). Rigid Body Dynamics Algorithms. *Springer (book)* | doi:10.1007/978-1-4899-7560-7 | Spatial-algebra treatment of rigid-body dynamics; notation for momentum matrix, RNEA and spatial forces in docs/math-spec.md. |
| `sucan2012open` | Ioan A. Sucan, Mark Moll, Lydia E. Kavraki (2012). The Open Motion Planning Library. *IEEE Robotics & Automation Magazine* | doi:10.1109/mra.2012.2205651 | OMPL sampling-based planning library; single-step planning baseline infrastructure. |
| `carpentier2018analytical` | Justin Carpentier, Nicolas Mansard (2018). Analytical Derivatives of Rigid Body Dynamics Algorithms. *Robotics: Science and Systems XIV* | doi:10.15607/rss.2018.xiv.038 | Analytical derivatives of rigid-body dynamics algorithms; used for torque/reaction gradients in the QP. |
| `carpentier2019pinocchio` | Justin Carpentier, Guilhem Saurel, Gabriele Buondonno et al. (2019). The Pinocchio C++ library : A fast and flexible implementation of rigid body dynamics algorithms and their analytical derivatives. *2019 IEEE/SICE International Symposium on System Integration (SII)* | doi:10.1109/sii.2019.8700380 | Pinocchio library (ADR 0001 kernel): kinematics, Jacobians, RNEA and derivatives. |
| `stellato2020osqp` | Bartolomeo Stellato, Goran Banjac, Paul Goulart et al. (2020). OSQP: an operator splitting solver for quadratic programs. *Mathematical Programming Computation* | doi:10.1007/s12532-020-00179-2 | OSQP solver (ADR 0001): ADMM-based convex QP with warm start; M3 solver. |
| `macenski2022robot` | Steven Macenski, Tully Foote, Brian Gerkey et al. (2022). Robot Operating System 2: Design, architecture, and uses in the wild. *Science Robotics* | doi:10.1126/scirobotics.abm6074 | ROS 2 design and architecture; middleware reference for Chapter 3. |
| `bambade2025proxqp` | Antoine Bambade, Fabian Schramm, Sarah El-Kazdadi et al. (2025). ProxQP: an Efficient and Versatile Quadratic Programming Solver for Real-Time Robotics Applications and Beyond. *IEEE Transactions on Robotics* | doi:10.1109/tro.2025.3577107 | ProxQP solver (ADR 0001 alternative): proximal augmented-Lagrangian QP for robotics. |

### F. Perception extension and statistics

| Key | Reference | Identifier | Takeaway |
|---|---|---|---|
| `wilcoxon1945individual` | Frank Wilcoxon (1945). Individual Comparisons by Ranking Methods. *Biometrics Bulletin* | doi:10.2307/3001968 | Wilcoxon signed-rank test; paired nonparametric test for E2. |
| `chaumette2006visual` | Francois Chaumette, Seth Hutchinson (2006). Visual servo control. I. Basic approaches. *IEEE Robotics & Automation Magazine* | doi:10.1109/mra.2006.250573 | Visual servo control basics (PBVS/IBVS); extension 3.5. |
| `olson2011apriltag` | Edwin Olson (2011). AprilTag: A robust and flexible visual fiducial system. *2011 IEEE International Conference on Robotics and Automation* | doi:10.1109/icra.2011.5979561 | AprilTag fiducial system; extension 3.5 (visual docking). |
| `wang2016apriltag` | John Wang, Edwin Olson (2016). AprilTag 2: Efficient and robust fiducial detection. *2016 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)* | doi:10.1109/iros.2016.7759617 | AprilTag 2 detector; extension 3.5. |

Cluster sizes: S = 3, R = 13, I = 18, K = 14, T = 10, P = 4. One additional entry (`gitai2023in2`) is a manufacturer datasheet used only as parameter source.

## 3. Synthesis

**S1. Base swapping is established; its kinematics are rarely unified.** Walking manipulators on trusses date from the self-mobile space manipulator and SM2 work (`xu1994modeling`, `nechyba1994sm`). Later climbing-robot work treats gait through step-wise grip planning (`chen2016multi`, `gu2018optimal`, `zhu2021planning`). In the records retrieved, the kinematic description is given per robot and per gait phase; a single formulation that maps the chain from either end onto one parameterisation is not the focus. For a symmetric chain this mapping is exact (docs/math-spec.md, Proposition 1).

**S2. Reaction control targets floating bases.** The reaction null-space line (`nenchev1992analysis`, `nenchev1999reaction`, `nenchev2013reaction`, `yoshida2001zero`) and the generalized-Jacobian line (`umetani1989resolved`, `papadopoulos1991nature`, `dubowsky1993kinematics`) concern disturbance of a free-floating satellite base. Recent optimisation-based variants remain floating-base (`wei2016optimal`, `xie2019compensation`, `zhou2026base`). The exception in the retrieved set is `nenchev1999reaction` (flexible-structure-mounted manipulators). For a rigid truss anchor, the relevant quantity is the wrench transmitted through the grapple socket, not the attitude of a free base. Within the search bounds stated in Section 1, no record formulated that wrench as a per-step QP term for a base-swapping chain.

**S3. QP whole-body control supplies the constraint machinery.** Prioritised and weighted QP formulations with inequality tasks (`kanoun2011kinematic`, `escande2014hierarchical`, `saab2013dynamic`, `bouyarmane2018weight`) provide joint, velocity, and torque bounds with warm-started solvers (`stellato2020osqp`, `bambade2025proxqp`). These were developed for humanoids and fixed-base arms. Their transfer to an anchored space chain with reaction-wrench cost is the gap addressed by M3.

**S4. Truss planners optimise steps and geometry, not dynamic load.** Retrieved truss planners minimise step count, path length, or use metaheuristics for collision-free routes (`gu2018optimal`, `dai2020spatial`, `dai2023three`, `zhu2016single`). Manipulability appears as a transition-grip criterion in `gu2018optimal`. The retrieved abstracts do not report anchor-wrench metrics. This supports evaluating peak base force and torque as a first-class metric.

**S5. Limits of this survey.** Search was run through Crossref, arXiv, and web discovery only; publisher-specific databases (IEEE Xplore, ScienceDirect, Scopus, Web of Science) were not queried directly, and records without a resolvable identifier were dropped. Claims of absence in S2 to S4 are therefore bounded to the retrieved set and must be phrased that way in the report.

## 4. Consequences for the specification and plan

| Finding | Consequence | Applied in |
|---|---|---|
| S2, S3: contributions of M3 mix three elements (QP form, reaction term, gait planner) | Add ablation variants of M3 that switch one element off: M3-R0 (reaction weight 0), M3-SH (M3 solver with shortest-hop gait). Needed to attribute any gain | `docs/task-spec.md` Sec. 3, `docs/project-plan.md` item 4.2 |
| S4: step count and path length dominate planners | Report step count and traversal time next to dynamic metrics, so M3 is compared on the metrics prior planners optimise | `docs/task-spec.md` Sec. 4 |
| S2: reaction is the target quantity | Add integrated reaction impulse and torque utilisation to peak wrench metrics | `docs/task-spec.md` Sec. 4 |
| Yoshikawa w depends on unit scaling | Report w (invariant under base swap, Proposition 2 in math-spec) and sigma_min of the unit-normalised Jacobian | `docs/task-spec.md` Sec. 4 |
| Paired scenarios, non-normal metrics | Wilcoxon signed-rank on per-scenario pairs (`wilcoxon1945individual`) with Holm correction and bootstrap confidence intervals | `docs/task-spec.md` Sec. 5, item 4.4 |

## 5. Candidates identified but not included

| Candidate | Reason |
|---|---|
| Hierarchical truss path planning for biped climbing (Fabregat-Jaén et al., 2024; repository record only) | Identifier not confirmed in Crossref/arXiv during this survey |
| Inchworm-like climbing robot with cable-driven grippers (Shou et al., IEEE/ASME Trans. Mechatronics, 2023) | Only supplementary-material DOIs were returned; main-article DOI not confirmed |
| Self-relocatable robot motion planning (repository record on CORE) | No DOI returned; related content covered by `rodriguez2024hybrid` and `hoffman2023design` |
| MIT/NASA inchworm and lattice-robot reports (conference/NTRS documents) | Report-type records without a confirmed DOI; excluded under E2 |
| GITAI press and brochure material | Excluded under E1; datasheet kept for parameters only |
