import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { RoomEnvironment } from "three/addons/environments/RoomEnvironment.js";
import {
  JOINT_META,
  Q_LIMITS_RAD,
  analyticalIK,
  estimateBaseWrench,
  extractPoseRPY,
  fk,
  fkDetailed,
  isWithinLimits,
  manipulability,
  poseFromRPY,
  solveIK,
  swapBaseState,
} from "./kinematics.js";

import {
  GRASP_PROXIMITY_M as COLLISION_GRASP_M,
  SCENE_SPECS,
  checkWorldCollision,
  ikToWorldPose as ikSolveCollisionFree,
} from "./collision.js";

// =============================================================================
// 1. Math & Transform Helpers (Z-Up Robotics World inside Y-Up Three.js)
// =============================================================================
const GRASP_PROXIMITY_M = COLLISION_GRASP_M; // Strict 80 mm physical capture envelope

function anchorFrameMatrix(pos, zAxis) {
  const z = new THREE.Vector3(...zAxis).normalize();
  const ref = Math.abs(z.z) < 0.9 ? new THREE.Vector3(0, 0, 1) : new THREE.Vector3(1, 0, 0);
  const x = new THREE.Vector3().crossVectors(ref, z).normalize();
  const y = new THREE.Vector3().crossVectors(z, x).normalize();
  const m = new THREE.Matrix4();
  m.makeBasis(x, y, z);
  m.setPosition(pos[0], pos[1], pos[2]);
  return m;
}

function mat4ToThree(arr) {
  const m = new THREE.Matrix4();
  m.set(
    arr[0], arr[1], arr[2], arr[3],
    arr[4], arr[5], arr[6], arr[7],
    arr[8], arr[9], arr[10], arr[11],
    arr[12], arr[13], arr[14], arr[15]
  );
  return m;
}

function threeToArr(m) {
  const e = m.elements;
  return new Float64Array([
    e[0], e[4], e[8], e[12],
    e[1], e[5], e[9], e[13],
    e[2], e[6], e[10], e[14],
    e[3], e[7], e[11], e[15],
  ]);
}

function createSolarTexture() {
  const cv = document.createElement("canvas");
  cv.width = 256;
  cv.height = 256;
  const ctx = cv.getContext("2d");
  ctx.fillStyle = "#102138";
  ctx.fillRect(0, 0, 256, 256);
  ctx.strokeStyle = "#d9e4f2";
  ctx.lineWidth = 4;
  ctx.strokeRect(4, 4, 248, 248);
  ctx.strokeStyle = "rgba(226, 236, 248, 0.65)";
  ctx.lineWidth = 2;
  for (let i = 1; i < 4; i++) {
    const p = i * 64;
    ctx.beginPath(); ctx.moveTo(p, 6); ctx.lineTo(p, 250); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(6, p); ctx.lineTo(250, p); ctx.stroke();
  }
  const tex = new THREE.CanvasTexture(cv);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

function createHazardTexture() {
  const cv = document.createElement("canvas");
  cv.width = 128;
  cv.height = 128;
  const ctx = cv.getContext("2d");
  ctx.fillStyle = "#dc2626";
  ctx.fillRect(0, 0, 128, 128);
  ctx.fillStyle = "#111827";
  for (let x = -128; x < 256; x += 32) {
    ctx.beginPath();
    ctx.moveTo(x, 0);
    ctx.lineTo(x + 16, 0);
    ctx.lineTo(x + 144, 128);
    ctx.lineTo(x + 128, 128);
    ctx.closePath();
    ctx.fill();
  }
  const tex = new THREE.CanvasTexture(cv);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(1, 3);
  return tex;
}

// =============================================================================
// 2. Application State & End-Effector State Machine
// =============================================================================
// EE States: "OPEN" | "CLOSING" | "HOLDING" | "RELEASING"
const state = {
  sceneId: "scene1",
  mode: "TEACH", // TEACH | DRY-RUN | PLAY
  jogMode: "JOINT",
  servoOn: true,
  estop: false,
  darkTheme: false,
  speedScale: 0.65,
  camPreset: "iso",
  activeBase: "A",
  anchorId: "TD0",
  baseWorldMatrix: new THREE.Matrix4(),
  q: [0, 0, 0, 0, 0, 0, 0],
  dq: [0, 0, 0, 0, 0, 0, 0],
  swivelDeg: 0,
  eeState: "OPEN", // OPEN | CLOSING | HOLDING | RELEASING
  heldObjectId: null,
  clawProgress: 0.0, // 0 = open claws, 1 = closed claws
  toolSpinning: false,
  job: [],
  jobCursor: 0,
  pointCounter: 1,
  playing: false,
  activeAnim: null,
  stepsCompleted: 0,
  cycleTime: 0,
  reactionAware: true,
  logs: [],
};

function logEvent(msg, level = "info") {
  const ts = new Date().toTimeString().slice(0, 8);
  state.logs.unshift({ ts, msg, level });
  if (state.logs.length > 35) state.logs.pop();
  const el = document.getElementById("eventLog");
  if (el) {
    el.innerHTML = state.logs
      .map((l) => `<div class="log-entry ${l.level}">[${l.ts}] ${l.msg}</div>`)
      .join("");
  }
}

function setPhaseText(txt) {
  document.getElementById("hudDemoPhase").textContent = txt;
}

function showWarning(msg) {
  const el = document.getElementById("hudWarning");
  el.textContent = msg;
  el.style.display = "flex";
  logEvent(msg, "warn");
}

function clearWarning() {
  document.getElementById("hudWarning").style.display = "none";
}

// =============================================================================
// 3. Three.js Studio CAD Viewport Setup
// =============================================================================
const container = document.getElementById("canvasContainer");
const scene = new THREE.Scene();
scene.background = new THREE.Color(0xe6ecf4);

const camera = new THREE.PerspectiveCamera(44, container.clientWidth / container.clientHeight, 0.04, 60);
camera.position.set(2.9, 2.45, 3.25);

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setSize(container.clientWidth, container.clientHeight);
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.06;
container.appendChild(renderer.domElement);

const pmrem = new THREE.PMREMGenerator(renderer);
scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.07;
controls.target.set(0.85, 0.95, 0.0);
controls.update();

const hemiLight = new THREE.HemisphereLight(0xffffff, 0xb8c6d8, 0.85);
scene.add(hemiLight);

const keyLight = new THREE.DirectionalLight(0xffffff, 1.35);
keyLight.position.set(4.5, 6.5, 4.2);
keyLight.castShadow = true;
keyLight.shadow.mapSize.set(2048, 2048);
keyLight.shadow.camera.near = 0.5;
keyLight.shadow.camera.far = 20;
keyLight.shadow.camera.left = -4.5;
keyLight.shadow.camera.right = 4.5;
keyLight.shadow.camera.top = 4.5;
keyLight.shadow.camera.bottom = -4.5;
keyLight.shadow.bias = -0.0005;
scene.add(keyLight);

const rimLight = new THREE.DirectionalLight(0x93c5fd, 0.55);
rimLight.position.set(-4.0, 3.0, -3.5);
scene.add(rimLight);

// Z-up robotics world root
const worldGroup = new THREE.Group();
worldGroup.rotation.x = -Math.PI / 2;
scene.add(worldGroup);

const floorPlane = new THREE.Mesh(
  new THREE.PlaneGeometry(16, 16),
  new THREE.MeshStandardMaterial({ color: 0xdbe3ed, roughness: 0.86, metalness: 0.05 })
);
floorPlane.position.z = -0.055;
floorPlane.receiveShadow = true;
worldGroup.add(floorPlane);

const gridHelper = new THREE.GridHelper(12, 48, 0x94a3b8, 0xcbd5e1);
gridHelper.rotation.x = Math.PI / 2;
gridHelper.position.z = -0.052;
worldGroup.add(gridHelper);

// Shared textures & structural materials
const solarTex = createSolarTexture();
const hazardTex = createHazardTexture();
const strutMat = new THREE.MeshStandardMaterial({ color: 0x64748b, metalness: 0.66, roughness: 0.30 });
const darkMetalMat = new THREE.MeshStandardMaterial({ color: 0x1e242e, metalness: 0.62, roughness: 0.34 });
const alumMat = new THREE.MeshStandardMaterial({ color: 0xcbd5e1, metalness: 0.72, roughness: 0.25 });
const whiteHullMat = new THREE.MeshStandardMaterial({ color: 0xf1f5f9, metalness: 0.18, roughness: 0.32 });

// Collision red-flash state
let activeFlashTimer = null;
let flashMeshes = [];
function flashCollisionHighlight(robotPart, obstacleId) {
  flashMeshes.forEach(({ mesh, prevEmissive, prevIntensity }) => {
    if (mesh.material && mesh.material.emissive) {
      mesh.material.emissive.setHex(prevEmissive);
      mesh.material.emissiveIntensity = prevIntensity;
    }
  });
  flashMeshes = [];
  if (activeFlashTimer) clearTimeout(activeFlashTimer);

  const highlightMesh = (obj) => {
    if (!obj) return;
    obj.traverse((c) => {
      if (c.isMesh && c.material && c.material.emissive) {
        c.material = c.material.clone();
        flashMeshes.push({
          mesh: c,
          prevEmissive: c.material.emissive.getHex(),
          prevIntensity: c.material.emissiveIntensity || 0,
        });
        c.material.emissive.setHex(0xdc2626);
        c.material.emissiveIntensity = 0.85;
      }
    });
  };

  if (robotPart.includes("Base")) highlightMesh(mainRobot.nodes.baseGrapple);
  if (robotPart.includes("Upper")) {
    highlightMesh(mainRobot.nodes.upperProx);
    highlightMesh(mainRobot.nodes.j3RollAndDist);
  }
  if (robotPart.includes("Forearm")) {
    highlightMesh(mainRobot.nodes.foreProx);
    highlightMesh(mainRobot.nodes.j5RollAndDist);
  }
  if (robotPart.includes("Tip")) highlightMesh(mainRobot.nodes.tipGrapple);

  if (obstacleId === "floor") {
    highlightMesh(floorPlane);
  } else if (obstacleId === "self") {
    highlightMesh(mainRobot.nodes.upperProx);
    highlightMesh(mainRobot.nodes.foreProx);
  } else if (activeSceneData && activeSceneData.obsMeshMap[obstacleId]) {
    activeSceneData.obsMeshMap[obstacleId].forEach((m) => highlightMesh(m));
  }

  activeFlashTimer = setTimeout(() => {
    flashMeshes.forEach(({ mesh, prevEmissive, prevIntensity }) => {
      if (mesh.material && mesh.material.emissive) {
        mesh.material.emissive.setHex(prevEmissive);
        mesh.material.emissiveIntensity = prevIntensity;
      }
    });
    flashMeshes = [];
  }, 650);
}

// =============================================================================
// 4. True-to-Hardware GITAI IN2 7-DOF Articulated Robot Model
//    Matches L_BASE=0.10, L_UPPER=0.90, L_FORE=0.90, L_EE=0.10 (2.00 m total)
//    Zero sphere joints: white aerospace pods + black harmonic end-caps + optic
// =============================================================================
function makeCoordTriad(len = 0.11) {
  const g = new THREE.Group();
  const mkAxis = (color, rotAxis, angle, offset) => {
    const m = new THREE.Mesh(
      new THREE.CylinderGeometry(0.0032, 0.0032, len, 8),
      new THREE.MeshBasicMaterial({ color })
    );
    if (rotAxis) m.rotateOnAxis(rotAxis, angle);
    m.position.set(...offset);
    return m;
  };
  g.add(mkAxis(0xef4444, new THREE.Vector3(0, 0, 1), -Math.PI / 2, [len / 2, 0, 0])); // X red
  g.add(mkAxis(0x22c55e, null, 0, [0, len / 2, 0])); // Y green
  g.add(mkAxis(0x3b82f6, new THREE.Vector3(1, 0, 0), Math.PI / 2, [0, 0, len / 2])); // Z blue
  return g;
}

function createArticulatedRobot(isGhost = false) {
  const root = new THREE.Group();
  const op = isGhost ? 0.28 : 1.0;

  const whiteMat = new THREE.MeshStandardMaterial({
    color: 0xf1f5f9, metalness: 0.16, roughness: 0.28, transparent: isGhost, opacity: op,
  });
  const blackCapMat = new THREE.MeshStandardMaterial({
    color: 0x1b212b, metalness: 0.62, roughness: 0.32, transparent: isGhost, opacity: op,
  });
  const steelMat = new THREE.MeshStandardMaterial({
    color: 0x94a3b8, metalness: 0.78, roughness: 0.24, transparent: isGhost, opacity: op,
  });
  const chevronMat = new THREE.MeshStandardMaterial({
    color: 0xf97316, metalness: 0.30, roughness: 0.38, transparent: isGhost, opacity: op,
  });
  const lensMat = new THREE.MeshStandardMaterial({
    color: 0x0f172a, metalness: 0.90, roughness: 0.10, transparent: isGhost, opacity: op,
  });

  const lockRingAMat = new THREE.MeshStandardMaterial({
    color: 0x10b981, emissive: 0x059669, emissiveIntensity: isGhost ? 0 : 0.75, transparent: isGhost, opacity: op,
  });
  const lockRingBMat = new THREE.MeshStandardMaterial({
    color: 0x06b6d4, emissive: 0x0891b2, emissiveIntensity: isGhost ? 0 : 0.75, transparent: isGhost, opacity: op,
  });

  const setShadow = (obj) => {
    if (!isGhost) {
      obj.traverse((c) => {
        if (c.isMesh) { c.castShadow = true; c.receiveShadow = true; }
      });
    }
    return obj;
  };

  // Symmetric GITAI IN2 Grapple End-Effector with camera optic, LED ring & 3 animated claws
  const buildGrapple = (ringMat) => {
    const g = new THREE.Group();

    // Matte-white lower adapter collar
    const collar = new THREE.Mesh(new THREE.CylinderGeometry(0.056, 0.062, 0.026, 24), whiteMat);
    collar.rotation.x = Math.PI / 2;
    collar.position.z = 0.036;
    g.add(collar);

    // Matte-black dual-ring docking noseplate (radius ~0.066 m)
    const housing = new THREE.Mesh(new THREE.CylinderGeometry(0.066, 0.062, 0.024, 24), blackCapMat);
    housing.rotation.x = Math.PI / 2;
    housing.position.z = 0.012;
    g.add(housing);

    // Emissive LED status ring
    const ring = new THREE.Mesh(new THREE.TorusGeometry(0.059, 0.0055, 12, 28), ringMat);
    ring.position.z = 0.025;
    g.add(ring);

    // Integrated optical camera lens on mating face (+X offset, dark optic + metallic bezel)
    const camBezel = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.014, 0.006, 16), steelMat);
    camBezel.rotation.x = Math.PI / 2;
    camBezel.position.set(0.028, 0, 0.001);
    g.add(camBezel);
    const camGlass = new THREE.Mesh(new THREE.CylinderGeometry(0.009, 0.009, 0.007, 16), lensMat);
    camGlass.rotation.x = Math.PI / 2;
    camGlass.position.set(0.028, 0, 0.0);
    g.add(camGlass);

    // Alignment index tab (+X)
    const fin = new THREE.Mesh(new THREE.BoxGeometry(0.020, 0.010, 0.028), chevronMat);
    fin.position.set(0.066, 0, 0.030);
    g.add(fin);

    // 3 articulated latching claws (pivots animated by clawProgress in [0, 1])
    const clawPivots = [];
    for (let k = 0; k < 3; k++) {
      const ang = (k * 2 * Math.PI) / 3 + Math.PI / 6;
      const mount = new THREE.Group();
      mount.position.set(Math.cos(ang) * 0.058, Math.sin(ang) * 0.058, 0.015);
      mount.rotation.z = ang;

      const pivot = new THREE.Group();
      const jaw = new THREE.Mesh(new THREE.BoxGeometry(0.016, 0.018, 0.034), steelMat);
      jaw.position.set(0.004, 0, -0.012);
      pivot.add(jaw);

      const pad = new THREE.Mesh(new THREE.BoxGeometry(0.014, 0.014, 0.010), blackCapMat);
      pad.position.set(-0.005, 0, -0.024);
      pivot.add(pad);

      mount.add(pivot);
      g.add(mount);
      clawPivots.push(pivot);
    }

    if (!isGhost) g.add(makeCoordTriad(0.11));
    setShadow(g);
    return { group: g, clawPivots };
  };

  // Roll Harmonic Actuator Assembly (local Z = roll axis) — white shell + black ring + index fin
  const buildRollModule = (zStart, zEnd, r = 0.050) => {
    const g = new THREE.Group();
    const len = zEnd - zStart;
    const zMid = 0.5 * (zStart + zEnd);

    const blackBand = new THREE.Mesh(new THREE.CylinderGeometry(r + 0.002, r + 0.002, len * 0.42, 24), blackCapMat);
    blackBand.rotation.x = Math.PI / 2;
    blackBand.position.z = zStart + len * 0.25;
    g.add(blackBand);

    const whiteBody = new THREE.Mesh(new THREE.CylinderGeometry(r, r, len * 0.58, 24), whiteMat);
    whiteBody.rotation.x = Math.PI / 2;
    whiteBody.position.z = zStart + len * 0.72;
    g.add(whiteBody);

    const slipRing = new THREE.Mesh(new THREE.CylinderGeometry(r + 0.005, r + 0.005, 0.009, 24), steelMat);
    slipRing.rotation.x = Math.PI / 2;
    slipRing.position.z = zStart + len * 0.46;
    g.add(slipRing);

    // Offset white actuator conduit boss + orange roll indicator so roll q1/q3/q5/q7 is unmistakable
    const pod = new THREE.Mesh(new THREE.BoxGeometry(0.022, 0.026, len * 0.72), whiteMat);
    pod.position.set(r + 0.006, 0, zMid);
    g.add(pod);

    const chevron = new THREE.Mesh(new THREE.BoxGeometry(0.010, 0.012, len * 0.55), chevronMat);
    chevron.position.set(r + 0.017, 0, zMid);
    g.add(chevron);

    return setShadow(g);
  };

  // Pitch Stator Housing (local Z = pitch rotation axis): white motor pod + black harmonic end-caps
  const buildPitchStator = () => {
    const g = new THREE.Group();
    // Cylindrical cross-drum along Z
    const drum = new THREE.Mesh(new THREE.CylinderGeometry(0.058, 0.058, 0.128, 28), whiteMat);
    drum.rotation.x = Math.PI / 2;
    g.add(drum);

    // Distinct matte-black harmonic-drive end-caps on +Z / -Z (matches video silhouette!)
    for (const sz of [-0.068, 0.068]) {
      const cap = new THREE.Mesh(new THREE.CylinderGeometry(0.052, 0.052, 0.014, 24), blackCapMat);
      cap.rotation.x = Math.PI / 2;
      cap.position.z = sz;
      g.add(cap);

      const bezel = new THREE.Mesh(new THREE.TorusGeometry(0.044, 0.0035, 10, 24), steelMat);
      bezel.position.z = sz + (sz > 0 ? 0.007 : -0.007);
      g.add(bezel);
    }
    return setShadow(g);
  };

  // Pitch Rotor Clevis Yoke (rotates around local Z with pitch angle q_i)
  const buildPitchRotor = () => {
    const g = new THREE.Group();
    for (const sz of [-0.058, 0.058]) {
      const arm = new THREE.Mesh(new THREE.BoxGeometry(0.062, 0.092, 0.016), whiteMat);
      arm.position.set(0, -0.028, sz);
      g.add(arm);
    }
    const bridge = new THREE.Mesh(new THREE.BoxGeometry(0.058, 0.036, 0.132), blackCapMat);
    bridge.position.set(0, -0.056, 0);
    g.add(bridge);

    const stripe = new THREE.Mesh(new THREE.BoxGeometry(0.016, 0.028, 0.136), chevronMat);
    stripe.position.set(0, -0.064, 0);
    g.add(stripe);
    return setShadow(g);
  };

  // White Aerospace Composite Shrouded Link Boom (extends along +Z)
  const buildBoomSegment = (zStart, zEnd, withSeam = true) => {
    const g = new THREE.Group();
    const len = zEnd - zStart;
    const zMid = 0.5 * (zStart + zEnd);

    const shell = new THREE.Mesh(new THREE.CylinderGeometry(0.047, 0.047, len, 20), whiteMat);
    shell.rotation.x = Math.PI / 2;
    shell.position.z = zMid;
    g.add(shell);

    // Side aerospace rib & black access hatch line
    const rib = new THREE.Mesh(new THREE.BoxGeometry(0.098, 0.026, len * 0.88), whiteMat);
    rib.position.z = zMid;
    g.add(rib);

    if (withSeam) {
      const seam = new THREE.Mesh(new THREE.BoxGeometry(0.014, 0.016, len * 0.90), blackCapMat);
      seam.position.set(0.048, 0, zMid);
      g.add(seam);
    }
    return setShadow(g);
  };

  const baseG = buildGrapple(lockRingAMat);
  const tipG = buildGrapple(lockRingBMat);

  const nodes = {
    baseGrapple: baseG.group,                      // d.base
    j1Roll: buildRollModule(0.048, 0.095, 0.050),  // d.post[0]
    j2Stator: buildPitchStator(),                  // d.pre[1]
    j2Rotor: buildPitchRotor(),                    // d.post[1]
    upperProx: buildBoomSegment(0.06, 0.40, false),// d.pre[2]
    j3RollAndDist: (() => {
      const g = new THREE.Group();
      g.add(buildRollModule(0.40, 0.51, 0.051));
      g.add(buildBoomSegment(0.51, 0.84, true));
      return g;
    })(),                                          // d.post[2]
    j4Stator: buildPitchStator(),                  // d.pre[3]
    j4Rotor: buildPitchRotor(),                    // d.post[3]
    foreProx: buildBoomSegment(0.06, 0.40, false), // d.pre[4]
    j5RollAndDist: (() => {
      const g = new THREE.Group();
      g.add(buildRollModule(0.40, 0.51, 0.051));
      g.add(buildBoomSegment(0.51, 0.84, true));
      return g;
    })(),                                          // d.post[4]
    j6Stator: buildPitchStator(),                  // d.pre[5]
    j6Rotor: buildPitchRotor(),                    // d.post[5]
    j7Roll: buildRollModule(0.028, 0.068, 0.048),  // d.post[6]
    tipGrapple: tipG.group,                        // d.tip
  };

  Object.values(nodes).forEach((n) => {
    n.matrixAutoUpdate = false;
    root.add(n);
  });

  worldGroup.add(root);
  return {
    root,
    nodes,
    lockRingAMat,
    lockRingBMat,
    baseClaws: baseG.clawPivots,
    tipClaws: tipG.clawPivots,
  };
}

const mainRobot = createArticulatedRobot(false);
const ghostRobot = createArticulatedRobot(true);
ghostRobot.root.visible = false;

// Dry-run path preview line
const trajGeo = new THREE.BufferGeometry();
const trajMat = new THREE.LineBasicMaterial({ color: 0x16a34a, linewidth: 2 });
const trajLine = new THREE.Line(trajGeo, trajMat);
worldGroup.add(trajLine);

function updateRobotPose(robotVis, q, baseMatWorld, clawProg = 0.0) {
  const d = fkDetailed(q);
  const setM = (node, localArr) => {
    node.matrix.copy(baseMatWorld).multiply(mat4ToThree(localArr));
  };
  setM(robotVis.nodes.baseGrapple, d.base);
  setM(robotVis.nodes.j1Roll, d.post[0]);
  setM(robotVis.nodes.j2Stator, d.pre[1]);
  setM(robotVis.nodes.j2Rotor, d.post[1]);
  setM(robotVis.nodes.upperProx, d.pre[2]);
  setM(robotVis.nodes.j3RollAndDist, d.post[2]);
  setM(robotVis.nodes.j4Stator, d.pre[3]);
  setM(robotVis.nodes.j4Rotor, d.post[3]);
  setM(robotVis.nodes.foreProx, d.pre[4]);
  setM(robotVis.nodes.j5RollAndDist, d.post[4]);
  setM(robotVis.nodes.j6Stator, d.pre[5]);
  setM(robotVis.nodes.j6Rotor, d.post[5]);
  setM(robotVis.nodes.j7Roll, d.post[6]);
  setM(robotVis.nodes.tipGrapple, d.tip);

  // Base grapple always locked onto anchor (claws closed = 0), free tip claws animated!
  const freeJawAngle = -0.38 * (1.0 - clawProg);
  robotVis.tipClaws.forEach((p) => { p.rotation.y = freeJawAngle; });
  robotVis.baseClaws.forEach((p) => { p.rotation.y = 0.0; });
}

// =============================================================================
// 5. Three Multi-Scene 3D Environment Builders
// =============================================================================
let activeSceneData = null; // { id, name, group, anchors, graspables, receptacles, bolts, defaultAnchorId, homeQ, ... }
const sceneEnvRoot = new THREE.Group();
worldGroup.add(sceneEnvRoot);

function clearGroup(grp) {
  while (grp.children.length > 0) grp.remove(grp.children[0]);
}

function addStrutTo(parent, p1, p2, r = 0.020, mat = strutMat) {
  const v1 = new THREE.Vector3(...p1);
  const v2 = new THREE.Vector3(...p2);
  const len = v1.distanceTo(v2);
  const mesh = new THREE.Mesh(new THREE.CylinderGeometry(r, r, len, 14), mat);
  mesh.position.copy(v1).add(v2).multiplyScalar(0.5);
  mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), v2.clone().sub(v1).normalize());
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  parent.add(mesh);
  return mesh;
}

function buildSocketVisual(parent, anchor, hitMeshes) {
  const grp = new THREE.Group();
  const baseRing = new THREE.Mesh(new THREE.CylinderGeometry(0.068, 0.075, 0.028, 24), darkMetalMat);
  baseRing.rotation.x = Math.PI / 2;
  baseRing.castShadow = true;
  baseRing.receiveShadow = true;
  grp.add(baseRing);

  const ledRing = new THREE.Mesh(
    new THREE.TorusGeometry(0.052, 0.0065, 12, 28),
    new THREE.MeshStandardMaterial({ color: 0x10b981, emissive: 0x059669, emissiveIntensity: 0.65 })
  );
  ledRing.position.z = 0.015;
  grp.add(ledRing);

  const m = anchorFrameMatrix(anchor.pos, anchor.axis);
  grp.position.setFromMatrixPosition(m);
  grp.quaternion.setFromRotationMatrix(m);
  parent.add(grp);

  baseRing.userData = { anchor };
  hitMeshes.push(baseRing);
}

function createPortHalo(parent) {
  const haloMat = new THREE.MeshBasicMaterial({
    color: 0x06b6d4, transparent: true, opacity: 0.45, side: THREE.DoubleSide,
  });
  const halo = new THREE.Mesh(new THREE.RingGeometry(0.064, 0.080, 28), haloMat);
  parent.add(halo);
  return halo;
}

function registerObsMesh(obsMeshMap, id, obj) {
  if (!obsMeshMap[id]) obsMeshMap[id] = [];
  obsMeshMap[id].push(obj);
}

// ---------- SCENE 1: Orbital Truss & Solar-Panel Tower Assembly (Video Case) ----------
function buildScene1() {
  const spec = SCENE_SPECS.scene1;
  const grp = new THREE.Group();
  const hitMeshes = [];
  const obsMeshMap = {};

  // Open truss pedestal with 4 diagonal stabilizer legs (matching SCENE_SPECS.scene1)
  const cx = 0.90, cy = 0.15;
  addStrutTo(grp, [cx - 0.27, cy - 0.21, 0.0], [cx - 0.27, cy - 0.21, 0.28], 0.022, alumMat);
  addStrutTo(grp, [cx + 0.27, cy - 0.21, 0.0], [cx + 0.27, cy - 0.21, 0.28], 0.022, alumMat);
  addStrutTo(grp, [cx - 0.27, cy + 0.21, 0.0], [cx - 0.27, cy + 0.21, 0.28], 0.022, alumMat);
  addStrutTo(grp, [cx + 0.27, cy + 0.21, 0.0], [cx + 0.27, cy + 0.21, 0.28], 0.022, alumMat);
  // Diagonal outrigger legs matching colliders leg_fl..leg_br
  const l1 = addStrutTo(grp, [0.63, -0.06, 0.26], [0.18, -0.30, 0.0], 0.020, darkMetalMat);
  const l2 = addStrutTo(grp, [1.17, -0.06, 0.26], [1.62, -0.30, 0.0], 0.020, darkMetalMat);
  const l3 = addStrutTo(grp, [0.63, 0.36, 0.26], [0.18, 0.48, 0.0], 0.020, darkMetalMat);
  const l4 = addStrutTo(grp, [1.17, 0.36, 0.26], [1.62, 0.48, 0.0], 0.020, darkMetalMat);
  registerObsMesh(obsMeshMap, "leg_fl", l1);
  registerObsMesh(obsMeshMap, "leg_fr", l2);
  registerObsMesh(obsMeshMap, "leg_bl", l3);
  registerObsMesh(obsMeshMap, "leg_br", l4);

  // Pedestal base pad for start anchor TD0 ([-0.08, 0.68, 0.0])
  const pad = new THREE.Mesh(new THREE.BoxGeometry(0.24, 0.24, 0.03), darkMetalMat);
  pad.position.set(-0.08, 0.68, -0.015);
  pad.receiveShadow = true;
  grp.add(pad);

  // 4 stacked Modular Solar Bays (z = 0.28 to 1.88, each 0.40 m tall)
  const solarFaceMat = new THREE.MeshStandardMaterial({ map: solarTex, roughness: 0.28, metalness: 0.45 });
  for (let i = 0; i < 4; i++) {
    const zMid = 0.28 + (i + 0.5) * 0.40;
    const bay = new THREE.Mesh(new THREE.BoxGeometry(0.54, 0.42, 0.385), whiteHullMat);
    bay.position.set(cx, cy, zMid);
    bay.castShadow = true;
    bay.receiveShadow = true;
    grp.add(bay);
    registerObsMesh(obsMeshMap, "solar_tower", bay);

    const pv = new THREE.Mesh(new THREE.PlaneGeometry(0.46, 0.33), solarFaceMat);
    pv.rotation.x = Math.PI / 2;
    pv.position.set(cx, cy - 0.212, zMid);
    grp.add(pv);
  }

  // Top tower docking frame indicator (TOWER_TOP receptacle @ [0.90, 0.15, 2.085])
  const topGuide = new THREE.Mesh(
    new THREE.BoxGeometry(0.50, 0.38, 0.025),
    new THREE.MeshStandardMaterial({ color: 0x0ea5e9, transparent: true, opacity: 0.35 })
  );
  topGuide.position.set(cx, cy, 1.895);
  grp.add(topGuide);

  // Staging Pedestal on left-front holding detachable SOLAR_CUBE before assembly
  const stPost = addStrutTo(grp, [0.10, -0.58, 0.0], [0.10, -0.58, 0.59], 0.035, darkMetalMat);
  registerObsMesh(obsMeshMap, "staging_post", stPost);
  const cradleTop = new THREE.Mesh(new THREE.BoxGeometry(0.42, 0.34, 0.025), darkMetalMat);
  cradleTop.position.set(0.10, -0.58, 0.59);
  cradleTop.receiveShadow = true;
  grp.add(cradleTop);
  registerObsMesh(obsMeshMap, "staging_cradle", cradleTop);

  const anchors = spec.anchors;
  anchors.forEach((a) => buildSocketVisual(grp, a, hitMeshes));

  // Graspable Detachable Solar-Panel Cube Payload (active port on -X side)
  const gSpec = spec.graspables[0];
  const cubeGroup = new THREE.Group();
  const cubeBody = new THREE.Mesh(new THREE.BoxGeometry(0.48, 0.38, 0.38), whiteHullMat);
  cubeBody.castShadow = true;
  cubeBody.receiveShadow = true;
  cubeGroup.add(cubeBody);
  const cubePV = new THREE.Mesh(new THREE.PlaneGeometry(0.42, 0.32), solarFaceMat);
  cubePV.rotation.x = Math.PI / 2;
  cubePV.position.set(0, -0.192, 0);
  cubeGroup.add(cubePV);

  for (const sx of [-0.245, 0.245]) {
    const portRing = new THREE.Mesh(new THREE.CylinderGeometry(0.068, 0.068, 0.024, 24), darkMetalMat);
    portRing.rotation.z = Math.PI / 2;
    portRing.position.set(sx, 0, 0);
    cubeGroup.add(portRing);
  }
  const portHalo = createPortHalo(cubeGroup);
  portHalo.rotation.y = Math.PI / 2;
  portHalo.position.set(-0.258, 0, 0);
  grp.add(cubeGroup);
  registerObsMesh(obsMeshMap, "SOLAR_CUBE", cubeGroup);

  const cubeHomeWorld = new THREE.Matrix4().makeTranslation(...gSpec.homeCenter);
  const portLocalMatrix = anchorFrameMatrix(gSpec.portLocalPos, gSpec.portLocalAxis);

  const graspables = [
    {
      id: gSpec.id,
      name: gSpec.name,
      mesh: cubeGroup,
      homeMatrix: cubeHomeWorld,
      worldMatrix: cubeHomeWorld.clone(),
      portLocalMatrix,
      centerLocal: gSpec.centerLocal,
      halfExtents: gSpec.halfExtents,
      halo: portHalo,
      targetReceptacleId: gSpec.targetReceptacleId,
      placed: false,
    },
  ];

  const recSpec = spec.receptacles[0];
  const receptacles = [
    {
      id: recSpec.id,
      name: recSpec.name,
      objectWorldMatrix: new THREE.Matrix4().makeTranslation(...recSpec.objectCenter),
      portPos: recSpec.portPos,
      onPlace: () => {
        topGuide.material.color.setHex(0x16a34a);
        topGuide.material.opacity = 0.65;
      },
      onReset: () => {
        topGuide.material.color.setHex(0x0ea5e9);
        topGuide.material.opacity = 0.35;
      },
    },
  ];

  return {
    id: "scene1",
    envBadge: spec.envBadge,
    gravity: spec.gravity,
    label: spec.label,
    group: grp,
    obsMeshMap,
    anchors,
    hitMeshes,
    graspables,
    receptacles,
    bolts: [],
    defaultAnchorId: spec.defaultAnchorId,
    homeQ: [...spec.homeQ],
    camIso: { pos: [3.2, 2.8, 3.2], target: [0.6, 1.1, 0.0] },
    signatureJob: () => spec.signatureJob.map((s) => ({ ...s })),
  };
}

// ---------- SCENE 2: Space Station Maintenance & Tool-Changing ----------
function buildScene2() {
  const spec = SCENE_SPECS.scene2;
  const grp = new THREE.Group();
  const hitMeshes = [];
  const obsMeshMap = {};

  addStrutTo(grp, [-0.15, 0, -0.03], [2.10, 0, -0.03]);
  addStrutTo(grp, [-0.15, 0.65, -0.03], [2.10, 0.65, -0.03]);
  addStrutTo(grp, [0, 0, -0.03], [0, 0.65, -0.03]);
  addStrutTo(grp, [0.75, 0, -0.03], [0.75, 0.65, -0.03]);
  addStrutTo(grp, [1.45, 0, -0.03], [1.45, 0.65, -0.03]);
  addStrutTo(grp, [0, 0, -0.03], [0.75, 0.65, -0.03], 0.012);
  addStrutTo(grp, [0.75, 0, -0.03], [1.45, 0.65, -0.03], 0.012);

  addStrutTo(grp, [2.09, 0, -0.03], [2.09, 0, 1.80]);
  addStrutTo(grp, [2.09, 0.65, -0.03], [2.09, 0.65, 1.80]);
  addStrutTo(grp, [2.09, 0, 0.85], [2.09, 0.65, 0.85]);
  addStrutTo(grp, [2.09, 0, 1.65], [2.09, 0.65, 1.65]);

  const anchors = spec.anchors;
  anchors.forEach((a) => buildSocketVisual(grp, a, hitMeshes));

  // 3-Bay Tool Rack (matches tool_rack AABB z = 0..0.09)
  const rackBase = new THREE.Mesh(new THREE.BoxGeometry(0.76, 0.18, 0.09), darkMetalMat);
  rackBase.position.set(0.90, -0.45, 0.045);
  rackBase.castShadow = true;
  rackBase.receiveShadow = true;
  grp.add(rackBase);
  registerObsMesh(obsMeshMap, "tool_rack", rackBase);

  const mkToolGraspable = (gSpec) => {
    const g = new THREE.Group();
    const flange = new THREE.Mesh(new THREE.CylinderGeometry(0.048, 0.052, 0.025, 18), darkMetalMat);
    flange.rotation.x = Math.PI / 2;
    flange.position.z = -0.014;
    g.add(flange);

    const body = new THREE.Mesh(
      new THREE.CylinderGeometry(0.034, 0.038, 0.11, 18),
      new THREE.MeshStandardMaterial({ color: gSpec.colorHex, metalness: 0.45, roughness: 0.30 })
    );
    body.rotation.x = Math.PI / 2;
    body.position.z = -0.08;
    body.castShadow = true;
    g.add(body);

    if (gSpec.kind === "driver") {
      const bit = new THREE.Mesh(new THREE.CylinderGeometry(0.008, 0.008, 0.07, 6), alumMat);
      bit.rotation.x = Math.PI / 2;
      bit.position.z = -0.165;
      g.add(bit);
    } else if (gSpec.kind === "gripper") {
      for (const sy of [-0.022, 0.022]) {
        const finger = new THREE.Mesh(new THREE.BoxGeometry(0.016, 0.010, 0.060), alumMat);
        finger.position.set(0, sy, -0.160);
        g.add(finger);
      }
    } else {
      const lens = new THREE.Mesh(new THREE.CylinderGeometry(0.026, 0.030, 0.04, 18), alumMat);
      lens.rotation.x = Math.PI / 2;
      lens.position.z = -0.155;
      g.add(lens);
      const optic = new THREE.Mesh(
        new THREE.CylinderGeometry(0.018, 0.018, 0.01, 18),
        new THREE.MeshStandardMaterial({ color: 0x06b6d4, emissive: 0x0891b2, emissiveIntensity: 0.7 })
      );
      optic.rotation.x = Math.PI / 2;
      optic.position.z = -0.176;
      g.add(optic);
    }

    const halo = createPortHalo(g);
    halo.position.z = 0.002;
    grp.add(g);
    registerObsMesh(obsMeshMap, gSpec.id, g);

    const homeMatrix = new THREE.Matrix4().makeTranslation(...gSpec.homeCenter);
    const rackRing = new THREE.Mesh(
      new THREE.TorusGeometry(0.044, 0.006, 10, 22),
      new THREE.MeshStandardMaterial({ color: gSpec.colorHex })
    );
    rackRing.position.set(gSpec.homeCenter[0], gSpec.homeCenter[1], 0.095);
    grp.add(rackRing);

    const recSpec = spec.receptacles.find((r) => r.id === gSpec.targetReceptacleId);
    return {
      id: gSpec.id,
      name: gSpec.name,
      mesh: g,
      homeMatrix,
      worldMatrix: homeMatrix.clone(),
      portLocalMatrix: anchorFrameMatrix(gSpec.portLocalPos, gSpec.portLocalAxis),
      centerLocal: gSpec.centerLocal,
      halfExtents: gSpec.halfExtents,
      halo,
      targetReceptacleId: gSpec.targetReceptacleId,
      placed: false,
      homeReceptacle: {
        id: recSpec.id,
        name: recSpec.name,
        objectWorldMatrix: new THREE.Matrix4().makeTranslation(...recSpec.objectCenter),
        portPos: recSpec.portPos,
      },
    };
  };

  const tools = spec.graspables.map(mkToolGraspable);

  // Orbital Avionics Wall & Panel (matches avionics_wall AABB)
  const panel = new THREE.Mesh(
    new THREE.BoxGeometry(0.10, 0.80, 1.85),
    new THREE.MeshStandardMaterial({ color: 0x1e3a5f, metalness: 0.55, roughness: 0.25 })
  );
  panel.position.set(2.09, 0.33, 0.925);
  panel.castShadow = true;
  panel.receiveShadow = true;
  grp.add(panel);
  registerObsMesh(obsMeshMap, "avionics_wall", panel);

  const bolts = spec.bolts.map((b) => ({ ...b, done: false }));
  bolts.forEach((b) => {
    const m = new THREE.Mesh(
      new THREE.CylinderGeometry(0.024, 0.024, 0.022, 6),
      new THREE.MeshStandardMaterial({ color: 0xf59e0b, emissive: 0xb45309, emissiveIntensity: 0.5, metalness: 0.6 })
    );
    m.rotation.z = Math.PI / 2;
    m.position.set(b.pos[0] + 0.015, b.pos[1], b.pos[2]);
    grp.add(m);
    b.mesh = m;
  });

  return {
    id: "scene2",
    envBadge: spec.envBadge,
    gravity: spec.gravity,
    label: spec.label,
    group: grp,
    obsMeshMap,
    anchors,
    hitMeshes,
    graspables: tools,
    receptacles: tools.map((t) => t.homeReceptacle),
    bolts,
    defaultAnchorId: spec.defaultAnchorId,
    homeQ: [...spec.homeQ],
    camIso: { pos: [2.9, 2.35, 3.15], target: [1.0, 0.55, 0.35] },
    signatureJob: () => spec.signatureJob.map((s) => ({ ...s })),
  };
}

// ---------- SCENE 3: Industrial Teach & Calibration Cell (ENV: EARTH LAB 1-G) ----------
function buildScene3() {
  const spec = SCENE_SPECS.scene3;
  const grp = new THREE.Group();
  const hitMeshes = [];
  const obsMeshMap = {};

  const bench = new THREE.Mesh(
    new THREE.BoxGeometry(2.5, 1.7, 0.06),
    new THREE.MeshStandardMaterial({ color: 0x334155, metalness: 0.55, roughness: 0.38 })
  );
  bench.position.set(0.85, 0.0, -0.032);
  bench.receiveShadow = true;
  grp.add(bench);
  registerObsMesh(obsMeshMap, "floor", bench);

  const anchors = spec.anchors;
  anchors.forEach((a) => buildSocketVisual(grp, a, hitMeshes));

  const startPad = new THREE.Mesh(new THREE.BoxGeometry(0.24, 0.24, 0.02), darkMetalMat);
  startPad.position.set(0.50, -0.52, 0.01);
  grp.add(startPad);

  const targetPad = new THREE.Mesh(
    new THREE.BoxGeometry(0.26, 0.26, 0.02),
    new THREE.MeshStandardMaterial({ color: 0x0ea5e9, transparent: true, opacity: 0.45 })
  );
  targetPad.position.set(1.28, -0.52, 0.01);
  grp.add(targetPad);

  // Hazard-striped obstacle strut
  const obsMat = new THREE.MeshStandardMaterial({ map: hazardTex, roughness: 0.4 });
  const obsPost = new THREE.Mesh(new THREE.CylinderGeometry(0.034, 0.034, 0.48, 16), obsMat);
  obsPost.rotation.x = Math.PI / 2;
  obsPost.position.set(0.89, -0.52, 0.24);
  obsPost.castShadow = true;
  grp.add(obsPost);
  registerObsMesh(obsMeshMap, "obstacle_post", obsPost);

  // 3 Calibration datum cones along +Y
  [0.45, 0.85, 1.25].forEach((x, idx) => {
    const cone = new THREE.Mesh(
      new THREE.ConeGeometry(0.035, 0.10, 18),
      new THREE.MeshStandardMaterial({ color: 0xf97316, metalness: 0.35, roughness: 0.3 })
    );
    cone.rotation.x = Math.PI / 2;
    cone.position.set(x, 0.48, 0.05);
    cone.castShadow = true;
    grp.add(cone);
    registerObsMesh(obsMeshMap, `cone_${idx + 1}`, cone);
  });

  // Calibration Cube Block
  const gSpec = spec.graspables[0];
  const calGroup = new THREE.Group();
  const calBox = new THREE.Mesh(
    new THREE.BoxGeometry(0.16, 0.16, 0.16),
    new THREE.MeshStandardMaterial({ color: 0xf97316, metalness: 0.28, roughness: 0.32 })
  );
  calBox.position.z = -0.10;
  calBox.castShadow = true;
  calGroup.add(calBox);
  const calCollar = new THREE.Mesh(new THREE.CylinderGeometry(0.052, 0.056, 0.025, 20), darkMetalMat);
  calCollar.rotation.x = Math.PI / 2;
  calCollar.position.z = -0.012;
  calGroup.add(calCollar);
  const calHalo = createPortHalo(calGroup);
  calHalo.position.z = 0.002;
  grp.add(calGroup);
  registerObsMesh(obsMeshMap, gSpec.id, calGroup);

  const calHomeMatrix = new THREE.Matrix4().makeTranslation(...gSpec.homeCenter);
  const graspables = [
    {
      id: gSpec.id,
      name: gSpec.name,
      mesh: calGroup,
      homeMatrix: calHomeMatrix,
      worldMatrix: calHomeMatrix.clone(),
      portLocalMatrix: anchorFrameMatrix(gSpec.portLocalPos, gSpec.portLocalAxis),
      centerLocal: gSpec.centerLocal,
      halfExtents: gSpec.halfExtents,
      halo: calHalo,
      targetReceptacleId: gSpec.targetReceptacleId,
      placed: false,
    },
  ];
  const recSpec = spec.receptacles[0];
  const receptacles = [
    {
      id: recSpec.id,
      name: recSpec.name,
      objectWorldMatrix: new THREE.Matrix4().makeTranslation(...recSpec.objectCenter),
      portPos: recSpec.portPos,
      onPlace: () => targetPad.material.color.setHex(0x16a34a),
      onReset: () => targetPad.material.color.setHex(0x0ea5e9),
    },
  ];

  return {
    id: "scene3",
    envBadge: spec.envBadge,
    gravity: spec.gravity,
    label: spec.label,
    group: grp,
    obsMeshMap,
    anchors,
    hitMeshes,
    graspables,
    receptacles,
    bolts: [],
    defaultAnchorId: spec.defaultAnchorId,
    homeQ: [...spec.homeQ],
    camIso: { pos: [2.5, 2.1, 2.7], target: [0.85, 0.35, 0.15] },
    signatureJob: () => spec.signatureJob.map((s) => ({ ...s })),
  };
}

const SCENE_BUILDERS = {
  scene1: buildScene1,
  scene2: buildScene2,
  scene3: buildScene3,
};

function loadScene(sceneId) {
  clearGroup(sceneEnvRoot);
  state.sceneId = sceneId;
  activeSceneData = SCENE_BUILDERS[sceneId]();
  sceneEnvRoot.add(activeSceneData.group);

  document.getElementById("signatureDemoBtn").innerHTML = `&#9654; RUN SIGNATURE DEMO: ${activeSceneData.label}`;
  const envEl = document.getElementById("hudEnv");
  if (envEl) {
    envEl.textContent = activeSceneData.envBadge.replace("ENV: ", "");
    envEl.className = `chip-val ${activeSceneData.gravity > 0 ? "amber" : "cyan"}`;
  }
  resetCellState();
  state.job = activeSceneData.signatureJob();
  state.jobCursor = 0;
  setCamPreset(state.camPreset);
  renderJobList();
  refreshUI();
  logEvent(`Loaded ${sceneId}: ${activeSceneData.label}`, "ok");
}

// =============================================================================
// 6. Kinematics, Proximity Sensors & Physical Grasp / Hold / Release Engine
// =============================================================================
function getTipWorldMatrix(q = state.q, baseMat = state.baseWorldMatrix) {
  return baseMat.clone().multiply(mat4ToThree(fk(q)));
}

function getPortWorldPose(graspable) {
  const m = graspable.worldMatrix.clone().multiply(graspable.portLocalMatrix);
  return {
    matrix: m,
    pos: new THREE.Vector3().setFromMatrixPosition(m),
  };
}

function getNearestAnchor(q = state.q) {
  const p = new THREE.Vector3().setFromMatrixPosition(getTipWorldMatrix(q));
  let best = null;
  let bestDist = Infinity;
  activeSceneData.anchors.forEach((a) => {
    if (a.id === state.anchorId) return;
    const dist = p.distanceTo(new THREE.Vector3(...a.pos));
    if (dist < bestDist) { bestDist = dist; best = a; }
  });
  return { anchor: best, dist: bestDist };
}

function getNearestGraspablePort(q = state.q) {
  const p = new THREE.Vector3().setFromMatrixPosition(getTipWorldMatrix(q));
  let best = null;
  let bestDist = Infinity;
  activeSceneData.graspables.forEach((g) => {
    if (g.id === state.heldObjectId) return;
    const dist = p.distanceTo(getPortWorldPose(g).pos);
    if (dist < bestDist) { bestDist = dist; best = g; }
  });
  return { obj: best, dist: bestDist };
}

function getCollisionContext() {
  const unheldObjects = activeSceneData.graspables
    .filter((g) => g.id !== state.heldObjectId)
    .map((g) => {
      const pp = getPortWorldPose(g);
      return {
        id: g.id,
        name: g.name,
        worldMatrixArr: threeToArr(g.worldMatrix),
        centerLocal: g.centerLocal,
        halfExtents: g.halfExtents,
        portWorldPos: [pp.pos.x, pp.pos.y, pp.pos.z],
      };
    });
  return {
    sceneId: state.sceneId,
    baseMatArr: threeToArr(state.baseWorldMatrix),
    activeAnchorId: state.anchorId,
    heldObjectId: state.heldObjectId,
    unheldObjects,
  };
}

function applySafeJointConfig(qCandidate) {
  const ctx = getCollisionContext();
  const res = checkWorldCollision({ ...ctx, q: qCandidate });
  if (res.collided) {
    flashCollisionHighlight(res.robotPart, res.obstacleId);
    showWarning(`COLLISION BLOCKED: ${res.robotPart} vs. ${res.obstacleName}`);
    return false;
  }
  state.q = qCandidate;
  clearWarning();
  return true;
}

function isJointPathSafe(qStart, qGoal, nSamples = 20) {
  const ctx = getCollisionContext();
  for (let i = 1; i <= nSamples; i++) {
    const s = i / nSamples;
    const qi = qStart.map((v, j) => v + s * (qGoal[j] - v));
    const res = checkWorldCollision({ ...ctx, q: qi });
    if (res.collided) return res;
  }
  return { collided: false };
}

function ikToWorldPose(pos, axis, swivelRad = 0, fallbackSeed = state.q) {
  return ikSolveCollisionFree(
    pos,
    axis,
    threeToArr(state.baseWorldMatrix),
    swivelRad,
    fallbackSeed,
    getCollisionContext()
  );
}

function getHeldObject() {
  return activeSceneData.graspables.find((g) => g.id === state.heldObjectId) || null;
}

function updateFreeTipRingColor() {
  // Base is always Green; Free Tip is Cyan (OPEN), Amber (CLOSING/RELEASING), Blue (HOLDING)
  mainRobot.lockRingAMat.color.setHex(0x10b981);
  mainRobot.lockRingAMat.emissive.setHex(0x059669);
  if (state.eeState === "HOLDING") {
    mainRobot.lockRingBMat.color.setHex(0x2563eb);
    mainRobot.lockRingBMat.emissive.setHex(0x1d4ed8);
  } else if (state.eeState === "CLOSING" || state.eeState === "RELEASING") {
    mainRobot.lockRingBMat.color.setHex(0xf59e0b);
    mainRobot.lockRingBMat.emissive.setHex(0xd97706);
  } else {
    mainRobot.lockRingBMat.color.setHex(0x06b6d4);
    mainRobot.lockRingBMat.emissive.setHex(0x0891b2);
  }
}

function attemptGrasp(onDone = null, preferredId = null) {
  if (!state.servoOn || state.estop) return false;
  if (state.eeState !== "OPEN") {
    showWarning(`Cannot grasp: End-Effector is ${state.eeState}`);
    return false;
  }

  let candidate = null;
  let dist = Infinity;
  if (preferredId) {
    candidate = activeSceneData.graspables.find((g) => g.id === preferredId);
    if (candidate) {
      const tipPos = new THREE.Vector3().setFromMatrixPosition(getTipWorldMatrix());
      dist = tipPos.distanceTo(getPortWorldPose(candidate).pos);
    }
  } else {
    const res = getNearestGraspablePort();
    candidate = res.obj;
    dist = res.dist;
  }

  if (!candidate || dist >= GRASP_PROXIMITY_M) {
    const mm = Number.isFinite(dist) ? (dist * 1000).toFixed(0) : "inf";
    showWarning(`No graspable object within 80 mm of TCP (nearest: ${candidate ? candidate.name : "none"} @ ${mm} mm)`);
    return false;
  }

  clearWarning();
  state.eeState = "CLOSING";
  state.heldObjectId = candidate.id;
  candidate.placed = false;
  updateFreeTipRingColor();
  refreshUI();

  const dur = 0.34 / state.speedScale;
  state.activeAnim = {
    type: "CLAW",
    fromClaw: state.clawProgress,
    toClaw: 1.0,
    t: 0,
    dur,
    onDone: () => {
      state.eeState = "HOLDING";
      state.clawProgress = 1.0;
      updateFreeTipRingColor();
      logEvent(`HOLDING ${candidate.name} (TCP offset ${(dist * 1000).toFixed(1)} mm)`, "ok");
      refreshUI();
      if (onDone) onDone();
    },
  };
  return true;
}

function attemptRelease(onDone = null) {
  if (!state.servoOn || state.estop) return false;
  const held = getHeldObject();
  if (state.eeState !== "HOLDING" || !held) {
    showWarning("Nothing held — End-Effector is already OPEN");
    return false;
  }

  clearWarning();
  state.eeState = "RELEASING";
  updateFreeTipRingColor();
  refreshUI();

  // Check if held object's target receptacle is within 80 mm for clean dock snap
  const tcpPos = new THREE.Vector3().setFromMatrixPosition(getTipWorldMatrix());
  const rec = activeSceneData.receptacles.find((r) => r.id === held.targetReceptacleId);
  let snappedRec = null;
  if (rec) {
    const dRec = tcpPos.distanceTo(new THREE.Vector3(...rec.portPos));
    if (dRec < GRASP_PROXIMITY_M) snappedRec = rec;
  }

  const dur = 0.32 / state.speedScale;
  state.activeAnim = {
    type: "CLAW",
    fromClaw: state.clawProgress,
    toClaw: 0.0,
    t: 0,
    dur,
    onDone: () => {
      if (snappedRec) {
        held.worldMatrix.copy(snappedRec.objectWorldMatrix);
        held.placed = true;
        if (snappedRec.onPlace) snappedRec.onPlace();
        logEvent(`Released ${held.name} into ${snappedRec.name}`, "ok");
      } else {
        // Detach at exact world pose; in Scene 3 (1-G Earth bench), trigger gravity drop
        held.worldMatrix.copy(
          getTipWorldMatrix().multiply(held.portLocalMatrix.clone().invert())
        );
        if (state.sceneId === "scene3") {
          held.vz = 0.0;
          held.falling = true;
          logEvent(`Released ${held.name} under 1-G gravity (falling to bench)`, "info");
        } else {
          logEvent(`Released ${held.name} in microgravity at current world pose`);
        }
      }
      state.heldObjectId = null;
      state.eeState = "OPEN";
      state.clawProgress = 0.0;
      updateFreeTipRingColor();
      refreshUI();
      if (onDone) onDone();
    },
  };
  return true;
}

function performBaseSwap(force = false) {
  if (state.eeState !== "OPEN") {
    showWarning("Release held object before swapping base (End-Effector must be OPEN)");
    return false;
  }
  const { anchor, dist } = getNearestAnchor();
  if (!anchor || (!force && dist > GRASP_PROXIMITY_M)) {
    showWarning(`Free Tip is ${(dist * 1000).toFixed(0)} mm from ${anchor?.id || "socket"} (must be < 80 mm to swap base)`);
    return false;
  }

  state.q = swapBaseState(state.q);
  state.activeBase = state.activeBase === "A" ? "B" : "A";
  state.anchorId = anchor.id;
  state.baseWorldMatrix = anchorFrameMatrix(anchor.pos, anchor.axis);
  state.stepsCompleted += 1;
  updateFreeTipRingColor();
  clearWarning();
  logEvent(`Base Swap: Locked End-${state.activeBase} @ ${anchor.id}`, "ok");
  refreshUI();
  return true;
}

function resetCellState() {
  state.playing = false;
  state.activeAnim = null;
  state.activeBase = "A";
  state.anchorId = activeSceneData.defaultAnchorId;
  const startAnc = activeSceneData.anchors.find((a) => a.id === state.anchorId);
  state.baseWorldMatrix = anchorFrameMatrix(startAnc.pos, startAnc.axis);
  state.q = [...activeSceneData.homeQ];
  state.dq = [0, 0, 0, 0, 0, 0, 0];
  state.swivelDeg = 0;
  state.eeState = "OPEN";
  state.heldObjectId = null;
  state.clawProgress = 0.0;
  state.toolSpinning = false;
  state.stepsCompleted = 0;
  state.cycleTime = 0;

  activeSceneData.graspables.forEach((g) => {
    g.worldMatrix.copy(g.homeMatrix);
    g.placed = false;
  });
  activeSceneData.receptacles.forEach((r) => {
    if (r.onReset) r.onReset();
  });
  activeSceneData.bolts.forEach((b) => {
    b.done = false;
    b.mesh.material.color.setHex(0xf59e0b);
    b.mesh.material.emissive.setHex(0xb45309);
  });

  trajGeo.setFromPoints([]);
  ghostRobot.root.visible = false;
  updateFreeTipRingColor();
  clearWarning();
}

// =============================================================================
// 7. Motion Engine, Job Execution & Ghost Dry-Run Verification
// =============================================================================
function startJointAnim(qTarget, durationSec, onDone, label = "") {
  if (label) setPhaseText(label);
  state.activeAnim = {
    type: "JOINT",
    qStart: [...state.q],
    qTarget,
    t: 0,
    dur: Math.max(0.25, durationSec / state.speedScale),
    onDone,
  };
}

function startSwivelAnim(fromDeg, toDeg, durationSec, onDone, label = "") {
  if (label) setPhaseText(label);
  state.activeAnim = {
    type: "SWIVEL",
    T_lock: fk(state.q),
    branch: state.q[3] >= 0 ? 1 : -1,
    fromDeg,
    toDeg,
    t: 0,
    dur: Math.max(0.4, durationSec / state.speedScale),
    onDone,
  };
}

function executeJobStep(idx, autoContinue = false) {
  if (idx < 0 || idx >= state.job.length) {
    state.playing = false;
    setPhaseText("Job completed cleanly.");
    refreshUI();
    return;
  }
  state.jobCursor = idx;
  const step = state.job[idx];
  renderJobList();

  const next = () => {
    if (autoContinue && state.playing && !state.estop) {
      executeJobStep(idx + 1, true);
    }
  };

  if (step.cmd === "MOVE_Q") {
    startJointAnim(step.q, 1.15, next, step.label || `MOVJ Step ${idx + 1}`);
  } else if (step.cmd === "MOVE_ANCHOR") {
    const a = activeSceneData.anchors.find((x) => x.id === step.target);
    const qGoal = a ? ikToWorldPose(a.pos, a.axis, step.swivel || 0) : null;
    if (qGoal) startJointAnim(qGoal, 1.30, next, step.label);
    else { showWarning(`Unreachable anchor ${step.target}`); state.playing = false; }
  } else if (step.cmd === "MOVE_WORLD") {
    const qGoal = ikToWorldPose(step.pos, step.axis, step.swivel || 0);
    if (qGoal) startJointAnim(qGoal, 1.30, next, step.label);
    else { showWarning(`Unreachable target pose at step ${idx + 1}`); state.playing = false; }
  } else if (step.cmd === "SWAP_BASE") {
    setPhaseText(step.label || "Swapping active base...");
    if (performBaseSwap(false)) setTimeout(next, 240);
    else state.playing = false;
  } else if (step.cmd === "GRASP") {
    setPhaseText(step.label || "Closing grapple claws...");
    if (!attemptGrasp(next, step.objectId || null)) state.playing = false;
  } else if (step.cmd === "RELEASE") {
    setPhaseText(step.label || "Opening grapple claws & releasing...");
    if (!attemptRelease(next)) state.playing = false;
  } else if (step.cmd === "SWIVEL_SWEEP") {
    startSwivelAnim(step.fromDeg, step.toDeg, 1.7, next, step.label);
  } else if (step.cmd === "SERVICE_BOLT") {
    setPhaseText(step.label || "Fastening panel bolt...");
    state.toolSpinning = true;
    setTimeout(() => {
      state.toolSpinning = false;
      const b = activeSceneData.bolts[step.boltIdx];
      if (b) {
        b.done = true;
        b.mesh.material.color.setHex(0x16a34a);
        b.mesh.material.emissive.setHex(0x15803d);
        logEvent(`Fastened ${b.id}`, "ok");
      }
      refreshUI();
      next();
    }, 620 / state.speedScale);
  }
}

function previewDryRunPath() {
  const banner = document.getElementById("dryRunBanner");
  if (state.mode !== "DRY-RUN" || state.job.length === 0) {
    ghostRobot.root.visible = false;
    trajGeo.setFromPoints([]);
    banner.className = "dryrun-banner";
    banner.textContent = "Dry-Run: Select DRY-RUN mode to preview Ghost Robot path";
    return;
  }
  const step = state.job[state.jobCursor];
  if (!step) return;

  let qGoal = null;
  if (step.cmd === "MOVE_Q") qGoal = step.q;
  else if (step.cmd === "MOVE_ANCHOR") {
    const a = activeSceneData.anchors.find((x) => x.id === step.target);
    if (a) qGoal = ikToWorldPose(a.pos, a.axis, step.swivel || 0);
  } else if (step.cmd === "MOVE_WORLD") {
    qGoal = ikToWorldPose(step.pos, step.axis, step.swivel || 0);
  }

  if (!qGoal) {
    ghostRobot.root.visible = false;
    trajGeo.setFromPoints([]);
    banner.className = "dryrun-banner";
    banner.textContent = `Dry-Run Step ${state.jobCursor + 1}: ${step.cmd} discrete action`;
    return;
  }

  ghostRobot.root.visible = true;
  updateRobotPose(ghostRobot, qGoal, state.baseWorldMatrix, state.clawProgress);

  const ctx = getCollisionContext();
  const pts = [];
  let safe = true;
  let minW = Infinity;
  let minClrMm = Infinity;
  let hitMsg = "";
  for (let i = 0; i <= 36; i++) {
    const s = i / 36;
    const qi = state.q.map((v, j) => v + s * (qGoal[j] - v));
    const w = manipulability(qi);
    minW = Math.min(minW, w);
    const col = checkWorldCollision({ ...ctx, q: qi });
    minClrMm = Math.min(minClrMm, col.minClearance * 1000);
    if (col.collided) {
      safe = false;
      if (!hitMsg) hitMsg = `${col.robotPart} vs. ${col.obstacleName}`;
    } else if (!isWithinLimits(qi) || w < 0.03) {
      safe = false;
      if (!hitMsg) hitMsg = `near limit / singularity (w=${w.toFixed(3)})`;
    }
    pts.push(new THREE.Vector3().setFromMatrixPosition(getTipWorldMatrix(qi)));
  }
  trajGeo.setFromPoints(pts);
  trajMat.color.setHex(safe ? 0x16a34a : 0xdc2626);
  banner.className = `dryrun-banner ${safe ? "pass" : "fail"}`;
  banner.textContent = safe
    ? `Dry-Run PASS (min clr ${minClrMm.toFixed(0)} mm, w=${minW.toFixed(3)})`
    : `Dry-Run COLLISION / BLOCKED: ${hitMsg}`;
}

// =============================================================================
// 8. UI Binding (Panthera-HT Sliders + igus iRC Controls)
// =============================================================================
const jointSlidersEl = document.getElementById("jointSliders");
const sliderRefs = [];

JOINT_META.forEach((jm, i) => {
  const row = document.createElement("div");
  row.className = "joint-row";
  row.innerHTML = `
    <div class="joint-head">
      <span class="joint-tag">${jm.id} <span class="axis-badge ${jm.type}">${jm.type}</span> <small style="color:var(--muted);font-weight:500">${jm.name}</small></span>
      <span class="joint-val" id="jval-${i}">0.0°</span>
    </div>
    <div class="joint-controls">
      <button class="nudge-btn" data-j="${i}" data-d="-5">&minus;</button>
      <input type="range" id="jslider-${i}" min="${-jm.limitDeg}" max="${jm.limitDeg}" step="0.5" value="0" />
      <button class="nudge-btn" data-j="${i}" data-d="5">+</button>
    </div>
  `;
  jointSlidersEl.appendChild(row);
  const slider = row.querySelector("input");
  const valEl = row.querySelector(".joint-val");
  slider.addEventListener("input", () => {
    if (!state.servoOn || state.estop) return;
    state.playing = false;
    state.activeAnim = null;
    const cand = [...state.q];
    cand[i] = (parseFloat(slider.value) * Math.PI) / 180.0;
    if (!applySafeJointConfig(cand)) {
      slider.value = ((state.q[i] * 180.0) / Math.PI).toFixed(1);
      return;
    }
    refreshUI();
  });
  row.querySelectorAll(".nudge-btn").forEach((b) => {
    b.addEventListener("click", () => {
      if (!state.servoOn || state.estop) return;
      state.playing = false;
      state.activeAnim = null;
      const cand = [...state.q];
      const delta = (parseFloat(b.dataset.d) * Math.PI) / 180.0;
      cand[i] = Math.max(-Q_LIMITS_RAD[i], Math.min(Q_LIMITS_RAD[i], cand[i] + delta));
      if (!applySafeJointConfig(cand)) return;
      refreshUI();
    });
  });
  sliderRefs.push({ slider, valEl });
});

const cartGrid = document.getElementById("cartButtons");
["+X", "-X", "+Y", "-Y", "+Z", "-Z", "+Roll", "-Roll", "+Pitch", "-Pitch", "+Yaw", "-Yaw"].forEach((lbl) => {
  const btn = document.createElement("button");
  btn.className = "cart-btn";
  btn.textContent = lbl;
  btn.addEventListener("click", () => {
    if (!state.servoOn || state.estop) return;
    const stepM = parseFloat(document.getElementById("cartStep").value);
    const stepRad = stepM * 2.0;
    const pose = extractPoseRPY(fk(state.q));
    const s = lbl.startsWith("+") ? 1 : -1;
    const axis = lbl.slice(1);
    if (axis === "X") pose.x += s * stepM;
    if (axis === "Y") pose.y += s * stepM;
    if (axis === "Z") pose.z += s * stepM;
    if (axis === "Roll") pose.roll += s * stepRad;
    if (axis === "Pitch") pose.pitch += s * stepRad;
    if (axis === "Yaw") pose.yaw += s * stepRad;
    const T_d = poseFromRPY(pose.x, pose.y, pose.z, pose.roll, pose.pitch, pose.yaw);
    const sol = solveIK(T_d, state.q, 60);
    if (sol.converged) {
      if (!applySafeJointConfig(sol.q)) return;
      refreshUI();
    } else {
      showWarning("Cartesian step outside reachable workspace");
    }
  });
  cartGrid.appendChild(btn);
});

const swivelSlider = document.getElementById("swivelSlider");
function applySwivelDeg(deg) {
  if (!state.servoOn || state.estop) return;
  const T_cur = fk(state.q);
  const qNew = analyticalIK(T_cur, (deg * Math.PI) / 180.0, 1) || analyticalIK(T_cur, (deg * Math.PI) / 180.0, -1);
  if (qNew) {
    if (!applySafeJointConfig(qNew)) {
      swivelSlider.value = state.swivelDeg;
      return;
    }
    state.swivelDeg = deg;
    refreshUI();
  } else {
    swivelSlider.value = state.swivelDeg;
    showWarning(`Swivel ${deg}° violates joint limits`);
  }
}
swivelSlider.addEventListener("input", () => applySwivelDeg(parseFloat(swivelSlider.value)));
document.getElementById("swivelMinus").addEventListener("click", () => applySwivelDeg(Math.max(-150, state.swivelDeg - 15)));
document.getElementById("swivelCenter").addEventListener("click", () => applySwivelDeg(0));
document.getElementById("swivelPlus").addEventListener("click", () => applySwivelDeg(Math.min(150, state.swivelDeg + 15)));

function tryStartManualJointAnim(qTarget, durationSec, label) {
  const pathCheck = isJointPathSafe(state.q, qTarget, 24);
  if (pathCheck.collided) {
    flashCollisionHighlight(pathCheck.robotPart, pathCheck.obstacleId);
    showWarning(`COLLISION BLOCKED: ${pathCheck.robotPart} vs. ${pathCheck.obstacleName}`);
    return;
  }
  clearWarning();
  startJointAnim(qTarget, durationSec, null, label);
}

// Quick pose & physical grapple buttons
document.getElementById("homePoseBtn").addEventListener("click", () => {
  if (!state.servoOn || state.estop) return;
  tryStartManualJointAnim([...activeSceneData.homeQ], 0.8, "Moving to Scene Home Pose");
});
document.getElementById("zeroPoseBtn").addEventListener("click", () => {
  if (!state.servoOn || state.estop) return;
  tryStartManualJointAnim([0, 0, 0, 0, 0, 0, 0], 0.8, "Straightening 7 Axes (0 deg)");
});
document.getElementById("approachPortBtn").addEventListener("click", () => {
  if (!state.servoOn || state.estop) return;
  const { obj } = getNearestGraspablePort();
  if (!obj) { showWarning("No unheld graspable object in scene"); return; }
  const portPose = getPortWorldPose(obj);
  const pos = [portPose.pos.x, portPose.pos.y, portPose.pos.z];
  const e = portPose.matrix.elements;
  const axis = [e[8], e[9], e[10]];
  const qGoal = ikToWorldPose(pos, axis, 0.2);
  if (qGoal) tryStartManualJointAnim(qGoal, 1.0, `Approaching ${obj.name} port (<80 mm)`);
  else showWarning(`${obj.name} port is outside 2.0 m reach from ${state.anchorId}`);
});
document.getElementById("snapAnchorBtn").addEventListener("click", () => {
  if (!state.servoOn || state.estop) return;
  const { anchor } = getNearestAnchor();
  if (!anchor) return;
  const qGoal = ikToWorldPose(anchor.pos, anchor.axis, 0.15);
  if (qGoal) tryStartManualJointAnim(qGoal, 0.9, `Moving Free Tip onto Socket ${anchor.id}`);
  else showWarning(`Socket ${anchor.id} is outside 2.0 m reach from ${state.anchorId}`);
});

document.getElementById("graspBtn").addEventListener("click", () => attemptGrasp());
document.getElementById("releaseBtn").addEventListener("click", () => attemptRelease());
document.getElementById("swapBaseBtn").addEventListener("click", () => performBaseSwap(false));

// Scene selector & camera controls
document.getElementById("sceneSelect").addEventListener("change", (e) => loadScene(e.target.value));

function setCamPreset(preset) {
  state.camPreset = preset;
  document.querySelectorAll(".cam-btn[data-cam]").forEach((x) => x.classList.toggle("active", x.dataset.cam === preset));
  if (preset === "iso") {
    const iso = activeSceneData.camIso;
    camera.position.set(...iso.pos);
    controls.target.set(...iso.target);
  } else if (preset === "front") {
    camera.position.set(0.9, 1.1, 3.9);
    controls.target.set(0.9, 0.9, 0.0);
  } else if (preset === "side") {
    camera.position.set(-2.6, 1.1, 0.4);
    controls.target.set(0.9, 0.9, 0.1);
  } else if (preset === "top") {
    camera.position.set(0.9, 4.6, 0.3);
    controls.target.set(0.9, 0.2, 0.0);
  }
  controls.update();
}

document.querySelectorAll(".cam-btn[data-cam]").forEach((b) => {
  b.addEventListener("click", () => setCamPreset(b.dataset.cam));
});

document.querySelectorAll("#modeSegmented .seg-btn").forEach((b) => {
  b.addEventListener("click", () => {
    document.querySelectorAll("#modeSegmented .seg-btn").forEach((x) => x.classList.remove("active"));
    b.classList.add("active");
    state.mode = b.dataset.mode;
    previewDryRunPath();
  });
});

document.getElementById("speedSlider").addEventListener("input", (e) => {
  const v = parseInt(e.target.value, 10);
  state.speedScale = v / 100.0;
  document.getElementById("speedVal").textContent = `${v}%`;
});

document.getElementById("themeBtn").addEventListener("click", (e) => {
  state.darkTheme = !state.darkTheme;
  document.body.classList.toggle("theme-dark", state.darkTheme);
  e.target.textContent = state.darkTheme ? "STUDIO" : "ORBIT";
  scene.background = new THREE.Color(state.darkTheme ? 0x0b1019 : 0xe6ecf4);
  floorPlane.material.color.setHex(state.darkTheme ? 0x111827 : 0xdbe3ed);
});

document.getElementById("servoBtn").addEventListener("click", (e) => {
  state.servoOn = !state.servoOn;
  e.target.classList.toggle("enabled", state.servoOn);
  e.target.textContent = state.servoOn ? "ENABLE: ON" : "ENABLE: OFF";
});

document.getElementById("estopBtn").addEventListener("click", (e) => {
  state.estop = true;
  state.playing = false;
  state.activeAnim = null;
  e.target.classList.add("tripped");
  document.getElementById("connLed").className = "status-led estop";
  showWarning("EMERGENCY STOP ACTIVE — Press RESET to recover");
});

document.getElementById("resetBtn").addEventListener("click", () => {
  state.estop = false;
  document.getElementById("estopBtn").classList.remove("tripped");
  document.getElementById("connLed").className = "status-led online";
  resetCellState();
  setPhaseText("System Reset — Ready");
  refreshUI();
  logEvent("System Reset complete");
});

// Tabs & Sub-tabs
document.querySelectorAll(".tab-btn").forEach((b) => {
  b.addEventListener("click", () => {
    document.querySelectorAll(".tab-btn").forEach((x) => x.classList.remove("active"));
    document.querySelectorAll(".tab-content").forEach((x) => x.classList.remove("active"));
    b.classList.add("active");
    document.getElementById(`tab-${b.dataset.tab}`).classList.add("active");
  });
});

document.querySelectorAll(".jog-mode-btn").forEach((b) => {
  b.addEventListener("click", () => {
    document.querySelectorAll(".jog-mode-btn").forEach((x) => x.classList.remove("active"));
    document.querySelectorAll(".jog-panel").forEach((x) => x.classList.remove("active"));
    b.classList.add("active");
    document.getElementById(`jog-${b.dataset.jog}`).classList.add("active");
  });
});

// Program & Teaching controls
function loadAndMaybeRun(jobArr, autoRun = false) {
  resetCellState();
  state.job = jobArr;
  state.jobCursor = 0;
  renderJobList();
  refreshUI();
  if (autoRun) {
    state.mode = "PLAY";
    document.querySelectorAll("#modeSegmented .seg-btn").forEach((x) => x.classList.toggle("active", x.dataset.mode === "PLAY"));
    state.playing = true;
    executeJobStep(0, true);
  }
}

document.getElementById("signatureDemoBtn").addEventListener("click", () => loadAndMaybeRun(activeSceneData.signatureJob(), true));
document.getElementById("loadSignatureJob").addEventListener("click", () => loadAndMaybeRun(activeSceneData.signatureJob(), false));
document.getElementById("loadSwivelJob").addEventListener("click", () => {
  const startDeg = state.swivelDeg || 0;
  const targetDeg = startDeg >= 0 ? startDeg - 55 : startDeg + 55;
  loadAndMaybeRun([
    { cmd: "SWIVEL_SWEEP", fromDeg: startDeg, toDeg: targetDeg, label: `Null-Space Swivel (${startDeg.toFixed(0)} deg -> ${targetDeg.toFixed(0)} deg, TCP Locked)` },
    { cmd: "SWIVEL_SWEEP", fromDeg: targetDeg, toDeg: startDeg, label: `Null-Space Swivel Return (${targetDeg.toFixed(0)} deg -> ${startDeg.toFixed(0)} deg)` },
  ], true);
});
document.getElementById("dryRunCheckBtn").addEventListener("click", () => {
  state.mode = "DRY-RUN";
  document.querySelectorAll("#modeSegmented .seg-btn").forEach((x) => x.classList.toggle("active", x.dataset.mode === "DRY-RUN"));
  previewDryRunPath();
});

document.getElementById("teachPointBtn").addEventListener("click", () => {
  const id = `P${String(state.pointCounter++).padStart(3, "0")}`;
  state.job.push({ cmd: "MOVE_Q", q: [...state.q], label: `MOVJ ${id}` });
  renderJobList();
});
document.getElementById("addGraspBtn").addEventListener("click", () => {
  state.job.push({ cmd: "GRASP", label: "GRASP (<80 mm Interlock)" });
  renderJobList();
});
document.getElementById("addReleaseBtn").addEventListener("click", () => {
  state.job.push({ cmd: "RELEASE", label: "RELEASE (Detach / Dock)" });
  renderJobList();
});
document.getElementById("addSwapBtn").addEventListener("click", () => {
  state.job.push({ cmd: "SWAP_BASE", label: "SWAP_BASE (End-A <-> End-B)" });
  renderJobList();
});

document.getElementById("fwdBtn").addEventListener("click", () => executeJobStep(Math.min(state.job.length - 1, state.jobCursor + 1), false));
document.getElementById("bwdBtn").addEventListener("click", () => executeJobStep(Math.max(0, state.jobCursor - 1), false));
document.getElementById("runJobBtn").addEventListener("click", () => {
  if (state.job.length === 0) return;
  state.playing = true;
  executeJobStep(0, true);
});
document.getElementById("stopJobBtn").addEventListener("click", () => { state.playing = false; state.activeAnim = null; });
document.getElementById("clearJobBtn").addEventListener("click", () => { state.job = []; state.jobCursor = 0; renderJobList(); });

document.getElementById("exportJobBtn").addEventListener("click", () => {
  const blob = new Blob([JSON.stringify(state.job, null, 2)], { type: "application/json" });
  const a = document.createElement("a");
  a.href = URL.createObjectURL(blob);
  a.download = `inchworm_${state.sceneId}_job.json`;
  a.click();
});
document.getElementById("importJobInput").addEventListener("change", (e) => {
  const file = e.target.files[0];
  if (!file) return;
  file.text().then((txt) => {
    state.job = JSON.parse(txt);
    state.jobCursor = 0;
    renderJobList();
  });
});

document.getElementById("reactionAwareToggle").addEventListener("change", (e) => {
  state.reactionAware = e.target.checked;
  refreshUI();
});

// Double-click any anchor socket in 3D to reach it directly
const raycaster = new THREE.Raycaster();
const pointer = new THREE.Vector2();
renderer.domElement.addEventListener("dblclick", (e) => {
  if (!state.servoOn || state.estop || !activeSceneData) return;
  const rect = renderer.domElement.getBoundingClientRect();
  pointer.x = ((e.clientX - rect.left) / rect.width) * 2 - 1;
  pointer.y = -((e.clientY - rect.top) / rect.height) * 2 + 1;
  raycaster.setFromCamera(pointer, camera);
  const hits = raycaster.intersectObjects(activeSceneData.hitMeshes);
  if (hits.length > 0) {
    const a = hits[0].object.userData.anchor;
    if (a.id === state.anchorId) return;
    const qGoal = ikToWorldPose(a.pos, a.axis, 0.15);
    if (qGoal) tryStartManualJointAnim(qGoal, 1.0, `Moving Free Tip to Socket ${a.id}`);
    else showWarning(`Socket ${a.id} is outside 2.0 m reach from ${state.anchorId}`);
  }
});

function renderJobList() {
  const el = document.getElementById("jobList");
  el.innerHTML = "";
  state.job.forEach((step, idx) => {
    const div = document.createElement("div");
    div.className = `job-item ${idx === state.jobCursor ? "active" : ""}`;
    div.innerHTML = `<span><span class="job-cmd">${String(idx + 1).padStart(2, "0")}</span> ${step.label || step.cmd}</span>`;
    div.addEventListener("click", () => {
      state.jobCursor = idx;
      renderJobList();
      previewDryRunPath();
    });
    el.appendChild(div);
  });
}

function refreshUI() {
  if (!activeSceneData) return;
  state.q.forEach((rad, i) => {
    const deg = (rad * 180) / Math.PI;
    sliderRefs[i].slider.value = deg.toFixed(1);
    sliderRefs[i].valEl.textContent = `${deg >= 0 ? "+" : ""}${deg.toFixed(1)}°`;
  });

  document.getElementById("swivelVal").textContent = `${state.swivelDeg.toFixed(1)}°`;
  swivelSlider.value = state.swivelDeg;

  const wVal = manipulability(state.q);
  const { anchor, dist: ancDist } = getNearestAnchor();
  const { obj: nearObj, dist: objDist } = getNearestGraspablePort();
  const held = getHeldObject();

  const eeLabel =
    state.eeState === "HOLDING" && held
      ? `HOLDING: ${held.name}`
      : state.eeState === "OPEN"
      ? "OPEN (Released)"
      : state.eeState;

  const hudToolEl = document.getElementById("hudTool");
  hudToolEl.textContent = eeLabel;
  hudToolEl.className = `chip-val ${
    state.eeState === "HOLDING" ? "blue" : state.eeState === "OPEN" ? "cyan" : "amber"
  }`;

  const badgeEl = document.getElementById("eeStateBadge");
  badgeEl.textContent = eeLabel;
  badgeEl.className = `ee-badge ${
    state.eeState === "HOLDING" ? "holding" : state.eeState === "OPEN" ? "open" : "transition"
  }`;

  document.getElementById("graspBtn").disabled = state.eeState !== "OPEN";
  document.getElementById("releaseBtn").disabled = state.eeState !== "HOLDING";

  const portStr = nearObj ? `${nearObj.name} (${(objDist * 1000).toFixed(0)} mm)` : "None";
  const ancStr = anchor ? `${anchor.id} (${(ancDist * 1000).toFixed(0)} mm)` : "None";

  document.getElementById("hudBase").textContent = `End-${state.activeBase} @ ${state.anchorId}`;
  document.getElementById("hudManip").textContent = wVal.toFixed(3);
  document.getElementById("hudCycleStats").textContent = `Steps: ${state.stepsCompleted} | Cycle: ${state.cycleTime.toFixed(1)} s | State: ${state.eeState}`;
  document.getElementById("nearestPort").textContent = portStr;
  document.getElementById("nearestAnchor").textContent = ancStr;

  document.getElementById("telEeState").textContent = eeLabel;
  document.getElementById("telClawPct").textContent = `${Math.round(state.clawProgress * 100)}%`;
  document.getElementById("telPortDist").textContent = portStr;
  document.getElementById("telSocketDist").textContent = ancStr;

  // Glow port proximity halos green when free TCP is within 80 mm docking envelope
  const tipPos = new THREE.Vector3().setFromMatrixPosition(getTipWorldMatrix());
  activeSceneData.graspables.forEach((g) => {
    if (!g.halo) return;
    const d = tipPos.distanceTo(getPortWorldPose(g).pos);
    g.halo.material.color.setHex(d < GRASP_PROXIMITY_M ? 0x16a34a : 0x06b6d4);
    g.halo.material.opacity = d < GRASP_PROXIMITY_M ? 0.85 : 0.40;
  });

  // TCP Pose grid
  const p = extractPoseRPY(fk(state.q));
  document.getElementById("tcpPoseGrid").innerHTML = [
    ["X (m)", p.x.toFixed(3)],
    ["Y (m)", p.y.toFixed(3)],
    ["Z (m)", p.z.toFixed(3)],
    ["Roll°", ((p.roll * 180) / Math.PI).toFixed(1)],
    ["Pitch°", ((p.pitch * 180) / Math.PI).toFixed(1)],
    ["Yaw°", ((p.yaw * 180) / Math.PI).toFixed(1)],
  ]
    .map(([k, v]) => `<div class="pose-cell"><span>${k}</span><strong>${v}</strong></div>`)
    .join("");

  document.getElementById("telManip").textContent = wVal.toFixed(4);
  document.getElementById("manipBar").style.width = `${Math.min(100, (wVal / 0.85) * 100).toFixed(1)}%`;
  document.getElementById("telStatus").textContent = wVal < 0.04 ? "NEAR SINGULARITY" : isWithinLimits(state.q) ? "NOMINAL" : "LIMIT WARNING";

  const wr = estimateBaseWrench(state.q, state.dq, state.reactionAware);
  document.getElementById("telForce").textContent = `${wr.forceN.toFixed(1)} N`;
  document.getElementById("telMoment").textContent = `${wr.momentNm.toFixed(1)} Nm`;
  document.getElementById("forceBar").style.width = `${Math.min(100, (wr.forceN / 60) * 100).toFixed(1)}%`;
  document.getElementById("momentBar").style.width = `${Math.min(100, (wr.momentNm / 50) * 100).toFixed(1)}%`;

  previewDryRunPath();
}

// =============================================================================
// 9. Animation & Physical Rigid-Coupling Render Loop
// =============================================================================
let prevTime = performance.now();
function animate(now) {
  requestAnimationFrame(animate);
  const dt = Math.min(0.05, (now - prevTime) / 1000);
  prevTime = now;

  if (state.activeAnim && !state.estop) {
    const a = state.activeAnim;
    a.t += dt;
    state.cycleTime += dt;
    const u = Math.min(1, a.t / a.dur);
    const s = u * u * u * (10 - 15 * u + 6 * u * u);
    const prevQ = [...state.q];

    if (a.type === "JOINT") {
      state.q = a.qStart.map((v, i) => v + s * (a.qTarget[i] - v));
    } else if (a.type === "SWIVEL") {
      const deg = a.fromDeg + s * (a.toDeg - a.fromDeg);
      const qNew = analyticalIK(a.T_lock, (deg * Math.PI) / 180.0, a.branch) || analyticalIK(a.T_lock, (deg * Math.PI) / 180.0, -a.branch);
      if (qNew) {
        state.swivelDeg = deg;
        state.q = qNew;
      }
    } else if (a.type === "CLAW") {
      state.clawProgress = a.fromClaw + s * (a.toClaw - a.fromClaw);
    }

    state.dq = state.q.map((v, i) => (v - prevQ[i]) / Math.max(dt, 1e-3));

    if (u >= 1) {
      const cb = a.onDone;
      state.activeAnim = null;
      state.dq = [0, 0, 0, 0, 0, 0, 0];
      if (cb) cb();
    }
    refreshUI();
  }

  updateRobotPose(mainRobot, state.q, state.baseWorldMatrix, state.clawProgress);

  // Rigidly couple any held object/tool to free TCP frame via T_world_tcp * inv(portLocal)
  if (activeSceneData) {
    const tipWorld = getTipWorldMatrix();
    activeSceneData.graspables.forEach((g) => {
      g.mesh.matrixAutoUpdate = false;
      if (g.id === state.heldObjectId) {
        g.falling = false;
        const spin = state.toolSpinning ? new THREE.Matrix4().makeRotationZ(now * 0.025) : new THREE.Matrix4();
        g.worldMatrix.copy(tipWorld).multiply(spin).multiply(g.portLocalMatrix.clone().invert());
      } else if (g.falling && state.sceneId === "scene3") {
        g.vz = (g.vz || 0) - 9.81 * dt;
        const pos = new THREE.Vector3().setFromMatrixPosition(g.worldMatrix);
        pos.z += g.vz * dt;
        const onStartPad = Math.abs(pos.x - 0.50) <= 0.12 && Math.abs(pos.y + 0.52) <= 0.12;
        const onDatumPad = Math.abs(pos.x - 1.28) <= 0.13 && Math.abs(pos.y + 0.52) <= 0.13;
        const zStop = onStartPad || onDatumPad ? 0.200 : 0.180;
        if (pos.z <= zStop) {
          pos.z = zStop;
          g.vz = 0;
          g.falling = false;
          // Settle upright solidly on optical bench/pad without penetrating z = 0
          g.worldMatrix.makeTranslation(pos.x, pos.y, pos.z);
          logEvent(`${g.name} landed solidly at z=${(pos.z - 0.180).toFixed(3)} m`, "ok");
        } else {
          g.worldMatrix.setPosition(pos.x, pos.y, pos.z);
        }
      }
      g.mesh.matrix.copy(g.worldMatrix);
    });
  }

  if (state.camPreset === "follow") {
    const tipPos = new THREE.Vector3().setFromMatrixPosition(getTipWorldMatrix());
    controls.target.lerp(new THREE.Vector3(tipPos.x, tipPos.z, -tipPos.y), 0.1);
  }

  controls.update();
  renderer.render(scene, camera);
}

window.addEventListener("resize", () => {
  camera.aspect = container.clientWidth / container.clientHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(container.clientWidth, container.clientHeight);
});

loadScene("scene1");
requestAnimationFrame(animate);
