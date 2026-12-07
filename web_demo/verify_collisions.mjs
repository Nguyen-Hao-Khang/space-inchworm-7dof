// Automated 3D Collision & Docking Verification for all 3 Web Demo Scenes
import {
  SCENE_SPECS,
  anchorFrameArr,
  checkWorldCollision,
  runSignatureVerificationForScene,
} from "./collision.js";
import { analyticalIK, mat4Inverse, mat4Mul } from "./kinematics.js";

console.log("=== POSITIVE TRAJECTORY VERIFICATION (50 samples/segment) ===");
let allOk = true;
const results = [];
for (const sceneId of ["scene1", "scene2", "scene3"]) {
  const res = runSignatureVerificationForScene(sceneId, 50);
  results.push(res);
  console.log(
    `${res.sceneId}: steps=${res.stepsTested}, samples=${res.samplesChecked}, minClearance=${res.minClearanceMm} mm, collisions=${res.collisions}`
  );
  if (res.collisions > 0) {
    allOk = false;
    res.failures.slice(0, 8).forEach((f) => console.log(`  FAIL: ${f}`));
  }
}

console.log("\n=== NEGATIVE COLLISION SANITY TESTS ===");
const negTests = [];

// 1. Tip driven below floor (z < 0)
{
  const spec = SCENE_SPECS.scene3;
  const baseMat = anchorFrameArr(spec.anchors[1].pos, spec.anchors[1].axis); // C1
  const T_tgt = anchorFrameArr([0.35, -0.40, -0.08], [0, 0, 1]);
  const qFloor = analyticalIK(mat4Mul(mat4Inverse(baseMat), T_tgt), 0.2, 1);
  const chk = qFloor ? checkWorldCollision({ sceneId: "scene3", q: qFloor, baseMatArr: baseMat, activeAnchorId: "C1" }) : { collided: false };
  negTests.push({ name: "Floor penetration (z=-0.08 m)", caught: chk.collided, detail: `${chk.robotPart} vs ${chk.obstacleName}` });
}

// 2. Forearm / Tip swung inside Solar Tower (Scene 1)
{
  const spec = SCENE_SPECS.scene1;
  const tl1 = spec.anchors.find((a) => a.id === "TL1");
  const baseMat = anchorFrameArr(tl1.pos, tl1.axis);
  const T_tgt = anchorFrameArr([0.90, 0.15, 1.00], [0, 0, 1]); // deep inside Solar Tower AABB!
  const qTower = analyticalIK(mat4Mul(mat4Inverse(baseMat), T_tgt), 0.0, 1);
  const chk = qTower ? checkWorldCollision({ sceneId: "scene1", q: qTower, baseMatArr: baseMat, activeAnchorId: "TL1" }) : { collided: false };
  negTests.push({ name: "Solar Tower penetration", caught: chk.collided, detail: `${chk.robotPart} vs ${chk.obstacleName}` });
}

// 3. Held Calibration Block moved straight through Obstacle Strut (Scene 3)
{
  const spec = SCENE_SPECS.scene3;
  const c1 = spec.anchors.find((a) => a.id === "C1");
  const baseMat = anchorFrameArr(c1.pos, c1.axis);
  const T_tgt = anchorFrameArr([0.89, -0.52, 0.30], [0, 0, 1]); // right through obstacle_post at [0.89, -0.52, 0..0.48]!
  const qObs = analyticalIK(mat4Mul(mat4Inverse(baseMat), T_tgt), 0.2, 1);
  const chk = qObs ? checkWorldCollision({
    sceneId: "scene3", q: qObs, baseMatArr: baseMat, activeAnchorId: "C1", heldObjectId: "CAL_CUBE",
  }) : { collided: false };
  negTests.push({ name: "Held Cube through Obstacle Strut", caught: chk.collided, detail: `${chk.robotPart} vs ${chk.obstacleName}` });
}

// 4. Extreme elbow fold self-collision (q4 = 160 deg while elevated above bench)
{
  const spec = SCENE_SPECS.scene3;
  const c1 = spec.anchors.find((a) => a.id === "C1");
  const baseMat = anchorFrameArr(c1.pos, c1.axis);
  const qSelf = [0.0, 0.0, 0.0, (160 * Math.PI) / 180.0, 0.0, 0.0, 0.0];
  const chk = checkWorldCollision({ sceneId: "scene3", q: qSelf, baseMatArr: baseMat, activeAnchorId: "C1" });
  negTests.push({ name: "Self-collision (q4=160 deg fold)", caught: chk.collided, detail: `${chk.robotPart} vs ${chk.obstacleName}` });
}

for (const t of negTests) {
  console.log(`${t.caught ? "PASS" : "FAIL"} [${t.name}] -> ${t.detail}`);
  if (!t.caught) allOk = false;
}

if (!allOk) process.exit(1);
console.log("\nALL_COLLISION_VERIFICATION_PASSED");
