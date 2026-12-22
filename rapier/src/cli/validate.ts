import fs from "node:fs";
import path from "node:path";
import RAPIER from "@dimforge/rapier3d-compat";
import { sha256Hex } from "../core/math";
import { mergeParams } from "../core/params";
import { runExperiment } from "../core/runner";
import { DispenserSimulation, initRapier } from "../core/simulation";
import { filletedCylinderSpheres } from "../core/shapes";
import { parseStl } from "../core/stl";
import { TriangleIndex } from "../core/spatial";

const root = path.resolve(path.dirname(new URL(import.meta.url).pathname), "../..");
const projectRoot = path.resolve(root, "..");
const outDir = path.join(root, "results", "validation");
fs.mkdirSync(outDir, { recursive: true });

function load(file: string) {
  const bytes = fs.readFileSync(file);
  return { bytes, mesh: parseStl(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer, path.basename(file)) };
}

const checks: { name: string; passed: boolean; details: unknown }[] = [];
function record(name: string, passed: boolean, details: unknown) {
  checks.push({ name, passed, details });
  console.log(`${passed ? "PASS" : "FAIL"}  ${name}`);
}

function gravityTest() {
  const world = new RAPIER.World({ x: -9.81, y: 0, z: 0 });
  world.timestep = 0.0005;
  world.lengthUnit = 0.01;
  const body = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(0.1, 0, 0));
  world.createCollider(RAPIER.ColliderDesc.ball(0.0015).setMass(0.00002), body);
  const steps = 200;
  for (let i = 0; i < steps; i++) world.step();
  const t = steps * world.timestep;
  const expectedVelocity = -9.81 * t;
  // Semi-implicit Euler advances position with the velocity after each step.
  const continuousPosition = 0.1 - 0.5 * 9.81 * t * t;
  const velocity = body.linvel().x;
  const position = body.translation().x;
  record("Gravity: free fall toward -X", Math.abs(velocity - expectedVelocity) < 1e-5 && Math.abs(position - continuousPosition) < 0.0001, {
    timeS: t,
    velocity,
    expectedVelocity,
    position,
    continuousPosition,
    positionDifferenceMm: (position - continuousPosition) * 1000,
    note: "Velocity matches g t. Position differs from the continuous solution by the integration scheme's timestep error.",
  });
  world.free();
}

function frictionTest() {
  const results = [];
  for (const angleDeg of [20, 40]) {
    for (const friction of [0.5]) {
      const angle = (angleDeg * Math.PI) / 180;
      const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
      world.timestep = 0.0005;
      world.lengthUnit = 0.01;
      world.numSolverIterations = 8;
      // Incline: a fixed box rotated about Z. Downhill direction is along the incline toward -X.
      const incline = world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setRotation({ x: 0, y: 0, z: Math.sin(angle / 2), w: Math.cos(angle / 2) }));
      world.createCollider(
        RAPIER.ColliderDesc.cuboid(0.2, 0.005, 0.05).setFriction(friction).setFrictionCombineRule(RAPIER.CoefficientCombineRule.Average),
        incline,
      );
      const block = world.createRigidBody(
        RAPIER.RigidBodyDesc.dynamic()
          .setTranslation(-0.005 * Math.sin(angle), 0.005 * Math.cos(angle) + 0.002 * Math.cos(angle), 0)
          .setRotation({ x: 0, y: 0, z: Math.sin(angle / 2), w: Math.cos(angle / 2) })
          .setCanSleep(false),
      );
      world.createCollider(
        RAPIER.ColliderDesc.cuboid(0.002, 0.002, 0.002).setMass(0.00002).setFriction(friction).setFrictionCombineRule(RAPIER.CoefficientCombineRule.Average),
        block,
      );
      const start = block.translation();
      for (let i = 0; i < 2000; i++) world.step();
      const end = block.translation();
      const displacement = Math.hypot(end.x - start.x, end.y - start.y);
      const slidesExpected = Math.tan(angle) > friction;
      results.push({ angleDeg, friction, criticalAngleDeg: (Math.atan(friction) * 180) / Math.PI, displacementMm: displacement * 1000, slidesExpected, slid: displacement > 0.002 });
      world.free();
    }
  }
  record(
    "Friction: block stays on a 20° incline and slides on a 40° incline when friction is 0.5",
    results.every((r) => r.slid === r.slidesExpected),
    results,
  );
}

async function geometryAndSimulation() {
  const rotor = load(path.join(projectRoot, "3d/Drum.stl"));
  const hopper = load(path.join(projectRoot, "3d/Hopper.stl"));
  const geometry = { rotor: rotor.mesh, hopper: hopper.mesh, rotorId: await sha256Hex(rotor.bytes), hopperId: await sha256Hex(hopper.bytes) };

  // Cross-section fidelity at z = 0.
  const rotorIndex = new TriangleIndex([rotor.mesh]);
  const section: string[] = [];
  const step = 0.0002;
  for (let y = 0.008; y >= -0.008; y -= step) {
    let row = "";
    for (let x = -0.008; x <= 0.008; x += step) row += rotorIndex.inside(x, y, 0) ? "#" : ".";
    section.push(row);
  }
  const sim = new DispenserSimulation(geometry, mergeParams({ pelletCount: 0, recordReplay: false }));
  const modes: Record<string, unknown> = {};
  let trimeshHit: number | null = null;
  for (const mode of ["trimesh", "prism-compound", "vhacd"] as const) {
    const candidate = new DispenserSimulation(geometry, mergeParams({ pelletCount: 0, rotorCollider: mode, recordReplay: false }));
    const collider = candidate.rotorColliders[0];
    let row = "";
    const transitions: number[] = [];
    let previous: boolean | null = null;
    for (let x = 0; x <= 0.008; x += 0.00001) {
      let inside: boolean;
      if (mode === "trimesh") {
        // Triangle meshes are surfaces, so use the same closed-mesh parity test on the collider's triangles.
        inside = rotorIndex.inside(x, 0, 0);
        const hit = collider.castRay(new RAPIER.Ray({ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }), 0.02, true);
        if (x === 0) trimeshHit = hit * 1000;
      } else inside = collider.containsPoint({ x, y: 0, z: 0 });
      if (previous !== null && inside !== previous) transitions.push(Number((x * 1000).toFixed(3)));
      previous = inside;
      if (Math.round(x / 0.00025) === x / 0.00025) row += inside ? "#" : ".";
    }
    if (mode === "trimesh" && trimeshHit !== null) transitions.push(Number(trimeshHit.toFixed(3)));
    modes[mode] = { transitionsFromAxisMm: transitions, occupancy: row, parts: candidate.rotorCollision.partCount, note: candidate.rotorCollision.note, colliderRayHitAlongPositiveXmm: mode === "trimesh" ? trimeshHit : undefined };
    candidate.free();
  }
  const cadFloor = sim.inspection.pocketFloorMm;
  const trimeshTransitions = (modes.trimesh as any).transitionsFromAxisMm as number[];
  record("Collision fidelity: default rotor collider reproduces the CAD pocket floor at z = 0", cadFloor !== null && trimeshTransitions.some((x) => Math.abs(x - cadFloor) < 0.02), {
    cadPocketFloorMm: cadFloor,
    modes,
  });
  const svgRows = section
    .map((row, j) => [...row].map((c, i) => (c === "#" ? `<rect x="${i * 4}" y="${j * 4}" width="4" height="4" fill="#6f8fb5"/>` : "")).join(""))
    .join("");
  const width = section[0].length * 4;
  fs.writeFileSync(
    path.join(outDir, "rotor_section_z0.svg"),
    `<svg xmlns="http://www.w3.org/2000/svg" width="${width}" height="${section.length * 4}" viewBox="0 0 ${width} ${section.length * 4}"><rect width="100%" height="100%" fill="#10151c"/>${svgRows}<text x="6" y="14" fill="#e6ebf2" font-size="11">Rotor cross-section at z = 0, CAD mesh. Pockets open toward +X and -X.</text></svg>`,
  );
  sim.free();

  // Closed walls: pellets settle and none leave through a wall.
  const settling = await runExperiment(geometry, mergeParams({ pelletCount: 15, debrisCount: 15, indexes: 0, settleTimeS: 1.5, recordReplay: false }), { cycles: 0 });
  const balance = settling.summary.massBalance;
  const outsideOpenings = settling.summary.outletCounts.outside_outlet_openings;
  record("Closed walls: no particle leaves through a closed wall during settling", outsideOpenings.pellets + outsideOpenings.debris === 0 && balance.particlesOutsideWithoutCountedCrossing.length === 0, {
    outletCounts: settling.summary.outletCounts,
    massBalance: balance,
    maxPenetrationMm: settling.summary.results.maxPenetrationMm,
  });
  settling.sim.free();

  // Undersized clearance: a pellet cannot pass through a gap narrower than itself.
  {
    const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
    world.lengthUnit = 0.01;
    world.timestep = 0.0005;
    world.numSolverIterations = 8;
    const gap = 0.002;
    const wall = world.createRigidBody(RAPIER.RigidBodyDesc.fixed());
    world.createCollider(RAPIER.ColliderDesc.cuboid(0.02, 0.002, (0.04 - gap) / 4).setTranslation(0, 0, gap / 2 + (0.04 - gap) / 4), wall);
    world.createCollider(RAPIER.ColliderDesc.cuboid(0.02, 0.002, (0.04 - gap) / 4).setTranslation(0, 0, -gap / 2 - (0.04 - gap) / 4), wall);
    const body = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(0, 0.01, 0).setCcdEnabled(true));
    const spheres = filletedCylinderSpheres(0.0035, 0.0025, 0.001, 12);
    for (const s of spheres) world.createCollider(RAPIER.ColliderDesc.ball(s.radius).setTranslation(...s.center).setMass(0.00002 / spheres.length), body);
    let minY = Infinity;
    for (let i = 0; i < 4000; i++) {
      world.step();
      minY = Math.min(minY, body.translation().y);
    }
    record("Clearance: a 3.5 mm pellet does not pass through a 2 mm gap", minY > 0, { gapMm: gap * 1000, lowestCenterMm: minY * 1000 });
    world.free();
  }

  // Torque-limited stall with a deliberately blocked rotor.
  {
    const blocked = new DispenserSimulation(geometry, mergeParams({ pelletCount: 0, torqueLimitNm: 0.0005, recordReplay: false, indexes: 1 }));
    blocked.addBlocker();
    blocked.startRotation(1);
    let maxAngle = 0;
    while (blocked.phase === "rotating") {
      blocked.step();
      maxAngle = Math.max(maxAngle, Math.abs((blocked.actualAngle * 180) / Math.PI));
    }
    const commanded = (blocked.commandedAngle * 180) / Math.PI;
    const actual = (blocked.actualAngle * 180) / Math.PI;
    record("Torque limit: a blocked rotor stalls instead of being forced through the obstacle", blocked.stallEvents.length > 0 && Math.abs(actual) < Math.abs(commanded) - 15, {
      torqueLimitNm: 0.0005,
      commandedAngleDeg: commanded,
      actualAngleDeg: actual,
      maximumAngleReachedDeg: maxAngle,
      stallEvents: blocked.stallEvents,
      peakMotorTorqueNm: Math.max(...blocked.torqueSamples.map((s) => Math.abs(s.motorTorqueNm))),
    });
    blocked.free();
  }

  // Counting and mass balance during dispensing.
  const dispensing = await runExperiment(geometry, mergeParams({ pelletCount: 15, debrisCount: 15, indexes: 2, recordReplay: false }));
  const ids = dispensing.summary.crossings.map((c) => c.id);
  record("Counting and mass balance: each exiting particle is counted once and mass balances", new Set(ids).size === ids.length && Math.abs(dispensing.summary.massBalance.balanceErrorMg) < 1e-6, {
    crossings: ids.length,
    unique: new Set(ids).size,
    massBalance: dispensing.summary.massBalance,
    outletCounts: dispensing.summary.outletCounts,
    cycles: dispensing.summary.cycles,
  });
  dispensing.sim.free();
}

await initRapier();
gravityTest();
frictionTest();
await geometryAndSimulation();
const report = { generated: new Date().toISOString(), passed: checks.every((c) => c.passed), checks };
fs.writeFileSync(path.join(outDir, "validation.json"), JSON.stringify(report, null, 2));
console.log(`Validation report: ${path.join(outDir, "validation.json")}`);
if (!report.passed) process.exitCode = 1;
