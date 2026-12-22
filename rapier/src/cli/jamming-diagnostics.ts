/**
 * Diagnostics that precede stage 3 of the debris jamming benchmark.
 *
 * 1. Mass sensitivity: the stage 1 converging-channel benchmark with the sphere mass
 *    increased by 100x and 10,000x, keeping its geometry.
 * 2. Direct compression: a 0.3 mm sphere squeezed between a fixed cuboid and a
 *    force-limited moving cuboid.
 * 3. Force verification: the piston pushes against an immovable blocker, to check
 *    that the piston stops and that the contact force reaches the actuator force limit.
 *
 * Overlap is measured from body positions and analytic geometry.
 */
import fs from "node:fs";
import path from "node:path";
import RAPIER from "@dimforge/rapier3d-compat";
import { defaultParams } from "../core/params";
import { initRapier } from "../core/simulation";

const MM = 0.001;
const SPHERE_RADIUS = 0.15 * MM;
const TIMESTEP = 0.000125;
const DURATION_S = 2;
const HOLD_S = 0.5;
const DRUM_RADIUS_M = 0.007;
const CONTROLLER_FORCE_N = (0.02 * 0.35 + 0.0008 * ((15 * 2 * Math.PI) / 60)) / DRUM_RADIUS_M;
const LIMIT_FORCE_N = defaultParams.torqueLimitNm / DRUM_RADIUS_M;
const TARGET_SPEED_M_S = ((defaultParams.motorSpeedRpm * 2 * Math.PI) / 60) * DRUM_RADIUS_M;
const gainForMotor = CONTROLLER_FORCE_N / (0.01 * TARGET_SPEED_M_S);

function groups(membership: number, filter: number): number {
  return (((membership & 0xffff) << 16) | (filter & 0xffff)) >>> 0;
}

function sphereMass(): number {
  const p = defaultParams;
  const pelletVolume = Math.PI * ((p.pelletDiameterMm * MM) / 2) ** 2 * p.pelletHeightMm * MM;
  const density = p.pelletMassKg / pelletVolume;
  return density * (4 / 3) * Math.PI * SPHERE_RADIUS ** 3;
}

function material(desc: RAPIER.ColliderDesc, friction: number, restitution: number) {
  return desc
    .setFriction(friction)
    .setRestitution(restitution)
    .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Average)
    .setRestitutionCombineRule(RAPIER.CoefficientCombineRule.Average)
    .setActiveEvents(RAPIER.ActiveEvents.CONTACT_FORCE_EVENTS)
    .setContactForceEventThreshold(0);
}

function makeWorld(frequencyHz: number) {
  const p = defaultParams;
  const world = new RAPIER.World({ x: 0, y: -p.gravity, z: 0 });
  world.lengthUnit = p.lengthUnitM;
  world.timestep = TIMESTEP;
  world.numSolverIterations = p.solverIterations;
  world.numInternalPgsIterations = p.internalPgsIterations;
  world.integrationParameters.normalizedAllowedLinearError = p.normalizedAllowedLinearError;
  world.integrationParameters.normalizedPredictionDistance = 0.002;
  world.integrationParameters.contact_natural_frequency = frequencyHz;
  world.maxCcdSubsteps = p.ccd ? 2 : 0;
  return world;
}

function coefficients() {
  const p = defaultParams;
  return {
    surfaceFriction: Math.max(0, 2 * p.frictionPelletHousing - p.frictionPelletPellet),
    surfaceRestitution: Math.max(0, 2 * p.restitutionPelletHopper - p.restitutionPelletPellet),
    sphereFriction: p.frictionDebris,
    sphereRestitution: Math.max(0, 2 * p.restitutionDebris - p.restitutionPelletPellet),
  };
}

function mean(values: number[]) {
  return values.length ? values.reduce((a, b) => a + b, 0) / values.length : 0;
}

/** Direct compression: fixed lower cuboid, sphere, and a moving upper cuboid driven downward. */
function directCompression(options: { frequencyHz: number; forceN: number; massFactor: number; includeSphere: boolean }) {
  const p = defaultParams;
  const c = coefficients();
  const world = makeWorld(options.frequencyHz);
  const events = new RAPIER.EventQueue(true);
  const FIXED = 0x0001, SPHERE = 0x0002, MOVING = 0x0004;
  const half = 1 * MM;

  const fixedBody = world.createRigidBody(RAPIER.RigidBodyDesc.fixed());
  // Compression acts along x. The fixed cuboid's contact face is at x = 0.
  const fixedCollider = world.createCollider(
    material(RAPIER.ColliderDesc.cuboid(half, half, half).setTranslation(half, 0, 0), c.surfaceFriction, c.surfaceRestitution)
      .setCollisionGroups(groups(FIXED, SPHERE)),
    fixedBody,
  );

  // Moving cuboid starts with its contact face 0.1 mm away from the sphere.
  const movingStartBottom = -(options.includeSphere ? 2 * SPHERE_RADIUS + 0.1 * MM : 0.4 * MM);
  const movingBody = world.createRigidBody(
    RAPIER.RigidBodyDesc.dynamic()
      .setTranslation(movingStartBottom - half, 0, 0)
      .enabledTranslations(true, false, false)
      .enabledRotations(false, false, false)
      .setGravityScale(0)
      .setCcdEnabled(p.ccd)
      .setCanSleep(false),
  );
  const movingCollider = world.createCollider(
    material(RAPIER.ColliderDesc.cuboid(half, half, half).setMass(0.001), c.surfaceFriction, c.surfaceRestitution)
      .setCollisionGroups(groups(MOVING, SPHERE)),
    movingBody,
  );
  const anchor = world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(movingStartBottom - half, 0, 0));
  const joint = world.createImpulseJoint(
    RAPIER.JointData.prismatic({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }),
    anchor,
    movingBody,
    true,
  ) as RAPIER.UnitImpulseJoint;
  joint.setContactsEnabled(false);
  joint.configureMotorVelocity(TARGET_SPEED_M_S, gainForMotor);
  joint.setMotorMaxForce(options.forceN);

  let sphereBody: RAPIER.RigidBody | null = null;
  let sphereCollider: RAPIER.Collider | null = null;
  const mass = sphereMass() * options.massFactor;
  if (options.includeSphere) {
    sphereBody = world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(-SPHERE_RADIUS, 0, 0)
        .enabledTranslations(true, false, false)
        .setGravityScale(0)
        .enabledRotations(false, false, false)
        .setCcdEnabled(p.ccd)
        .setCanSleep(false),
    );
    sphereCollider = world.createCollider(
      material(RAPIER.ColliderDesc.ball(SPHERE_RADIUS).setMass(mass), c.sphereFriction, c.sphereRestitution)
        .setCollisionGroups(groups(SPHERE, FIXED | MOVING)),
      sphereBody,
    );
  }

  const steps = Math.round(DURATION_S / TIMESTEP);
  const started = performance.now();
  let maxOverlapUpper = 0;
  let maxOverlapLower = 0;
  let peakUpperForce = 0;
  let peakLowerForce = 0;
  const samples: { t: number; bottom: number; velocity: number; sphereY: number | null; upperOverlap: number; lowerOverlap: number; upperForce: number; lowerForce: number }[] = [];
  let initialOverlap = 0;

  for (let step = 0; step <= steps; step++) {
    let upperForce = 0;
    let lowerForce = 0;
    if (step > 0) {
      world.step(events);
      events.drainContactForceEvents((event) => {
        const handles = [event.collider1(), event.collider2()];
        if (!sphereCollider || !handles.includes(sphereCollider.handle)) return;
        if (handles.includes(movingCollider.handle)) upperForce += event.totalForceMagnitude();
        if (handles.includes(fixedCollider.handle)) lowerForce += event.totalForceMagnitude();
      });
    }
    // Distances are measured from the fixed cuboid face toward the moving cuboid, along -x.
    const bottom = -movingBody.translation().x - half;
    const sphereY = sphereBody ? -sphereBody.translation().x : null;
    const upperOverlap = sphereY === null ? 0 : Math.max(0, SPHERE_RADIUS - (bottom - sphereY));
    const lowerOverlap = sphereY === null ? 0 : Math.max(0, SPHERE_RADIUS - (sphereY - 0));
    if (step === 0) initialOverlap = Math.max(upperOverlap, lowerOverlap);
    maxOverlapUpper = Math.max(maxOverlapUpper, upperOverlap);
    maxOverlapLower = Math.max(maxOverlapLower, lowerOverlap);
    peakUpperForce = Math.max(peakUpperForce, upperForce);
    peakLowerForce = Math.max(peakLowerForce, lowerForce);
    samples.push({ t: step * TIMESTEP, bottom, velocity: -movingBody.linvel().x, sphereY, upperOverlap, lowerOverlap, upperForce, lowerForce });
  }
  const runtimeMs = performance.now() - started;
  const end = samples[samples.length - 1];
  const hold = samples.filter((s) => s.t >= DURATION_S - HOLD_S);
  const holdDisplacement = Math.max(...hold.map((s) => Math.abs(s.bottom - end.bottom)));
  const stopped = holdDisplacement <= 1e-6 && Math.abs(end.velocity) < 1e-4;
  const holdUpperForce = mean(hold.map((s) => s.upperForce));
  const holdLowerForce = mean(hold.map((s) => s.lowerForce));
  const holdOverlap = Math.max(...hold.map((s) => Math.max(s.upperOverlap, s.lowerOverlap)));
  const maxOverlap = Math.max(maxOverlapUpper, maxOverlapLower);

  let outcome: string;
  if (!options.includeSphere) outcome = end.bottom < -1 * MM ? "moving cuboid traveled freely past the fixed surface" : "moving cuboid did not travel freely";
  else if (stopped && holdLowerForce > 0.5 * options.forceN && maxOverlap <= 10e-6) outcome = "sustained compression with transmitted load";
  else if (maxOverlap > 10e-6) outcome = "failed: overlap exceeded 10 µm";
  else if (!stopped) outcome = "failed: moving cuboid did not remain stopped";
  else outcome = "failed: load was not transmitted to the fixed cuboid";

  const result = {
    diagnostic: "direct compression",
    frequencyHz: options.frequencyHz,
    actuatorForceLimitN: options.forceN,
    includeSphere: options.includeSphere,
    sphereMassKg: options.includeSphere ? mass : null,
    sphereMassFactor: options.massFactor,
    movingCuboidMassKg: 0.001,
    outcome,
    initialOverlapUm: initialOverlap * 1e6,
    movingCuboidBottomStartMm: -movingStartBottom / MM,
    movingCuboidBottomFinalMm: end.bottom / MM,
    movingCuboidFinalVelocityMmS: end.velocity / MM,
    movingCuboidDisplacementDuringFinalHalfSecondUm: holdDisplacement * 1e6,
    stoppedForFinalHalfSecond: stopped,
    sphereCenterFinalMm: end.sphereY === null ? null : end.sphereY / MM,
    gapBetweenCuboidsFinalMm: end.bottom / MM,
    maximumOverlapWithMovingCuboidUm: maxOverlapUpper * 1e6,
    maximumOverlapWithFixedCuboidUm: maxOverlapLower * 1e6,
    maximumOverlapDuringFinalHalfSecondUm: holdOverlap * 1e6,
    peakForceMovingCuboidToSphereN: peakUpperForce,
    peakForceSphereToFixedCuboidN: peakLowerForce,
    meanForceMovingCuboidToSphereDuringFinalHalfSecondN: holdUpperForce,
    meanForceSphereToFixedCuboidDuringFinalHalfSecondN: holdLowerForce,
    runtimeMs,
    samples: samples.filter((_, i) => i % 80 === 0).map((s) => ({
      timeS: +s.t.toFixed(4),
      movingCuboidBottomMm: +(s.bottom / MM).toFixed(5),
      sphereCenterMm: s.sphereY === null ? null : +(s.sphereY / MM).toFixed(5),
      overlapUm: +(Math.max(s.upperOverlap, s.lowerOverlap) * 1e6).toFixed(3),
      forceMovingCuboidToSphereN: +s.upperForce.toFixed(6),
      forceSphereToFixedCuboidN: +s.lowerForce.toFixed(6),
    })),
  };
  world.free();
  events.free();
  return result;
}

/** Force verification: piston driven along x into an immovable blocker. */
function blockerTest(options: { frequencyHz: number; forceN: number; forceBasedMotor?: boolean }) {
  const p = defaultParams;
  const c = coefficients();
  const world = makeWorld(options.frequencyHz);
  const events = new RAPIER.EventQueue(true);
  const BLOCKER = 0x0001, PISTON = 0x0004;
  const pistonHalfX = 0.1 * MM;
  const pistonStartX = -1.2 * MM;
  const blockerFaceX = 0;
  const blockerHalfX = 1 * MM;

  const blockerBody = world.createRigidBody(RAPIER.RigidBodyDesc.fixed());
  const blocker = world.createCollider(
    material(
      RAPIER.ColliderDesc.cuboid(blockerHalfX, 1 * MM, 1 * MM).setTranslation(blockerFaceX + blockerHalfX, 0, 0),
      c.surfaceFriction,
      c.surfaceRestitution,
    ).setCollisionGroups(groups(BLOCKER, PISTON)),
    blockerBody,
  );

  const pistonBody = world.createRigidBody(
    RAPIER.RigidBodyDesc.dynamic()
      .setTranslation(pistonStartX, 0, 0)
      .enabledTranslations(true, false, false)
      .enabledRotations(false, false, false)
      .setGravityScale(0)
      .setCcdEnabled(p.ccd)
      .setCanSleep(false),
  );
  const piston = world.createCollider(
    material(RAPIER.ColliderDesc.cuboid(pistonHalfX, 0.3 * MM, 0.3 * MM).setMass(0.001), c.surfaceFriction, c.surfaceRestitution)
      .setCollisionGroups(groups(PISTON, BLOCKER)),
    pistonBody,
  );
  const anchor = world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(pistonStartX, 0, 0));
  const joint = world.createImpulseJoint(
    RAPIER.JointData.prismatic({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }),
    anchor,
    pistonBody,
    true,
  ) as RAPIER.UnitImpulseJoint;
  joint.setContactsEnabled(false);
  if (options.forceBasedMotor) joint.configureMotorModel(RAPIER.MotorModel.ForceBased);
  joint.configureMotorVelocity(TARGET_SPEED_M_S, gainForMotor);
  joint.setMotorMaxForce(options.forceN);

  const steps = Math.round(DURATION_S / TIMESTEP);
  const started = performance.now();
  let maxOverlap = 0;
  let peakForce = 0;
  const samples: { t: number; front: number; velocity: number; overlap: number; force: number }[] = [];
  for (let step = 0; step <= steps; step++) {
    let force = 0;
    if (step > 0) {
      world.step(events);
      events.drainContactForceEvents((event) => {
        const handles = [event.collider1(), event.collider2()];
        if (handles.includes(piston.handle) && handles.includes(blocker.handle)) force += event.totalForceMagnitude();
      });
    }
    const front = pistonBody.translation().x + pistonHalfX;
    const overlap = Math.max(0, front - blockerFaceX);
    maxOverlap = Math.max(maxOverlap, overlap);
    peakForce = Math.max(peakForce, force);
    samples.push({ t: step * TIMESTEP, front, velocity: pistonBody.linvel().x, overlap, force });
  }
  const runtimeMs = performance.now() - started;
  const end = samples[samples.length - 1];
  const hold = samples.filter((s) => s.t >= DURATION_S - HOLD_S);
  const holdDisplacement = Math.max(...hold.map((s) => Math.abs(s.front - end.front)));
  const stopped = holdDisplacement <= 1e-6 && Math.abs(end.velocity) < 1e-4;
  const holdForce = mean(hold.map((s) => s.force));
  const forceRatio = holdForce / options.forceN;
  let outcome: string;
  if (end.front > blockerFaceX + 2 * blockerHalfX) outcome = "failed: piston passed through the blocker";
  else if (!stopped) outcome = "failed: piston did not remain stopped";
  else if (Math.abs(forceRatio - 1) <= 0.05 && maxOverlap <= 10e-6) outcome = "piston stalled at the intended force limit";
  else if (Math.abs(forceRatio - 1) <= 0.05) outcome = "piston stalled at the intended force limit, with overlap above 10 µm";
  else outcome = "piston stopped, but contact force differs from the force limit";

  const result = {
    diagnostic: "force verification with immovable blocker",
    motorModel: options.forceBasedMotor ? "force-based" : "default acceleration-based",
    frequencyHz: options.frequencyHz,
    actuatorForceLimitN: options.forceN,
    outcome,
    pistonFrontStartMm: (pistonStartX + pistonHalfX) / MM,
    pistonFrontFinalMm: end.front / MM,
    blockerFaceMm: blockerFaceX / MM,
    pistonFinalVelocityMmS: end.velocity / MM,
    pistonDisplacementDuringFinalHalfSecondUm: holdDisplacement * 1e6,
    stoppedForFinalHalfSecond: stopped,
    maximumOverlapUm: maxOverlap * 1e6,
    peakContactForceN: peakForce,
    meanContactForceDuringFinalHalfSecondN: holdForce,
    contactForceAsFractionOfLimit: forceRatio,
    runtimeMs,
    samples: samples.filter((_, i) => i % 80 === 0).map((s) => ({
      timeS: +s.t.toFixed(4),
      pistonFrontMm: +(s.front / MM).toFixed(5),
      overlapUm: +(s.overlap * 1e6).toFixed(3),
      contactForceN: +s.force.toFixed(6),
    })),
  };
  world.free();
  events.free();
  return result;
}

await initRapier();

// Mass sensitivity reuses the converging-channel benchmark.
const { runCase: runChannelCase } = await import("./jamming");
const massSensitivity = [];
for (const frequencyHz of [120, 8000]) {
  for (const massFactor of [1, 100, 10000]) {
    massSensitivity.push(
      await runChannelCase({
        name: `Converging channel, sphere mass ×${massFactor}, ${frequencyHz} Hz, controller load`,
        includeSphere: true,
        forceN: CONTROLLER_FORCE_N,
        frequencyHz,
        massFactor,
      }),
    );
  }
}

const compression = [];
for (const frequencyHz of [120, 8000]) {
  compression.push(directCompression({ frequencyHz, forceN: CONTROLLER_FORCE_N, massFactor: 1, includeSphere: false }));
  for (const massFactor of [1, 100, 10000]) {
    compression.push(directCompression({ frequencyHz, forceN: CONTROLLER_FORCE_N, massFactor, includeSphere: true }));
  }
  compression.push(directCompression({ frequencyHz, forceN: LIMIT_FORCE_N, massFactor: 1, includeSphere: true }));
}

const blocker = [];
for (const frequencyHz of [120, 8000]) {
  for (const forceN of [CONTROLLER_FORCE_N, LIMIT_FORCE_N]) {
    blocker.push(blockerTest({ frequencyHz, forceN }));
    blocker.push(blockerTest({ frequencyHz, forceN, forceBasedMotor: true }));
  }
}

const report = {
  generated: new Date().toISOString(),
  description: "Diagnostics before stage 3: sphere mass sensitivity in the converging channel, direct compression between two cuboids, and force verification against an immovable blocker.",
  settings: {
    timestepS: TIMESTEP,
    solverIterations: defaultParams.solverIterations,
    internalPgsIterations: defaultParams.internalPgsIterations,
    allowedLinearErrorUm: defaultParams.normalizedAllowedLinearError * defaultParams.lengthUnitM * 1e6,
    baseSphereMassKg: sphereMass(),
    pistonOrMovingCuboidMassKg: 0.001,
    controllerForceN: CONTROLLER_FORCE_N,
    motorLimitForceN: LIMIT_FORCE_N,
    targetSpeedMmS: TARGET_SPEED_M_S / MM,
  },
  massSensitivity,
  directCompression: compression,
  forceVerification: blocker,
};
const outDir = path.resolve("results/jamming");
fs.mkdirSync(outDir, { recursive: true });
fs.writeFileSync(path.join(outDir, "diagnostics-before-stage-3.json"), JSON.stringify(report, null, 2));

console.log(`base sphere mass ${sphereMass().toExponential(4)} kg; piston mass 0.001 kg; ratio ${(0.001 / sphereMass()).toExponential(3)}`);
console.log("\nMass sensitivity, converging channel");
for (const r of massSensitivity) {
  console.log(`${r.name} | ${r.outcome} | mass ${r.sphereMassKg?.toExponential(3)} kg | piston final ${r.pistonFinalMm.toFixed(3)} mm | overlap over floor ${r.maximumOverlapWhileOverFloorUm.toFixed(3)} µm | piston-sphere overlap ${r.maximumPistonSphereOverlapUm.toFixed(3)} µm | through min gap ${r.spherePassedThroughMinimumGapSection} | peak piston-sphere force ${r.peakPistonSphereForceN.toExponential(3)} N | ${r.runtimeMs.toFixed(0)} ms`);
}
console.log("\nDirect compression");
for (const r of compression) {
  console.log(`${r.frequencyHz} Hz | limit ${r.actuatorForceLimitN.toFixed(3)} N | sphere ${r.includeSphere ? `mass ×${r.sphereMassFactor}` : "none"} | ${r.outcome} | bottom ${r.movingCuboidBottomStartMm.toFixed(3)} -> ${r.movingCuboidBottomFinalMm.toFixed(4)} mm | stopped ${r.stoppedForFinalHalfSecond} | overlap upper ${r.maximumOverlapWithMovingCuboidUm.toFixed(3)} µm, lower ${r.maximumOverlapWithFixedCuboidUm.toFixed(3)} µm | force upper ${r.meanForceMovingCuboidToSphereDuringFinalHalfSecondN.toFixed(5)} N, lower ${r.meanForceSphereToFixedCuboidDuringFinalHalfSecondN.toFixed(5)} N | peak lower ${r.peakForceSphereToFixedCuboidN.toFixed(5)} N | ${r.runtimeMs.toFixed(0)} ms`);
}
console.log("\nForce verification");
for (const r of blocker) {
  console.log(`${r.frequencyHz} Hz | ${r.motorModel} | limit ${r.actuatorForceLimitN.toFixed(3)} N | ${r.outcome} | front ${r.pistonFrontFinalMm.toFixed(5)} mm | stopped ${r.stoppedForFinalHalfSecond} | overlap ${r.maximumOverlapUm.toFixed(3)} µm | mean force ${r.meanContactForceDuringFinalHalfSecondN.toFixed(5)} N = ${(100 * r.contactForceAsFractionOfLimit).toFixed(1)}% of limit | ${r.runtimeMs.toFixed(0)} ms`);
}
