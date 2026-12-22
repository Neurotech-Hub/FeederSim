/**
 * Static force-balance diagnostic without joints or joint motors.
 *
 * Repeat the direct force-balance tests at 800 kHz against a stationary kinematic surface.
 *
 * A: dynamic cuboid pressed against a kinematic cuboid.
 * B: dynamic 0.3 mm sphere pressed against a kinematic cuboid.
 * C: 0.3 mm sphere compressed between a dynamic cuboid and a kinematic cuboid.
 *
 * The load is applied with RigidBody.addForce(), ramped from zero to the target,
 * and then held. Gravity is disabled. Overlap is measured from body positions.
 */
import fs from "node:fs";
import path from "node:path";
import RAPIER from "@dimforge/rapier3d-compat";
import { defaultParams } from "../core/params";
import { initRapier } from "../core/simulation";

const MM = 0.001;
const SPHERE_RADIUS = 0.15 * MM;
const TIMESTEP = 0.000125;
const RAMP_S = 0.5;
const HOLD_S = 1.5;
const DURATION_S = RAMP_S + HOLD_S;
const EQUILIBRIUM_S = 0.5;
const LOADS_N = [0.001, 0.01, 0.1, 1.18];

function groups(membership: number, filter: number): number {
  return (((membership & 0xffff) << 16) | (filter & 0xffff)) >>> 0;
}

function sphereMass(): number {
  const p = defaultParams;
  const pelletVolume = Math.PI * ((p.pelletDiameterMm * MM) / 2) ** 2 * p.pelletHeightMm * MM;
  return (p.pelletMassKg / pelletVolume) * (4 / 3) * Math.PI * SPHERE_RADIUS ** 3;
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

type TestId = "A" | "B" | "C";

function run(test: TestId, loadN: number, frequencyHz: number) {
  const p = defaultParams;
  const world = new RAPIER.World({ x: 0, y: 0, z: 0 });
  world.lengthUnit = p.lengthUnitM;
  world.timestep = TIMESTEP;
  world.numSolverIterations = p.solverIterations;
  world.numInternalPgsIterations = p.internalPgsIterations;
  world.integrationParameters.normalizedAllowedLinearError = p.normalizedAllowedLinearError;
  world.integrationParameters.normalizedPredictionDistance = 0.002;
  world.integrationParameters.contact_natural_frequency = frequencyHz;
  world.maxCcdSubsteps = p.ccd ? 2 : 0;
  const events = new RAPIER.EventQueue(true);

  const surfaceFriction = Math.max(0, 2 * p.frictionPelletHousing - p.frictionPelletPellet);
  const surfaceRestitution = Math.max(0, 2 * p.restitutionPelletHopper - p.restitutionPelletPellet);
  const sphereFriction = p.frictionDebris;
  const sphereRestitution = Math.max(0, 2 * p.restitutionDebris - p.restitutionPelletPellet);

  const FIXED = 0x0001;
  const PARTICLE = 0x0002;
  const PUSHER = 0x0004;
  const half = 1 * MM;
  const gap = 0.02 * MM;

  // Fixed cuboid occupies x >= 0. Its contact face is x = 0. Load pushes toward +x.
  const fixedBody = world.createRigidBody(RAPIER.RigidBodyDesc.kinematicPositionBased());
  const blockerStart = fixedBody.translation();
  let blockerMotion = 0;
  const fixedCollider = world.createCollider(
    material(RAPIER.ColliderDesc.cuboid(half, half, half).setTranslation(half, 0, 0), surfaceFriction, surfaceRestitution)
      .setCollisionGroups(groups(FIXED, test === "C" ? PARTICLE : test === "A" ? PUSHER : PARTICLE)),
    fixedBody,
  );

  let sphereBody: RAPIER.RigidBody | null = null;
  let sphereCollider: RAPIER.Collider | null = null;
  let pusherBody: RAPIER.RigidBody | null = null;
  let pusherCollider: RAPIER.Collider | null = null;
  const pusherHalfX = test === "A" ? half : 0.5 * MM;

  if (test === "B" || test === "C") {
    sphereBody = world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(-(SPHERE_RADIUS + gap), 0, 0)
        .enabledTranslations(true, false, false)
        .enabledRotations(false, false, false)
        .setCcdEnabled(p.ccd)
        .setCanSleep(false),
    );
    sphereCollider = world.createCollider(
      material(RAPIER.ColliderDesc.ball(SPHERE_RADIUS).setMass(sphereMass()), sphereFriction, sphereRestitution)
        .setCollisionGroups(groups(PARTICLE, test === "C" ? FIXED | PUSHER : FIXED)),
      sphereBody,
    );
  }

  if (test === "A" || test === "C") {
    const face = test === "A" ? -gap : -(2 * SPHERE_RADIUS + 2 * gap);
    pusherBody = world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(face - pusherHalfX, 0, 0)
        .enabledTranslations(true, false, false)
        .enabledRotations(false, false, false)
        .setCcdEnabled(p.ccd)
        .setCanSleep(false),
    );
    pusherCollider = world.createCollider(
      material(RAPIER.ColliderDesc.cuboid(pusherHalfX, half, half).setMass(0.001), surfaceFriction, surfaceRestitution)
        .setCollisionGroups(groups(PUSHER, test === "A" ? FIXED : PARTICLE)),
      pusherBody,
    );
  }

  const driven = test === "B" ? sphereBody! : pusherBody!;
  const drivenStartX = driven.translation().x;

  const steps = Math.round(DURATION_S / TIMESTEP);
  const started = performance.now();
  const samples: {
    t: number;
    applied: number;
    drivenX: number;
    drivenVelocity: number;
    sphereX: number | null;
    overlapFixed: number;
    overlapPusher: number;
    forceFixed: number;
    forcePusher: number;
  }[] = [];
  let maxOverlap = 0;
  let unstable = false;

  for (let step = 0; step <= steps; step++) {
    const t = step * TIMESTEP;
    const applied = loadN * Math.min(1, t / RAMP_S);
    let forceFixed = 0;
    let forcePusher = 0;
    if (step > 0) {
      driven.resetForces(true);
      driven.addForce({ x: applied, y: 0, z: 0 }, true);
      fixedBody.setNextKinematicTranslation(blockerStart);
      world.step(events);
      const bp = fixedBody.translation();
      blockerMotion = Math.max(blockerMotion, Math.hypot(bp.x - blockerStart.x, bp.y - blockerStart.y, bp.z - blockerStart.z));
      events.drainContactForceEvents((event) => {
        const handles = [event.collider1(), event.collider2()];
        const force = event.totalForceMagnitude();
        if (handles.includes(fixedCollider.handle)) forceFixed += force;
        if (pusherCollider && sphereCollider && handles.includes(pusherCollider.handle) && handles.includes(sphereCollider.handle)) {
          forcePusher += force;
        }
      });
    }

    const drivenX = driven.translation().x;
    let overlapFixed = 0;
    let overlapPusher = 0;
    let sphereX: number | null = null;
    if (test === "A") {
      overlapFixed = Math.max(0, drivenX + pusherHalfX);
    } else {
      sphereX = sphereBody!.translation().x;
      overlapFixed = Math.max(0, SPHERE_RADIUS - (0 - sphereX));
      if (test === "C") {
        const pusherFace = drivenX + pusherHalfX;
        overlapPusher = Math.max(0, SPHERE_RADIUS - (sphereX - pusherFace));
      }
    }
    maxOverlap = Math.max(maxOverlap, overlapFixed, overlapPusher);
    if (![drivenX, sphereX ?? 0].every(Number.isFinite)) unstable = true;
    samples.push({
      t,
      applied,
      drivenX,
      drivenVelocity: driven.linvel().x,
      sphereX,
      overlapFixed,
      overlapPusher,
      forceFixed,
      forcePusher,
    });
    if (unstable) break;
  }
  const runtimeMs = performance.now() - started;

  const end = samples[samples.length - 1];
  const eq = samples.filter((s) => s.t >= DURATION_S - EQUILIBRIUM_S);
  const avg = (pick: (s: (typeof samples)[number]) => number) => eq.reduce((sum, s) => sum + pick(s), 0) / eq.length;
  const equilibriumOverlap = Math.max(avg((s) => s.overlapFixed), avg((s) => s.overlapPusher));
  const reactionFixed = avg((s) => s.forceFixed);
  const reactionPusher = avg((s) => s.forcePusher);
  const displacement = end.drivenX - drivenStartX;
  const eqMotion = Math.max(...eq.map((s) => Math.abs(s.drivenX - end.drivenX)));
  const atRest = eqMotion <= 1e-6 && Math.abs(end.drivenVelocity) < 1e-5;
  const passedThroughFixed = test === "A" ? end.drivenX + pusherHalfX > 2 * half : (end.sphereX ?? -1) - SPHERE_RADIUS > 2 * half;
  const forceMatches = Math.abs(reactionFixed - loadN) <= 0.05 * loadN;
  const overlapOk = equilibriumOverlap <= 10e-6 && maxOverlap <= 10e-6;

  let outcome: string;
  if (unstable) outcome = "numerical instability";
  else if (passedThroughFixed) outcome = "failed: body passed through the kinematic cuboid";
  else if (!atRest) outcome = "failed: no equilibrium reached";
  else if (!overlapOk) outcome = "failed: overlap exceeded 10 µm";
  else if (!forceMatches) outcome = "failed: reaction force differs from applied load";
  else outcome = "passed: equilibrium with overlap below 10 µm and reaction force matching the load";

  const result = {
    test,
    description:
      test === "A"
        ? "Dynamic cuboid pressed against fixed cuboid"
        : test === "B"
          ? "Dynamic 0.3 mm sphere pressed against fixed cuboid"
          : "0.3 mm sphere compressed between dynamic and fixed cuboids",
    frequencyHz,
    surfaceBodyType: fixedBody.isKinematic() ? "stationary kinematic, position-based" : "other",
    surfaceMaximumDisplacementUm: blockerMotion * 1e6,
    appliedLoadN: loadN,
    outcome,
    passed: outcome.startsWith("passed"),
    drivenBodyMassKg: driven.mass(),
    sphereMassKg: sphereBody ? sphereBody.mass() : null,
    equilibriumOverlapUm: equilibriumOverlap * 1e6,
    maximumOverlapUm: maxOverlap * 1e6,
    reactionForceAtFixedCuboidN: reactionFixed,
    reactionForceAsFractionOfLoad: reactionFixed / loadN,
    forceBetweenPusherAndSphereN: test === "C" ? reactionPusher : null,
    drivenBodyDisplacementMm: displacement / MM,
    drivenBodyMotionDuringFinalHalfSecondUm: eqMotion * 1e6,
    atRestDuringFinalHalfSecond: atRest,
    drivenBodyFinalPositionMm: end.drivenX / MM,
    sphereFinalPositionMm: end.sphereX === null ? null : end.sphereX / MM,
    passedThroughFixedCuboid: passedThroughFixed,
    runtimeMs,
    samples: samples.filter((_, i) => i % 80 === 0).map((s) => ({
      timeS: +s.t.toFixed(4),
      appliedForceN: +s.applied.toFixed(6),
      drivenXMm: +(s.drivenX / MM).toFixed(5),
      sphereXMm: s.sphereX === null ? null : +(s.sphereX / MM).toFixed(5),
      overlapFixedUm: +(s.overlapFixed * 1e6).toFixed(3),
      overlapPusherUm: +(s.overlapPusher * 1e6).toFixed(3),
      forceAtFixedCuboidN: +s.forceFixed.toFixed(6),
      forcePusherToSphereN: +s.forcePusher.toFixed(6),
    })),
  };
  world.free();
  events.free();
  return result;
}

await initRapier();

const results = [];
for (const frequencyHz of [800_000]) {
  for (const test of ["A", "B", "C"] as TestId[]) {
    for (const loadN of LOADS_N) results.push(run(test, loadN, frequencyHz));
  }
}

const report = {
  generated: new Date().toISOString(),
  description: "Static force balance at 800 kHz against a stationary kinematic surface, with external forces applied by RigidBody.addForce(), without joints or joint motors, and with gravity disabled.",
  settings: {
    timestepS: TIMESTEP,
    solverIterations: defaultParams.solverIterations,
    internalPgsIterations: defaultParams.internalPgsIterations,
    allowedLinearErrorUm: defaultParams.normalizedAllowedLinearError * defaultParams.lengthUnitM * 1e6,
    rampS: RAMP_S,
    holdS: HOLD_S,
    equilibriumWindowS: EQUILIBRIUM_S,
    gravity: 0,
    sphereMassKg: sphereMass(),
    dynamicCuboidMassKg: 0.001,
    initialGapMm: 0.02,
  },
  acceptance: "Equilibrium overlap at most 10 µm, and reaction force at the fixed cuboid within 5% of the applied load.",
  results,
};

const outDir = path.resolve("results/jamming");
fs.mkdirSync(outDir, { recursive: true });
fs.writeFileSync(path.join(outDir, "force-balance-kinematic-800khz.json"), JSON.stringify(report, null, 2));

for (const r of results) {
  console.log(
    `${r.frequencyHz} Hz | ${r.test} | load ${r.appliedLoadN} N | ${r.outcome} | eq overlap ${r.equilibriumOverlapUm.toFixed(3)} µm | max overlap ${r.maximumOverlapUm.toFixed(3)} µm | reaction ${r.reactionForceAtFixedCuboidN.toFixed(6)} N (${(100 * r.reactionForceAsFractionOfLoad).toFixed(1)}%) | displacement ${r.drivenBodyDisplacementMm.toFixed(5)} mm | rest ${r.atRestDuringFinalHalfSecond} | through ${r.passedThroughFixedCuboid}`,
  );
}
