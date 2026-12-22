/**
 * Repeat force-balance Test A with three kinds of blocker:
 * - fixed
 * - kinematic, position-based, held at its initial position
 * - dynamic, with every translation and rotation locked
 *
 * No joints or motors. The moving cuboid is loaded with RigidBody.addForce(),
 * ramped over 0.5 s and held for 1.5 s. Gravity is disabled.
 */
import fs from "node:fs";
import path from "node:path";
import RAPIER from "@dimforge/rapier3d-compat";
import { defaultParams } from "../core/params";
import { initRapier } from "../core/simulation";

const MM = 0.001;
const TIMESTEP = 0.000125;
const RAMP_S = 0.5;
const HOLD_S = 1.5;
const DURATION_S = RAMP_S + HOLD_S;
const EQUILIBRIUM_S = 0.5;
const LOADS_N = [0.001, 0.01, 0.1, 1.18];

type BlockerKind = "fixed" | "kinematic" | "constrained-dynamic" | "fixed-snapshot-static-8000";

function groups(membership: number, filter: number): number {
  return (((membership & 0xffff) << 16) | (filter & 0xffff)) >>> 0;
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

function softnessFromSnapshot(world: RAPIER.World) {
  const snap = world.takeSnapshot();
  const view = new DataView(snap.buffer, snap.byteOffset, snap.byteLength);
  return {
    contactNaturalFrequencyHz: view.getFloat32(20, true),
    contactDampingRatio: view.getFloat32(24, true),
    staticContactNaturalFrequencyHz: view.getFloat32(28, true),
    staticContactDampingRatio: view.getFloat32(32, true),
  };
}

function blockerDesc(kind: BlockerKind): RAPIER.RigidBodyDesc {
  if (kind === "fixed" || kind === "fixed-snapshot-static-8000") return RAPIER.RigidBodyDesc.fixed();
  if (kind === "kinematic") return RAPIER.RigidBodyDesc.kinematicPositionBased();
  return RAPIER.RigidBodyDesc.dynamic()
    .enabledTranslations(false, false, false)
    .enabledRotations(false, false, false)
    .setCanSleep(false);
}

function run(kind: BlockerKind, loadN: number, frequencyHz: number) {
  const p = defaultParams;
  let world = new RAPIER.World({ x: 0, y: 0, z: 0 });
  world.lengthUnit = p.lengthUnitM;
  world.timestep = TIMESTEP;
  world.numSolverIterations = p.solverIterations;
  world.numInternalPgsIterations = p.internalPgsIterations;
  world.integrationParameters.normalizedAllowedLinearError = p.normalizedAllowedLinearError;
  world.integrationParameters.normalizedPredictionDistance = 0.002;
  world.integrationParameters.contact_natural_frequency = frequencyHz;
  world.maxCcdSubsteps = p.ccd ? 2 : 0;
  if (kind === "fixed-snapshot-static-8000") {
    const snap = world.takeSnapshot();
    new DataView(snap.buffer, snap.byteOffset, snap.byteLength).setFloat32(28, 8000, true);
    world.free();
    world = RAPIER.World.restoreSnapshot(snap);
  }
  const softness = softnessFromSnapshot(world);
  const events = new RAPIER.EventQueue(true);

  const surfaceFriction = Math.max(0, 2 * p.frictionPelletHousing - p.frictionPelletPellet);
  const surfaceRestitution = Math.max(0, 2 * p.restitutionPelletHopper - p.restitutionPelletPellet);

  const BLOCKER = 0x0001;
  const PUSHER = 0x0004;
  const half = 1 * MM;
  const gap = 0.02 * MM;

  const blocker = world.createRigidBody(blockerDesc(kind));
  const blockerCollider = world.createCollider(
    material(RAPIER.ColliderDesc.cuboid(half, half, half).setTranslation(half, 0, 0).setMass(0.001), surfaceFriction, surfaceRestitution)
      .setCollisionGroups(groups(BLOCKER, PUSHER)),
    blocker,
  );
  const blockerStart = blocker.translation();

  const pusher = world.createRigidBody(
    RAPIER.RigidBodyDesc.dynamic()
      .setTranslation(-gap - half, 0, 0)
      .enabledTranslations(true, false, false)
      .enabledRotations(false, false, false)
      .setCcdEnabled(p.ccd)
      .setCanSleep(false),
  );
  const pusherCollider = world.createCollider(
    material(RAPIER.ColliderDesc.cuboid(half, half, half).setMass(0.001), surfaceFriction, surfaceRestitution)
      .setCollisionGroups(groups(PUSHER, BLOCKER)),
    pusher,
  );
  const pusherStartX = pusher.translation().x;

  const steps = Math.round(DURATION_S / TIMESTEP);
  const samples: {
    t: number;
    applied: number;
    pusherX: number;
    velocity: number;
    blockerX: number;
    overlap: number;
    force: number;
  }[] = [];
  let maxOverlap = 0;
  let maxBlockerMotion = 0;
  let unstable = false;

  for (let step = 0; step <= steps; step++) {
    const t = step * TIMESTEP;
    const applied = loadN * Math.min(1, t / RAMP_S);
    let force = 0;
    if (step > 0) {
      pusher.resetForces(true);
      pusher.addForce({ x: applied, y: 0, z: 0 }, true);
      if (kind === "kinematic") {
        blocker.setNextKinematicTranslation({ x: blockerStart.x, y: blockerStart.y, z: blockerStart.z });
      }
      world.step(events);
      events.drainContactForceEvents((event) => {
        const handles = [event.collider1(), event.collider2()];
        if (handles.includes(blockerCollider.handle) && handles.includes(pusherCollider.handle)) {
          force += event.totalForceMagnitude();
        }
      });
    }
    const pusherX = pusher.translation().x;
    const blockerPos = blocker.translation();
    const blockerFront = blockerPos.x;
    const overlap = Math.max(0, pusherX + half - blockerFront);
    maxOverlap = Math.max(maxOverlap, overlap);
    maxBlockerMotion = Math.max(
      maxBlockerMotion,
      Math.hypot(blockerPos.x - blockerStart.x, blockerPos.y - blockerStart.y, blockerPos.z - blockerStart.z),
    );
    if (![pusherX, blockerFront].every(Number.isFinite)) unstable = true;
    samples.push({
      t,
      applied,
      pusherX,
      velocity: pusher.linvel().x,
      blockerX: blockerFront,
      overlap,
      force,
    });
    if (unstable) break;
  }

  const end = samples[samples.length - 1];
  const eq = samples.filter((s) => s.t >= DURATION_S - EQUILIBRIUM_S);
  const avg = (pick: (s: (typeof samples)[number]) => number) => eq.reduce((sum, s) => sum + pick(s), 0) / eq.length;
  const equilibriumOverlap = avg((s) => s.overlap);
  const reaction = avg((s) => s.force);
  const eqMotion = Math.max(...eq.map((s) => Math.abs(s.pusherX - end.pusherX)));
  const atRest = eqMotion <= 1e-6 && Math.abs(end.velocity) < 1e-5;
  const passedThrough = end.pusherX + half - end.blockerX > 2 * half;
  const forceMatches = Math.abs(reaction - loadN) <= 0.05 * loadN;
  const overlapOk = equilibriumOverlap <= 10e-6 && maxOverlap <= 10e-6;

  let outcome: string;
  if (unstable) outcome = "numerical instability";
  else if (passedThrough) outcome = "failed: moving cuboid passed through the blocker";
  else if (!atRest) outcome = "failed: no equilibrium reached";
  else if (!overlapOk) outcome = "failed: overlap exceeded 10 µm";
  else if (!forceMatches) outcome = "failed: reaction force differs from applied load";
  else outcome = "passed: equilibrium with overlap below 10 µm and reaction force matching the load";

  const result = {
    blocker: kind,
    blockerBodyType: blocker.bodyType(),
    blockerIsFixed: blocker.isFixed(),
    blockerIsKinematic: blocker.isKinematic(),
    blockerIsDynamic: blocker.isDynamic(),
    frequencyHz,
    softnessFromSnapshot: softness,
    appliedLoadN: loadN,
    outcome,
    passed: outcome.startsWith("passed"),
    equilibriumOverlapUm: equilibriumOverlap * 1e6,
    maximumOverlapUm: maxOverlap * 1e6,
    reactionForceN: reaction,
    reactionForceAsFractionOfLoad: reaction / loadN,
    movingCuboidDisplacementMm: (end.pusherX - pusherStartX) / MM,
    movingCuboidMotionDuringFinalHalfSecondUm: eqMotion * 1e6,
    atRestDuringFinalHalfSecond: atRest,
    blockerMaximumDisplacementUm: maxBlockerMotion * 1e6,
    passedThroughBlocker: passedThrough,
    effectiveStiffnessNPerM: equilibriumOverlap > 0 && !passedThrough && atRest ? loadN / equilibriumOverlap : null,
  };
  world.free();
  events.free();
  return result;
}

await initRapier();

const results = [];
for (const frequencyHz of [defaultParams.contactNaturalFrequency, 8000]) {
  for (const kind of ["fixed", "kinematic", "constrained-dynamic", "fixed-snapshot-static-8000"] as BlockerKind[]) {
    for (const loadN of LOADS_N) results.push(run(kind, loadN, frequencyHz));
  }
}

const report = {
  generated: new Date().toISOString(),
  description:
    "Force-balance Test A repeated with a fixed blocker, a stationary kinematic position-based blocker, and a dynamic blocker with all translations and rotations locked. An additional fixed-blocker case sets the serialized static contact natural frequency to 8,000 Hz by editing and restoring a world snapshot. External force applied with RigidBody.addForce(); no joints or motors; gravity disabled.",
  settings: {
    timestepS: TIMESTEP,
    solverIterations: defaultParams.solverIterations,
    internalPgsIterations: defaultParams.internalPgsIterations,
    allowedLinearErrorUm: defaultParams.normalizedAllowedLinearError * defaultParams.lengthUnitM * 1e6,
    rampS: RAMP_S,
    holdS: HOLD_S,
    gravity: 0,
    movingCuboidMassKg: 0.001,
    initialGapMm: 0.02,
  },
  results,
};

const outDir = path.resolve("results/jamming");
fs.mkdirSync(outDir, { recursive: true });
fs.writeFileSync(path.join(outDir, "static-contact-blockers.json"), JSON.stringify(report, null, 2));

for (const r of results) {
  console.log(
    `${r.frequencyHz} Hz | ${r.blocker} | load ${r.appliedLoadN} N | ${r.outcome} | eq overlap ${r.equilibriumOverlapUm.toFixed(3)} µm | max ${r.maximumOverlapUm.toFixed(3)} µm | reaction ${r.reactionForceN.toFixed(6)} N | blocker motion ${r.blockerMaximumDisplacementUm.toFixed(6)} µm | k ${r.effectiveStiffnessNPerM === null ? "n/a" : r.effectiveStiffnessNPerM.toFixed(1)} N/m | softness ${r.softnessFromSnapshot.contactNaturalFrequencyHz}/${r.softnessFromSnapshot.staticContactNaturalFrequencyHz} Hz`,
  );
}
