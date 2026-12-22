/**
 * Experimental loaded hybrid integration for the Failure Mode geometry.
 *
 * Restores the checkpoint saved immediately before particle 384's first interference,
 * audits all particles, continues settling to 0.5 s with penetration prevention, and
 * commands 45 degrees of drum rotation with active obstruction handling.
 * Results are appended as the run proceeds. The run stops at a 10-minute wall-clock limit.
 */
import fs from "node:fs";
import path from "node:path";
import RAPIER from "@dimforge/rapier3d-compat";
import { DispenserSimulation, initRapier } from "../core/simulation";
import { mergeParams } from "../core/params";
import { parseStl } from "../core/stl";
import type { MeshData } from "../core/types";

const wallStart = performance.now();
const WALL_LIMIT_MS = 10 * 60 * 1000;
const elapsedMs = () => performance.now() - wallStart;
const limitReached = () => elapsedMs() >= WALL_LIMIT_MS;

const MM = 0.001;
const load = (file: string): MeshData => {
  const bytes = fs.readFileSync(file);
  return parseStl(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer, path.basename(file), "mm");
};
const pair = JSON.parse(fs.readFileSync(path.resolve("../3d/Failure Mode/pair.json"), "utf8"));
const params = mergeParams({
  ...pair.settings,
  pelletCount: 200,
  debrisCount: 300,
  indexes: 1,
  indexAngleDeg: 45,
  recordReplay: false,
  pelletCollider: "spheres-8",
  contactNaturalFrequency: 8000,
  hybridJamming: true,
});
const drumMesh = load("../3d/Failure Mode/Drum.stl");
const hopperMesh = load("../3d/Failure Mode/Hopper.stl");
const checkpointPath = "results/jamming/hybrid/settled/particle-384-before-interference";
const checkpoint = JSON.parse(fs.readFileSync(`${checkpointPath}.json`, "utf8"));
const output = "results/jamming/hybrid/loaded-hybrid-integration.jsonl";
const summaryPath = "results/jamming/hybrid/loaded-hybrid-integration.json";
fs.writeFileSync(output, "");

function append(record: Record<string, unknown>) {
  fs.appendFileSync(output, `${JSON.stringify({ wallTimeS: elapsedMs() / 1000, ...record })}\n`);
}

await initRapier();
const sim = new DispenserSimulation({ rotor: drumMesh, hopper: hopperMesh, rotorId: "drum", hopperId: "hopper" }, params);
const rotorHandle = sim.rotorBody.handle;
const rotorColliderHandles = sim.rotorColliders.map((collider) => collider.handle);
const hopperColliderHandles = sim.hopperColliders.map((collider) => collider.handle);
const handles = sim.particles.map((particle) => ({
  body: particle.body.handle,
  collider: particle.collider.handle,
  colliders: particle.colliders.map((collider) => collider.handle),
}));
const bytes = fs.readFileSync(`${checkpointPath}.rapier`);
sim.world.free();
sim.world = RAPIER.World.restoreSnapshot(new Uint8Array(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength)));
sim.rotorBody = sim.world.getRigidBody(rotorHandle);
sim.rotorColliders = rotorColliderHandles.map((handle) => sim.world.getCollider(handle));
sim.hopperColliders = hopperColliderHandles.map((handle) => sim.world.getCollider(handle));
for (const collider of sim.hopperColliders) collider.parent()?.setBodyType(RAPIER.RigidBodyType.KinematicPositionBased, true);
sim.particles.forEach((particle, i) => {
  particle.body = sim.world.getRigidBody(handles[i].body);
  particle.collider = sim.world.getCollider(handles[i].collider);
  particle.colliders = handles[i].colliders.map((handle) => sim.world.getCollider(handle));
  particle.disabled = !particle.body.isEnabled();
});
sim.timeS = checkpoint.checkpoint.checkpointTimeS;
sim.phase = "settling";
const collisionCheck = sim.verifyHybridCollisionGroups();

const descriptions = sim.particleDescriptions();
const pelletSphereCounts = [...new Set(descriptions.filter((d) => d.kind === "pellet").map((d) => d.spheres.length / 4))];
const frequency = (() => {
  const snapshot = sim.world.takeSnapshot();
  return new DataView(snapshot.buffer, snapshot.byteOffset, snapshot.byteLength).getFloat32(20, true);
})();
const restored384 = sim.particles.find((particle) => particle.info.id === 384)!;
const t384 = restored384.body.translation();
const expected384 = checkpoint.checkpoint.checkpointState.positionMm;
const restoredDifferenceUm = Math.hypot(t384.x - expected384[0] * MM, t384.y - expected384[1] * MM, t384.z - expected384[2] * MM) * 1e6;

function audit(label: string) {
  const hybrid = sim.hybrid!;
  const rows = hybrid.audit(sim.hybridParticles(), sim.actualAngle);
  const above = rows.filter((row) => row.penetrationUm > 10);
  const contacts = rows.filter((row) => row.contact === "ordinary surface contact");
  const entrapment = rows.filter((row) => row.contact === "potential mechanical entrapment");
  const maximum = rows.reduce((max, row) => row.penetrationUm > max.penetrationUm ? row : max, rows[0]);
  const classifications: Record<string, number> = {};
  for (const row of rows) classifications[row.classification] = (classifications[row.classification] ?? 0) + 1;
  return {
    label,
    simulationTimeS: sim.timeS,
    drumAngleDeg: (sim.actualAngle * 180) / Math.PI,
    enabledParticles: rows.length,
    disabledParticles: sim.particles.filter((particle) => particle.disabled || !particle.body.isEnabled()).map((particle) => particle.info.id),
    particlesAbove10Um: above.map((row) => ({ id: row.id, kind: row.kind, penetrationUm: row.penetrationUm, drumPenetrationUm: row.drumPenetrationUm, hopperPenetrationUm: row.hopperPenetrationUm, positionMm: row.positionMm })),
    particlesAbove50Um: above.filter((row) => row.penetrationUm > 50).length,
    particlesAbove100Um: above.filter((row) => row.penetrationUm > 100).length,
    maximumPenetrationUm: maximum?.penetrationUm ?? 0,
    maximumPenetrationParticle: maximum ? { id: maximum.id, kind: maximum.kind, positionMm: maximum.positionMm } : null,
    ordinarySurfaceContactCount: contacts.length,
    ordinarySurfaceContacts: contacts.filter((row) => row.penetrationUm > 0 || row.drumPenetrationUm > 0 || row.hopperPenetrationUm > 0).slice(0, 40).map((row) => ({ id: row.id, kind: row.kind, penetrationUm: row.penetrationUm, classification: row.classification, positionMm: row.positionMm })),
    potentialMechanicalEntrapment: entrapment.map((row) => ({ id: row.id, kind: row.kind, penetrationUm: row.penetrationUm, classification: row.classification, escape: row.escape, positionMm: row.positionMm })),
    classificationCounts: classifications,
  };
}

const restoration = {
  type: "restoration",
  checkpointStep: checkpoint.checkpoint.checkpointStep,
  checkpointTimeS: checkpoint.checkpoint.checkpointTimeS,
  particle384RestoredDifferenceUm: restoredDifferenceUm,
  pelletSphereCounts,
  contactNaturalFrequencyHz: frequency,
  hopperKinematic: sim.hopperColliders.every((collider) => collider.parent()?.isKinematic()),
  hybridJamming: params.hybridJamming === true,
  collisionCheck,
  particles: sim.particles.length,
};
append(restoration);
console.log(JSON.stringify(restoration));
if (restoredDifferenceUm > 0.01 || frequency !== 8000 || !restoration.hopperKinematic || pelletSphereCounts.some((count) => count !== 8)) {
  throw new Error("Restored checkpoint does not match the requested loaded configuration");
}

const checkpointAudit = audit("checkpoint immediately before particle 384 interference");
append({ type: "audit", ...checkpointAudit });
console.log(JSON.stringify({ checkpointAudit: { ...checkpointAudit, ordinarySurfaceContacts: checkpointAudit.ordinarySurfaceContacts.length } }));

let stoppedByLimit = false;
let lastProgress = performance.now();
const settlingStart = sim.timeS;
const settlingTarget = 0.5;
let settlingAnalyzerStart = sim.hybrid!.analyzerTimeMs;
let settlingRapierStart = sim.rapierStepTimeMs;

function progress(phase: string) {
  if (performance.now() - lastProgress < 15000) return;
  lastProgress = performance.now();
  const snapshot = sim.snapshot();
  append({
    type: "progress",
    phase,
    simulationTimeS: sim.timeS,
    commandedAngleDeg: snapshot.commandedAngleDeg,
    actualAngleDeg: snapshot.actualAngleDeg,
    maximumPenetrationUm: sim.hybrid!.maximumPenetrationM * 1e6,
    obstruction: sim.hybrid!.obstructionActive,
    particleCorrections: sim.hybrid!.particleCorrections,
    drumConstraints: sim.hybrid!.drumConstraints,
    analyzerTimeS: sim.hybrid!.analyzerTimeMs / 1000,
    rapierTimeS: sim.rapierStepTimeMs / 1000,
  });
  console.log(phase, "t", sim.timeS.toFixed(4), "angle", snapshot.actualAngleDeg.toFixed(3), "cmd", snapshot.commandedAngleDeg.toFixed(3), "wall", (elapsedMs() / 1000).toFixed(1), "pen", (sim.hybrid!.maximumPenetrationM * 1e6).toFixed(3));
}

while (sim.timeS + 1e-12 < settlingTarget) {
  if (limitReached()) {
    stoppedByLimit = true;
    break;
  }
  sim.step();
  for (const event of sim.hybridStep?.events ?? []) append({ type: "event", phase: "settling", ...event });
  progress("settling");
}

const settling = {
  type: "settling",
  completed: !stoppedByLimit && sim.timeS + 1e-9 >= settlingTarget,
  startTimeS: settlingStart,
  endTimeS: sim.timeS,
  analyzerTimeS: (sim.hybrid!.analyzerTimeMs - settlingAnalyzerStart) / 1000,
  rapierTimeS: (sim.rapierStepTimeMs - settlingRapierStart) / 1000,
  particleCorrections: sim.hybrid!.particleCorrections,
  maximumPenetrationUm: sim.hybrid!.maximumPenetrationM * 1e6,
};
append(settling);
const settledAudit = audit("after settling with penetration prevention");
append({ type: "audit", ...settledAudit });
if (settling.completed) {
  fs.writeFileSync("results/jamming/hybrid/settled/loaded-hybrid-settled.rapier", sim.world.takeSnapshot());
  fs.writeFileSync("results/jamming/hybrid/settled/loaded-hybrid-settled.json", JSON.stringify({ timeS: sim.timeS, drumAngleDeg: (sim.actualAngle * 180) / Math.PI, audit: settledAudit }, null, 2));
}
console.log(JSON.stringify({ settling, settledAudit: { maximumPenetrationUm: settledAudit.maximumPenetrationUm, above10: settledAudit.particlesAbove10Um, disabled: settledAudit.disabledParticles, entrapment: settledAudit.potentialMechanicalEntrapment } }));

const rotationSamples: Record<string, unknown>[] = [];
let rotationCompleted = false;
const rotationAnalyzerStart = sim.hybrid!.analyzerTimeMs;
const rotationRapierStart = sim.rapierStepTimeMs;
const crossingsBefore = sim.crossings.length;
const correctionsBefore = sim.hybrid!.particleCorrections;
let rotationMaximumPenetration = 0;
let rotationStartTime = sim.timeS;
let nextSample = 0;

if (!stoppedByLimit && settling.completed) {
  sim.startRotation(1, 45);
  const commandDuration = (45 * Math.PI / 180) / sim.commandedSpeed;
  const rotationEnd = sim.timeS + commandDuration + 0.1;
  rotationStartTime = sim.timeS;
  while (sim.timeS + 1e-12 < rotationEnd) {
    if (limitReached()) {
      stoppedByLimit = true;
      break;
    }
    sim.step();
    rotationMaximumPenetration = Math.max(rotationMaximumPenetration, sim.hybridStep?.maximumPenetrationUm ?? 0);
    for (const event of sim.hybridStep?.events ?? []) {
      append({ type: "event", phase: "rotation", ...event });
      console.log(JSON.stringify(event));
    }
    const rotationTime = sim.timeS - rotationStartTime;
    if (rotationTime + 1e-12 >= nextSample) {
      const snapshot = sim.snapshot();
      const sample = {
        rotationTimeS: rotationTime,
        simulationTimeS: sim.timeS,
        commandedAngleDeg: snapshot.commandedAngleDeg,
        actualAngleDeg: snapshot.actualAngleDeg,
        angularVelocityDegS: snapshot.angularVelocityRadS * 180 / Math.PI,
        motorTorqueMicroNm: snapshot.motorTorqueNm * 1e6,
        obstruction: sim.hybrid!.obstructionActive,
        constrainedParticleIds: sim.hybridStep?.constrainedParticleIds ?? [],
        maximumPenetrationUm: sim.hybridStep?.maximumPenetrationUm ?? 0,
        trappedParticleIds: [...sim.hybrid!.trapped.keys()],
        motorLagStallEvents: sim.stallEvents.length,
      };
      rotationSamples.push(sample);
      append({ type: "rotation sample", ...sample });
      nextSample += 0.025;
    }
    progress("rotation");
  }
  rotationCompleted = !stoppedByLimit && sim.timeS + 1e-9 >= rotationEnd;
}

const finalAudit = audit(rotationCompleted ? "end of loaded rotation" : "state when the run stopped");
append({ type: "audit", ...finalAudit });
const debrisExits = sim.crossings.slice(crossingsBefore).filter((crossing) => crossing.kind === "debris");
const rewardDebris = debrisExits.filter((crossing) => crossing.outlet === "reward_outlet");
const snapshot = sim.snapshot();
if (sim.hybrid!.obstructionActive) {
  sim.hybrid!.obstructionDurationS += sim.timeS - (sim.hybrid!.events.at(-1)?.timeS ?? sim.timeS);
}

const summary = {
  configuration: {
    geometry: "Failure Mode",
    pelletCollider: params.pelletCollider,
    hopper: "stationary kinematic",
    contactNaturalFrequencyHz: frequency,
    hybridJamming: true,
    rapierOnlyAvailable: "hybridJamming defaults to disabled",
    collisionCheck,
  },
  restoration,
  checkpointAudit,
  settling,
  settledAudit,
  rotation: {
    completed: rotationCompleted,
    commandedRotationDeg: 45,
    startSimulationTimeS: rotationStartTime,
    endSimulationTimeS: sim.timeS,
    commandedAngleDeg: snapshot.commandedAngleDeg,
    actualAngleDeg: snapshot.actualAngleDeg,
    maximumPenetrationUm: rotationMaximumPenetration,
    analyzerTimeS: (sim.hybrid!.analyzerTimeMs - rotationAnalyzerStart) / 1000,
    rapierTimeS: (sim.rapierStepTimeMs - rotationRapierStart) / 1000,
    particleCorrections: sim.hybrid!.particleCorrections - correctionsBefore,
    drumConstraints: sim.hybrid!.drumConstraints,
    obstructionDurationS: sim.hybrid!.obstructionDurationS,
    obstructionActiveAtEnd: sim.hybrid!.obstructionActive,
    events: sim.hybrid!.events,
    trappedParticles: [...sim.hybrid!.trapped.values()],
    unresolvedParticleIds: [...sim.hybrid!.unresolvedIds],
    motorLagStallEvents: sim.stallEvents,
    debrisCrossings: debrisExits,
    debrisThroughRewardOutlet: rewardDebris,
    samples: rotationSamples,
  },
  finalAudit,
  computation: {
    analyzerTimeS: sim.hybrid!.analyzerTimeMs / 1000,
    rapierTimeS: sim.rapierStepTimeMs / 1000,
    wallTimeS: elapsedMs() / 1000,
    wallLimitS: WALL_LIMIT_MS / 1000,
  },
  stoppedByLimit,
  escapeAnalyses: sim.hybrid!.escapeAnalyses,
};
fs.writeFileSync(summaryPath, JSON.stringify(summary, null, 2));
append({ type: "summary", stoppedByLimit, rotationCompleted, settlingCompleted: settling.completed, wallTimeS: elapsedMs() / 1000 });
fs.writeFileSync("results/jamming/hybrid/settled/loaded-hybrid-end.rapier", sim.world.takeSnapshot());
console.log(JSON.stringify({
  stoppedByLimit,
  rotationCompleted,
  settlingCompleted: settling.completed,
  commandedAngleDeg: snapshot.commandedAngleDeg,
  actualAngleDeg: snapshot.actualAngleDeg,
  rotationMaximumPenetrationUm: rotationMaximumPenetration,
  finalMaximumPenetrationUm: finalAudit.maximumPenetrationUm,
  finalAbove10: finalAudit.particlesAbove10Um,
  trapped: summary.rotation.trappedParticles,
  events: sim.hybrid!.events,
  obstructionDurationS: sim.hybrid!.obstructionDurationS,
  unresolved: summary.rotation.unresolvedParticleIds,
  rewardDebris: rewardDebris.length,
  debrisCrossings: debrisExits.map((c) => ({ id: c.id, outlet: c.outlet, timeS: c.timeS })),
  disabled: finalAudit.disabledParticles,
  entrapment: finalAudit.potentialMechanicalEntrapment,
  analyzerTimeS: summary.computation.analyzerTimeS,
  rapierTimeS: summary.computation.rapierTimeS,
  wallTimeS: summary.computation.wallTimeS,
}, null, 1));
sim.free();
