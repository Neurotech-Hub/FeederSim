/**
 * Diagnostic-only observation of the hybrid jamming analyzer during a loaded
 * Failure Mode dispenser simulation with 300 debris fragments.
 * The analyzer reads particle and drum states. It does not alter the simulation
 * or the motor.
 */
import fs from "node:fs";
import path from "node:path";
import { DispenserSimulation, initRapier } from "../core/simulation";
import { mergeParams, benchmarkCases } from "../core/params";
import { parseStl } from "../core/stl";
import { settleSimulation } from "../core/runner";
import {
  analyzeJamming,
  findCandidates,
  particleClearance,
  surfaceFromMesh,
  type ParticleGeometry,
} from "../core/jamming";
import type { Quat, Vec3 } from "../core/types";

const MM = 0.001;
const load = (file: string) => {
  const bytes = fs.readFileSync(file);
  return parseStl(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer, path.basename(file), "mm");
};
const pair = JSON.parse(fs.readFileSync(path.resolve("../3d/Failure Mode/pair.json"), "utf8"));
const debrisCount = Number(process.argv.find((arg) => arg.startsWith("--debris="))?.split("=")[1] ?? 300);
const pelletCount = Number(process.argv.find((arg) => arg.startsWith("--pellets="))?.split("=")[1] ?? benchmarkCases.loaded.params.pelletCount);
const rotationLimitS = Number(process.argv.find((arg) => arg.startsWith("--rotation-s="))?.split("=")[1] ?? 2);
const sampleIntervalS = Number(process.argv.find((arg) => arg.startsWith("--sample-s="))?.split("=")[1] ?? 0.05);

const params = mergeParams({
  ...pair.settings,
  pelletCount,
  debrisCount,
  indexes: 1,
  indexAngleDeg: 180,
  recordReplay: false,
});
const geometry = {
  rotor: load(path.resolve("../3d/Failure Mode/Drum.stl")),
  hopper: load(path.resolve("../3d/Failure Mode/Hopper.stl")),
  rotorId: "Failure Mode/Drum.stl",
  hopperId: "Failure Mode/Hopper.stl",
};

await initRapier();
const wallStart = performance.now();
const sim = new DispenserSimulation(geometry, params);
console.log(`constructed ${sim.particles.length} particles after ${((performance.now() - wallStart) / 1000).toFixed(1)} s`);
await settleSimulation(sim);
console.log(`settled after ${((performance.now() - wallStart) / 1000).toFixed(1)} s`);
const descriptions = sim.particleDescriptions();
const pivot: Vec3 = [params.rotorPivotMm[0] * MM, params.rotorPivotMm[1] * MM, params.rotorPivotMm[2] * MM];
const drumMesh = geometry.rotor;
const drumAt = (angle: number) => surfaceFromMesh("drum", "drum", [drumMesh], params.frictionDebris, { kind: "rotation", axis: params.rotorAxis, pivot, angle }, 0.001);
const hopper = surfaceFromMesh("hopper", "hopper", [geometry.hopper], params.frictionDebris, { kind: "fixed" }, 0.001);
const options = {
  gravity: params.gravityDirection.map((v) => v * params.gravity) as Vec3,
  drumAxis: params.rotorAxis,
  drumPivot: pivot,
  rotationDirection: params.rotationDirection,
  availableTorqueNm: params.torqueLimitNm,
  proximityM: 0.0003,
  contactDistanceM: 20e-6,
  penetrationLimitM: 10e-6,
  particleFriction: params.frictionDebris,
  axialDirection: [0, 0, 1] as Vec3,
  // Diagnostic observation identifies potential obstructions without refining admissible rotation fractions.
  bisectionIterations: 0,
};

function particlesNow(): ParticleGeometry[] {
  const snapshot = sim.snapshot();
  const list: ParticleGeometry[] = [];
  sim.particles.forEach((particle, i) => {
    if (particle.disabled) return;
    const description = descriptions[i];
    list.push({
      id: description.id,
      kind: description.kind,
      position: [snapshot.particles[i * 7], snapshot.particles[i * 7 + 1], snapshot.particles[i * 7 + 2]],
      rotation: [snapshot.particles[i * 7 + 3], snapshot.particles[i * 7 + 4], snapshot.particles[i * 7 + 5], snapshot.particles[i * 7 + 6]] as Quat,
      spheres: Float32Array.from(description.spheres),
      massKg: description.massKg,
    });
  });
  return list;
}

const samples: Record<string, unknown>[] = [];
const events: Record<string, unknown>[] = [];
let analyzerMs = 0;
let analyses = 0;
const classificationCounts: Record<string, number> = {};

function observe(phase: string) {
  const snapshot = sim.snapshot();
  const angle = (snapshot.actualAngleDeg * Math.PI) / 180;
  const proposed = angle + params.rotationDirection * (Math.PI / 180);
  const particles = particlesNow();
  const current = [drumAt(angle), hopper];
  const next = [drumAt(proposed), hopper];
  const candidates = findCandidates(particles, current, options.proximityM);
  const t0 = performance.now();
  console.log(`analysis ${analyses + 1}: ${phase}, simulated ${snapshot.timeS.toFixed(3)} s, candidates ${candidates.length}`);
  const result = analyzeJamming(particles, current, next, options);
  console.log(`  analysis completed in ${(performance.now() - t0).toFixed(0)} ms: ${result.classification}`);
  analyzerMs += performance.now() - t0;
  analyses++;
  classificationCounts[result.classification] = (classificationCounts[result.classification] ?? 0) + 1;
  const details = result.particles.map((item) => {
    const particle = particles.find((p) => p.id === item.particleId)!;
    return {
      id: item.particleId,
      kind: item.kind,
      classification: item.classification,
      positionMm: particle.position.map((v) => v / MM),
      drumClearanceUm: particleClearance(particle, [current[0]]) * 1e6,
      hopperClearanceUm: particleClearance(particle, [hopper]) * 1e6,
      proposedPenetrationUm: item.penetrationM * 1e6,
      escape: item.escape?.outcome ?? null,
      escapeReason: item.escape?.reason ?? null,
      displacementUm: (item.escape?.displacementM ?? 0) * 1e6,
    };
  });
  samples.push({
    phase,
    timeS: snapshot.timeS,
    drumAngleDeg: snapshot.actualAngleDeg,
    commandedAngleDeg: snapshot.commandedAngleDeg,
    contactResistanceTorqueMicroNm: snapshot.contactResistanceTorqueNm * 1e6,
    particles: particles.length,
    candidatesNearBoth: candidates.length,
    classification: result.classification,
    particleClassifications: details.reduce<Record<string, number>>((counts, item) => {
      counts[item.classification] = (counts[item.classification] ?? 0) + 1;
      return counts;
    }, {}),
  });
  for (const item of details) {
    if (item.classification === "Free") continue;
    events.push({
      phase,
      timeS: snapshot.timeS,
      drumAngleDeg: snapshot.actualAngleDeg,
      contactResistanceTorqueMicroNm: snapshot.contactResistanceTorqueNm * 1e6,
      ...item,
    });
  }
}

observe("settled");
sim.startRotation(1);
const rotationStart = sim.timeS;
let nextSample = sim.timeS + sampleIntervalS;
while (sim.phase === "rotating" && sim.timeS - rotationStart < rotationLimitS) {
  sim.step();
  if (sim.timeS + 1e-12 >= nextSample) {
    observe("rotating");
    nextSample += sampleIntervalS;
    if (samples.length % 10 === 0) console.log(`diagnostic sample ${samples.length}: simulated ${sim.timeS.toFixed(3)} s, angle ${sim.snapshot().actualAngleDeg.toFixed(1)}°, wall ${((performance.now() - wallStart) / 1000).toFixed(1)} s`);
  }
}

const placed = {
  pellets: descriptions.filter((item) => item.kind === "pellet").length,
  debris: descriptions.filter((item) => item.kind === "debris").length,
};
const eventCounts: Record<string, number> = {};
for (const event of events) {
  const key = `${event.kind}: ${event.classification}`;
  eventCounts[key] = (eventCounts[key] ?? 0) + 1;
}
const report = {
  generated: new Date().toISOString(),
  mode: "diagnostic-only; analyzer output does not affect the simulation or motor",
  geometry: "3d/Failure Mode",
  requested: { pellets: pelletCount, debris: debrisCount },
  placed,
  placementWarnings: sim.placementWarnings,
  timestepS: params.timestepS,
  rotationObservedS: sim.timeS - rotationStart,
  finalDrumAngleDeg: sim.snapshot().actualAngleDeg,
  sampleIntervalS,
  proposedRotationDeg: params.rotationDirection,
  samples: samples.length,
  analyses,
  sampleClassifications: classificationCounts,
  nonFreeParticleObservations: eventCounts,
  simulationStallEvents: sim.stallEvents,
  analyzerTimeMs: analyzerMs,
  wallTimeS: (performance.now() - wallStart) / 1000,
  sampleHistory: samples,
  events,
};
fs.mkdirSync(path.resolve("results/jamming/hybrid"), { recursive: true });
fs.writeFileSync(path.resolve("results/jamming/hybrid/diagnostic-debris.json"), JSON.stringify(report, null, 2));
console.log(JSON.stringify({
  placed,
  placementWarnings: sim.placementWarnings.length,
  rotationObservedS: report.rotationObservedS,
  finalDrumAngleDeg: report.finalDrumAngleDeg,
  samples: samples.length,
  sampleClassifications: classificationCounts,
  nonFreeParticleObservations: eventCounts,
  simulationStallEvents: sim.stallEvents,
  analyzerTimeMs: analyzerMs,
  wallTimeS: report.wallTimeS,
  candidateRange: [Math.min(...samples.map((s) => s.candidatesNearBoth as number)), Math.max(...samples.map((s) => s.candidatesNearBoth as number))],
}, null, 1));
sim.free();
