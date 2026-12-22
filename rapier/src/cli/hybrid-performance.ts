/**
 * Performance checks for the geometry analyzer on the saved settled state.
 * The analyzer is diagnostic only.
 */
import fs from "node:fs";
import path from "node:path";
import { parseStl } from "../core/stl";
import {
  analyzeEscape,
  analyzeJamming,
  findCandidates,
  meshIndexBuildCount,
  particleClearance,
  surfaceFromMesh,
  type ParticleGeometry,
} from "../core/jamming";
import { defaultParams } from "../core/params";
import type { Quat, Vec3 } from "../core/types";

const MM = 0.001;
const load = (file: string) => {
  const bytes = fs.readFileSync(file);
  return parseStl(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer, path.basename(file), "mm");
};
const saved = JSON.parse(fs.readFileSync(path.resolve("results/jamming/hybrid/settled/failure-mode-loaded.json"), "utf8"));
const drumMesh = load(path.resolve("../3d/Failure Mode/Drum.stl"));
const hopperMesh = load(path.resolve("../3d/Failure Mode/Hopper.stl"));
const params = saved.parameters;
const pivot: Vec3 = [params.rotorPivotMm[0] * MM, params.rotorPivotMm[1] * MM, params.rotorPivotMm[2] * MM];
const buildsBefore = meshIndexBuildCount();
const drumAt = (angle: number) => surfaceFromMesh("drum", "drum", [drumMesh], params.frictionDebris, { kind: "rotation", axis: params.rotorAxis, pivot, angle }, 0.001);
const hopper = surfaceFromMesh("hopper", "hopper", [hopperMesh], params.frictionDebris, { kind: "fixed" }, 0.001);
const angle = (saved.drumAngleDeg * Math.PI) / 180;
const proposed = angle + params.rotationDirection * Math.PI / 180;
const current = [drumAt(angle), hopper];
const next = [drumAt(proposed), hopper];
for (let i = 0; i < 20; i++) drumAt(angle + i * 0.01);
const buildsAfter = meshIndexBuildCount();

const particles: ParticleGeometry[] = saved.particles
  .filter((particle: { disabled: boolean }) => !particle.disabled)
  .map((particle: { id: number; kind: ParticleGeometry["kind"]; position: Vec3; rotation: Quat; spheres: number[]; massKg: number }) => ({
    id: particle.id,
    kind: particle.kind,
    position: particle.position,
    rotation: particle.rotation,
    spheres: Float32Array.from(particle.spheres),
    massKg: particle.massKg,
  }));

const options = {
  gravity: params.gravityDirection.map((v: number) => v * params.gravity) as Vec3,
  drumAxis: params.rotorAxis as Vec3,
  drumPivot: pivot,
  rotationDirection: params.rotationDirection,
  availableTorqueNm: params.torqueLimitNm ?? defaultParams.torqueLimitNm,
  proximityM: 0.0003,
  contactDistanceM: 20e-6,
  penetrationLimitM: 10e-6,
  particleFriction: params.frictionDebris,
  axialDirection: [0, 0, 1] as Vec3,
};

const screenStart = performance.now();
const candidates = findCandidates(particles, current, options.proximityM);
const proposedCandidates = findCandidates(particles, next, options.proximityM);
const ids = new Set(candidates.map((p) => p.id));
for (const particle of proposedCandidates) if (!ids.has(particle.id)) {
  candidates.push(particle);
  ids.add(particle.id);
}
const screening = candidates.map((particle) => {
  const proposedClearance = particleClearance(particle, next);
  return {
    id: particle.id,
    kind: particle.kind,
    proposedClearanceUm: proposedClearance * 1e6,
    violatesClearance: proposedClearance < -options.penetrationLimitM,
  };
});
const screenMs = performance.now() - screenStart;
const pinch = screening.filter((item) => item.violatesClearance);

const fullStart = performance.now();
const result = analyzeJamming(particles, current, next, options);
const fullMs = performance.now() - fullStart;

const individual = pinch.map((item) => {
  const particle = particles.find((p) => p.id === item.id)!;
  const start = performance.now();
  const single = analyzeJamming(particles, current, next, options);
  const analysis = single.particles.find((p) => p.particleId === item.id);
  const escapeStart = performance.now();
  const escape = analyzeEscape(particle, next, particles.filter((other) => other.id !== particle.id), {
    toleranceM: options.penetrationLimitM,
    axialDirection: options.axialDirection,
    initialSurfaces: current,
  });
  return {
    id: item.id,
    kind: item.kind,
    proposedClearanceUm: item.proposedClearanceUm,
    fullAnalysisIncludingAllCandidatesMs: performance.now() - start,
    escapeOnlyWithAllNeighborsMs: performance.now() - escapeStart,
    classification: analysis?.classification ?? null,
    escape: escape.outcome,
  };
});

const report = {
  generated: new Date().toISOString(),
  particles: particles.length,
  meshIndexesBuiltDuringRepeatedDrumQueries: buildsAfter - buildsBefore,
  proximityCandidates: candidates.length,
  screeningMs: screenMs,
  candidatesViolatingProposedClearance: pinch.length,
  fullAnalysisMs: fullMs,
  fullAnalysisClassification: result.classification,
  classifications: result.particles.reduce<Record<string, number>>((counts, item) => {
    counts[item.classification] = (counts[item.classification] ?? 0) + 1;
    return counts;
  }, {}),
  individual,
  screening,
  targets: {
    screenAllCandidatesMs: 1000,
    individualPinchCandidateMs: 100,
  },
};
fs.writeFileSync(path.resolve("results/jamming/hybrid/analyzer-performance.json"), JSON.stringify(report, null, 2));
console.log(JSON.stringify({ ...report, screening: undefined }, null, 1));
