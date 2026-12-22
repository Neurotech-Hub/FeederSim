/**
 * Locked-fragment control on the Failure Mode STL geometry, and checks that
 * blockers and neighboring fragments participate in escape-path clearance.
 * The analyzer only reports results. It does not change any motor command.
 */
import fs from "node:fs";
import path from "node:path";
import { parseStl } from "../core/stl";
import { irregularFragmentSpheres, spheresToPoints } from "../core/shapes";
import {
  analyzeEscape,
  analyzeJamming,
  boxMesh,
  particleClearance,
  particlePairClearance,
  surfaceFromMesh,
  withPose,
  type ParticleGeometry,
  type SurfaceGeometry,
} from "../core/jamming";
import { defaultParams } from "../core/params";
import type { Quat, Vec3 } from "../core/types";

const MM = 0.001;
const tolerance = 10e-6;
const load = (file: string) => {
  const bytes = fs.readFileSync(file);
  return parseStl(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer, path.basename(file), "mm");
};
const drumMesh = load(path.resolve("../3d/Failure Mode/Drum.stl"));
const hopperMesh = load(path.resolve("../3d/Failure Mode/Hopper.stl"));
const pivot: Vec3 = [0, -0.56 * MM, 0];
const drumAt = (angle: number) => surfaceFromMesh("drum", "drum", [drumMesh], 0.5, { kind: "rotation", axis: [0, 0, 1], pivot, angle }, 0.001);
const hopper = surfaceFromMesh("hopper", "hopper", [hopperMesh], 0.5, { kind: "fixed" }, 0.001);
const drum0 = drumAt(0);
const fragmentSpheres = spheresToPoints(irregularFragmentSpheres(0.3 * MM, { uniform: (a: number, b: number) => (a + b) / 2 } as never));
const fragment = (id: number, position: Vec3, rotation: Quat = [0, 0, 0, 1]): ParticleGeometry => ({
  id,
  kind: "debris",
  position,
  rotation,
  spheres: fragmentSpheres,
  massKg: 1e-8,
});
const increment = Math.PI / 180;
const options = {
  gravity: [0, -9.81, 0] as Vec3,
  drumAxis: [0, 0, 1] as Vec3,
  drumPivot: pivot,
  rotationDirection: 1,
  availableTorqueNm: defaultParams.torqueLimitNm,
  proximityM: 0.0003,
  contactDistanceM: 20e-6,
  penetrationLimitM: tolerance,
  particleFriction: defaultParams.frictionDebris,
  axialDirection: [0, 0, 1] as Vec3,
};

const previous = JSON.parse(fs.readFileSync(path.resolve("results/jamming/hybrid/stage-4-investigation.json"), "utf8"));
const case2 = previous.pathChecks.find((item: { case: number }) => item.case === 2);
const position: Vec3 = case2.initialPositionMm.map((v: number) => v * MM) as Vec3;
const particle = fragment(0, position);
const proposedAngle = case2.proposedRotationDeg * increment;
const proposedDrum = drumAt(proposedAngle);

function summarize(result: ReturnType<typeof analyzeJamming>) {
  const analysis = result.particles.find((item) => item.particleId === 0);
  return {
    classification: result.classification,
    particleClassification: analysis?.classification ?? null,
    penetrationUm: (analysis?.penetrationM ?? 0) * 1e6,
    escape: analysis?.escape?.outcome ?? null,
    escapeReason: analysis?.escape?.reason ?? null,
    displacementUm: (analysis?.escape?.displacementM ?? 0) * 1e6,
    escapePositionMm: analysis?.escape?.pose?.position.map((v) => v / MM) ?? null,
    admissibleFraction: analysis?.admissibleFraction ?? null,
    stallsMotor: result.stallsMotor,
  };
}

const started = performance.now();
const locked = analyzeJamming([particle], [drum0, hopper], [proposedDrum, hopper], { ...options, lockedParticleIds: [0] });
const unlocked = analyzeJamming([particle], [drum0, hopper], [proposedDrum, hopper], options);
const lockedInterferenceUm = -particleClearance(particle, [proposedDrum, hopper]) * 1e6;
const initialClearanceUm = particleClearance(particle, [drum0, hopper]) * 1e6;

function interpolate(a: Vec3, b: Vec3, t: number): Vec3 {
  return [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t];
}
function interpolateQuat(a: Quat, b: Quat, t: number): Quat {
  const q: Quat = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t, a[3] + (b[3] - a[3]) * t];
  const n = Math.hypot(...q) || 1;
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
}

/** Independent clearance against each object along synchronized drum and fragment motion. */
function pathParticipation(
  targetPosition: Vec3,
  targetRotation: Quat,
  objects: { name: string; surface?: SurfaceGeometry; initialSurface?: SurfaceGeometry; neighbor?: ParticleGeometry }[],
) {
  const samples = 40;
  const measurements = objects.map((object) => ({
    object: object.name,
    minimumClearanceUm: Infinity,
    initialClearanceUm: 0,
    samplesBeyondLimit: 0,
  }));
  for (let i = 0; i <= samples; i++) {
    const t = i / samples;
    const pose = withPose(particle, interpolate(position, targetPosition, t), interpolateQuat(particle.rotation, targetRotation, t));
    objects.forEach((object, index) => {
      let clearance: number;
      if (object.neighbor) clearance = particlePairClearance(pose, object.neighbor).clearance;
      else {
        const surface = object.initialSurface && object.surface?.motion.kind === "rotation"
          ? drumAt((object.initialSurface.motion.kind === "rotation" ? object.initialSurface.motion.angle : 0) + proposedAngle * t)
          : object.surface!;
        clearance = particleClearance(pose, [surface]);
      }
      const measurement = measurements[index];
      if (i === 0) measurement.initialClearanceUm = clearance * 1e6;
      measurement.minimumClearanceUm = Math.min(measurement.minimumClearanceUm, clearance * 1e6);
      if (clearance < -tolerance) measurement.samplesBeyondLimit++;
    });
  }
  return measurements.map((item) => ({ ...item, withinLimit: item.minimumClearanceUm >= -tolerance * 1e6 }));
}

const unlockedPose = unlocked.particles.find((item) => item.particleId === 0)?.escape?.pose ?? { position, rotation: particle.rotation };
const originalPath = pathParticipation(unlockedPose.position, unlockedPose.rotation, [
  { name: "drum", surface: proposedDrum, initialSurface: drum0 },
  { name: "hopper", surface: hopper },
]);

// Blocker placed on the unlocked escape path, beyond the fragment's initial extent.
const direction: Vec3 = [
  unlockedPose.position[0] - position[0],
  unlockedPose.position[1] - position[1],
  unlockedPose.position[2] - position[2],
];
const length = Math.hypot(...direction) || 1;
const unit: Vec3 = [direction[0] / length, direction[1] / length, direction[2] / length];
function blockerAt(distance: number, halfSize: number) {
  const center: Vec3 = [position[0] + unit[0] * distance, position[1] + unit[1] * distance, position[2] + unit[2] * distance];
  return surfaceFromMesh(
    "validation-blocker",
    "obstacle",
    [boxMesh("validation-blocker", [center[0] - halfSize, center[1] - halfSize, center[2] - halfSize], [center[0] + halfSize, center[1] + halfSize, center[2] + halfSize])],
    0.5,
    { kind: "fixed" },
    0.0005,
  );
}

const blockerChecks = [
  { halfSizeMm: 0.03, extraMm: 0.07 },
  { halfSizeMm: 0.05, extraMm: 0.09 },
  { halfSizeMm: 0.08, extraMm: 0.11 },
].map(({ halfSizeMm, extraMm }) => {
  const blocker = blockerAt(length + halfSizeMm * MM + extraMm * MM, halfSizeMm * MM);
  const result = analyzeJamming([particle], [drum0, hopper, blocker], [proposedDrum, hopper, blocker], options);
  const analysis = result.particles.find((item) => item.particleId === 0);
  const pose = analysis?.escape?.pose ?? { position, rotation: particle.rotation };
  const originalPathAgainstBlocker = pathParticipation(unlockedPose.position, unlockedPose.rotation, [{ name: "blocker", surface: blocker }]);
  return {
    halfSizeMm,
    initialBlockerClearanceUm: particleClearance(particle, [blocker]) * 1e6,
    originalEscapePathAgainstBlocker: originalPathAgainstBlocker[0],
    analyzer: summarize(result),
    returnedPath: pathParticipation(pose.position, pose.rotation, [
      { name: "drum", surface: proposedDrum, initialSurface: drum0 },
      { name: "hopper", surface: hopper },
      { name: "blocker", surface: blocker },
    ]),
    returnedPathDiffersFromOriginal: Math.hypot(
      pose.position[0] - unlockedPose.position[0],
      pose.position[1] - unlockedPose.position[1],
      pose.position[2] - unlockedPose.position[2],
    ) > 1e-9,
  };
});

// Neighboring fragment placed on the unlocked escape path.
const neighborPlacements: { direction: Vec3; distanceMm: number }[] = [
  { direction: [0, -Math.SQRT1_2, Math.SQRT1_2], distanceMm: 0.24 },
  { direction: [0, 0, 1], distanceMm: 0.2 },
  { direction: [Math.SQRT1_2, -Math.SQRT1_2, 0], distanceMm: 0.22 },
];
const neighborChecks = neighborPlacements.map(({ direction: neighborDirection, distanceMm }) => {
  const neighborPosition: Vec3 = [
    position[0] + neighborDirection[0] * distanceMm * MM,
    position[1] + neighborDirection[1] * distanceMm * MM,
    position[2] + neighborDirection[2] * distanceMm * MM,
  ];
  const neighbor = fragment(1, neighborPosition);
  const result = analyzeJamming([particle, neighbor], [drum0, hopper], [proposedDrum, hopper], options);
  const analysis = result.particles.find((item) => item.particleId === 0);
  const pose = analysis?.escape?.pose ?? { position, rotation: particle.rotation };
  return {
    neighborDistanceMm: distanceMm,
    neighborPositionMm: neighborPosition.map((v) => v / MM),
    initialNeighborClearanceUm: particlePairClearance(particle, neighbor).clearance * 1e6,
    neighborInitialSurfaceClearanceUm: particleClearance(neighbor, [drum0, hopper]) * 1e6,
    originalEscapePathAgainstNeighbor: pathParticipation(unlockedPose.position, unlockedPose.rotation, [{ name: "neighbor", neighbor }])[0],
    analyzer: summarize(result),
    neighborClassification: result.particles.find((item) => item.particleId === 1)?.classification ?? null,
    returnedPath: pathParticipation(pose.position, pose.rotation, [
      { name: "drum", surface: proposedDrum, initialSurface: drum0 },
      { name: "hopper", surface: hopper },
      { name: "neighbor", neighbor },
    ]),
  };
});

const lockedSummary = summarize(locked);
const unlockedSummary = summarize(unlocked);
const report = {
  generated: new Date().toISOString(),
  geometry: "3d/Failure Mode",
  case: 2,
  initialPositionMm: case2.initialPositionMm,
  proposedRotationDeg: case2.proposedRotationDeg,
  initialClearanceUm,
  lockedInterferenceAtProposedAngleUm: lockedInterferenceUm,
  penetrationLimitUm: tolerance * 1e6,
  locked: lockedSummary,
  unlocked: unlockedSummary,
  lockedControlPassed:
    lockedSummary.classification === "Geometric obstruction" &&
    lockedInterferenceUm > tolerance * 1e6 &&
    initialClearanceUm >= 0,
  unlockedEscapeRestored: unlockedSummary.escape === "escapable" && unlockedSummary.classification === "Displaceable debris",
  originalUnlockedPath: originalPath,
  blockerChecks,
  neighborChecks,
  runtimeMs: performance.now() - started,
};
fs.writeFileSync(path.resolve("results/jamming/hybrid/stage-4-locked-control.json"), JSON.stringify(report, null, 2));
console.log(JSON.stringify({
  locked: report.locked,
  unlocked: report.unlocked,
  lockedInterferenceAtProposedAngleUm: lockedInterferenceUm,
  initialClearanceUm,
  lockedControlPassed: report.lockedControlPassed,
  unlockedEscapeRestored: report.unlockedEscapeRestored,
  originalUnlockedPath: originalPath,
  blockerChecks: blockerChecks.map((item) => ({
    halfSizeMm: item.halfSizeMm,
    initialBlockerClearanceUm: item.initialBlockerClearanceUm,
    originalPathBlockerMinimumUm: item.originalEscapePathAgainstBlocker.minimumClearanceUm,
    classification: item.analyzer.classification,
    escape: item.analyzer.escape,
    displacementUm: item.analyzer.displacementUm,
    returnedPathDiffersFromOriginal: item.returnedPathDiffersFromOriginal,
    returnedPath: item.returnedPath.map((p) => `${p.object} ${p.minimumClearanceUm.toFixed(1)} µm`),
  })),
  neighborChecks: neighborChecks.map((item) => ({
    neighborDistanceMm: item.neighborDistanceMm,
    initialNeighborClearanceUm: item.initialNeighborClearanceUm,
    neighborInitialSurfaceClearanceUm: item.neighborInitialSurfaceClearanceUm,
    originalPathNeighborMinimumUm: item.originalEscapePathAgainstNeighbor.minimumClearanceUm,
    classification: item.analyzer.classification,
    escape: item.analyzer.escape,
    displacementUm: item.analyzer.displacementUm,
    neighborClassification: item.neighborClassification,
    returnedPath: item.returnedPath.map((p) => `${p.object} ${p.minimumClearanceUm.toFixed(1)} µm`),
  })),
  runtimeMs: report.runtimeMs,
}, null, 1));
