/**
 * Stage 4 investigation on the Failure Mode STL geometry.
 *
 * 1. Recover the escape paths of the displaceable single-fragment cases and
 *    check clearance along the particle path and while the drum rotates.
 * 2. Block the escape path of one case with a temporary validation blocker,
 *    then remove the blocker.
 * 3. Place groups of fragments together and check collective obstruction.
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
  surfaceFromMesh,
  withPose,
  type ParticleGeometry,
  type SurfaceGeometry,
} from "../core/jamming";
import { defaultParams } from "../core/params";
import type { Quat, Vec3 } from "../core/types";

const MM = 0.001;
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
const tolerance = 10e-6;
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

const previous = JSON.parse(fs.readFileSync(path.resolve("results/jamming/hybrid/stage-4.json"), "utf8"));
const cases: { positionMm: number[]; direction: 1 | -1 }[] = previous.evaluated
  .filter((item: { forward: string; backward: string }) => item.forward === "Displaceable debris" || item.backward === "Displaceable debris")
  .map((item: { positionMm: number[]; forward: string }) => ({
    positionMm: item.positionMm,
    direction: item.forward === "Displaceable debris" ? 1 : -1,
  }));

function clearance(particle: ParticleGeometry, surfaces: SurfaceGeometry[], neighbors: ParticleGeometry[] = []) {
  let value = particleClearance(particle, surfaces);
  for (const neighbor of neighbors) {
    if (neighbor.id === particle.id) continue;
    // Pair clearance through the analyzer's particle clearance against neighbor spheres is handled below.
  }
  return value;
}
void clearance;

function neighborClearance(particle: ParticleGeometry, neighbors: ParticleGeometry[]) {
  let minimum = Infinity;
  const own = sphereCenters(particle);
  for (const neighbor of neighbors) {
    if (neighbor.id === particle.id) continue;
    for (const a of own) for (const b of sphereCenters(neighbor)) {
      minimum = Math.min(minimum, Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]) - a[3] - b[3]);
    }
  }
  return minimum;
}
function sphereCenters(particle: ParticleGeometry): [number, number, number, number][] {
  const [qx, qy, qz, qw] = particle.rotation;
  const list: [number, number, number, number][] = [];
  for (let i = 0; i + 3 < particle.spheres.length; i += 4) {
    const x = particle.spheres[i], y = particle.spheres[i + 1], z = particle.spheres[i + 2];
    // Quaternion rotation.
    const ix = qw * x + qy * z - qz * y;
    const iy = qw * y + qz * x - qx * z;
    const iz = qw * z + qx * y - qy * x;
    const iw = -qx * x - qy * y - qz * z;
    list.push([
      particle.position[0] + ix * qw + iw * -qx + iy * -qz - iz * -qy,
      particle.position[1] + iy * qw + iw * -qy + iz * -qx - ix * -qz,
      particle.position[2] + iz * qw + iw * -qz + ix * -qy - iy * -qx,
      particle.spheres[i + 3],
    ]);
  }
  return list;
}

function interpolate(a: Vec3, b: Vec3, t: number): Vec3 {
  return [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t];
}
function interpolateQuat(a: Quat, b: Quat, t: number): Quat {
  const q: Quat = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t, a[3] + (b[3] - a[3]) * t];
  const n = Math.hypot(...q) || 1;
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
}

const started = performance.now();
const pathChecks = cases.map((item, index) => {
  const position: Vec3 = [item.positionMm[0] * MM, item.positionMm[1] * MM, item.positionMm[2] * MM];
  const particle = fragment(0, position);
  const proposedDrum = drumAt(item.direction * increment);
  const surfaces = [proposedDrum, hopper];
  const escape = analyzeEscape(particle, surfaces, [], { toleranceM: tolerance, axialDirection: [0, 0, 1], initialSurfaces: [drum0, hopper] });
  const target = escape.pose ?? { position, rotation: particle.rotation };
  const samples = 40;
  let minimumAlongPathAtProposed = Infinity;
  let minimumAlongSynchronizedMotion = Infinity;
  const path: { t: number; positionMm: number[]; clearanceAtProposedUm: number; synchronizedClearanceUm: number }[] = [];
  for (let i = 0; i <= samples; i++) {
    const t = i / samples;
    const pose = withPose(particle, interpolate(position, target.position, t), interpolateQuat(particle.rotation, target.rotation, t));
    const atProposed = particleClearance(pose, surfaces);
    // Drum and fragment move together from the initial configuration to the proposed one.
    const synchronized = particleClearance(pose, [drumAt(item.direction * increment * t), hopper]);
    minimumAlongPathAtProposed = Math.min(minimumAlongPathAtProposed, atProposed);
    minimumAlongSynchronizedMotion = Math.min(minimumAlongSynchronizedMotion, synchronized);
    path.push({
      t,
      positionMm: pose.position.map((v) => v / MM),
      clearanceAtProposedUm: atProposed * 1e6,
      synchronizedClearanceUm: synchronized * 1e6,
    });
  }
  const displacement = Math.hypot(target.position[0] - position[0], target.position[1] - position[1], target.position[2] - position[2]);
  const rotationChanged = target.rotation.some((v, i) => Math.abs(v - particle.rotation[i]) > 1e-9);
  return {
    case: index + 1,
    initialPositionMm: item.positionMm,
    proposedRotationDeg: item.direction,
    escapeOutcome: escape.outcome,
    escapeReason: escape.reason,
    displacementUm: displacement * 1e6,
    rotationChanged,
    targetPositionMm: target.position.map((v) => v / MM),
    initialClearanceAtProposedUm: particleClearance(particle, surfaces) * 1e6,
    finalClearanceUm: particleClearance(withPose(particle, target.position, target.rotation), surfaces) * 1e6,
    minimumClearanceAlongPathAtProposedUm: minimumAlongPathAtProposed * 1e6,
    minimumClearanceDuringSynchronizedMotionUm: minimumAlongSynchronizedMotion * 1e6,
    pathWithinToleranceAtProposed: minimumAlongPathAtProposed >= -tolerance,
    synchronizedMotionWithinTolerance: minimumAlongSynchronizedMotion >= -tolerance,
    path,
  };
});

// Positive control: block the escape path of the first case that has a nonzero displacement.
const controlSource = pathChecks.find((item) => item.case === 2) ?? pathChecks[0];
const sourceCase = cases[controlSource.case - 1];
const controlPosition: Vec3 = [sourceCase.positionMm[0] * MM, sourceCase.positionMm[1] * MM, sourceCase.positionMm[2] * MM];
const controlParticle = fragment(0, controlPosition);
const controlDrum = drumAt(sourceCase.direction * increment);
const targetPosition = controlSource.targetPositionMm.map((v) => v * MM) as Vec3;
const direction: Vec3 = [targetPosition[0] - controlPosition[0], targetPosition[1] - controlPosition[1], targetPosition[2] - controlPosition[2]];
const directionLength = Math.hypot(...direction) || 1;
const unit: Vec3 = [direction[0] / directionLength, direction[1] / directionLength, direction[2] / directionLength];

// Place a blocker just beyond the escape target, spanning the path, and enlarge it until it closes nearby alternatives.
function blockerAt(distance: number, halfSize: number): SurfaceGeometry {
  const center: Vec3 = [
    controlPosition[0] + unit[0] * distance,
    controlPosition[1] + unit[1] * distance,
    controlPosition[2] + unit[2] * distance,
  ];
  const mesh = boxMesh(
    "validation-blocker",
    [center[0] - halfSize, center[1] - halfSize, center[2] - halfSize],
    [center[0] + halfSize, center[1] + halfSize, center[2] + halfSize],
  );
  return surfaceFromMesh("validation-blocker", "obstacle", [mesh], 0.5, { kind: "fixed" }, 0.0005);
}

const blockerTrials = [];
let chosenBlocker: SurfaceGeometry | null = null;
for (const halfSizeMm of [0.05, 0.1, 0.15, 0.25, 0.4]) {
  // Keep the blocker beyond the fragment's initial extent so the initial placement stays free of overlap.
  const blocker = blockerAt(Math.max(directionLength, 0) + halfSizeMm * MM + 0.2 * MM, halfSizeMm * MM);
  const initialOverlap = particleClearance(controlParticle, [blocker]);
  const result = analyzeJamming(
    [controlParticle],
    [drum0, hopper, blocker],
    [controlDrum, hopper, blocker],
    { ...options, rotationDirection: sourceCase.direction },
  );
  const escape = analyzeEscape(controlParticle, [controlDrum, hopper, blocker], [], { toleranceM: tolerance, axialDirection: [0, 0, 1], initialSurfaces: [drum0, hopper, blocker] });
  blockerTrials.push({
    halfSizeMm,
    initialBlockerClearanceUm: initialOverlap * 1e6,
    classification: result.classification,
    escape: escape.outcome,
    reason: escape.reason,
  });
  if (!chosenBlocker && initialOverlap >= 0 && result.classification === "Geometric obstruction") chosenBlocker = blocker;
}
// Enclosure: six slabs around the fragment, outside its initial geometry, closing every escape direction.
function enclosure(gap: number): SurfaceGeometry {
  const thickness = 0.3 * MM;
  const reach = 0.18 * MM + gap;
  const [x, y, z] = controlPosition;
  const slabs = [
    boxMesh("wall+x", [x + reach, y - 2 * MM, z - 2 * MM], [x + reach + thickness, y + 2 * MM, z + 2 * MM]),
    boxMesh("wall-x", [x - reach - thickness, y - 2 * MM, z - 2 * MM], [x - reach, y + 2 * MM, z + 2 * MM]),
    boxMesh("wall+y", [x - 2 * MM, y + reach, z - 2 * MM], [x + 2 * MM, y + reach + thickness, z + 2 * MM]),
    boxMesh("wall-y", [x - 2 * MM, y - reach - thickness, z - 2 * MM], [x + 2 * MM, y - reach, z + 2 * MM]),
    boxMesh("wall+z", [x - 2 * MM, y - 2 * MM, z + reach], [x + 2 * MM, y + 2 * MM, z + reach + thickness]),
    boxMesh("wall-z", [x - 2 * MM, y - 2 * MM, z - reach - thickness], [x + 2 * MM, y + 2 * MM, z - reach]),
  ];
  return surfaceFromMesh("validation-enclosure", "obstacle", slabs, 0.5, { kind: "fixed" }, 0.0005);
}
const enclosureTrials = [0.01, 0.03, 0.06].map((gapMm) => {
  const walls = enclosure(gapMm * MM);
  const result = analyzeJamming([controlParticle], [drum0, hopper, walls], [controlDrum, hopper, walls], { ...options, rotationDirection: sourceCase.direction });
  const escape = analyzeEscape(controlParticle, [controlDrum, hopper, walls], [], { toleranceM: tolerance, axialDirection: [0, 0, 1], initialSurfaces: [drum0, hopper, walls] });
  return {
    gapMm,
    initialClearanceUm: particleClearance(controlParticle, [walls]) * 1e6,
    classification: result.classification,
    escape: escape.outcome,
    reason: escape.reason,
  };
});

const withoutBlocker = analyzeJamming(
  [controlParticle],
  [drum0, hopper],
  [controlDrum, hopper],
  { ...options, rotationDirection: sourceCase.direction },
);
const withBlocker = chosenBlocker
  ? analyzeJamming([controlParticle], [drum0, hopper, chosenBlocker], [controlDrum, hopper, chosenBlocker], { ...options, rotationDirection: sourceCase.direction })
  : null;
const removedBlocker = analyzeJamming(
  [controlParticle],
  [drum0, hopper],
  [controlDrum, hopper],
  { ...options, rotationDirection: sourceCase.direction },
);

// Collective arrangements around the same placement.
function cluster(count: number): ParticleGeometry[] {
  const particles = [fragment(0, controlPosition)];
  const spacing = 0.32 * MM;
  const offsets: Vec3[] = [];
  for (let ring = 1; offsets.length < count - 1; ring++) {
    for (let x = -ring; x <= ring; x++) for (let y = -ring; y <= ring; y++) for (let z = -ring; z <= ring; z++) {
      if (Math.max(Math.abs(x), Math.abs(y), Math.abs(z)) !== ring) continue;
      offsets.push([x * spacing, y * spacing, z * spacing]);
    }
  }
  for (const offset of offsets) {
    if (particles.length >= count) break;
    const position: Vec3 = [controlPosition[0] + offset[0], controlPosition[1] + offset[1], controlPosition[2] + offset[2]];
    const candidate = fragment(particles.length, position);
    if (particleClearance(candidate, [drum0, hopper]) < 0) continue;
    if (neighborClearance(candidate, particles) < 0) continue;
    particles.push(candidate);
  }
  return particles;
}

const collective = [1, 2, 5, 10, 20].map((requested) => {
  const particles = cluster(requested);
  const results = ([1, -1] as const).map((directionSign) => {
    const result = analyzeJamming(
      particles,
      [drum0, hopper],
      [drumAt(directionSign * increment), hopper],
      { ...options, rotationDirection: directionSign },
    );
    const counts: Record<string, number> = {};
    for (const particle of result.particles) counts[particle.classification] = (counts[particle.classification] ?? 0) + 1;
    return {
      rotationDeg: directionSign,
      classification: result.classification,
      candidates: result.candidates,
      particleClassifications: counts,
      stallsMotor: result.stallsMotor,
    };
  });
  let initialOverlap = false;
  for (const particle of particles) {
    if (particleClearance(particle, [drum0, hopper]) < 0 || neighborClearance(particle, particles) < -1e-9) initialOverlap = true;
  }
  return { requested, placed: particles.length, initialOverlap, positionsMm: particles.map((p) => p.position.map((v) => v / MM)), results };
});

const report = {
  generated: new Date().toISOString(),
  geometry: "3d/Failure Mode",
  runtimeMs: performance.now() - started,
  pathChecks,
  positiveControl: {
    case: controlSource.case,
    initialPositionMm: sourceCase.positionMm,
    proposedRotationDeg: sourceCase.direction,
    escapeDisplacementUm: controlSource.displacementUm,
    withoutBlocker: withoutBlocker.classification,
    blockerTrials,
    enclosureTrials,
    withBlocker: withBlocker?.classification ?? null,
    blockerRemoved: removedBlocker.classification,
  },
  collective,
};
fs.writeFileSync(path.resolve("results/jamming/hybrid/stage-4-investigation.json"), JSON.stringify(report, null, 2));

// Spatial view of the 13 escape paths, projected onto x-y and x-z.
const panels = pathChecks.map((item) => {
  const points = item.path.map((p) => p.positionMm);
  const xs = points.map((p) => p[0]), ys = points.map((p) => p[1]), zs = points.map((p) => p[2]);
  const cx = (Math.min(...xs) + Math.max(...xs)) / 2;
  const cy = (Math.min(...ys) + Math.max(...ys)) / 2;
  const cz = (Math.min(...zs) + Math.max(...zs)) / 2;
  const span = Math.max(0.4, Math.max(...xs) - Math.min(...xs), Math.max(...ys) - Math.min(...ys), Math.max(...zs) - Math.min(...zs)) * 1.4;
  const size = 150;
  const map = (u: number, v: number, cu: number, cv: number) => `${(size / 2 + ((u - cu) / span) * size).toFixed(1)},${(size / 2 - ((v - cv) / span) * size).toFixed(1)}`;
  const xy = points.map((p) => map(p[0], p[1], cx, cy)).join(" ");
  const xz = points.map((p) => map(p[0], p[2], cx, cz)).join(" ");
  const start = points[0], end = points[points.length - 1];
  return `<g>
  <text x="4" y="14" font-size="11">Case ${item.case}: rotation ${item.proposedRotationDeg > 0 ? "+" : ""}${item.proposedRotationDeg}°, displacement ${item.displacementUm.toFixed(1)} µm</text>
  <svg x="0" y="20" width="${size}" height="${size}" role="img" aria-label="Case ${item.case} escape path in x and y">
    <rect width="${size}" height="${size}" fill="none" stroke="currentColor" stroke-opacity="0.25"/>
    <polyline points="${xy}" fill="none" stroke="#2563eb" stroke-width="2"/>
    <circle cx="${map(start[0], start[1], cx, cy).split(",")[0]}" cy="${map(start[0], start[1], cx, cy).split(",")[1]}" r="4" fill="#111827"/>
    <circle cx="${map(end[0], end[1], cx, cy).split(",")[0]}" cy="${map(end[0], end[1], cx, cy).split(",")[1]}" r="4" fill="none" stroke="#dc2626" stroke-width="2"/>
    <text x="4" y="${size - 5}" font-size="10">x–y</text>
  </svg>
  <svg x="${size + 8}" y="20" width="${size}" height="${size}" role="img" aria-label="Case ${item.case} escape path in x and z">
    <rect width="${size}" height="${size}" fill="none" stroke="currentColor" stroke-opacity="0.25"/>
    <polyline points="${xz}" fill="none" stroke="#2563eb" stroke-width="2"/>
    <circle cx="${map(start[0], start[2], cx, cz).split(",")[0]}" cy="${map(start[0], start[2], cx, cz).split(",")[1]}" r="4" fill="#111827"/>
    <circle cx="${map(end[0], end[2], cx, cz).split(",")[0]}" cy="${map(end[0], end[2], cx, cz).split(",")[1]}" r="4" fill="none" stroke="#dc2626" stroke-width="2"/>
    <text x="4" y="${size - 5}" font-size="10">x–z</text>
  </svg>
  <text x="4" y="${size + 36}" font-size="10">minimum clearance on path ${item.minimumClearanceAlongPathAtProposedUm.toFixed(1)} µm; during rotation ${item.minimumClearanceDuringSynchronizedMotionUm.toFixed(1)} µm</text>
</g>`;
});
const columns = 2;
const cellW = 330, cellH = 205;
const svg = `<svg xmlns="http://www.w3.org/2000/svg" width="${columns * cellW}" height="${Math.ceil(panels.length / columns) * cellH + 30}" font-family="sans-serif">
<text x="8" y="18" font-size="13">Failure Mode escape paths. Filled circle: initial position. Open circle: calculated escape position. Blue: path.</text>
${panels.map((panel, i) => `<svg x="${(i % columns) * cellW}" y="${30 + Math.floor(i / columns) * cellH}" width="${cellW}" height="${cellH}">${panel}</svg>`).join("\n")}
</svg>`;
fs.writeFileSync(path.resolve("results/jamming/hybrid/stage-4-escape-paths.svg"), svg);

console.log("Escape paths");
for (const item of pathChecks) {
  console.log(`case ${item.case} at ${item.initialPositionMm.map((v) => v.toFixed(2)).join(", ")} mm | rotation ${item.proposedRotationDeg}° | ${item.escapeOutcome} | displacement ${item.displacementUm.toFixed(1)} µm | rotation changed ${item.rotationChanged} | path clearance ${item.minimumClearanceAlongPathAtProposedUm.toFixed(1)} µm | synchronized ${item.minimumClearanceDuringSynchronizedMotionUm.toFixed(1)} µm | ${item.escapeReason}`);
}
console.log("\nPositive control", JSON.stringify(report.positiveControl, null, 1));
console.log("\nCollective");
for (const item of collective) {
  console.log(`requested ${item.requested}, placed ${item.placed}, initial overlap ${item.initialOverlap}: ${item.results.map((r) => `${r.rotationDeg}° ${r.classification}, candidates ${r.candidates}, ${JSON.stringify(r.particleClassifications)}`).join(" | ")}`);
}
console.log(`runtime ${report.runtimeMs.toFixed(0)} ms`);
