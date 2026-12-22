/**
 * Hybrid validation, stage 4: one fragment in the Failure Mode STL geometry.
 *
 * The analyzer queries the drum and hopper STL surfaces. One compound-sphere
 * fragment is placed where it is close to both surfaces, and a second placement
 * is in the open hopper. The proposed drum rotation is checked to distinguish
 * a fragment that becomes trapped from one that remains free to move.
 */
import fs from "node:fs";
import path from "node:path";
import { parseStl } from "../core/stl";
import { irregularFragmentSpheres, spheresToPoints } from "../core/shapes";
import {
  analyzeJamming,
  particleClearance,
  particleSurfaceContacts,
  surfaceFromMesh,
  type ParticleGeometry,
} from "../core/jamming";
import { defaultParams } from "../core/params";

const MM = 0.001;
const load = (file: string) => {
  const bytes = fs.readFileSync(file);
  return parseStl(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer, path.basename(file), "mm");
};

const drumMesh = load(path.resolve("../3d/Failure Mode/Drum.stl"));
const hopperMesh = load(path.resolve("../3d/Failure Mode/Hopper.stl"));
const pivot: [number, number, number] = [0, -0.56 * MM, 0];
const drumAt = (angle: number) => surfaceFromMesh("drum", "drum", [drumMesh], 0.5, { kind: "rotation", axis: [0, 0, 1], pivot, angle }, 0.001);
const hopper = surfaceFromMesh("hopper", "hopper", [hopperMesh], 0.5, { kind: "fixed" }, 0.001);
const drum0 = drumAt(0);

const fragmentSize = 0.3 * MM;
const fragmentSpheres = spheresToPoints(irregularFragmentSpheres(fragmentSize, { uniform: (a: number, b: number) => (a + b) / 2 } as never));
const fragment = (position: [number, number, number], rotation: [number, number, number, number] = [0, 0, 0, 1]): ParticleGeometry => ({
  id: 0,
  kind: "debris",
  position,
  rotation,
  spheres: fragmentSpheres,
  massKg: 1e-8,
});

const options = {
  gravity: [0, -9.81, 0] as [number, number, number],
  drumAxis: [0, 0, 1] as [number, number, number],
  drumPivot: pivot,
  rotationDirection: 1,
  availableTorqueNm: defaultParams.torqueLimitNm,
  proximityM: 0.0003,
  contactDistanceM: 20e-6,
  penetrationLimitM: 10e-6,
  particleFriction: defaultParams.frictionDebris,
  axialDirection: [0, 0, 1] as [number, number, number],
};

const started = performance.now();
type Placement = { position: [number, number, number]; drumClearance: number; hopperClearance: number };
const nearBoth: Placement[] = [];
for (let z = -0.02; z <= 0.03; z += 0.0005) {
  for (let x = -0.008; x <= 0.008; x += 0.00025) {
    for (let y = -0.009; y <= 0.009; y += 0.00025) {
      const particle = fragment([x, y, z]);
      const drumClearance = particleClearance(particle, [drum0]);
      if (drumClearance < 0 || drumClearance > 0.0002) continue;
      const hopperClearance = particleClearance(particle, [hopper]);
      if (hopperClearance < 0 || hopperClearance > 0.0002) continue;
      nearBoth.push({ position: [x, y, z], drumClearance, hopperClearance });
    }
  }
}
const scanMs = performance.now() - started;

const increment = (1 * Math.PI) / 180;
const evaluated = nearBoth.map((placement) => {
  const particle = fragment(placement.position);
  const forward = analyzeJamming([particle], [drum0, hopper], [drumAt(increment), hopper], options);
  const backward = analyzeJamming([particle], [drum0, hopper], [drumAt(-increment), hopper], { ...options, rotationDirection: -1 });
  const proposedClearance = Math.min(
    particleClearance(particle, [drumAt(increment)]),
    particleClearance(particle, [drumAt(-increment)]),
  );
  return {
    ...placement,
    forward: forward.classification,
    backward: backward.classification,
    forwardEscape: forward.particles[0]?.escape?.outcome ?? null,
    backwardEscape: backward.particles[0]?.escape?.outcome ?? null,
    forwardReason: forward.particles[0]?.escape?.reason ?? forward.particles[0]?.behavior ?? null,
    proposedClearance,
    contacts: particleSurfaceContacts(particle, drum0, 0.0002).contacts.length + particleSurfaceContacts(particle, hopper, 0.0002).contacts.length,
  };
});

// Open placement: inside the hopper reservoir, away from the drum.
const openCandidates: Placement[] = [];
for (const position of [[0.010, 0.020, 0], [0.008, 0.024, 0.005], [-0.008, 0.024, -0.005], [0, 0.028, 0]] as [number, number, number][]) {
  const particle = fragment(position);
  openCandidates.push({
    position,
    drumClearance: particleClearance(particle, [drum0]),
    hopperClearance: particleClearance(particle, [hopper]),
  });
}
const open = openCandidates
  .filter((placement) => placement.drumClearance > 0.001 && placement.hopperClearance > 0)
  .map((placement) => {
    const particle = fragment(placement.position);
    const result = analyzeJamming([particle], [drum0, hopper], [drumAt(increment), hopper], options);
    return { ...placement, classification: result.classification, candidates: result.candidates };
  });

const trapped = evaluated.filter((item) => item.forward === "Geometric obstruction" || item.backward === "Geometric obstruction");
const movable = evaluated.filter((item) => item.forward !== "Geometric obstruction" && item.backward !== "Geometric obstruction" && item.forward !== "Unresolved" && item.backward !== "Unresolved");
const unresolved = evaluated.filter((item) => item.forward === "Unresolved" || item.backward === "Unresolved");

const passed = trapped.length > 0 && open.length > 0 && open.every((item) => item.classification === "Free") && evaluated.every((item) => item.drumClearance >= 0 && item.hopperClearance >= 0);
const report = {
  generated: new Date().toISOString(),
  stage: 4,
  passed,
  geometry: "3d/Failure Mode/Drum.stl and Hopper.stl",
  fragment: "one compound fragment of four overlapping spheres, longest extent 0.3 mm",
  proposedRotationDeg: 1,
  acceptance: "At least one fragment placement close to both STL surfaces is classified as geometric obstruction for a proposed drum rotation, and a fragment in the open hopper remains free. Initial placements have no overlap.",
  placementsNearBothSurfaces: nearBoth.length,
  trappedPlacements: trapped.length,
  movablePlacements: movable.length,
  unresolvedPlacements: unresolved.length,
  scanMs,
  runtimeMs: performance.now() - started,
  open,
  evaluated: evaluated.map((item) => ({
    positionMm: item.position.map((v) => v / MM),
    drumClearanceUm: item.drumClearance * 1e6,
    hopperClearanceUm: item.hopperClearance * 1e6,
    proposedClearanceUm: item.proposedClearance * 1e6,
    forward: item.forward,
    backward: item.backward,
    forwardEscape: item.forwardEscape,
    backwardEscape: item.backwardEscape,
    forwardReason: item.forwardReason,
  })),
};
fs.mkdirSync(path.resolve("results/jamming/hybrid"), { recursive: true });
fs.writeFileSync(path.resolve("results/jamming/hybrid/stage-4.json"), JSON.stringify(report, null, 2));
console.log(`placements near both surfaces: ${nearBoth.length}; obstruction: ${trapped.length}; movable: ${movable.length}; unresolved: ${unresolved.length}`);
for (const item of report.evaluated) {
  console.log(`position ${item.positionMm.map((v) => v.toFixed(2)).join(", ")} mm | clearances drum ${item.drumClearanceUm.toFixed(1)} µm, hopper ${item.hopperClearanceUm.toFixed(1)} µm | proposed ${item.proposedClearanceUm.toFixed(1)} µm | forward ${item.forward} (${item.forwardEscape}) | backward ${item.backward} (${item.backwardEscape})`);
}
for (const item of open) {
  console.log(`open position ${item.position.map((v) => (v / MM).toFixed(2)).join(", ")} mm | drum clearance ${(item.drumClearance / MM).toFixed(3)} mm | hopper clearance ${(item.hopperClearance / MM).toFixed(3)} mm | ${item.classification}`);
}
console.log(`stage 4 passed: ${passed} | runtime ${report.runtimeMs.toFixed(0)} ms`);
if (!passed) process.exitCode = 1;
