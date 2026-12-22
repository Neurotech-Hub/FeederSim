/**
 * One 0.5-second settling run with the 8-sphere pellet collider.
 * Penetration against the drum and hopper is measured with the corrected geometry query.
 * Particle poses are recorded so the interval containing the first invalid penetration can be inspected.
 */
import fs from "node:fs";
import path from "node:path";
import { DispenserSimulation, initRapier } from "../core/simulation";
import { mergeParams } from "../core/params";
import { parseStl } from "../core/stl";
import { particleClearance, surfaceFromMesh, worldSpheres, sphereSurfaceClearance, type ParticleGeometry } from "../core/jamming";
import type { Quat, Vec3 } from "../core/types";

const MM = 0.001;
const load = (file: string) => {
  const bytes = fs.readFileSync(file);
  return parseStl(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer, path.basename(file), "mm");
};
const pair = JSON.parse(fs.readFileSync(path.resolve("../3d/Failure Mode/pair.json"), "utf8"));
const params = mergeParams({ ...pair.settings, pelletCount: 200, debrisCount: 300, indexes: 1, recordReplay: false, pelletCollider: "spheres-8" });
const drumMesh = load("../3d/Failure Mode/Drum.stl");
const hopperMesh = load("../3d/Failure Mode/Hopper.stl");
const geometry = { rotor: drumMesh, hopper: hopperMesh, rotorId: "drum", hopperId: "hopper" };
const pivot: Vec3 = [params.rotorPivotMm[0] * MM, params.rotorPivotMm[1] * MM, params.rotorPivotMm[2] * MM];
const drumAt = (angle: number) => surfaceFromMesh("drum", "drum", [drumMesh], 0.6, { kind: "rotation", axis: params.rotorAxis, pivot, angle }, 0.001);
const hopper = surfaceFromMesh("hopper", "hopper", [hopperMesh], 0.6, { kind: "fixed" }, 0.001);

await initRapier();
const started = performance.now();
const sim = new DispenserSimulation(geometry, params);
const descriptions = sim.particleDescriptions();

function particlesNow(): ParticleGeometry[] {
  return sim.particles.flatMap((particle, i) => {
    if (particle.disabled) return [];
    const t = particle.body.translation();
    const r = particle.body.rotation();
    const description = descriptions[i];
    return [{
      id: description.id,
      kind: description.kind,
      position: [t.x, t.y, t.z] as Vec3,
      rotation: [r.x, r.y, r.z, r.w] as Quat,
      spheres: Float32Array.from(description.spheres),
      massKg: description.massKg,
    }];
  });
}

function measure(step: number) {
  const angle = (sim.snapshot().actualAngleDeg * Math.PI) / 180;
  const drum = drumAt(angle);
  const particles = particlesNow();
  const rows = particles.map((particle) => {
    const drumClearance = particleClearance(particle, [drum]);
    const hopperClearance = particleClearance(particle, [hopper]);
    return {
      id: particle.id,
      kind: particle.kind,
      positionMm: particle.position.map((v) => v / MM),
      drumClearanceUm: drumClearance * 1e6,
      hopperClearanceUm: hopperClearance * 1e6,
      penetrationUm: Math.max(0, -Math.min(drumClearance, hopperClearance)) * 1e6,
    };
  });
  const invalid = rows.filter((row) => row.penetrationUm > 10).sort((a, b) => b.penetrationUm - a.penetrationUm);
  return {
    step,
    timeS: sim.timeS,
    drumAngleDeg: sim.snapshot().actualAngleDeg,
    particles: rows.length,
    invalidCount: invalid.length,
    maximumPenetrationUm: rows.reduce((max, row) => Math.max(max, row.penetrationUm), 0),
    deepest: invalid.slice(0, 5),
    poses: particles.map((p) => ({ id: p.id, position: p.position, rotation: p.rotation })),
  };
}

const history: ReturnType<typeof measure>[] = [];
history.push(measure(0));
sim.startSettling();
const steps = Math.ceil(params.settleTimeS / params.timestepS);
let firstInvalid: ReturnType<typeof measure> | null = history[0].invalidCount ? history[0] : null;
const sampleEvery = 20;
for (let step = 1; step <= steps; step++) {
  sim.step();
  if (step % sampleEvery === 0 || step === steps) {
    const sample = measure(step);
    history.push(sample);
    if (!firstInvalid && sample.invalidCount) firstInvalid = sample;
  }
}
sim.saveSettledState();

const directory = path.resolve("results/jamming/hybrid/settled");
fs.mkdirSync(directory, { recursive: true });
if (sim.settledSnapshot) fs.writeFileSync(path.join(directory, "failure-mode-loaded-8-sphere.rapier"), sim.settledSnapshot);
const state = sim.snapshot();
fs.writeFileSync(path.join(directory, "failure-mode-loaded-8-sphere.json"), JSON.stringify({
  generated: new Date().toISOString(),
  geometry: "3d/Failure Mode",
  pelletCollider: "spheres-8",
  parameters: params,
  timeS: state.timeS,
  drumAngleDeg: state.actualAngleDeg,
  particles: descriptions.map((description, i) => ({
    ...description,
    disabled: sim.particles[i].disabled,
    position: [state.particles[i * 7], state.particles[i * 7 + 1], state.particles[i * 7 + 2]],
    rotation: [state.particles[i * 7 + 3], state.particles[i * 7 + 4], state.particles[i * 7 + 5], state.particles[i * 7 + 6]],
  })),
}, null, 2));

let firstDetail: unknown = null;
if (firstInvalid && firstInvalid.deepest[0]) {
  const deepest = firstInvalid.deepest[0];
  const pose = firstInvalid.poses.find((p) => p.id === deepest.id)!;
  const description = descriptions.find((d) => d.id === deepest.id)!;
  const particle: ParticleGeometry = { id: deepest.id, kind: description.kind, position: pose.position, rotation: pose.rotation, spheres: Float32Array.from(description.spheres), massKg: description.massKg };
  const drum = drumAt((firstInvalid.drumAngleDeg * Math.PI) / 180);
  const spheres = worldSpheres(particle).map((sphere, index) => ({
    sphere: index,
    centerMm: sphere.center.map((v) => v / MM),
    radiusMm: sphere.radius / MM,
    drumClearanceUm: (sphereSurfaceClearance(drum, sphere.center, sphere.radius, sphere.radius + 0.002)?.clearance ?? Infinity) * 1e6,
    hopperClearanceUm: (sphereSurfaceClearance(hopper, sphere.center, sphere.radius, sphere.radius + 0.002)?.clearance ?? Infinity) * 1e6,
  }));
  firstDetail = { ...deepest, drumAngleDeg: firstInvalid.drumAngleDeg, spheres };
}

const report = {
  generated: new Date().toISOString(),
  pelletCollider: "spheres-8",
  timestepS: params.timestepS,
  sampleEverySteps: sampleEvery,
  wallTimeS: (performance.now() - started) / 1000,
  initialInvalidCount: history[0].invalidCount,
  firstInvalidSample: firstInvalid ? { step: firstInvalid.step, timeS: firstInvalid.timeS, invalidCount: firstInvalid.invalidCount, maximumPenetrationUm: firstInvalid.maximumPenetrationUm } : null,
  firstInvalidParticle: firstDetail,
  samples: history.map(({ poses, ...sample }) => {
    void poses;
    return sample;
  }),
};
fs.writeFileSync("results/jamming/hybrid/eight-sphere-settling-audit.json", JSON.stringify(report, null, 2));
fs.writeFileSync("results/jamming/hybrid/settled/eight-sphere-settling-poses.json", JSON.stringify(history.map((sample) => ({ step: sample.step, timeS: sample.timeS, poses: sample.poses }))));
console.log(JSON.stringify({
  wallTimeS: report.wallTimeS,
  initialInvalidCount: report.initialInvalidCount,
  firstInvalidSample: report.firstInvalidSample,
  firstInvalidParticle: firstDetail && {
    id: (firstDetail as { id: number }).id,
    kind: (firstDetail as { kind: string }).kind,
    positionMm: (firstDetail as { positionMm: number[] }).positionMm,
    penetrationUm: (firstDetail as { penetrationUm: number }).penetrationUm,
    drumClearanceUm: (firstDetail as { drumClearanceUm: number }).drumClearanceUm,
    hopperClearanceUm: (firstDetail as { hopperClearanceUm: number }).hopperClearanceUm,
  },
  samples: report.samples.filter((_, i) => i % 10 === 0 || i === report.samples.length - 1).map((s) => ({ step: s.step, timeS: Number(s.timeS.toFixed(4)), invalid: s.invalidCount, maxUm: Number(s.maximumPenetrationUm.toFixed(1)) })),
}, null, 1));
sim.free();
