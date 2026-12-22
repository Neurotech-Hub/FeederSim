/**
 * Compare pellet collision approximations on the Failure Mode geometry.
 * The default 38-sphere compound remains unchanged unless a comparison selects another approximation.
 * Visual pellet geometry is independent of these collision approximations.
 */
import fs from "node:fs";
import path from "node:path";
import { DispenserSimulation, initRapier } from "../core/simulation";
import { mergeParams } from "../core/params";
import { parseStl } from "../core/stl";
import { summarize } from "../core/runner";
import type { SimulationParams } from "../core/types";

const load = (file: string) => {
  const bytes = fs.readFileSync(file);
  return parseStl(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer, path.basename(file), "mm");
};
const pair = JSON.parse(fs.readFileSync(path.resolve("../3d/Failure Mode/pair.json"), "utf8"));
const geometry = {
  rotor: load(path.resolve("../3d/Failure Mode/Drum.stl")),
  hopper: load(path.resolve("../3d/Failure Mode/Hopper.stl")),
  rotorId: "Failure Mode/Drum.stl",
  hopperId: "Failure Mode/Hopper.stl",
};
const arg = (name: string, fallback: number) => Number(process.argv.find((item) => item.startsWith(`--${name}=`))?.split("=")[1] ?? fallback);
const pelletCount = arg("pellets", 200);
const debrisCount = arg("debris", 300);
const rotationS = arg("rotation-s", 0.5);
const selected = (process.argv.find((item) => item.startsWith("--colliders="))?.split("=")[1] ?? "spheres-38,spheres-8,spheres-4,capsule").split(",");

await initRapier();
const results: Record<string, unknown>[] = [];

for (const collider of selected) {
  const params = mergeParams({
    ...pair.settings,
    pelletCount,
    debrisCount,
    indexes: 1,
    indexAngleDeg: 180,
    recordReplay: false,
    pelletCollider: collider as SimulationParams["pelletCollider"],
  });
  const wallStart = performance.now();
  const sim = new DispenserSimulation(geometry, params);
  let colliders = 0;
  sim.world.forEachCollider(() => colliders++);
  const pelletColliders = sim.particles.filter((p) => p.info.kind === "pellet").reduce((sum, p) => sum + p.colliders.length, 0);
  const debrisColliders = sim.particles.filter((p) => p.info.kind === "debris").reduce((sum, p) => sum + p.colliders.length, 0);

  sim.startSettling();
  const settleSteps = Math.ceil(params.settleTimeS / params.timestepS);
  const settleStart = performance.now();
  for (let i = 0; i < settleSteps; i++) sim.step();
  const settleMs = performance.now() - settleStart;
  sim.saveSettledState();
  const settled = sim.snapshot();
  const settledPositions = sim.particles.map((p) => {
    const t = p.body.translation();
    return { kind: p.info.kind, disabled: p.disabled, x: t.x, y: t.y, z: t.z };
  });
  const activePellets = settledPositions.filter((p) => p.kind === "pellet" && !p.disabled);
  const pelletCenter = [0, 1, 2].map((axis) => activePellets.reduce((sum, p) => sum + [p.x, p.y, p.z][axis], 0) / Math.max(1, activePellets.length));
  const spread = Math.sqrt(activePellets.reduce((sum, p) => sum + (p.x - pelletCenter[0]) ** 2 + (p.y - pelletCenter[1]) ** 2 + (p.z - pelletCenter[2]) ** 2, 0) / Math.max(1, activePellets.length));
  const lowestPelletY = activePellets.reduce((min, p) => Math.min(min, p.y), Infinity);

  sim.startRotation(1);
  const rotationStart = sim.timeS;
  const rotationWall = performance.now();
  let rotationSteps = 0;
  while (sim.phase === "rotating" && sim.timeS - rotationStart < rotationS) {
    sim.step();
    rotationSteps++;
  }
  const rotationMs = performance.now() - rotationWall;
  const summary = summarize(sim, (performance.now() - wallStart) / 1000);
  const result = {
    collider,
    pelletsPlaced: sim.particles.filter((p) => p.info.kind === "pellet").length,
    debrisPlaced: sim.particles.filter((p) => p.info.kind === "debris").length,
    placementWarnings: sim.placementWarnings.length,
    colliders,
    pelletColliders,
    debrisColliders,
    settlingWallS: settleMs / 1000,
    settlingMsPerStep: settleMs / settleSteps,
    settledPelletSpeedMax: sim.maxParticleSpeed(),
    settledPelletSpreadMm: spread * 1000,
    lowestPelletYMm: lowestPelletY * 1000,
    settledDrumAngleDeg: settled.actualAngleDeg,
    rotationObservedS: sim.timeS - rotationStart,
    rotationSteps,
    rotationWallS: rotationMs / 1000,
    rotationMsPerStep: rotationSteps ? rotationMs / rotationSteps : null,
    finalDrumAngleDeg: sim.snapshot().actualAngleDeg,
    singlePelletRewards: summary.results.singlePelletRewards,
    missedRewards: summary.results.missedRewards,
    multiplePelletCycles: summary.results.multiplePelletCycles,
    stalledCycles: summary.results.stalledCycles,
    maxPenetrationMm: summary.results.maxPenetrationMm,
    disabledParticles: sim.particles.filter((p) => p.disabled).length,
    stallEvents: sim.stallEvents.length,
    peakContactResistanceMicroNm: summary.torque.peakContactResistanceTorqueNm * 1e6,
    totalWallS: (performance.now() - wallStart) / 1000,
    settledPelletPositionsMm: activePellets.map((p) => [p.x * 1000, p.y * 1000, p.z * 1000]),
  };
  results.push(result);
  const { settledPelletPositionsMm, ...printable } = result;
  void settledPelletPositionsMm;
  console.log(JSON.stringify(printable));
  fs.mkdirSync(path.resolve("results/jamming/hybrid"), { recursive: true });
  fs.writeFileSync(path.resolve("results/jamming/hybrid/pellet-collider-comparison.json"), JSON.stringify({ generated: new Date().toISOString(), pelletCount, debrisCount, rotationS, results }, null, 2));
  sim.free();
}
