/**
 * Settle the loaded Failure Mode simulation once and save the Rapier snapshot
 * together with particle poses and geometry, so diagnostic runs can reuse it.
 */
import fs from "node:fs";
import path from "node:path";
import { DispenserSimulation, initRapier } from "../core/simulation";
import { mergeParams, benchmarkCases } from "../core/params";
import { parseStl } from "../core/stl";
import { settleSimulation } from "../core/runner";

const load = (file: string) => {
  const bytes = fs.readFileSync(file);
  return parseStl(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer, path.basename(file), "mm");
};
const pair = JSON.parse(fs.readFileSync(path.resolve("../3d/Failure Mode/pair.json"), "utf8"));
const params = mergeParams({
  ...pair.settings,
  pelletCount: benchmarkCases.loaded.params.pelletCount,
  debrisCount: 300,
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
const started = performance.now();
const sim = new DispenserSimulation(geometry, params);
console.log(`constructed ${sim.particles.length} particles`);
sim.startSettling();
const steps = Math.ceil(params.settleTimeS / params.timestepS);
for (let i = 0; i < steps; i++) {
  sim.step();
  if ((i + 1) % 800 === 0) console.log(`settling step ${i + 1}/${steps}, simulated ${sim.timeS.toFixed(3)} s, wall ${((performance.now() - started) / 1000).toFixed(1)} s`);
}
sim.saveSettledState();

const directory = path.resolve("results/jamming/hybrid/settled");
fs.mkdirSync(directory, { recursive: true });
const snapshot = sim.settledSnapshot;
if (!snapshot) throw new Error("The settled Rapier snapshot was not created.");
fs.writeFileSync(path.join(directory, "failure-mode-loaded.rapier"), snapshot);

const state = sim.snapshot();
const descriptions = sim.particleDescriptions();
const particles = descriptions.map((description, i) => ({
  ...description,
  disabled: sim.particles[i].disabled,
  position: [state.particles[i * 7], state.particles[i * 7 + 1], state.particles[i * 7 + 2]],
  rotation: [state.particles[i * 7 + 3], state.particles[i * 7 + 4], state.particles[i * 7 + 5], state.particles[i * 7 + 6]],
}));
fs.writeFileSync(path.join(directory, "failure-mode-loaded.json"), JSON.stringify({
  generated: new Date().toISOString(),
  geometry: "3d/Failure Mode",
  parameters: params,
  timeS: state.timeS,
  drumAngleDeg: state.actualAngleDeg,
  rotorRotation: state.rotorRotation,
  placementWarnings: sim.placementWarnings,
  settlingWallTimeS: (performance.now() - started) / 1000,
  snapshotFile: "failure-mode-loaded.rapier",
  particles,
}, null, 2));
console.log(`saved settled snapshot after ${((performance.now() - started) / 1000).toFixed(1)} s; particles ${particles.length}; snapshot bytes ${snapshot.byteLength}`);
sim.free();
void settleSimulation;
