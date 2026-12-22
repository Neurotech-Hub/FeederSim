import fs from "node:fs";
import path from "node:path";
import { DispenserSimulation, initRapier } from "/Users/mattgaidica/Documents/Software/FED4-FeederSim/rapier/src/core/simulation.ts";
import { browserParams } from "/Users/mattgaidica/Documents/Software/FED4-FeederSim/rapier/src/cli/architecture-benchmark.ts";
import { summarize } from "/Users/mattgaidica/Documents/Software/FED4-FeederSim/rapier/src/core/runner.ts";

const pair = process.argv[2];
const enabled = process.argv[3] === "on";
const pellets = Number(process.argv[4] ?? 15);
const collider = process.argv[5] ?? "spheres-38";
const limitS = 120;
const outDir = "/Users/mattgaidica/Documents/Software/FED4-FeederSim/rapier/results/engineering/heuristic-resistance";
fs.mkdirSync(outDir, { recursive: true });

await initRapier();
const { params, geometry } = browserParams(pair, {
  pelletCount: pellets,
  debrisCount: 100,
  hybridJamming: false,
  seed: 1,
  settleTimeS: 0.5,
  pelletCollider: collider as any,
  heuristicDebrisResistance: enabled,
  indexes: 1,
});
const started = performance.now();
const elapsed = () => (performance.now() - started) / 1000;
const sim = new DispenserSimulation(geometry, params);
sim.startSettling();
while (sim.timeS < params.settleTimeS - 1e-12 && elapsed() <= limitS) sim.step();
if (sim.phase === "settling" && sim.timeS >= params.settleTimeS - 1e-12) sim.saveSettledState();
if (elapsed() <= limitS && sim.phase === "settled") sim.startRotation(1);
while (sim.phase === "rotating" && elapsed() <= limitS) sim.step();
const wallS = elapsed();
const incomplete = sim.phase !== "finished";
const summary = summarize(sim, wallS);
const samples = sim.torqueSamples.filter((s) => sim.rotationStartS === null || s.timeS >= sim.rotationStartS);
const peak = (values: number[]) => values.reduce((m, v) => Math.max(m, v), 0);
const slug = pair.toLowerCase().replace(/[^a-z0-9]+/g, "-");
const result = {
  pair,
  model: enabled ? "on" : "off",
  pellets,
  debris: 100,
  seed: 1,
  pelletCollider: collider,
  phase: sim.phase,
  incomplete,
  wallS,
  runtime: incomplete && wallS > limitS ? `>${limitS} s` : `${wallS.toFixed(1)} s`,
  simulatedTimeS: sim.timeS,
  peakMotorTorqueMicroNm: peak(samples.map((s) => Math.abs(s.motorTorqueNm))) * 1e6,
  peakTotalResistanceMicroNm: peak(samples.map((s) => Math.abs(s.contactResistanceTorqueNm))) * 1e6,
  peakHeuristicResistanceMicroNm: peak(samples.map((s) => Math.abs(s.heuristicResistanceNm ?? 0))) * 1e6,
  peakBudgetMicroNm: peak(samples.map((s) => s.heuristicBudgetNm ?? 0)) * 1e6,
  peakRapierResidualMicroNm: peak(samples.map((s) => Math.abs(s.rapierResidualResistanceNm ?? s.contactResistanceTorqueNm))) * 1e6,
  peakConfinedFragments: peak(samples.map((s) => s.confinedFragments ?? 0)),
  peakInvalidCandidates: peak(samples.map((s) => s.invalidConfinementCandidates ?? 0)),
  finalAngleDeg: (sim.actualAngle * 180) / Math.PI,
  commandedAngleDeg: (sim.commandedAngle * 180) / Math.PI,
  stalls: sim.stallEvents.length,
  torqueLimitedStall: summary.obstruction ? (summary as any).obstruction.torqueLimitedStall : sim.obstructionReport().torqueLimitedStall,
  singlePelletSuccess: incomplete ? "incomplete" : `${summary.singulation.successfulDispenses}/${summary.singulation.attemptedCycles}`,
  debrisCleared: summary.debrisOutcomes.cleared.count,
  debrisOutcomes: Object.fromEntries(Object.entries(summary.debrisOutcomes.outcomes).map(([k, v]) => [k, v.count])),
  outletCounts: summary.outletCounts,
  heuristic: (summary as any).heuristicResistance
    ? { ...((summary as any).heuristicResistance), fragmentStatus: undefined }
    : null,
  heuristicQueryMs: enabled ? sim.heuristicResistance.queryMs : 0,
  resistanceMetrics: summary.torque.cumulative,
};
const file = path.join(outDir, `${slug}-p${pellets}-${collider}-${enabled ? "on" : "off"}.json`);
fs.writeFileSync(file, JSON.stringify(result, null, 2) + "\n");
console.log(JSON.stringify(result));
sim.free();
