import fs from "node:fs";
import path from "node:path";
import { DispenserSimulation, initRapier } from "../../../src/core/simulation.ts";
import { browserParams } from "../../../src/cli/architecture-benchmark.ts";
import { summarize } from "../../../src/core/runner.ts";

const pair = process.argv[2] ?? "Failure Mode";
const configuration = process.argv[3];
const limitS = 120;
const outDir = path.dirname(new URL(import.meta.url).pathname);

await initRapier();
const { params, geometry } = browserParams(pair, {
  pelletCount: 15,
  debrisCount: 100,
  hybridJamming: false,
  seed: 1,
  settleTimeS: 0.5,
  pelletCollider: "spheres-38",
  indexes: 1,
  ...(configuration === "legacy" ? { hopperConfiguration: "legacy" as const } : {}),
});
const started = performance.now();
const elapsed = () => (performance.now() - started) / 1000;
const sim = new DispenserSimulation(geometry, params);
const body = sim.hopperColliders[0].parent();
const bodyType = body?.isFixed() ? "fixed" : body?.isKinematic() ? "stationary kinematic, position-based" : "dynamic";
const frequency = sim.world.integrationParameters.contact_natural_frequency;

sim.startSettling();
while (sim.timeS < params.settleTimeS - 1e-12 && elapsed() <= limitS) sim.step();
if (sim.phase === "settling" && sim.timeS >= params.settleTimeS - 1e-12) sim.saveSettledState();
if (elapsed() <= limitS && sim.phase === "settled") sim.startRotation(1);
while (sim.phase === "rotating" && elapsed() <= limitS) sim.step();
const wallS = elapsed();
const incomplete = sim.phase !== "finished";
const summary = summarize(sim, wallS) as any;
const confinement = summary.confinement ?? {};
const result = {
  pair,
  hopperConfiguration: sim.hopperConfiguration,
  hopperBodyType: bodyType,
  contactNaturalFrequencyHz: frequency,
  heuristicDebrisResistance: params.heuristicDebrisResistance === true,
  effectiveForceN: params.heuristicForceN,
  phase: sim.phase,
  runtime: incomplete && wallS > limitS ? `>${limitS} s` : `${wallS.toFixed(1)} s`,
  finalAngleDeg: (sim.actualAngle * 180) / Math.PI,
  stalls: sim.stallEvents.length,
  singlePelletSuccess: `${summary.singulation.successfulDispenses}/${summary.singulation.attemptedCycles}`,
  peakAppliedHeuristicResistanceMicroNm: sim.heuristicResistance.peakAppliedResistanceNm * 1e6,
  confinement: {
    eligibleFragments: confinement.eligibleFragments,
    invalidCandidates: confinement.invalidCandidates,
    peakEligibleFragments: confinement.peakEligibleFragments,
    peakInvalidCandidates: confinement.peakInvalidCandidates,
    resistanceApplied: confinement.resistanceApplied,
    queryMs: confinement.queryMs,
  },
  debrisOutcomes: Object.fromEntries(Object.entries(summary.debrisOutcomes.outcomes).map(([key, value]: [string, any]) => [key, value.count])),
  debrisCleared: summary.debrisOutcomes.cleared.count,
  resistanceMetrics: sim.resistanceMetrics(),
};
const slug = pair.toLowerCase().replace(/[^a-z0-9]+/g, "-");
const tag = configuration === "legacy" ? "legacy" : "default";
fs.writeFileSync(path.join(outDir, `configuration-${tag}-${slug}.json`), JSON.stringify(result, null, 2) + "\n");
console.log(JSON.stringify(result, null, 2));
sim.free();
