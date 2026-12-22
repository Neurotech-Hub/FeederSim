/**
 * Stage 3 feasibility test.
 *
 * Physical sphere mass, stationary kinematic channel, and 800 kHz contact frequency.
 * Solver iterations, internal PGS iterations, and timestep are varied separately
 * around the baseline of 8 solver iterations, 2 internal PGS iterations, and 125 µs.
 */
import fs from "node:fs";
import path from "node:path";
import { defaultParams } from "../core/params";
import { initRapier } from "../core/simulation";
import { runCase } from "./jamming";

const DRUM_RADIUS_M = 0.007;
const CONTROLLER_TORQUE_NM = 0.02 * 0.35 + 0.0008 * ((15 * 2 * Math.PI) / 60);
const CONTROLLER_FORCE_N = CONTROLLER_TORQUE_NM / DRUM_RADIUS_M;
const LIMIT_FORCE_N = defaultParams.torqueLimitNm / DRUM_RADIUS_M;
const FREQUENCY_HZ = 800_000;

const BASE = { solverIterations: 8, internalPgsIterations: 2, timestepS: 0.000125 };

const variants = [
  { sweep: "baseline", ...BASE },
  { sweep: "solver iterations", ...BASE, solverIterations: 32 },
  { sweep: "solver iterations", ...BASE, solverIterations: 128 },
  { sweep: "internal PGS iterations", ...BASE, internalPgsIterations: 8 },
  { sweep: "internal PGS iterations", ...BASE, internalPgsIterations: 32 },
  { sweep: "timestep", ...BASE, timestepS: 0.00003125 },
  { sweep: "timestep", ...BASE, timestepS: 0.0000078125 },
];

await initRapier();

const results = [];
for (const variant of variants) {
  const tag = `${variant.sweep}: solver ${variant.solverIterations}, PGS ${variant.internalPgsIterations}, timestep ${(variant.timestepS * 1e6).toFixed(4)} µs`;
  const common = {
    frequencyHz: FREQUENCY_HZ,
    massFactor: 1,
    kinematicChannel: true,
    solverIterations: variant.solverIterations,
    internalPgsIterations: variant.internalPgsIterations,
    timestepS: variant.timestepS,
  };
  const cases = [
    await runCase({ ...common, name: `Negative control, no sphere, controller load, ${tag}`, includeSphere: false, forceN: CONTROLLER_FORCE_N }),
    await runCase({ ...common, name: `0.3 mm sphere, controller load, ${tag}`, includeSphere: true, forceN: CONTROLLER_FORCE_N }),
    await runCase({ ...common, name: `0.3 mm sphere, motor torque limit load, ${tag}`, includeSphere: true, forceN: LIMIT_FORCE_N }),
  ];
  for (const result of cases) results.push({ sweep: variant.sweep, ...result });
}

const report = {
  generated: new Date().toISOString(),
  stage: 3,
  description:
    "Final feasibility sweep of the single-sphere jamming benchmark with the physical sphere mass, a stationary kinematic channel, and an 800 kHz contact natural frequency. Solver iterations, internal PGS iterations, and timestep are varied one at a time.",
  settings: {
    contactNaturalFrequencyHz: FREQUENCY_HZ,
    sphereMassFactor: 1,
    channel: "stationary kinematic, position-based",
    allowedLinearErrorUm: defaultParams.normalizedAllowedLinearError * defaultParams.lengthUnitM * 1e6,
    baseline: BASE,
  },
  acceptance:
    "The 300 µm sphere cannot pass through the 132 µm gap, the piston remains stopped for at least 0.5 s under sustained force, overlap stays below 10 µm, and the actuator load is opposed by contact force transmitted through the sphere.",
  results,
};

const outDir = path.resolve("results/jamming");
fs.mkdirSync(outDir, { recursive: true });
fs.writeFileSync(path.join(outDir, "stage-3.json"), JSON.stringify(report, null, 2));

for (const r of results) {
  console.log(
    [
      r.name,
      r.outcome,
      `piston ${r.pistonStartMm.toFixed(3)} -> ${r.pistonFinalMm.toFixed(3)} mm`,
      r.sphereFinalMm ? `sphere final x ${r.sphereFinalMm.x.toFixed(4)}, y ${r.sphereFinalMm.y.toFixed(4)} mm` : "",
      `channel overlap ${r.maximumOverlapWhileOverFloorUm.toFixed(3)} µm`,
      `piston-sphere overlap ${r.maximumPistonSphereOverlapUm.toFixed(3)} µm`,
      `final-half overlap ${r.maximumOverlapDuringFinalHalfSecondUm.toFixed(3)} µm`,
      `passed narrow section ${r.spherePassedThroughMinimumGapSection}`,
      `stopped ${r.stoppedForFinalHalfSecond}`,
      `hold displacement ${r.pistonDisplacementDuringFinalHalfSecondUm.toFixed(3)} µm`,
      `peak piston-sphere ${r.peakPistonSphereForceN.toExponential(4)} N`,
      `peak channel ${r.peakSphereChannelForceN.toExponential(4)} N`,
      `final piston-sphere ${r.meanPistonSphereForceDuringFinalHalfSecondN.toExponential(4)} N`,
      `final channel ${r.meanSphereChannelForceDuringFinalHalfSecondN.toExponential(4)} N`,
      `initial overlap ${JSON.stringify(r.initialOverlapUm)}`,
      `unstable ${r.unstable}`,
      `runtime ${r.runtimeMs.toFixed(0)} ms`,
    ]
      .filter(Boolean)
      .join(" | "),
  );
}
