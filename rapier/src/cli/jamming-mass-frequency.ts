/**
 * Mass and contact-frequency sweep of the single-sphere jamming benchmark.
 * The channel is a stationary kinematic body, so sphere–channel contacts and
 * piston–sphere contacts use the same contact softness.
 *
 * Requested combinations:
 *   8,000 Hz with sphere mass ×100 and ×10,000
 *   80,000 Hz and 800,000 Hz with the physical sphere mass
 * The previous 8,000 Hz physical-mass case is repeated as the baseline.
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
const TIMESTEP = 0.000125;

const combinations = [
  { frequencyHz: 8000, massFactor: 1, label: "baseline" },
  { frequencyHz: 8000, massFactor: 100, label: "mass sensitivity" },
  { frequencyHz: 8000, massFactor: 10000, label: "mass sensitivity" },
  { frequencyHz: 80000, massFactor: 1, label: "frequency sensitivity" },
  { frequencyHz: 800000, massFactor: 1, label: "frequency sensitivity" },
];

await initRapier();

const results = [];
for (const combination of combinations) {
  const tag = `${combination.frequencyHz} Hz, mass ×${combination.massFactor}`;
  const common = {
    frequencyHz: combination.frequencyHz,
    massFactor: combination.massFactor,
    kinematicChannel: true,
  };
  const cases = [
    await runCase({
      ...common,
      name: `Negative control, no sphere, controller load, ${tag}`,
      includeSphere: false,
      forceN: CONTROLLER_FORCE_N,
    }),
    await runCase({
      ...common,
      name: `0.3 mm sphere, controller load, ${tag}`,
      includeSphere: true,
      forceN: CONTROLLER_FORCE_N,
    }),
    await runCase({
      ...common,
      name: `0.3 mm sphere, motor torque limit load, ${tag}`,
      includeSphere: true,
      forceN: LIMIT_FORCE_N,
    }),
  ];
  for (const result of cases) {
    const speeds = result.samples.map((s, i, all) => {
      if (i === 0) return 0;
      const dt = s.timeS - all[i - 1].timeS;
      return dt > 0 ? Math.abs(s.pistonXMm - all[i - 1].pistonXMm) / dt : 0;
    });
    const sphereSpeeds = result.samples.map((s, i, all) => {
      if (i === 0 || s.sphereXMm === null || all[i - 1].sphereXMm === null) return 0;
      const dt = s.timeS - all[i - 1].timeS;
      const dx = s.sphereXMm - (all[i - 1].sphereXMm as number);
      const dy = (s.sphereYMm ?? 0) - (all[i - 1].sphereYMm ?? 0);
      return dt > 0 ? Math.hypot(dx, dy) / dt : 0;
    });
    results.push({
      sweep: combination.label,
      ...result,
      maximumSampledPistonSpeedMmS: Math.max(...speeds),
      maximumSampledSphereSpeedMmS: Math.max(...sphereSpeeds),
      timestepS: TIMESTEP,
      timestepRelativeToContactPeriod: TIMESTEP * combination.frequencyHz,
    });
  }
}

const report = {
  generated: new Date().toISOString(),
  description:
    "Single-sphere jamming benchmark with a stationary kinematic channel. Sphere mass is multiplied by 100 and 10,000 at 8,000 Hz, and contact frequency is raised to 80,000 Hz and 800,000 Hz at the physical sphere mass. Timestep, solver iterations, and allowed linear error are unchanged.",
  settings: {
    timestepS: TIMESTEP,
    solverIterations: defaultParams.solverIterations,
    internalPgsIterations: defaultParams.internalPgsIterations,
    allowedLinearErrorUm: defaultParams.normalizedAllowedLinearError * defaultParams.lengthUnitM * 1e6,
    channel: "stationary kinematic, position-based",
    productionMassChanged: false,
  },
  acceptance:
    "The 300 µm sphere cannot pass through the 132 µm gap, the piston remains stopped for at least 0.5 s under sustained force, and overlap stays below 10 µm.",
  results,
};

const outDir = path.resolve("results/jamming");
fs.mkdirSync(outDir, { recursive: true });
fs.writeFileSync(path.join(outDir, "mass-frequency-sweep.json"), JSON.stringify(report, null, 2));

for (const r of results) {
  console.log(
    [
      r.name,
      r.outcome,
      `mass ${r.sphereMassKg}`,
      `piston ${r.pistonStartMm.toFixed(3)} -> ${r.pistonFinalMm.toFixed(3)} mm`,
      r.sphereFinalMm ? `sphere final x ${r.sphereFinalMm.x.toFixed(4)}, y ${r.sphereFinalMm.y.toFixed(4)} mm` : "",
      `gap at final sphere ${r.localGapAtFinalSpherePositionMm === null ? "n/a" : r.localGapAtFinalSpherePositionMm.toFixed(4)} mm`,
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
      `channel motion ${r.channelMaximumDisplacementUm.toFixed(6)} µm`,
      `max piston speed ${r.maximumSampledPistonSpeedMmS.toFixed(3)} mm/s`,
      `max sphere speed ${r.maximumSampledSphereSpeedMmS.toFixed(3)} mm/s`,
      `unstable ${r.unstable}`,
      `runtime ${r.runtimeMs.toFixed(0)} ms`,
    ]
      .filter(Boolean)
      .join(" | "),
  );
}
