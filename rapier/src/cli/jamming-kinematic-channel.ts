/**
 * Repeat the single-sphere jamming benchmark at 8,000 Hz with the channel
 * attached to a stationary kinematic body, so the sphere–channel contact uses
 * the same contact softness as the piston–sphere contact.
 *
 * The fixed-channel cases at 8,000 Hz are repeated alongside for comparison.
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
const FREQUENCY_HZ = 8000;

await initRapier();

const results = [];
for (const kinematicChannel of [true, false]) {
  const channel = kinematicChannel ? "stationary kinematic channel" : "fixed channel";
  results.push(
    await runCase({
      name: `Negative control, no sphere, controller load, ${FREQUENCY_HZ} Hz, ${channel}`,
      includeSphere: false,
      forceN: CONTROLLER_FORCE_N,
      frequencyHz: FREQUENCY_HZ,
      kinematicChannel,
    }),
    await runCase({
      name: `0.3 mm sphere, controller load, ${FREQUENCY_HZ} Hz, ${channel}`,
      includeSphere: true,
      forceN: CONTROLLER_FORCE_N,
      frequencyHz: FREQUENCY_HZ,
      kinematicChannel,
    }),
    await runCase({
      name: `0.3 mm sphere, motor torque limit load, ${FREQUENCY_HZ} Hz, ${channel}`,
      includeSphere: true,
      forceN: LIMIT_FORCE_N,
      frequencyHz: FREQUENCY_HZ,
      kinematicChannel,
    }),
  );
}

const report = {
  generated: new Date().toISOString(),
  description:
    "Original single-sphere jamming benchmark repeated at a contact natural frequency of 8,000 Hz. The channel is attached to a stationary kinematic position-based body so sphere–channel contacts use contact_softness. Fixed-channel cases at the same frequency are included for comparison.",
  contactNaturalFrequencyHz: FREQUENCY_HZ,
  acceptance:
    "The 300 µm sphere cannot pass through the 132 µm gap, the piston remains stopped for at least 0.5 s under sustained force, and overlap stays below 10 µm.",
  results,
};

const outDir = path.resolve("results/jamming");
fs.mkdirSync(outDir, { recursive: true });
fs.writeFileSync(path.join(outDir, "kinematic-channel-8000hz.json"), JSON.stringify(report, null, 2));

for (const r of results) {
  console.log(
    [
      r.name,
      r.outcome,
      `channel ${r.channelBodyType}, displacement ${r.channelMaximumDisplacementUm.toFixed(6)} µm`,
      `piston ${r.pistonStartMm.toFixed(3)} -> ${r.pistonFinalMm.toFixed(3)} mm`,
      r.sphereFinalMm ? `sphere final x ${r.sphereFinalMm.x.toFixed(4)} mm, y ${r.sphereFinalMm.y.toFixed(4)} mm` : "",
      `local gap at final sphere ${r.localGapAtFinalSpherePositionMm === null ? "n/a" : r.localGapAtFinalSpherePositionMm.toFixed(4)} mm`,
      `max channel overlap over floor ${r.maximumOverlapWhileOverFloorUm.toFixed(3)} µm`,
      `max piston-sphere overlap ${r.maximumPistonSphereOverlapUm.toFixed(3)} µm`,
      `farthest sphere x over floor ${r.farthestSphereXWhileOverFloorMm === null ? "n/a" : r.farthestSphereXWhileOverFloorMm.toFixed(4)} mm`,
      `passed minimum-gap section ${r.spherePassedThroughMinimumGapSection}`,
      `stopped final 0.5 s ${r.stoppedForFinalHalfSecond}`,
      `final 0.5 s piston displacement ${r.pistonDisplacementDuringFinalHalfSecondUm.toFixed(3)} µm`,
      `peak piston-sphere force ${r.peakPistonSphereForceN.toExponential(4)} N`,
      `peak sphere-channel force ${r.peakSphereChannelForceN.toExponential(4)} N`,
      `mean final piston-sphere force ${r.meanPistonSphereForceDuringFinalHalfSecondN.toExponential(4)} N`,
      `mean final sphere-channel force ${r.meanSphereChannelForceDuringFinalHalfSecondN.toExponential(4)} N`,
      `final overlap ${r.maximumOverlapDuringFinalHalfSecondUm.toFixed(3)} µm`,
      `initial overlap ${JSON.stringify(r.initialOverlapUm)}`,
      `mass ${r.sphereMassKg}`,
      `unstable ${r.unstable}`,
      `runtime ${r.runtimeMs.toFixed(0)} ms`,
    ]
      .filter(Boolean)
      .join(" | "),
  );
}
console.log(`gap equals sphere diameter at x = ${results[1].gapWhereChannelHeightEqualsSphereDiameterMm.toFixed(4)} mm`);
