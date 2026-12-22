import fs from "node:fs";
import path from "node:path";
import RAPIER from "@dimforge/rapier3d-compat";
import { DispenserSimulation, initRapier } from "../../../src/core/simulation.ts";
import { browserParams } from "../../../src/cli/architecture-benchmark.ts";
import { summarize } from "../../../src/core/runner.ts";
import { sphereSurfaceClearance, toSurfaceFrame, worldSpheres } from "../../../src/core/jamming/geometry.ts";

const pair = process.argv[2] ?? "Crowned - Loose Fit";
const configuration = process.argv[3] ?? "fixed";
const kinematic = configuration !== "fixed";
const zeroForce = process.argv[4] === "zero";
const limitS = 120;
const sampleIntervalS = 0.01;
const outDir = path.dirname(new URL(import.meta.url).pathname);

await initRapier();
const { params, geometry } = browserParams(pair, {
  pelletCount: 15,
  debrisCount: 100,
  hybridJamming: false,
  seed: 1,
  settleTimeS: 0.5,
  pelletCollider: "spheres-38",
  heuristicDebrisResistance: true,
  ...(zeroForce ? { heuristicForceN: 0 } : {}),
  indexes: 1,
  ...(kinematic ? { contactNaturalFrequency: 8000 } : { hopperConfiguration: "legacy" as const }),
});

const sim = new DispenserSimulation(geometry, params);
if (kinematic) {
  for (const collider of sim.hopperColliders) {
    collider.parent()?.setBodyType(RAPIER.RigidBodyType.KinematicPositionBased, true);
  }
}

const hopperBody = () => sim.hopperColliders[0].parent();
const bodyType = () => {
  const body = hopperBody();
  if (!body) return "missing";
  if (body.isFixed()) return "fixed";
  if (body.isKinematic()) return "stationary kinematic, position-based";
  return "dynamic";
};
const initialPosition = { ...hopperBody()!.translation() };
const initialType = bodyType();
const stored = sim.world.integrationParameters as unknown as Record<string, number>;
const softness = {
  contactNaturalFrequencyHz: stored.contact_natural_frequency,
  staticContactNaturalFrequencyHz: stored.contact_natural_frequency_static ?? null,
};

interface Observation {
  timeS: number;
  id: number;
  invalidCandidate: boolean;
  penetrationUm: number;
  centreInside: boolean;
  surface: string;
  exited: boolean;
}

const observations: Observation[] = [];
const confinementSamples: { timeS: number; eligible: number; invalid: number }[] = [];
let nextAuditS = 0;
let auditSamples = 0;
let auditMs = 0;
let maximumHopperDisplacementM = 0;

function audit() {
  const started = performance.now();
  const model = sim.heuristicResistance;
  const invalidIds = new Set(model.fragments.filter((fragment) => fragment.status === "invalid").map((fragment) => fragment.id));
  confinementSamples.push({ timeS: sim.timeS, eligible: model.eligibleFragments, invalid: model.invalidCandidates });
  const exited = new Set(sim.crossings.filter((crossing) => crossing.kind === "debris").map((crossing) => crossing.id));
  const { drum, hopper } = sim.engineering.surfaces();
  const position = hopperBody()!.translation();
  maximumHopperDisplacementM = Math.max(
    maximumHopperDisplacementM,
    Math.hypot(position.x - initialPosition.x, position.y - initialPosition.y, position.z - initialPosition.z),
  );
  for (const particle of sim.particles) {
    if (particle.info.kind !== "debris") continue;
    const t = particle.body.translation();
    const r = particle.body.rotation();
    const spheres = worldSpheres({
      id: particle.info.id,
      kind: "debris",
      position: [t.x, t.y, t.z],
      rotation: [r.x, r.y, r.z, r.w],
      spheres: particle.info.spheres,
      massKg: particle.info.massKg,
    });
    let penetrationM = 0;
    let centreInside = false;
    let surface = "";
    for (const sphere of spheres) {
      for (const [name, geometrySurface] of [["drum", drum], ["hopper", hopper]] as const) {
        const query = sphereSurfaceClearance(geometrySurface, sphere.center, sphere.radius, 0.01);
        if (query && -query.clearance > penetrationM) {
          penetrationM = -query.clearance;
          surface = name;
        }
        const local = toSurfaceFrame(geometrySurface, sphere.center);
        const lo = geometrySurface.index.boundsMin;
        const hi = geometrySurface.index.boundsMax;
        const outsideBounds = local[0] < lo[0] || local[1] < lo[1] || local[2] < lo[2] || local[0] > hi[0] || local[1] > hi[1] || local[2] > hi[2];
        if (!outsideBounds && geometrySurface.index.insideAlongRay(local[0], local[1], local[2])) centreInside = true;
      }
    }
    observations.push({
      timeS: sim.timeS,
      id: particle.info.id,
      invalidCandidate: invalidIds.has(particle.info.id),
      penetrationUm: penetrationM * 1e6,
      centreInside,
      surface,
      exited: exited.has(particle.info.id),
    });
  }
  auditSamples++;
  auditMs += performance.now() - started;
}

const started = performance.now();
const elapsed = () => (performance.now() - started) / 1000;
sim.startSettling();
while (sim.timeS < params.settleTimeS - 1e-12 && elapsed() <= limitS) {
  sim.step();
  if (sim.timeS + 1e-12 >= nextAuditS) {
    audit();
    nextAuditS = sim.timeS + sampleIntervalS;
  }
}
if (sim.phase === "settling" && sim.timeS >= params.settleTimeS - 1e-12) sim.saveSettledState();
if (elapsed() <= limitS && sim.phase === "settled") sim.startRotation(1);
while (sim.phase === "rotating" && elapsed() <= limitS) {
  sim.step();
  if (sim.timeS + 1e-12 >= nextAuditS) {
    audit();
    nextAuditS = sim.timeS + sampleIntervalS;
  }
}

const wallS = elapsed();
const incomplete = sim.phase !== "finished";
const summary = summarize(sim, wallS);

function quantile(values: number[], q: number): number | null {
  if (!values.length) return null;
  const sorted = [...values].sort((a, b) => a - b);
  const position = q * (sorted.length - 1);
  const lower = Math.floor(position);
  const upper = Math.ceil(position);
  return sorted[lower] + (sorted[upper] - sorted[lower]) * (position - lower);
}

const bins = [
  { label: "0–10 µm", min: 0, max: 10 },
  { label: "10–20 µm", min: 10, max: 20 },
  { label: "20–50 µm", min: 20, max: 50 },
  { label: "50–100 µm", min: 50, max: 100 },
  { label: "100–250 µm", min: 100, max: 250 },
  { label: "250–500 µm", min: 250, max: 500 },
  { label: "500–1000 µm", min: 500, max: 1000 },
  { label: ">1000 µm", min: 1000, max: Infinity },
];

function distribution(rows: Observation[]) {
  const depths = rows.map((row) => row.penetrationUm);
  return {
    observations: rows.length,
    minimumUm: depths.length ? Math.min(...depths) : null,
    percentile25Um: quantile(depths, 0.25),
    medianUm: quantile(depths, 0.5),
    percentile75Um: quantile(depths, 0.75),
    percentile95Um: quantile(depths, 0.95),
    maximumUm: depths.length ? Math.max(...depths) : null,
    sphereCentreInsideSolid: rows.filter((row) => row.centreInside).length,
    penetratingDrum: rows.filter((row) => row.surface === "drum").length,
    penetratingHopper: rows.filter((row) => row.surface === "hopper").length,
    bins: Object.fromEntries(
      bins.map((bin, index) => [
        bin.label,
        rows.filter((row) => (index === 0 ? row.penetrationUm >= 0 && row.penetrationUm <= 10 : row.penetrationUm > bin.min && (bin.max === Infinity || row.penetrationUm <= bin.max))).length,
      ]),
    ),
  };
}

const finalTime = observations.length ? Math.max(...observations.map((row) => row.timeS)) : 0;
const finalRows = observations.filter((row) => Math.abs(row.timeS - finalTime) < 1e-9);
const penetrating = observations.filter((row) => row.penetrationUm > 0);
const invalidObservations = observations.filter((row) => row.invalidCandidate);
const outcomes = summary.debrisOutcomes;
const outcomeById = new Map(outcomes.fragments.map((fragment) => [fragment.id, fragment]));
const finalInvalidIds = sim.heuristicResistance.fragments.filter((fragment) => fragment.status === "invalid").map((fragment) => fragment.id);
const finalInvalidRows = finalRows.filter((row) => row.invalidCandidate);

const finalInvalidByOutcome: Record<string, number> = {};
for (const id of finalInvalidIds) {
  const outcome = outcomeById.get(id)?.outcome ?? "missing";
  finalInvalidByOutcome[outcome] = (finalInvalidByOutcome[outcome] ?? 0) + 1;
}
const invalidOutcomeFragments = outcomes.fragments.filter((fragment) => fragment.outcome === "invalid");
const invalidOutcomeByReason: Record<string, number> = {};
for (const fragment of invalidOutcomeFragments) {
  const reason = fragment.reason.startsWith("sphere centre inside")
    ? `sphere centre inside ${fragment.reason.split(" ")[3]}`
    : fragment.reason;
  invalidOutcomeByReason[reason] = (invalidOutcomeByReason[reason] ?? 0) + 1;
}
const invalidOutcomeIds = new Set(invalidOutcomeFragments.map((fragment) => fragment.id));
const finalInvalidSet = new Set(finalInvalidIds);
const eligibleValues = confinementSamples.map((sample) => sample.eligible);
const invalidValues = confinementSamples.map((sample) => sample.invalid);
const rotationSamples = confinementSamples.filter((sample) => sim.rotationStartS !== null && sample.timeS >= sim.rotationStartS - 1e-9);
const mean = (values: number[]) => (values.length ? values.reduce((a, b) => a + b, 0) / values.length : null);

const result = {
  pair,
  configuration: kinematic ? "stationary kinematic hopper, contact frequency 8 kHz" : "fixed hopper, existing contact frequency",
  effectiveForceN: sim.heuristicResistance.forceN,
  peakAppliedHeuristicResistanceMicroNm: sim.heuristicResistance.peakAppliedResistanceNm * 1e6,
  singulation: {
    successfulDispenses: summary.singulation.successfulDispenses,
    attemptedCycles: summary.singulation.attemptedCycles,
    misses: summary.singulation.misses,
    doubleDispenses: summary.singulation.doubleDispenses,
    dispensingEfficiency: summary.singulation.dispensingEfficiency,
  },
  stalls: sim.stallEvents.length,
  crossedBottomIncludingUncertain: outcomes.outcomes.debrisOutlet.count + outcomes.outcomes.rewardOutlet.count + (outcomes.outcomes.uncertainClearance?.count ?? 0),
  hybridJamming: params.hybridJamming,
  heuristicDebrisResistance: params.heuristicDebrisResistance,
  pellets: 15,
  debris: 100,
  seed: 1,
  pelletCollider: "spheres-38",
  timestepS: params.timestepS,
  hopperBodyTypeAtStart: initialType,
  hopperBodyTypeAtEnd: bodyType(),
  maximumHopperDisplacementM,
  contactNaturalFrequencyParamHz: params.contactNaturalFrequency,
  storedSoftness: softness,
  phase: sim.phase,
  incomplete,
  wallSIncludingAudit: wallS,
  auditS: auditMs / 1000,
  simulationWallSExcludingAudit: wallS - auditMs / 1000,
  runtime: incomplete && wallS > limitS ? `>${limitS} s` : `${(wallS - auditMs / 1000).toFixed(1)} s`,
  auditSampleIntervalS: sampleIntervalS,
  auditSamples,
  penetrationDefinition: "Largest overlap of any collision sphere of a debris fragment with the drum or hopper surface. Distributions include observations with positive overlap.",
  allDebrisPenetration: distribution(penetrating),
  allDebrisPenetrationAtFinish: distribution(finalRows.filter((row) => row.penetrationUm > 0)),
  invalidCandidatePenetration: distribution(invalidObservations),
  invalidCandidatePenetrationAtFinish: distribution(finalInvalidRows),
  confinement: {
    samples: confinementSamples.length,
    peakEligibleFragments: Math.max(0, ...eligibleValues),
    meanEligibleFragments: mean(eligibleValues),
    meanEligibleFragmentsDuringRotation: mean(rotationSamples.map((sample) => sample.eligible)),
    eligibleFragmentsAtFinish: sim.heuristicResistance.eligibleFragments,
    peakInvalidCandidates: Math.max(0, ...invalidValues),
    meanInvalidCandidates: mean(invalidValues),
    meanInvalidCandidatesDuringRotation: mean(rotationSamples.map((sample) => sample.invalid)),
    invalidCandidatesAtFinish: sim.heuristicResistance.invalidCandidates,
    confinedFragmentExposureFragmentS: sim.resistanceMetrics().confinedFragmentExposureFragmentS,
  },
  maximumPenetrationMm: summary.results.maxPenetrationMm,
  debrisOutcomes: Object.fromEntries(Object.entries(outcomes.outcomes).map(([key, value]) => [key, value.count])),
  debrisCleared: outcomes.cleared.count,
  countComparison: {
    finalInvalidCandidates: finalInvalidIds.length,
    numericallyInvalidDebrisOutcomes: invalidOutcomeFragments.length,
    finalInvalidCandidatesByDebrisOutcome: finalInvalidByOutcome,
    numericallyInvalidDebrisOutcomesByReason: invalidOutcomeByReason,
    inBoth: [...finalInvalidSet].filter((id) => invalidOutcomeIds.has(id)).length,
    finalInvalidCandidatesOnly: [...finalInvalidSet].filter((id) => !invalidOutcomeIds.has(id)).sort((a, b) => a - b),
    numericallyInvalidOnly: [...invalidOutcomeIds].filter((id) => !finalInvalidSet.has(id)).sort((a, b) => a - b),
    finalInvalidCandidatesWithSphereCentreInsideAtFinish: finalInvalidRows.filter((row) => row.centreInside).length,
    fragmentsThatExitedBottomAndWereEverInvalidCandidates: [
      ...new Set(observations.filter((row) => row.invalidCandidate && row.exited).map((row) => row.id)),
    ].length,
    latchedSphereCentreInsideSolid: [...sim.engineering.penetratedIds.entries()].map(([id, hit]) => ({
      id,
      ...hit,
      outcome: outcomeById.get(id)?.outcome ?? null,
      finalInvalidCandidate: finalInvalidSet.has(id),
    })),
  },
  resistanceMetrics: sim.resistanceMetrics(),
  finalAngleDeg: (sim.actualAngle * 180) / Math.PI,
};

const slug = pair.toLowerCase().replace(/[^a-z0-9]+/g, "-");
fs.writeFileSync(path.join(outDir, `hopper-${configuration}${zeroForce ? "-zero-force" : ""}-${slug}-reclassified.json`), JSON.stringify(result, null, 2) + "\n");
console.log(JSON.stringify(result, null, 2));
sim.free();
