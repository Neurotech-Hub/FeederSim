import fs from "node:fs";
import path from "node:path";
import { DispenserSimulation, initRapier } from "../../../src/core/simulation.ts";
import { browserParams } from "../../../src/cli/architecture-benchmark.ts";
import { sphereSurfaceClearance, toSurfaceFrame, worldSpheres } from "../../../src/core/jamming/geometry.ts";

const pair = process.argv[2];
const limitS = 120;
const outDir = path.dirname(new URL(import.meta.url).pathname);
const sampleIntervalS = 0.01;
const toleranceM = 10e-6;

await initRapier();
const { params, geometry } = browserParams(pair, {
  pelletCount: 15,
  debrisCount: 100,
  hybridJamming: false,
  seed: 1,
  settleTimeS: 0.5,
  pelletCollider: "spheres-38",
  heuristicDebrisResistance: true,
  indexes: 1,
});

const started = performance.now();
const elapsed = () => (performance.now() - started) / 1000;
const sim = new DispenserSimulation(geometry, params);

interface Observation {
  timeS: number;
  phase: string;
  id: number;
  reason: string;
  penetrationUm: number;
  centreInside: boolean;
  centreDepthUm: number;
  uncertain: boolean;
  surface: string;
  nearBoth: boolean;
  censoredDepth: boolean;
}

const observations: Observation[] = [];
let nextAuditS = 0;
let auditSamples = 0;

function audit() {
  const model = sim.heuristicResistance;
  const invalid = model.fragments.filter((fragment) => fragment.status === "invalid");
  if (invalid.length === 0) return;
  const { drum, hopper } = sim.engineering.surfaces();
  for (const fragment of invalid) {
    const particle = sim.particles.find((candidate) => candidate.info.id === fragment.id);
    if (!particle) continue;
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
    let centreDepthM = 0;
    let uncertain = false;
    let surface = "";
    let censoredDepth = false;
    let drumClearance = Infinity;
    let hopperClearance = Infinity;
    for (const sphere of spheres) {
      for (const [name, geometrySurface] of [["drum", drum], ["hopper", hopper]] as const) {
        const query = sphereSurfaceClearance(geometrySurface, sphere.center, sphere.radius, 0.01);
        if (!query) continue;
        if (name === "drum") drumClearance = Math.min(drumClearance, query.clearance);
        else hopperClearance = Math.min(hopperClearance, query.clearance);
        if (query.triangle < 0) {
          uncertain = true;
          censoredDepth = true;
        }
        if (-query.clearance > penetrationM) {
          penetrationM = -query.clearance;
          surface = name;
        }
        const local = toSurfaceFrame(geometrySurface, sphere.center);
        const lo = geometrySurface.index.boundsMin;
        const hi = geometrySurface.index.boundsMax;
        const outsideBounds = local[0] < lo[0] || local[1] < lo[1] || local[2] < lo[2] || local[0] > hi[0] || local[1] > hi[1] || local[2] > hi[2];
        if (!outsideBounds && geometrySurface.index.insideAlongRay(local[0], local[1], local[2])) {
          centreInside = true;
          const centreQuery = sphereSurfaceClearance(geometrySurface, sphere.center, 0, 0.01);
          if (centreQuery) centreDepthM = Math.max(centreDepthM, -centreQuery.clearance);
        }
      }
    }
    observations.push({
      timeS: sim.timeS,
      phase: sim.phase,
      id: fragment.id,
      reason: fragment.reason,
      penetrationUm: penetrationM * 1e6,
      centreInside,
      centreDepthUm: centreDepthM * 1e6,
      uncertain: uncertain || fragment.reason === "containment is uncertain",
      surface,
      nearBoth: drumClearance <= 0.000225 && hopperClearance <= 0.000225,
      censoredDepth,
    });
  }
  auditSamples++;
}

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

function quantile(values: number[], q: number): number | null {
  if (!values.length) return null;
  const sorted = [...values].sort((a, b) => a - b);
  const position = q * (sorted.length - 1);
  const lower = Math.floor(position);
  const upper = Math.ceil(position);
  return sorted[lower] + (sorted[upper] - sorted[lower]) * (position - lower);
}

const bins = [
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
    bins: Object.fromEntries(bins.map((bin) => [bin.label, rows.filter((row) => row.penetrationUm > bin.min - 1e-9 && (bin.max === Infinity || row.penetrationUm <= bin.max)).length])),
  };
}

function classify(rows: Observation[]) {
  const centreInside = rows.filter((row) => row.centreInside);
  const surfaceOnly = rows.filter((row) => !row.centreInside && !row.uncertain);
  const uncertain = rows.filter((row) => !row.centreInside && row.uncertain);
  const ids = new Set(rows.map((row) => row.id));
  const embeddedIds = new Set(centreInside.map((row) => row.id));
  const surfaceOnlyIds = new Set([...ids].filter((id) => !embeddedIds.has(id) && rows.some((row) => row.id === id && !row.centreInside && !row.uncertain)));
  return {
    observations: rows.length,
    sphereCentreInsideSolid: centreInside.length,
    surfacePenetrationBeyond10umWithCentreOutside: surfaceOnly.length,
    uncertainContainment: uncertain.length,
    uniqueFragments: ids.size,
    uniqueFragmentsWithSphereCentreInsideSolid: embeddedIds.size,
    uniqueFragmentsOnlySurfacePenetration: surfaceOnlyIds.size,
    penetration: distribution(rows),
    penetrationWithCentreInside: distribution(centreInside),
    penetrationWithCentreOutside: distribution(surfaceOnly),
    surfaceOfPenetration: {
      drum: rows.filter((row) => row.surface === "drum").length,
      hopper: rows.filter((row) => row.surface === "hopper").length,
    },
    nearBothSurfaces: rows.filter((row) => row.nearBoth).length,
    depthCensoredBySearchLimit: rows.filter((row) => row.censoredDepth).length,
    penetrationAtOrBelow10um: rows.filter((row) => row.penetrationUm <= 10 + 1e-6).length,
    penetrationAtOrBelow10umReasons: Object.fromEntries(
      [...new Set(rows.filter((row) => row.penetrationUm <= 10 + 1e-6).map((row) => row.reason))].map((reason) => [
        reason,
        rows.filter((row) => row.penetrationUm <= 10 + 1e-6 && row.reason === reason).length,
      ]),
    ),
  };
}

const rotation = observations.filter((row) => row.timeS >= (sim.rotationStartS ?? Infinity) - 1e-9 || row.phase === "rotating" || row.phase === "finished");
const result = {
  pair,
  model: "on",
  pellets: 15,
  debris: 100,
  seed: 1,
  pelletCollider: "spheres-38",
  phase: sim.phase,
  incomplete,
  runtime: incomplete && wallS > limitS ? `>${limitS} s` : `${wallS.toFixed(1)} s`,
  auditSampleIntervalS: sampleIntervalS,
  auditSamples,
  penetrationToleranceUm: toleranceM * 1e6,
  definitions: {
    sphereCentreInsideSolid: "At least one collision-sphere centre of the invalid fragment lies inside the drum or hopper solid.",
    surfacePenetrationBeyond10umWithCentreOutside: "The collision-sphere surface penetrates a surface by more than 10 µm, while every sphere centre remains outside the solid.",
    penetrationDepth: "Largest overlap of any collision sphere of the fragment with the drum or hopper surface: minus the minimum signed clearance.",
  },
  wholeRun: classify(observations),
  rotation: classify(rotation),
  finalState: classify(observations.filter((row) => Math.abs(row.timeS - Math.max(...observations.map((item) => item.timeS))) < 1e-9)),
  resistanceMetrics: sim.resistanceMetrics(),
};
const slug = pair.toLowerCase().replace(/[^a-z0-9]+/g, "-");
fs.writeFileSync(path.join(outDir, `invalid-audit-${slug}.json`), JSON.stringify(result, null, 2) + "\n");
console.log(JSON.stringify({
  pair,
  runtime: result.runtime,
  phase: result.phase,
  wholeRun: { ...result.wholeRun, penetration: result.wholeRun.penetration },
  rotation: {
    observations: result.rotation.observations,
    sphereCentreInsideSolid: result.rotation.sphereCentreInsideSolid,
    surfacePenetrationBeyond10umWithCentreOutside: result.rotation.surfacePenetrationBeyond10umWithCentreOutside,
    uncertainContainment: result.rotation.uncertainContainment,
    uniqueFragments: result.rotation.uniqueFragments,
    uniqueFragmentsWithSphereCentreInsideSolid: result.rotation.uniqueFragmentsWithSphereCentreInsideSolid,
    penetration: result.rotation.penetration,
  },
  finalState: {
    observations: result.finalState.observations,
    sphereCentreInsideSolid: result.finalState.sphereCentreInsideSolid,
    surfacePenetrationBeyond10umWithCentreOutside: result.finalState.surfacePenetrationBeyond10umWithCentreOutside,
    penetration: result.finalState.penetration,
  },
  resistanceMetrics: result.resistanceMetrics,
}, null, 2));
sim.free();
