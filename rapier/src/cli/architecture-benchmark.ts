/**
 * Browser-pathway benchmark. Builds the same parameters the worker receives
 * (defaults, then the pair's geometry settings, then the overrides below) and
 * advances DispenserSimulation.step() exactly as the worker does.
 *
 *   npx tsx src/cli/architecture-benchmark.ts --pair "Failure Mode" --pellets 15 --debris 100 \
 *     --hybrid 1 --seed 1 --settle 0.05 --rotate 0.05 [--set key=value ...] [--out file.json]
 */
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { DispenserSimulation, initRapier } from "../core/simulation";
import { defaultParams, mergeParams } from "../core/params";
import { parseStl } from "../core/stl";
import { summarize } from "../core/runner";
import { StepProfiler } from "../core/profiler";
import { particleClearance, surfaceFromMesh, type ParticleGeometry } from "../core/jamming/geometry";
import type { MeshData, SimulationParams, Vec3 } from "../core/types";

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "../..");
const projectRoot = path.resolve(root, "..");
const geometrySettingKeys = ["cadUnits", "rotorAxis", "rotorPivotMm", "gravityDirection", "closeAxialEnds", "rotorCollider", "outlets", "placementRegionMm", "timestepS"] as const;

function arg(name: string, fallback?: string) {
  const i = process.argv.indexOf(`--${name}`);
  return i >= 0 ? process.argv[i + 1] : fallback;
}
function sets(): Record<string, unknown> {
  const out: Record<string, unknown> = {};
  process.argv.forEach((value, i) => {
    if (value !== "--set") return;
    const [key, raw] = process.argv[i + 1].split("=");
    out[key] = raw === "true" ? true : raw === "false" ? false : Number.isFinite(Number(raw)) ? Number(raw) : raw;
  });
  return out;
}

const load = (file: string): MeshData => {
  const bytes = fs.readFileSync(file);
  return parseStl(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer, path.basename(file), "mm");
};

export function browserParams(pairName: string, overrides: Partial<SimulationParams>) {
  const pairDir = path.join(projectRoot, "3d", pairName);
  // Pairs without pair.json use Drum.stl, Hopper.stl and the default settings, as the browser does.
  const configPath = path.join(pairDir, "pair.json");
  const pair = fs.existsSync(configPath) ? JSON.parse(fs.readFileSync(configPath, "utf8")) : { drum: "Drum.stl", hopper: "Hopper.stl" };
  const next: Record<string, unknown> = { ...defaultParams };
  for (const key of geometrySettingKeys) if (pair.settings?.[key] !== undefined) next[key] = structuredClone(pair.settings[key]);
  const params = mergeParams({ ...(next as Partial<SimulationParams>), ...overrides });
  const geometry = {
    rotor: load(path.join(pairDir, pair.drum)),
    hopper: load(path.join(pairDir, pair.hopper)),
    rotorId: `${pairName}/drum`,
    hopperId: `${pairName}/hopper`,
  };
  return { params, geometry };
}

async function main() {
  await initRapier();
  const pairName = arg("pair", "Failure Mode")!;
  const settleS = Number(arg("settle", "0.05"));
  const rotateS = Number(arg("rotate", "0.05"));
  const cycles = Number(arg("cycles", "1"));
  const overrides: Partial<SimulationParams> = {
    pelletCount: Number(arg("pellets", "15")),
    debrisCount: Number(arg("debris", "100")),
    hybridJamming: arg("hybrid", "1") === "1",
    seed: Number(arg("seed", "1")),
    settleTimeS: settleS,
    ...(sets() as Partial<SimulationParams>),
  };
  const { params, geometry } = browserParams(pairName, overrides);
  const buildStart = performance.now();
  const sim = new DispenserSimulation(geometry, params);
  const buildMs = performance.now() - buildStart;
  // Diagnostic: continuous collision detection on the drum body only. Particle CCD is unchanged.
  if (arg("rotor-ccd") === "0") sim.rotorBody.enableCcd(false);
  const profiler = arg("profile", "1") === "1" ? new StepProfiler() : null;
  sim.profiler = profiler;
  // Emulates the worker's viewer snapshot, which is sent at most every 50 ms of wall time.
  const snapshotEveryMs = Number(arg("snapshot-ms", "0"));
  const wallCapS = Number(arg("wall-cap-s", "0"));
  const runStarted = performance.now();
  let snapshotMs = 0;
  let snapshots = 0;
  let lastSnapshot = -Infinity;
  let wallCapped = false;
  const maybeSnapshot = () => {
    if (!(snapshotEveryMs > 0)) return;
    const now = performance.now();
    if (now - lastSnapshot < snapshotEveryMs) return;
    lastSnapshot = now;
    sim.snapshot();
    sim.outletCounts();
    sim.frictionHeatmap();
    sim.obstructionReport();
    sim.kineticEnergy();
    snapshots++;
    snapshotMs += performance.now() - now;
  };
  const overCap = () => {
    if (!(wallCapS > 0)) return false;
    if ((performance.now() - runStarted + buildMs) / 1000 > wallCapS) wallCapped = true;
    return wallCapped;
  };

  const phase = (name: string, run: () => void) => {
    if (profiler) profiler.label = name;
    const rapier0 = sim.rapierStepTimeMs;
    const hybrid0 = sim.hybrid?.analyzerTimeMs ?? 0;
    const steps0 = sim.stepCount;
    const t0 = sim.timeS;
    const wall0 = performance.now();
    run();
    const wallMs = performance.now() - wall0;
    const rapierMs = sim.rapierStepTimeMs - rapier0;
    const hybridMs = (sim.hybrid?.analyzerTimeMs ?? 0) - hybrid0;
    const steps = sim.stepCount - steps0;
    const simS = sim.timeS - t0;
    return {
      name,
      steps,
      simulatedS: simS,
      wallS: wallMs / 1000,
      simSecondsPerWallSecond: simS / (wallMs / 1000),
      msPerStep: wallMs / Math.max(1, steps),
      rapierMsPerStep: rapierMs / Math.max(1, steps),
      hybridMsPerStep: hybridMs / Math.max(1, steps),
      otherMsPerStep: (wallMs - rapierMs - hybridMs) / Math.max(1, steps),
    };
  };

  // Independent penetration audit against the STL surfaces, identical for every configuration.
  // Audit time is excluded from the phase timings.
  const auditEveryS = Number(arg("audit-ms", "0")) / 1000;
  const pivot: Vec3 = [params.rotorPivotMm[0] / 1000, params.rotorPivotMm[1] / 1000, params.rotorPivotMm[2] / 1000];
  const hopperSurface = surfaceFromMesh("hopper", "hopper", [geometry.hopper], 0.6, { kind: "fixed" }, 0.001);
  const kindAudit = () => ({ particleSamples: 0, maxUm: 0, over50: 0, centresInsideSolid: 0, worst: null as null | { timeS: number; id: number; um: number; surface: string; drumAngleDeg: number } });
  const audit = { samples: 0, maxUm: 0, maxDrumUm: 0, maxHopperUm: 0, overLimitSamples: 0, particleSamplesOver10: 0, particleSamplesOver25: 0, particleSamplesOver50: 0, particleSamplesOverGap: 0, centresInsideSolid: 0, byKind: { pellet: kindAudit(), debris: kindAudit() }, worst: null as null | { timeS: number; id: number; kind: string; um: number; surface: string } };
  let auditMs = 0;
  let nextAudit = 0;
  const runAudit = () => {
    const started = performance.now();
    const drumSurface = surfaceFromMesh("drum", "drum", [geometry.rotor], 0.6, { kind: "rotation", axis: params.rotorAxis, pivot, angle: sim.actualAngle }, 0.001);
    let sampleMax = 0;
    for (const particle of sim.particles) {
      if (particle.disabled) continue;
      const t = particle.body.translation();
      const r = particle.body.rotation();
      const g: ParticleGeometry = { id: particle.info.id, kind: particle.info.kind, position: [t.x, t.y, t.z], rotation: [r.x, r.y, r.z, r.w], spheres: particle.info.spheres, massKg: particle.info.massKg };
      const drum = Math.max(0, -particleClearance(g, [drumSurface]));
      const hopper = Math.max(0, -particleClearance(g, [hopperSurface]));
      const worst = Math.max(drum, hopper);
      sampleMax = Math.max(sampleMax, worst);
      audit.maxDrumUm = Math.max(audit.maxDrumUm, drum * 1e6);
      audit.maxHopperUm = Math.max(audit.maxHopperUm, hopper * 1e6);
      if (worst > 10e-6) audit.particleSamplesOver10++;
      if (worst > 25e-6) audit.particleSamplesOver25++;
      if (worst > 50e-6) audit.particleSamplesOver50++;
      if (worst > 131.7e-6) audit.particleSamplesOverGap++;
      const byKind = audit.byKind[particle.info.kind];
      byKind.particleSamples++;
      if (worst * 1e6 > byKind.maxUm) byKind.worst = { timeS: sim.timeS, id: particle.info.id, um: worst * 1e6, surface: drum >= hopper ? "drum" : "hopper", drumAngleDeg: (sim.actualAngle * 180) / Math.PI };
      byKind.maxUm = Math.max(byKind.maxUm, worst * 1e6);
      if (worst > 50e-6) byKind.over50++;
      for (let i = 0; i < particle.info.spheres.length; i += 4) {
        if (worst > particle.info.spheres[i + 3]) { audit.centresInsideSolid++; byKind.centresInsideSolid++; break; }
      }
      if (worst * 1e6 > (audit.worst?.um ?? 0)) audit.worst = { timeS: sim.timeS, id: particle.info.id, kind: particle.info.kind, um: worst * 1e6, surface: drum >= hopper ? "drum" : "hopper" };
    }
    audit.samples++;
    if (sampleMax > 10e-6) audit.overLimitSamples++;
    audit.maxUm = Math.max(audit.maxUm, sampleMax * 1e6);
    auditMs += performance.now() - started;
  };
  const stepAudited = () => {
    sim.step();
    maybeSnapshot();
    if (auditEveryS > 0 && sim.timeS + 1e-12 >= nextAudit) {
      runAudit();
      nextAudit = sim.timeS + auditEveryS;
    }
  };

  sim.startSettling();
  const settle = phase("settle", () => {
    while (sim.timeS < settleS - 1e-12 && !overCap()) {
      stepAudited();
      if (params.settleUntilRest && sim.timeS > 0.2 && sim.maxParticleSpeed() < 1e-4) break;
    }
  });
  const settleAuditMs = auditMs;
  settle.wallS -= settleAuditMs / 1000;
  settle.simSecondsPerWallSecond = settle.simulatedS / settle.wallS;
  settle.otherMsPerStep -= settleAuditMs / Math.max(1, settle.steps);
  settle.msPerStep -= settleAuditMs / Math.max(1, settle.steps);
  const settleAudit = structuredClone(audit);
  // Settled packing: centre heights above the drum pivot, measured against gravity.
  const packing = (() => {
    const g = params.gravityDirection;
    const gLength = Math.hypot(g[0], g[1], g[2]) || 1;
    const heights = { pellet: [] as number[], debris: [] as number[] };
    for (const particle of sim.particles) {
      if (particle.disabled) continue;
      const t = particle.body.translation();
      heights[particle.info.kind].push(-((t.x - pivot[0]) * g[0] + (t.y - pivot[1]) * g[1] + (t.z - pivot[2]) * g[2]) / gLength);
    }
    const stats = (values: number[]) => {
      const sorted = values.map((v) => v * 1000).sort((a, b) => a - b);
      const at = (q: number) => sorted[Math.min(sorted.length - 1, Math.floor(q * sorted.length))] ?? 0;
      return { count: sorted.length, minMm: sorted[0] ?? 0, p10Mm: at(0.1), p50Mm: at(0.5), meanMm: sorted.reduce((s, v) => s + v, 0) / Math.max(1, sorted.length), p90Mm: at(0.9), maxMm: sorted[sorted.length - 1] ?? 0 };
    };
    return { pellet: stats(heights.pellet), debris: stats(heights.debris) };
  })();
  sim.saveSettledState();
  sim.startRotation(cycles);
  const rotate = phase("rotate", () => {
    const end = sim.timeS + rotateS;
    while (sim.phase === "rotating" && sim.timeS < end - 1e-12 && !overCap()) stepAudited();
  });
  const rotateAuditMs = auditMs - settleAuditMs;
  rotate.wallS -= rotateAuditMs / 1000;
  rotate.simSecondsPerWallSecond = rotate.simulatedS / rotate.wallS;
  rotate.otherMsPerStep -= rotateAuditMs / Math.max(1, rotate.steps);
  rotate.msPerStep -= rotateAuditMs / Math.max(1, rotate.steps);

  const summary = summarize(sim, settle.wallS + rotate.wallS);
  const hybrid = sim.hybrid;
  const report = {
    generated: new Date().toISOString(),
    pair: pairName,
    params: {
      pelletCount: params.pelletCount,
      debrisCount: params.debrisCount,
      hybridJamming: params.hybridJamming,
      seed: params.seed,
      timestepS: params.timestepS,
      contactNaturalFrequency: params.contactNaturalFrequency,
      pelletRingCount: params.pelletRingCount,
      pelletCollider: params.pelletCollider,
      ccd: params.ccd,
      solverIterations: params.solverIterations,
    },
    bodies: sim.bodyCounts(),
    colliders: sim.world.colliders.len(),
    placementWarnings: sim.placementWarnings.length,
    buildMs,
    totalWallS: (performance.now() - runStarted + buildMs) / 1000 - auditMs / 1000,
    wallCapS: wallCapS || null,
    wallCapped,
    settle,
    settledPacking: packing,
    rotate,
    profile: profiler ? { settle: profiler.report("settle"), rotate: profiler.report("rotate") } : null,
    viewerSnapshots: snapshotEveryMs > 0 ? { everyMs: snapshotEveryMs, count: snapshots, totalMs: snapshotMs } : null,
    rotor: { commandedDeg: (sim.commandedAngle * 180) / Math.PI, actualDeg: (sim.actualAngle * 180) / Math.PI },
    crossings: { pellets: sim.crossings.filter((c) => c.kind === "pellet").length, debris: sim.crossings.filter((c) => c.kind === "debris").length },
    peakContactResistanceNm: summary.torque.peakContactResistanceTorqueNm,
    rapierMaxPenetrationUm: sim.maxPenetrationM * 1e6,
    stlAudit: auditEveryS > 0 ? { everyMs: auditEveryS * 1000, settle: settleAudit, overall: audit } : null,
    cycles: sim.cycleResults().map((c) => ({ cycle: c.cycle, rewardPellets: c.rewardPellets, classification: c.classification, stalled: c.stalled, peakContactResistanceNm: c.peakContactResistanceTorqueNm })),
    singulation: summary.singulation,
    debrisOutcomes: (() => {
      const { fragments, ...rest } = summary.debrisOutcomes;
      return { ...rest, fragmentOutcomes: fragments.map((f) => [f.id, f.outcome]) };
    })(),
    metricSampleMs: sim.engineering.sampleMs,
    stallEvents: sim.stallEvents.length,
    obstruction: sim.obstructionReport(),
    hybrid: hybrid
      ? {
          maximumPenetrationUm: hybrid.maximumPenetrationM * 1e6,
          unresolvedParticles: hybrid.unresolvedIds.size,
          particleCorrections: hybrid.particleCorrections,
          drumConstraints: hybrid.drumConstraints,
          escapeAnalyses: hybrid.escapeAnalyses,
          localSolveAttempts: hybrid.localSolveAttempts,
          clearanceQueries: hybrid.clearanceQueries,
          clearanceSkips: hybrid.clearanceSkips,
          clearanceRejects: hybrid.clearanceRejects,
          obstructionEvents: hybrid.events.filter((e) => e.type === "obstruction detected").length,
        }
      : null,
  };
  const out = arg("out");
  if (out) fs.writeFileSync(out, JSON.stringify(report, null, 2) + "\n");
  console.log(JSON.stringify(report, null, 2));
  sim.free();
}

if (process.argv[1] && fileURLToPath(import.meta.url) === path.resolve(process.argv[1])) void main();
