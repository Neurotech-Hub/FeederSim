import { DispenserSimulation, initRapier, type InitialParticle, type SimulationGeometry } from "./simulation";
import type { SimulationParams } from "./types";
import { singulationSummary } from "./engineering";

export interface RunOptions {
  cycles?: number;
  settle?: boolean;
  onProgress?: (info: { phase: string; timeS: number; fraction: number }) => void | Promise<void>;
  shouldStop?: () => boolean;
  initialParticles?: InitialParticle[];
  yieldEverySteps?: number;
}

export async function settleSimulation(sim: DispenserSimulation, options: RunOptions = {}) {
  const p = sim.params;
  sim.startSettling();
  const steps = Math.ceil(p.settleTimeS / p.timestepS);
  const yieldEvery = options.yieldEverySteps ?? 0;
  for (let i = 0; i < steps; i++) {
    if (options.shouldStop?.()) break;
    sim.step();
    if (p.settleUntilRest && sim.timeS > 0.2 && sim.maxParticleSpeed() < 1e-4) break;
    if (yieldEvery && i % yieldEvery === 0) {
      await options.onProgress?.({ phase: "settling", timeS: sim.timeS, fraction: i / steps });
      await new Promise((resolve) => setTimeout(resolve, 0));
    }
  }
  sim.saveSettledState();
}

export async function rotateSimulation(sim: DispenserSimulation, cycles: number, options: RunOptions = {}) {
  sim.startRotation(cycles);
  const yieldEvery = options.yieldEverySteps ?? 0;
  const p = sim.params;
  const duration = cycles * (((p.indexAngleDeg * Math.PI) / 180) / sim.commandedSpeed + p.pauseBetweenIndexesS) + 0.5;
  let i = 0;
  while (sim.phase === "rotating") {
    if (options.shouldStop?.()) break;
    sim.step();
    i++;
    if (i > (duration / p.timestepS) * 1.5 + 1000) break;
    if (yieldEvery && i % yieldEvery === 0) {
      await options.onProgress?.({ phase: "rotating", timeS: sim.timeS, fraction: Math.min(1, (sim.timeS - (sim.rotationStartS ?? 0)) / duration) });
      await new Promise((resolve) => setTimeout(resolve, 0));
    }
  }
}

export function summarize(sim: DispenserSimulation, wallTimeS: number, extra: Record<string, unknown> = {}) {
  const cycles = sim.cycleResults();
  const counts = sim.outletCounts();
  const torque = sim.torqueSamples.filter((s) => sim.rotationStartS === null || s.timeS >= sim.rotationStartS);
  const peakResistance = torque.reduce((m, s) => Math.max(m, s.contactResistanceTorqueNm), 0);
  const peakMotor = torque.reduce((m, s) => Math.max(m, Math.abs(s.motorTorqueNm)), 0);
  const bodies = sim.bodyCounts();
  const debrisTotal = sim.particles.filter((p) => p.info.kind === "debris").length;
  const debrisNames = new Set(sim.params.outlets.filter((o) => o.role === "debris").map((o) => o.name));
  const rewardNames = new Set(sim.params.outlets.filter((o) => o.role === "reward").map((o) => o.name));
  const debrisEvacuated = sim.crossings.filter((c) => c.kind === "debris" && debrisNames.has(c.outlet)).length;
  const debrisOutcomes = sim.engineering.debrisOutcomes();
  const debrisCleared = debrisOutcomes.cleared.count;
  const debrisInReward = sim.crossings.filter((c) => c.kind === "debris" && rewardNames.has(c.outlet)).length;
  return {
    engine: "Rapier 3D 0.21.0",
    geometry: {
      rotor: sim.geometry.rotorId,
      hopper: sim.geometry.hopperId,
      rotorCollider: sim.rotorCollision.mode,
      rotorCollisionParts: sim.rotorCollision.partCount,
      rotorCollisionNote: sim.rotorCollision.note,
    },
    parameters: sim.params,
    seed: sim.params.seed,
    timing: {
      wallTimeS,
      simulatedTimeS: sim.timeS,
      timestepS: sim.params.timestepS,
      stepCount: sim.stepCount,
      iterationsPerSecond: wallTimeS > 0 ? sim.stepCount / wallTimeS : 0,
      solverIterations: sim.params.solverIterations,
      internalPgsIterations: sim.params.internalPgsIterations,
    },
    counts: bodies,
    rotor: {
      commandedAngleDeg: (sim.commandedAngle * 180) / Math.PI,
      actualAngleDeg: (sim.actualAngle * 180) / Math.PI,
      massKg: sim.rotorBody.mass(),
    },
    torque: {
      peakContactResistanceTorqueNm: peakResistance,
      peakMotorTorqueNm: peakMotor,
      contactResistanceDefinition:
        "Inferred from the rotor's axial angular-impulse balance: I * change in angular velocity / timestep - applied motor torque. Positive values oppose the commanded rotation. This is distinct from motor drive torque.",
      validation: "Unvalidated. Motor resistance and torque predictions have not been compared with measurements on a printed dispenser.",
      samples: sim.torqueSamples.length,
      cumulative: sim.resistanceMetrics(),
    },
    outletCounts: counts,
    crossings: sim.crossings,
    cycles,
    results: {
      singlePelletRewards: cycles.filter((c) => c.classification === "single-pellet reward").length,
      missedRewards: cycles.filter((c) => c.classification === "missed reward").length,
      multiplePelletCycles: cycles.filter((c) => c.classification === "multiple pellets").length,
      stalledCycles: cycles.filter((c) => c.stalled).length,
      stalls: sim.stallEvents,
      debrisTotal,
      debrisEvacuatedThroughDebrisOutlets: debrisEvacuated,
      debrisClearedThroughBottom: debrisCleared,
      debrisRecoveryFraction: debrisTotal ? debrisCleared / debrisTotal : null,
      debrisInRewardOutlet: debrisInReward,
      maxPenetrationMm: sim.maxPenetrationM * 1000,
    },
    massBalance: sim.massBalance(),
    singulation: singulationSummary(sim, sim.engineering),
    debrisOutcomes,
    hopperConfiguration: sim.hopperConfiguration,
    confinement: (() => {
      const { fragments, ...state } = sim.heuristicResistance.state();
      void fragments;
      return {
        ...state,
        resistanceApplied: sim.params.heuristicDebrisResistance === true,
        fragmentStatus: fragments.map((f) => ({ id: f.id, score: f.score, status: f.status, reason: f.reason })),
      };
    })(),
    ...(sim.params.heuristicDebrisResistance === true
      ? {
          heuristicResistance: (() => {
            const { fragments, ...state } = sim.heuristicResistance.state();
            const samples = sim.torqueSamples;
            return {
              ...state,
              peakMotorTorqueNm: samples.reduce((m, s) => Math.max(m, Math.abs(s.motorTorqueNm)), 0),
              peakRapierResidualResistanceNm: samples.reduce((m, s) => Math.max(m, Math.abs(s.rapierResidualResistanceNm ?? 0)), 0),
              fragmentStatus: fragments.map((f) => ({ id: f.id, score: f.score, status: f.status, reason: f.reason })),
            };
          })(),
        }
      : {}),
    placementWarnings: sim.placementWarnings,
    inspection: sim.inspection,
    ...extra,
  };
}

export async function runExperiment(geometry: SimulationGeometry, params: SimulationParams, options: RunOptions = {}) {
  await initRapier();
  const start = performance.now();
  const sim = new DispenserSimulation(geometry, params, options.initialParticles);
  if (options.settle !== false) await settleSimulation(sim, options);
  await rotateSimulation(sim, options.cycles ?? params.indexes, options);
  const wallTimeS = (performance.now() - start) / 1000;
  return { sim, summary: summarize(sim, wallTimeS) };
}

export function torqueCsv(sim: DispenserSimulation): string {
  const header = "time_s,rotor_angle_deg,commanded_angle_deg,angular_velocity_rad_s,motor_torque_nm,contact_resistance_torque_nm,max_penetration_mm,max_contact_impulse_ns";
  const rows = sim.torqueSamples.map((s) =>
    [s.timeS, s.rotorAngleDeg, s.commandedAngleDeg, s.angularVelocityRadS, s.motorTorqueNm, s.contactResistanceTorqueNm, s.maxPenetrationMm, s.maxContactImpulseNs].join(","),
  );
  return [header, ...rows].join("\n") + "\n";
}

export function crossingsCsv(sim: DispenserSimulation): string {
  const header = "id,kind,time_s,time_since_rotation_s,rotor_angle_deg,commanded_angle_deg,cycle,outlet,crossing_y_mm,crossing_z_mm,mass_mg";
  const rows = sim.crossings.map((c) =>
    [c.id, c.kind, c.timeS, c.timeSinceRotationS, c.rotorAngleDeg, c.commandedAngleDeg, c.cycle, c.outlet, c.yMm, c.zMm, c.massKg * 1e6].join(","),
  );
  return [header, ...rows].join("\n") + "\n";
}

export function rankRuns(runs: { name: string; summary: ReturnType<typeof summarize> }[]) {
  return [...runs]
    .map((run) => {
      const r = run.summary.results;
      const cycles = Math.max(1, run.summary.cycles.length);
      // Higher is better. Verified delivery is weighted first; stalls, misses, doubles and contamination reduce the score.
      const score =
        (r.singlePelletRewards / cycles) * 100 -
        (r.stalledCycles / cycles) * 40 -
        (r.missedRewards / cycles) * 30 -
        (r.multiplePelletCycles / cycles) * 30 +
        (r.debrisRecoveryFraction ?? 0) * 10 -
        r.debrisInRewardOutlet * 5 -
        run.summary.torque.peakContactResistanceTorqueNm * 100;
      return { name: run.name, score, ...r, peakContactResistanceTorqueNm: run.summary.torque.peakContactResistanceTorqueNm };
    })
    .sort((a, b) => b.score - a.score);
}
