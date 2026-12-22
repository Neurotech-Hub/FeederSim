import { sphereSurfaceClearance, surfaceFromMesh, toSurfaceFrame, worldSpheres, type ParticleGeometry, type SurfaceGeometry } from "./jamming/geometry";
import { diskMesh } from "./stl";
import type { DispenserSimulation } from "./simulation";
import type { MeshData, Vec3 } from "./types";

/**
 * Engineering metrics for design comparison: singulation and debris outcomes.
 * The geometry queries read particle poses and STL surfaces. They do not change the simulation.
 */

/** Distance from a fragment surface to both the drum and the hopper that counts as near the drum–hopper interface. */
export const INTERFACE_BAND_M = 0.001;
/** Interval between geometry samples of debris penetration and pocket occupancy, in simulated seconds. */
export const METRIC_SAMPLE_INTERVAL_S = 0.05;

export type DebrisOutcome = "debrisOutlet" | "rewardOutlet" | "uncertainClearance" | "interface" | "hopper" | "invalid";

export const DEBRIS_OUTCOMES: DebrisOutcome[] = ["debrisOutlet", "rewardOutlet", "uncertainClearance", "interface", "hopper", "invalid"];

export const DEBRIS_OUTCOME_LABELS: Record<DebrisOutcome, string> = {
  debrisOutlet: "Exited through the bottom of the hopper",
  rewardOutlet: "Exited through the bottom of the hopper at the reward outlet",
  uncertainClearance: "Uncertain clearance: entered solid geometry before reaching an outlet",
  interface: "Remaining near drum–hopper interface",
  hopper: "Retained in hopper",
  invalid: "Numerically invalid",
};

export interface OutcomeTally {
  count: number;
  massMg: number;
}

export interface DebrisFragmentOutcome {
  id: number;
  sizeMm: number;
  massMg: number;
  outcome: DebrisOutcome;
  reason: string;
  drumClearanceMm: number | null;
  hopperClearanceMm: number | null;
}

export interface DebrisOutcomes {
  interfaceBandMm: number;
  total: OutcomeTally;
  outcomes: Record<DebrisOutcome, OutcomeTally>;
  bySize: { rangeMm: [number, number]; total: number; outcomes: Record<DebrisOutcome, OutcomeTally> }[];
  /** Debris fragments that exited through the bottom of the hopper, including the reward outlet. */
  cleared: OutcomeTally;
  /** Share of fragments that exited through the bottom of the hopper. Invalid fragments are excluded. */
  recoveryFraction: number | null;
  fragments: DebrisFragmentOutcome[];
  definition: string;
}

export interface PocketSample {
  timeS: number;
  cycle: number;
  angleDeg: number;
  pellets: number;
  ids: number[];
}

const SIZE_BINS: [number, number][] = [
  [0, 0.6],
  [0.6, 1.0],
  [1.0, 1.5],
];

function tally(): OutcomeTally {
  return { count: 0, massMg: 0 };
}

function emptyOutcomes(): Record<DebrisOutcome, OutcomeTally> {
  return { debrisOutlet: tally(), rewardOutlet: tally(), uncertainClearance: tally(), interface: tally(), hopper: tally(), invalid: tally() };
}

function geometryOf(particle: DispenserSimulation["particles"][number]): ParticleGeometry {
  const t = particle.body.translation();
  const r = particle.body.rotation();
  return {
    id: particle.info.id,
    kind: particle.info.kind,
    position: [t.x, t.y, t.z],
    rotation: [r.x, r.y, r.z, r.w],
    spheres: particle.info.spheres,
    massKg: particle.info.massKg,
  };
}

export class EngineeringMetrics {
  private readonly drum: SurfaceGeometry;
  private readonly hopper: SurfaceGeometry;
  private readonly pivot: Vec3;
  private readonly axis: Vec3;
  private readonly drumOuterRadius: number;
  /** Debris fragments whose collision-sphere centre was found inside the drum or hopper solid. */
  readonly penetratedIds = new Map<number, { timeS: number; surface: string; depthMm: number }>();
  readonly pocketSamples: PocketSample[] = [];
  private nextSampleS = 0;
  sampleMs = 0;

  constructor(private readonly sim: DispenserSimulation) {
    const p = sim.params;
    this.pivot = [p.rotorPivotMm[0] / 1000, p.rotorPivotMm[1] / 1000, p.rotorPivotMm[2] / 1000];
    this.axis = sim.axis;
    this.drum = surfaceFromMesh("drum", "drum", [sim.geometry.rotor], 0.6, { kind: "rotation", axis: this.axis, pivot: this.pivot, angle: 0 }, 0.001);
    const closures: MeshData[] = p.closeAxialEnds ? [diskMesh("bearing_end_closure", -0.031, 0.0066), diskMesh("motor_end_closure", 0.0289, 0.0082)] : [];
    this.hopper = surfaceFromMesh("hopper", "hopper", [sim.geometry.hopper, ...closures], 0.6, { kind: "fixed" }, 0.001);
    const v = sim.geometry.rotor.vertices;
    let outer = 0;
    for (let i = 0; i < v.length; i += 3) {
      const d = this.radial([v[i] - this.pivot[0], v[i + 1] - this.pivot[1], v[i + 2] - this.pivot[2]]);
      if (d > outer) outer = d;
    }
    this.drumOuterRadius = outer;
  }

  /** Distance from the drum axis. */
  private radial(offset: Vec3): number {
    const along = offset[0] * this.axis[0] + offset[1] * this.axis[1] + offset[2] * this.axis[2];
    return Math.hypot(offset[0] - along * this.axis[0], offset[1] - along * this.axis[1], offset[2] - along * this.axis[2]);
  }

  private updateDrumAngle() {
    if (this.drum.motion.kind === "rotation") this.drum.motion.angle = this.sim.actualAngle;
  }

  /** Drum and hopper surfaces at the current drum angle, shared with the heuristic resistance estimate. */
  surfaces(): { drum: SurfaceGeometry; hopper: SurfaceGeometry } {
    this.updateDrumAngle();
    return { drum: this.drum, hopper: this.hopper };
  }

  /** Distance of a world point from the drum shaft. */
  distanceFromShaft(point: Vec3): number {
    return this.radial([point[0] - this.pivot[0], point[1] - this.pivot[1], point[2] - this.pivot[2]]);
  }

  /** Called after each physics step. Samples geometry every METRIC_SAMPLE_INTERVAL_S. */
  afterStep() {
    if (this.sim.timeS + 1e-12 < this.nextSampleS) return;
    this.nextSampleS = this.sim.timeS + METRIC_SAMPLE_INTERVAL_S;
    const started = performance.now();
    this.updateDrumAngle();
    this.samplePenetration();
    if (this.sim.phase === "rotating" || this.sim.phase === "finished") this.samplePocket();
    this.sampleMs += performance.now() - started;
  }

  reset() {
    this.penetratedIds.clear();
    this.pocketSamples.length = 0;
    this.nextSampleS = 0;
  }

  /** Sphere centre inside solid geometry means the fragment has entered a wall. */
  private centreInside(g: ParticleGeometry): { surface: string; depthMm: number } | null {
    for (const sphere of worldSpheres(g)) {
      for (const surface of [this.drum, this.hopper]) {
        const q = sphereSurfaceClearance(surface, sphere.center, 0, sphere.radius);
        if (q && q.clearance < 0) return { surface: surface.name, depthMm: -q.clearance * 1000 };
      }
    }
    return null;
  }

  private samplePenetration() {
    for (const particle of this.sim.particles) {
      if (particle.info.kind !== "debris" || particle.disabled || this.penetratedIds.has(particle.info.id)) continue;
      const hit = this.centreInside(geometryOf(particle));
      if (hit) this.penetratedIds.set(particle.info.id, { timeS: this.sim.timeS, ...hit });
    }
  }

  /**
   * A pellet is in a drum pocket when its centre lies inside the drum's outer radius, outside the drum solid,
   * with drum material toward the axis and on both sides, either along the direction of rotation or along the axis.
   */
  pocketPelletIds(): number[] {
    this.updateDrumAngle();
    const ids: number[] = [];
    const reach = 0.004;
    for (const particle of this.sim.particles) {
      if (particle.info.kind !== "pellet" || particle.disabled) continue;
      const g = geometryOf(particle);
      const offset: Vec3 = [g.position[0] - this.pivot[0], g.position[1] - this.pivot[1], g.position[2] - this.pivot[2]];
      const radius = this.radial(offset);
      if (radius > this.drumOuterRadius || radius < 1e-6) continue;
      if (this.drum.index.inside(...this.toDrum(g.position))) continue;
      const along = offset[0] * this.axis[0] + offset[1] * this.axis[1] + offset[2] * this.axis[2];
      const radial: Vec3 = [(offset[0] - along * this.axis[0]) / radius, (offset[1] - along * this.axis[1]) / radius, (offset[2] - along * this.axis[2]) / radius];
      const tangent: Vec3 = [
        this.axis[1] * radial[2] - this.axis[2] * radial[1],
        this.axis[2] * radial[0] - this.axis[0] * radial[2],
        this.axis[0] * radial[1] - this.axis[1] * radial[0],
      ];
      if (!this.rayHitsDrum(g.position, [-radial[0], -radial[1], -radial[2]], reach)) continue;
      const circumferential = this.rayHitsDrum(g.position, tangent, reach) && this.rayHitsDrum(g.position, [-tangent[0], -tangent[1], -tangent[2]], reach);
      const axial = circumferential || (this.rayHitsDrum(g.position, this.axis, reach) && this.rayHitsDrum(g.position, [-this.axis[0], -this.axis[1], -this.axis[2]], reach));
      if (axial) ids.push(particle.info.id);
    }
    return ids;
  }

  private toDrum(p: Vec3): Vec3 {
    // The drum surface rotates about the axis; express the point in the drum's reference frame.
    return toSurfaceFrame(this.drum, p);
  }

  private rayHitsDrum(origin: Vec3, dir: Vec3, reach: number): boolean {
    const steps = 40;
    for (let i = 1; i <= steps; i++) {
      const t = (reach * i) / steps;
      const p: Vec3 = [origin[0] + dir[0] * t, origin[1] + dir[1] * t, origin[2] + dir[2] * t];
      const [x, y, z] = this.toDrum(p);
      if (this.drum.index.inside(x, y, z)) return true;
    }
    return false;
  }

  private samplePocket() {
    const ids = this.pocketPelletIds();
    const cycleDuration = ((this.sim.params.indexAngleDeg * Math.PI) / 180) / this.sim.commandedSpeed + this.sim.params.pauseBetweenIndexesS;
    const elapsed = this.sim.rotationStartS === null ? 0 : this.sim.timeS - this.sim.rotationStartS;
    let cycle = Math.max(1, Math.floor(elapsed / cycleDuration + 1e-9) + 1);
    // Samples after the last commanded index, during the release wait, belong to the last cycle.
    const commandedCycles = Math.max(1, Math.round(Math.abs(this.sim.commandedAngle) / ((this.sim.params.indexAngleDeg * Math.PI) / 180)));
    if (this.sim.phase === "finished" || elapsed >= cycleDuration * commandedCycles) cycle = Math.min(cycle, commandedCycles);
    this.pocketSamples.push({ timeS: this.sim.timeS, cycle, angleDeg: (this.sim.actualAngle * 180) / Math.PI, pellets: ids.length, ids });
  }

  /** Clearance of the fragment surface from the drum and hopper, and whether both surfaces face it across the clearance. */
  private interfaceCheck(g: ParticleGeometry): { near: boolean; drum: number; hopper: number } {
    let drum = Infinity;
    let hopper = Infinity;
    let near = false;
    for (const sphere of worldSpheres(g)) {
      const search = INTERFACE_BAND_M;
      const d = sphereSurfaceClearance(this.drum, sphere.center, sphere.radius, search);
      const h = sphereSurfaceClearance(this.hopper, sphere.center, sphere.radius, search);
      if (d) drum = Math.min(drum, d.clearance);
      if (h) hopper = Math.min(hopper, h.clearance);
      if (!d || !h || d.clearance > INTERFACE_BAND_M || h.clearance > INTERFACE_BAND_M) continue;
      // The two surfaces face each other across the clearance when their normals toward the fragment oppose,
      // and the closest points on the two surfaces are close to each other.
      const facing = d.normal[0] * h.normal[0] + d.normal[1] * h.normal[1] + d.normal[2] * h.normal[2] < 0;
      const separation = Math.hypot(d.point[0] - h.point[0], d.point[1] - h.point[1], d.point[2] - h.point[2]);
      if (facing && separation <= 2 * INTERFACE_BAND_M + sphere.radius * 2) near = true;
    }
    return { near, drum, hopper };
  }

  debrisOutcomes(): DebrisOutcomes {
    this.updateDrumAngle();
    this.samplePenetration();
    const sim = this.sim;
    const rewardNames = new Set(sim.params.outlets.filter((o) => o.role === "reward").map((o) => o.name));
    const crossingById = new Map(sim.crossings.filter((c) => c.kind === "debris").map((c) => [c.id, c]));
    const outside = new Set(sim.massBalance().particlesOutsideWithoutCountedCrossing);
    const fragments: DebrisFragmentOutcome[] = [];
    for (const particle of sim.particles) {
      if (particle.info.kind !== "debris") continue;
      const g = geometryOf(particle);
      const crossing = crossingById.get(particle.info.id);
      const penetrated = this.penetratedIds.get(particle.info.id);
      let outcome: DebrisOutcome;
      let reason: string;
      let drumClearance: number | null = null;
      let hopperClearance: number | null = null;
      if (crossing && penetrated && penetrated.timeS <= crossing.timeS + 1e-9) {
        outcome = "uncertainClearance";
        reason = `exited through the bottom of the hopper at ${crossing.outlet} at ${crossing.timeS.toFixed(3)} s after a sphere centre entered the ${penetrated.surface} solid at ${penetrated.timeS.toFixed(3)} s, depth ${penetrated.depthMm.toFixed(3)} mm`;
      } else if (crossing && rewardNames.has(crossing.outlet)) {
        // Debris that exits through the bottom of the hopper counts as cleared, including at the reward outlet.
        outcome = "rewardOutlet";
        reason = `exited through the bottom of the hopper at ${crossing.outlet}`;
      } else if (crossing) {
        // Any debris crossing of the bottom outlet plane counts, including crossings outside designated openings.
        outcome = "debrisOutlet";
        reason = crossing.outlet === "outside_outlet_openings"
          ? "exited through the bottom of the hopper outside the designated outlet openings"
          : `exited through the bottom of the hopper at ${crossing.outlet}`;
      } else if (penetrated) {
        outcome = "invalid";
        reason = `sphere centre inside ${penetrated.surface} at ${penetrated.timeS.toFixed(3)} s, depth ${penetrated.depthMm.toFixed(3)} mm`;
      } else if (outside.has(particle.info.id) || particle.disabled) {
        outcome = "invalid";
        reason = "left the dispenser without crossing the bottom of the hopper";
      } else {
        const check = this.interfaceCheck(g);
        drumClearance = Number.isFinite(check.drum) ? check.drum * 1000 : null;
        hopperClearance = Number.isFinite(check.hopper) ? check.hopper * 1000 : null;
        if (check.near) {
          outcome = "interface";
          reason = `surface within ${INTERFACE_BAND_M * 1000} mm of both the drum and the hopper where they face each other`;
        } else {
          outcome = "hopper";
          reason = "remains in the dispenser away from the drum–hopper interface";
        }
      }
      fragments.push({
        id: particle.info.id,
        sizeMm: particle.info.sizeMm,
        massMg: particle.info.massKg * 1e6,
        outcome,
        reason,
        drumClearanceMm: drumClearance,
        hopperClearanceMm: hopperClearance,
      });
    }
    const outcomes = emptyOutcomes();
    const total = tally();
    const bySize = SIZE_BINS.map((rangeMm) => ({ rangeMm, total: 0, outcomes: emptyOutcomes() }));
    for (const f of fragments) {
      outcomes[f.outcome].count++;
      outcomes[f.outcome].massMg += f.massMg;
      total.count++;
      total.massMg += f.massMg;
      const bin = bySize.find((b) => f.sizeMm >= b.rangeMm[0] && f.sizeMm < b.rangeMm[1]) ?? bySize[bySize.length - 1];
      bin.total++;
      bin.outcomes[f.outcome].count++;
      bin.outcomes[f.outcome].massMg += f.massMg;
    }
    return {
      interfaceBandMm: INTERFACE_BAND_M * 1000,
      total,
      outcomes,
      bySize,
      cleared: {
        count: outcomes.debrisOutlet.count + outcomes.rewardOutlet.count,
        massMg: outcomes.debrisOutlet.massMg + outcomes.rewardOutlet.massMg,
      },
      recoveryFraction: total.count ? (outcomes.debrisOutlet.count + outcomes.rewardOutlet.count) / total.count : null,
      fragments,
      definition:
        "Each fragment has one outcome. Debris that exits through the bottom of the hopper counts as cleared, wherever it crosses that bottom plane, including the reward outlet and places outside designated outlet openings. Debris that entered the drum or hopper solid before reaching an outlet and then crossed the bottom of the hopper is an uncertain clearance outcome and is not counted as cleared. A fragment that remains in the dispenser is numerically invalid if a collision-sphere centre entered the drum or hopper solid. A fragment that left the dispenser without crossing the bottom of the hopper is also numerically invalid. Invalid fragments do not count as cleared. Interface retention means the fragment surface is within the interface band of both the drum and the hopper, at places where the two surfaces face each other. Successful rewards count only pellets that leave through the reward outlet.",
    };
  }

  /**
   * Pocket occupancy before release: the number of pellets in the drum pockets at the last sample
   * before the first reward pellet of the cycle crossed the outlet. If no pellet was released, the
   * last sample before the cycle's index finished.
   */
  pocketOccupancy(cycle: number, releaseTimeS: number | null, cycleEndS: number): { pellets: number | null; timeS: number | null; maximum: number } {
    const samples = this.pocketSamples.filter((s) => s.cycle === cycle);
    const limit = releaseTimeS ?? cycleEndS;
    const before = samples.filter((s) => s.timeS <= limit + 1e-12);
    const chosen = before[before.length - 1];
    return {
      pellets: chosen ? chosen.pellets : null,
      timeS: chosen ? chosen.timeS : null,
      maximum: samples.reduce((m, s) => Math.max(m, s.pellets), 0),
    };
  }
}


export interface SingulationSummary {
  attemptedCycles: number;
  successfulDispenses: number;
  misses: number;
  doubleDispenses: number;
  dispensingEfficiency: number | null;
  actualTravelDeg: number;
  /** Actual angular displacement of the drum divided by the number of successful dispenses. */
  motorTravelDegPerSuccessfulReward: number | null;
  cycles: {
    cycle: number;
    outcome: "successful dispense" | "miss" | "double dispense";
    rewardPellets: number;
    pocketOccupancy: number | null;
    pocketOccupancyMaximum: number;
    pocketSampleTimeS: number | null;
    actualTravelDeg: number;
  }[];
}

export function singulationSummary(sim: DispenserSimulation, metrics: EngineeringMetrics): SingulationSummary {
  const cycles = sim.cycleResults();
  const rewardNames = new Set(sim.params.outlets.filter((o) => o.role === "reward").map((o) => o.name));
  const p = sim.params;
  const cycleDuration = ((p.indexAngleDeg * Math.PI) / 180) / sim.commandedSpeed + p.pauseBetweenIndexesS;
  const start = sim.rotationStartS ?? 0;
  const angleAt = (timeS: number) => {
    let best: number | null = null;
    let bestDt = Infinity;
    for (const s of sim.torqueSamples) {
      const dt = Math.abs(s.timeS - timeS);
      if (dt < bestDt) {
        bestDt = dt;
        best = s.rotorAngleDeg;
      }
    }
    return best;
  };
  const rows = cycles.map((c) => {
    const release = sim.crossings
      .filter((x) => x.kind === "pellet" && x.cycle === c.cycle && rewardNames.has(x.outlet))
      .reduce<number | null>((m, x) => (m === null || x.timeS < m ? x.timeS : m), null);
    const cycleStart = start + (c.cycle - 1) * cycleDuration;
    const indexEnd = cycleStart + ((p.indexAngleDeg * Math.PI) / 180) / sim.commandedSpeed;
    const occupancy = metrics.pocketOccupancy(c.cycle, release, Math.min(indexEnd, sim.timeS));
    const a0 = angleAt(cycleStart) ?? 0;
    const endTime = Math.min(cycleStart + cycleDuration, sim.timeS);
    const a1 = c.cycle === cycles.length && sim.phase === "finished" ? (sim.actualAngle * 180) / Math.PI : angleAt(endTime) ?? (sim.actualAngle * 180) / Math.PI;
    return {
      cycle: c.cycle,
      outcome: (c.rewardPellets === 1 ? "successful dispense" : c.rewardPellets === 0 ? "miss" : "double dispense") as "successful dispense" | "miss" | "double dispense",
      rewardPellets: c.rewardPellets,
      pocketOccupancy: occupancy.pellets,
      pocketOccupancyMaximum: occupancy.maximum,
      pocketSampleTimeS: occupancy.timeS,
      actualTravelDeg: Math.abs(a1 - a0),
    };
  });
  const successful = rows.filter((r) => r.outcome === "successful dispense").length;
  const actualTravelDeg = sim.rotationStartS === null ? 0 : Math.abs((sim.actualAngle * 180) / Math.PI);
  return {
    attemptedCycles: rows.length,
    successfulDispenses: successful,
    misses: rows.filter((r) => r.outcome === "miss").length,
    doubleDispenses: rows.filter((r) => r.outcome === "double dispense").length,
    dispensingEfficiency: rows.length ? successful / rows.length : null,
    actualTravelDeg,
    motorTravelDegPerSuccessfulReward: successful ? actualTravelDeg / successful : null,
    cycles: rows,
  };
}