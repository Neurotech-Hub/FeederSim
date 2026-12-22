import {
  INTERFACE_BAND_M,
  type EngineeringMetrics,
} from "./engineering";
import {
  PENETRATION_LIMIT_M,
  toSurfaceFrame,
  toWorldFrame,
  worldSpheres,
  type ParticleGeometry,
  type SurfaceGeometry,
} from "./jamming/geometry";
import type { DispenserSimulation } from "./simulation";
import type { Vec3 } from "./types";

/**
 * Optional confinement-based estimate of resistance from debris between the drum and the hopper.
 * It is an uncalibrated engineering approximation. It reads particle poses and applies one
 * braking torque to the drum. It does not move particles.
 */

export const HEURISTIC_SAMPLE_HZ = 1000;
export const DEFAULT_CONFINEMENT_UM = 25;
export const DEFAULT_EFFECTIVE_FORCE_N = 0.1;

/** Extra search distance that covers motion of the drum and fragments between 1 kHz samples. */
const SWEPT_MARGIN_M = 0.0002;

export interface ConfinementFragment {
  id: number;
  score: number;
  drumClearanceM: number;
  hopperClearanceM: number;
  radiusM: number;
  status: "eligible" | "invalid" | "clear";
  reason: string;
}

export interface ConfinementState {
  enabled: boolean;
  budgetNm: number;
  appliedTorqueNm: number;
  appliedResistanceNm: number;
  eligibleFragments: number;
  invalidCandidates: number;
  peakScore: number;
  fragments: ConfinementFragment[];
  queryMs: number;
}

function clamp(value: number, min: number, max: number): number {
  return Math.min(max, Math.max(min, value));
}

export function confinementWeight(clearanceM: number, thresholdM: number): number {
  if (!(thresholdM > 0)) return clearanceM <= 0 ? 1 : 0;
  return clamp(1 - Math.max(0, clearanceM) / thresholdM, 0, 1);
}

/**
 * Bounded friction-like brake. It opposes the motion predicted from the current speed and motor torque,
 * and its magnitude is limited to the torque that would bring that predicted motion to rest.
 */
export function boundedBrake(omegaBefore: number, motorTorque: number, dt: number, inertia: number, budget: number): number {
  if (!(budget > 0) || !(dt > 0) || !(inertia > 0)) return 0;
  const omegaFree = omegaBefore + (motorTorque * dt) / inertia;
  const arrestTorque = (inertia * omegaFree) / dt;
  return -clamp(arrestTorque, -budget, budget);
}

interface CachedFragment {
  drumCenters: Vec3[];
  hopperCenters: Vec3[];
  result: ConfinementFragment | null;
  included: boolean;
  drumInside: (ContainmentSample | undefined)[];
  hopperInside: (ContainmentSample | undefined)[];
}

interface ContainmentSample {
  local: Vec3;
  inside: boolean;
  /** Lower bound on the distance from `local` to the surface. */
  distanceLowerM: number;
}

interface ClearanceQuery {
  clearance: number;
  point: Vec3;
  normal: Vec3;
  triangle: number;
}

/**
 * Signed clearance with the same result as sphereSurfaceClearance.
 * Containment uses ray parity, which is the expensive part, so a previous containment
 * result is reused while the sphere centre has moved less than its distance to the surface.
 * A centre that moves less than that distance cannot cross the surface.
 */
function cachedSphereClearance(
  surface: SurfaceGeometry,
  center: Vec3,
  radius: number,
  search: number,
  samples: (ContainmentSample | undefined)[],
  sphereIndex: number,
): ClearanceQuery | null {
  const local = toSurfaceFrame(surface, center);
  const closest = surface.index.closestPoint(local[0], local[1], local[2], search + radius);
  const previous = samples[sphereIndex];
  let inside: boolean;
  if (previous && distance(local, previous.local) < previous.distanceLowerM - 1e-9) {
    inside = previous.inside;
  } else {
    const lo = surface.index.boundsMin;
    const hi = surface.index.boundsMax;
    if (local[0] < lo[0] || local[1] < lo[1] || local[2] < lo[2] || local[0] > hi[0] || local[1] > hi[1] || local[2] > hi[2]) inside = false;
    else inside = surface.index.insideAlongRay(local[0], local[1], local[2]);
  }

  let far: { distance: number; point: [number, number, number]; triangle: number } | null = null;
  let farChecked = false;
  // Outside the solid, a centre with no surface inside the search range is far from the surface.
  // The wider 10 mm search is needed only to distinguish an embedded centre from one beyond that range.
  if (!closest && inside && search + radius < 0.01) {
    far = surface.index.closestPoint(local[0], local[1], local[2], 0.01);
    farChecked = true;
    if (!far) {
      samples[sphereIndex] = { local, inside, distanceLowerM: 0.01 };
      return null;
    }
  }
  const distanceLowerM = closest ? closest.distance : farChecked && far ? far.distance : search + radius;
  samples[sphereIndex] = { local, inside, distanceLowerM };

  if (!closest) {
    if (!inside) return null;
    return { clearance: -radius - search, point: center, normal: [0, 1, 0], triangle: -1 };
  }
  const point = toWorldFrame(surface, closest.point);
  let normal: Vec3;
  if (closest.distance > 1e-12) {
    normal = [(center[0] - point[0]) / closest.distance, (center[1] - point[1]) / closest.distance, (center[2] - point[2]) / closest.distance];
    if (inside) normal = [-normal[0], -normal[1], -normal[2]];
  } else {
    const localNormal = surface.index.triangleNormal(closest.triangle);
    const origin = toWorldFrame(surface, [0, 0, 0]);
    const tip = toWorldFrame(surface, localNormal);
    const n: Vec3 = [tip[0] - origin[0], tip[1] - origin[1], tip[2] - origin[2]];
    normal = inside ? [-n[0], -n[1], -n[2]] : n;
  }
  const signed = inside ? -closest.distance : closest.distance;
  return { clearance: signed - radius, point, normal, triangle: closest.triangle };
}

function distance(a: Vec3, b: Vec3): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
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

export class HeuristicResistance {
  budgetNm = 0;
  appliedTorqueNm = 0;
  eligibleFragments = 0;
  invalidCandidates = 0;
  peakScore = 0;
  peakEligible = 0;
  peakInvalid = 0;
  peakBudgetNm = 0;
  peakAppliedResistanceNm = 0;
  queryMs = 0;
  fragments: ConfinementFragment[] = [];
  private nextSampleS = 0;
  private rapierResidualTorqueNm = 0;
  private cache = new Map<number, CachedFragment>();
  reusedFragments = 0;
  queriedFragments = 0;

  constructor(
    private readonly sim: DispenserSimulation,
    private readonly metrics: EngineeringMetrics,
  ) {}

  get enabled(): boolean {
    return this.sim.params.heuristicDebrisResistance === true;
  }

  get thresholdM(): number {
    const um = this.sim.params.heuristicConfinementUm;
    return (um === undefined || !Number.isFinite(um) ? DEFAULT_CONFINEMENT_UM : Math.max(0, um)) / 1e6;
  }

  get forceN(): number {
    const force = this.sim.params.heuristicForceN;
    return force === undefined || !Number.isFinite(force) ? DEFAULT_EFFECTIVE_FORCE_N : Math.max(0, force);
  }

  reset() {
    this.budgetNm = 0;
    this.appliedTorqueNm = 0;
    this.eligibleFragments = 0;
    this.invalidCandidates = 0;
    this.peakScore = 0;
    this.peakEligible = 0;
    this.peakInvalid = 0;
    this.peakBudgetNm = 0;
    this.peakAppliedResistanceNm = 0;
    this.fragments = [];
    this.nextSampleS = 0;
    this.rapierResidualTorqueNm = 0;
    this.cache.clear();
  }

  /** Refresh confinement at 1 kHz. Returns the current torque budget. */
  refreshBudget(): number {
    // Confinement is measured independently of whether the experimental resistance is applied.
    // Zero effective force keeps confinement measurements and applies no additional resistance.
    if (this.sim.timeS + 1e-12 < this.nextSampleS) return this.budgetNm;
    this.nextSampleS = this.sim.timeS + 1 / HEURISTIC_SAMPLE_HZ;
    const started = performance.now();
    this.evaluate();
    this.queryMs += performance.now() - started;
    return this.budgetNm;
  }

  private evaluate() {
    const { drum, hopper } = this.metrics.surfaces();
    const X = this.thresholdM;
    const search = Math.max(X, PENETRATION_LIMIT_M) + SWEPT_MARGIN_M;
    const exited = new Set(this.sim.crossings.filter((c) => c.kind === "debris").map((c) => c.id));
    const fragments: ConfinementFragment[] = [];
    let budget = 0;
    let eligible = 0;
    let invalid = 0;
    let peakScore = 0;

    for (const particle of this.sim.particles) {
      if (particle.info.kind !== "debris") continue;
      if (particle.disabled || particle.counted || exited.has(particle.info.id)) continue;
      const g = geometryOf(particle);
      const spheres = worldSpheres(g);
      const drumCenters = spheres.map((sphere) => toSurfaceFrame(drum, sphere.center));
      const hopperCenters = spheres.map((sphere) => toSurfaceFrame(hopper, sphere.center));
      const cached = this.cache.get(particle.info.id);
      if (cached && cached.drumCenters.length === spheres.length) {
        let drumMove = 0;
        let hopperMove = 0;
        for (let i = 0; i < spheres.length; i++) {
          drumMove = Math.max(drumMove, distance(drumCenters[i], cached.drumCenters[i]));
          hopperMove = Math.max(hopperMove, distance(hopperCenters[i], cached.hopperCenters[i]));
        }
        const previous = cached.result;
        let reusable = false;
        if (!cached.included) {
          // A fragment omitted previously stays omitted only if it cannot have reached both surfaces.
          if (previous) {
            // A missing query means the surface is at least `search` away, and no farther distance is known.
            const drumLower = Number.isFinite(previous.drumClearanceM) ? previous.drumClearanceM : search;
            const hopperLower = Number.isFinite(previous.hopperClearanceM) ? previous.hopperClearanceM : search;
            const drumFar = drumLower - drumMove > search;
            const hopperFar = hopperLower - hopperMove > search;
            // Penetration of either surface makes the fragment invalid even when it is far from the other surface.
            const drumSafe = drumLower - drumMove >= -PENETRATION_LIMIT_M;
            const hopperSafe = hopperLower - hopperMove >= -PENETRATION_LIMIT_M;
            reusable = (drumFar || hopperFar) && drumSafe && hopperSafe;
          }
        } else if (previous && previous.status === "clear") {
          const drumLower = Number.isFinite(previous.drumClearanceM) ? previous.drumClearanceM : search;
          const hopperLower = Number.isFinite(previous.hopperClearanceM) ? previous.hopperClearanceM : search;
          const drumFar = drumLower - drumMove > X;
          const hopperFar = hopperLower - hopperMove > X;
          // Penetration of either surface makes the fragment invalid even when it is far from the other surface.
          const drumSafe = drumLower - drumMove >= -PENETRATION_LIMIT_M;
          const hopperSafe = hopperLower - hopperMove >= -PENETRATION_LIMIT_M;
          reusable = (drumFar || hopperFar) && drumSafe && hopperSafe;
        } else if (previous && previous.status === "invalid" && previous.reason === "surface penetration exceeds 10 µm") {
          const drumDeep = previous.drumClearanceM + drumMove < -PENETRATION_LIMIT_M;
          const hopperDeep = previous.hopperClearanceM + hopperMove < -PENETRATION_LIMIT_M;
          reusable = (drumDeep || hopperDeep) && previous.drumClearanceM > -Infinity;
        }
        if (reusable) {
          this.reusedFragments++;
          if (previous) {
            if (cached.included) {
              fragments.push(previous);
              if (previous.status === "invalid") invalid++;
            }
          }
          continue;
        }
      }
      this.queriedFragments++;
      const drumInside = cached?.drumInside ?? [];
      const hopperInside = cached?.hopperInside ?? [];
      const remember = (result: ConfinementFragment | null, included: boolean) => {
        this.cache.set(particle.info.id, { drumCenters, hopperCenters, result, included, drumInside, hopperInside });
      };
      let drumClearance = Infinity;
      let hopperClearance = Infinity;
      let opposing = false;
      let uncertain = false;
      let deepPenetration = false;

      for (let sphereIndex = 0; sphereIndex < spheres.length; sphereIndex++) {
        const sphere = spheres[sphereIndex];
        const d = cachedSphereClearance(drum, sphere.center, sphere.radius, search, drumInside, sphereIndex);
        const h = cachedSphereClearance(hopper, sphere.center, sphere.radius, search, hopperInside, sphereIndex);
        if (d && d.clearance < drumClearance) drumClearance = d.clearance;
        if (h && h.clearance < hopperClearance) hopperClearance = h.clearance;
        if ((d && d.triangle < 0) || (h && h.triangle < 0)) uncertain = true;
        if ((d && d.clearance < -PENETRATION_LIMIT_M) || (h && h.clearance < -PENETRATION_LIMIT_M)) deepPenetration = true;
        if (!d || !h || d.clearance > INTERFACE_BAND_M || h.clearance > INTERFACE_BAND_M) continue;
        const facing = d.normal[0] * h.normal[0] + d.normal[1] * h.normal[1] + d.normal[2] * h.normal[2] < 0;
        const separation = Math.hypot(d.point[0] - h.point[0], d.point[1] - h.point[1], d.point[2] - h.point[2]);
        if (facing && separation <= 2 * INTERFACE_BAND_M + sphere.radius * 2) opposing = true;
      }

      if (!deepPenetration && (!Number.isFinite(drumClearance) || !Number.isFinite(hopperClearance))) {
        remember({
          id: particle.info.id,
          score: 0,
          drumClearanceM: drumClearance,
          hopperClearanceM: hopperClearance,
          radiusM: this.metrics.distanceFromShaft(g.position),
          status: "clear",
          reason: "far from the drum or the hopper",
        }, false);
        continue;
      }
      const nearBoth = drumClearance <= search && hopperClearance <= search;
      if (!nearBoth && !deepPenetration) {
        remember({
          id: particle.info.id,
          score: 0,
          drumClearanceM: drumClearance,
          hopperClearanceM: hopperClearance,
          radiusM: this.metrics.distanceFromShaft(g.position),
          status: "clear",
          reason: "not near both surfaces",
        }, false);
        continue;
      }

      const position = g.position;
      const radiusM = this.metrics.distanceFromShaft(position);

      if (deepPenetration || uncertain) {
        if (nearBoth || deepPenetration) {
          invalid++;
          const invalidFragment: ConfinementFragment = {
            id: particle.info.id,
            score: 0,
            drumClearanceM: drumClearance,
            hopperClearanceM: hopperClearance,
            radiusM,
            status: "invalid",
            reason: deepPenetration ? "surface penetration exceeds 10 µm" : "containment is uncertain",
          };
          fragments.push(invalidFragment);
          remember(invalidFragment, true);
        }
        continue;
      }

      const score = opposing ? confinementWeight(drumClearance, X) * confinementWeight(hopperClearance, X) : 0;
      if (score > 0) {
        eligible++;
        peakScore = Math.max(peakScore, score);
        budget += score * this.forceN * radiusM;
      }
      const fragment: ConfinementFragment = {
        id: particle.info.id,
        score,
        drumClearanceM: drumClearance,
        hopperClearanceM: hopperClearance,
        radiusM,
        status: score > 0 ? "eligible" : "clear",
        reason: opposing ? "opposing drum and hopper surfaces" : "drum and hopper surfaces do not oppose each other",
      };
      fragments.push(fragment);
      remember(fragment, true);
    }

    this.fragments = fragments;
    this.budgetNm = budget;
    this.eligibleFragments = eligible;
    this.invalidCandidates = invalid;
    this.peakScore = Math.max(this.peakScore, peakScore);
    this.peakEligible = Math.max(this.peakEligible, eligible);
    this.peakInvalid = Math.max(this.peakInvalid, invalid);
    this.peakBudgetNm = Math.max(this.peakBudgetNm, budget);
  }

  recordApplied(torqueNm: number) {
    this.appliedTorqueNm = torqueNm;
    const resistance = -this.sim.params.rotationDirection * torqueNm;
    this.peakAppliedResistanceNm = Math.max(this.peakAppliedResistanceNm, Math.abs(resistance));
  }

  recordResidual(residualNm: number) {
    this.rapierResidualTorqueNm = residualNm;
  }

  get rapierResidualResistanceNm(): number {
    return -this.sim.params.rotationDirection * this.rapierResidualTorqueNm;
  }

  state(): ConfinementState & {
    rapierResidualResistanceNm: number;
    peakEligibleFragments: number;
    peakInvalidCandidates: number;
    peakBudgetNm: number;
    peakAppliedResistanceNm: number;
    confinementThresholdUm: number;
    effectiveForceN: number;
    label: string;
  } {
    return {
      enabled: this.enabled,
      budgetNm: this.budgetNm,
      appliedTorqueNm: this.appliedTorqueNm,
      appliedResistanceNm: -this.sim.params.rotationDirection * this.appliedTorqueNm,
      eligibleFragments: this.eligibleFragments,
      invalidCandidates: this.invalidCandidates,
      peakScore: this.peakScore,
      fragments: this.fragments,
      queryMs: this.queryMs,
      rapierResidualResistanceNm: this.rapierResidualResistanceNm,
      peakEligibleFragments: this.peakEligible,
      peakInvalidCandidates: this.peakInvalid,
      peakBudgetNm: this.peakBudgetNm,
      peakAppliedResistanceNm: this.peakAppliedResistanceNm,
      confinementThresholdUm: this.thresholdM * 1e6,
      effectiveForceN: this.forceN,
      label: "Uncalibrated confinement-based resistance estimate",
    };
  }
}
