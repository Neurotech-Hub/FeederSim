import type { MeshData, Quat, SimulationParams, Vec3 } from "../types";
import { collisionGroups, collisionGroupsInteract } from "../collision-groups";
import { twistAngle } from "../math";
import { analyzeEscape, type EscapeOutcome } from "./escape";
import { solveLocalRigidContact, type LocalContactResult } from "./local-contact";
import { closestPointOnTriangle } from "../spatial";
import {
  particleBoundRadius,
  particleClearance,
  particlePairClearance,
  particleSurfaceContacts,
  sphereSurfaceClearance,
  surfaceFromMesh,
  toSurfaceFrame,
  withPose,
  worldSpheres,
  type ParticleGeometry,
  type SurfaceGeometry,
} from "./geometry";
import type { JamClassification } from "./classify";

const LIMIT_M = 10e-6;
const ADMISSIBLE_M = LIMIT_M - 1e-9;

export interface HybridParticle {
  id: number;
  kind: "pellet" | "debris";
  /** Held in place for a validation control. Fixed Rapier bodies are also immovable. */
  locked?: boolean;
  body: {
    isEnabled(): boolean;
    isFixed?(): boolean;
    translation(): { x: number; y: number; z: number };
    rotation(): { x: number; y: number; z: number; w: number };
    linvel(): { x: number; y: number; z: number };
    angvel(): { x: number; y: number; z: number };
    principalInertia(): { x: number; y: number; z: number };
    principalInertiaLocalFrame(): { x: number; y: number; z: number; w: number };
    setTranslation(position: { x: number; y: number; z: number }, wake: boolean): void;
    setRotation(rotation: { x: number; y: number; z: number; w: number }, wake: boolean): void;
    setLinvel(velocity: { x: number; y: number; z: number }, wake: boolean): void;
    setAngvel(velocity: { x: number; y: number; z: number }, wake: boolean): void;
  };
  spheres: Float32Array;
  massKg: number;
  boundRadius: number;
}

interface Pose {
  position: Vec3;
  rotation: Quat;
}

interface SphereFeature {
  triangle: number;
  clearanceM: number;
  centerInside: boolean;
}

interface ClearanceCache {
  position: Vec3;
  rotation: Quat;
  drumAngle: number;
  clearanceM: number;
  drum: (SphereFeature | null)[];
  hopper: (SphereFeature | null)[];
}

export interface HybridEvent {
  type: "obstruction detected" | "obstruction released" | "unresolved";
  timeS: number;
  durationS?: number;
  commandedAngleDeg: number;
  actualAngleDeg: number;
  proposedAngleDeg: number;
  particleIds: number[];
  penetrationUm: number;
}

export interface HybridParticleState {
  id: number;
  kind: "pellet" | "debris";
  positionMm: Vec3;
  penetrationUm: number;
  drumPenetrationUm: number;
  hopperPenetrationUm: number;
  classification: JamClassification;
  escape: EscapeOutcome | null;
  contact: "none" | "ordinary surface contact" | "potential mechanical entrapment";
}

export interface HybridStepReport {
  drumConstrained: boolean;
  obstruction: boolean;
  particleCorrections: number;
  constrainedParticleIds: number[];
  events: HybridEvent[];
  maximumPenetrationUm: number;
  analyzerMs: number;
  escapeAnalyses: number;
  unresolved: number;
}

interface ColliderGroups {
  collisionGroups(): number;
}

/**
 * Experimental hybrid handling for the loaded dispenser.
 * Particle movement is kept within 10 µm of penetration against the drum and hopper.
 * During rotation, the drum is limited only when the particles involved cannot
 * remain admissible at the proposed drum angle.
 */
export class HybridJamming {
  readonly hopper: SurfaceGeometry;
  private readonly drumMesh: MeshData;
  private readonly pivot: Vec3;
  private readonly axis: Vec3;
  private previous = new Map<number, Pose>();
  private previousMotion = new Map<number, { linvel: Vec3; angvel: Vec3 }>();
  private previousAngle = 0;
  private previousDrumOmega: Vec3 = [0, 0, 0];
  drumInertiaAxis = 0;
  localContact310 = true;
  lastLocalSolve: LocalContactResult | null = null;
  localSolveAttempts = 0;
  localSolveSuccesses = 0;
  localSolveFailures = 0;
  localSolveTimeMs = 0;
  localSolveSteps = 0;
  /** Accumulated drum angular impulse from local contact solves, in N·m·s. */
  localReactionImpulseNms = 0;
  localReactionImpulsePeakNms = 0;
  /** Peak local contact reaction torque, in N·m. */
  localReactionTorquePeakNm = 0;
  /** Local contact reaction torque from the latest step, in N·m. */
  localReactionTorqueNm = 0;
  readonly localSolveIds = new Set<number>();
  private localVelocities = new Map<number, { linvel: Vec3; angvel: Vec3; drumOmega: Vec3 }>();
  private stepReactionAxial = 0;
  private obstruction = false;
  private obstructionStart = 0;
  obstructionDurationS = 0;
  readonly events: HybridEvent[] = [];
  analyzerTimeMs = 0;
  particleCorrections = 0;
  drumConstraints = 0;
  escapeAnalyses = 0;
  maximumPenetrationM = 0;
  private escapeCache = new Map<number, { key: string; outcome: EscapeOutcome; classification: JamClassification }>();
  private clearanceCache = new Map<number, ClearanceCache>();
  clearanceQueries = 0;
  clearanceSkips = 0;
  clearanceRejects = 0;
  localContactUpdates = 0;
  private lastStates = new Map<number, { classification: JamClassification; escape: EscapeOutcome | null }>();
  trapped = new Map<number, { id: number; kind: string; positionMm: Vec3; classification: JamClassification; firstTimeS: number; lastTimeS: number; penetrationUm: number }>();
  unresolvedIds = new Set<number>();
  /** Optional timing buckets filled while profiling. */
  profile: { clearanceScanMs: number; correctionMs: number; rollbackMs: number; steps: number } | null = null;

  constructor(
    drumMesh: MeshData,
    hopperMesh: MeshData,
    private readonly params: SimulationParams,
  ) {
    this.drumMesh = drumMesh;
    this.pivot = [params.rotorPivotMm[0] / 1000, params.rotorPivotMm[1] / 1000, params.rotorPivotMm[2] / 1000];
    this.axis = params.rotorAxis;
    this.hopper = surfaceFromMesh("hopper", "hopper", [hopperMesh], params.frictionDebris, { kind: "fixed" }, 0.001);
  }

  private drumAt(angle: number): SurfaceGeometry {
    return surfaceFromMesh("drum", "drum", [this.drumMesh], this.params.frictionDebris, { kind: "rotation", axis: this.axis, pivot: this.pivot, angle }, 0.001);
  }

  private geometry(particle: HybridParticle, pose: Pose): ParticleGeometry {
    return {
      id: particle.id,
      kind: particle.kind,
      position: pose.position,
      rotation: pose.rotation,
      spheres: particle.spheres,
      massKg: particle.massKg,
    };
  }

  private penetration(particle: HybridParticle, pose: Pose, surfaces: SurfaceGeometry[], exact = true): number {
    const angle = surfaces[0]?.motion.kind === "rotation" ? surfaces[0].motion.angle : 0;
    const clearance = this.clearanceOf(particle, pose, angle, exact).clearanceM;
    return Math.max(0, -clearance);
  }

  /**
   * Whether penetration exceeds the admissible limit. A cached clearance bound is
   * used when it already decides the comparison; otherwise the pose is measured.
   */
  private exceedsAdmissible(particle: HybridParticle, pose: Pose, surfaces: SurfaceGeometry[]): boolean {
    const angle = surfaces[0]?.motion.kind === "rotation" ? surfaces[0].motion.angle : 0;
    const cache = this.clearanceCache.get(particle.id);
    if (cache) {
      const motion = this.motionBound(particle, cache, pose, angle);
      if (motion <= 1e-15) return Math.max(0, -cache.clearanceM) > ADMISSIBLE_M;
      // Clearance is 1-Lipschitz in the motion bound, so these tests cannot
      // misclassify a pose that the exact measurement would accept or reject.
      if (cache.clearanceM - motion >= -ADMISSIBLE_M) return false;
      if (cache.clearanceM + motion < -ADMISSIBLE_M) return true;
    }
    return this.penetration(particle, pose, surfaces) > ADMISSIBLE_M;
  }

  /** Surface contacts, querying only spheres whose cached clearance can still form a contact. */
  private contactsWithin(particle: HybridParticle, pose: Pose, surfaces: SurfaceGeometry[], contactDistance: number, maximumClearance: number) {
    const angle = surfaces[0]?.motion.kind === "rotation" ? surfaces[0].motion.angle : 0;
    this.clearanceOf(particle, pose, angle, true);
    const cache = this.clearanceCache.get(particle.id);
    const geometry = this.geometry(particle, pose);
    return surfaces.flatMap((surface) => {
      const features = surface.role === "drum" ? cache?.drum : surface.role === "hopper" ? cache?.hopper : undefined;
      const mask = features?.map((feature) => !feature || feature.clearanceM <= contactDistance);
      return particleSurfaceContacts(geometry, surface, contactDistance, mask).contacts.filter((contact) => contact.clearance <= maximumClearance);
    });
  }

  private rotationAngle(a: Quat, b: Quat) {
    const cosine = Math.min(1, Math.abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]));
    return 2 * Math.acos(cosine);
  }

  private motionBound(particle: HybridParticle, cache: ClearanceCache, pose: Pose, angle: number) {
    const translation = this.distance(cache.position, pose.position);
    const rotation = particle.boundRadius * this.rotationAngle(cache.rotation, pose.rotation);
    const radial = Math.hypot(pose.position[0] - this.pivot[0], pose.position[1] - this.pivot[1]) + particle.boundRadius;
    const drum = radial * Math.abs(angle - cache.drumAngle);
    return translation + rotation + drum;
  }

  private edgeDistance(point: Vec3, vertices: Float32Array, triangle: number) {
    const o = triangle * 9;
    let nearest = Infinity;
    for (let edge = 0; edge < 3; edge++) {
      const a = o + edge * 3;
      const b = o + ((edge + 1) % 3) * 3;
      const abx = vertices[b] - vertices[a], aby = vertices[b + 1] - vertices[a + 1], abz = vertices[b + 2] - vertices[a + 2];
      const length = abx * abx + aby * aby + abz * abz || 1;
      const t = Math.max(0, Math.min(1, ((point[0] - vertices[a]) * abx + (point[1] - vertices[a + 1]) * aby + (point[2] - vertices[a + 2]) * abz) / length));
      nearest = Math.min(nearest, Math.hypot(point[0] - (vertices[a] + abx * t), point[1] - (vertices[a + 1] + aby * t), point[2] - (vertices[a + 2] + abz * t)));
    }
    return nearest;
  }

  private localFeatureClearance(surface: SurfaceGeometry, center: Vec3, radius: number, feature: SphereFeature, margin: number): number | null {
    if (feature.triangle < 0 || feature.centerInside) return null;
    const local = toSurfaceFrame(surface, center);
    const point = closestPointOnTriangle(local[0], local[1], local[2], surface.index.vertices, feature.triangle * 9);
    if (this.edgeDistance(point, surface.index.vertices, feature.triangle) <= margin) return null;
    const distance = Math.hypot(point[0] - local[0], point[1] - local[1], point[2] - local[2]);
    // The cached feature is usable only while the sphere remains outside the solid.
    if (distance + 1e-9 < feature.clearanceM + radius - margin) return null;
    const clearance = distance - radius;
    // Near the penetration limit, confirm the nearest triangle with a mesh query.
    // A cached triangle can remain locally valid while another triangle becomes closer.
    if (clearance < 20e-6) return null;
    return clearance;
  }

  /** Distance from a point to the surface bounding box, in the surface frame. Zero inside the box. */
  private boxDistance(surface: SurfaceGeometry, center: Vec3) {
    const local = toSurfaceFrame(surface, center);
    const lo = surface.index.boundsMin;
    const hi = surface.index.boundsMax;
    return Math.hypot(
      Math.max(lo[0] - local[0], 0, local[0] - hi[0]),
      Math.max(lo[1] - local[1], 0, local[1] - hi[1]),
      Math.max(lo[2] - local[2], 0, local[2] - hi[2]),
    );
  }

  /**
   * Search only far enough to decide contact or the permitted penetration.
   * Cached clearance is a lower bound, not a search radius.
   */
  private searchRadius(radius: number, motion: number) {
    return radius + LIMIT_M + Math.max(0, motion) + 50e-6;
  }

  private queryFeature(surface: SurfaceGeometry, center: Vec3, radius: number, previous?: SphereFeature | null, motion = 0): SphereFeature {
    const outside = this.boxDistance(surface, center);
    const reach = this.searchRadius(radius, motion);
    // Far outside the mesh box, separation is known without a triangle query.
    if (outside > reach) {
      this.clearanceRejects++;
      return { triangle: -1, clearanceM: outside - radius, centerInside: false };
    }

    this.clearanceQueries++;
    const previousDistance = previous && !previous.centerInside ? previous.clearanceM + radius : null;
    const stayedOutside = previousDistance !== null && motion < previousDistance;
    const local = toSurfaceFrame(surface, center);
    const closest = surface.index.closestPoint(local[0], local[1], local[2], reach);
    if (closest && (stayedOutside || outside > 0)) {
      const clearance = closest.distance - radius;
      // A separated sphere only needs a conservative lower bound.
      if (clearance > LIMIT_M) return { triangle: -1, clearanceM: clearance, centerInside: false };
      return { triangle: closest.triangle, clearanceM: clearance, centerInside: false };
    }
    // No triangle inside the contact search band. If the centre stayed outside the
    // solid, the sphere is separated by more than the penetration limit.
    if (!closest && (outside > 0 || stayedOutside)) {
      return { triangle: -1, clearanceM: Math.max(outside, reach) - radius, centerInside: false };
    }
    // The centre is inside the bounding box, or it may have crossed the surface.
    // Signed clearance, including containment, is required only in that case.
    const query = sphereSurfaceClearance(surface, center, radius, radius + 0.002);
    if (!query) return { triangle: -1, clearanceM: Math.max(LIMIT_M, reach - radius), centerInside: false };
    return { triangle: query.triangle, clearanceM: query.clearance, centerInside: query.clearance + radius < 0 };
  }

  /** Clearance query used by the distance regression. Counts triangle searches, not box rejections. */
  probeSphereClearance(surface: "drum" | "hopper", center: Vec3, radius: number, motion = 0, angle = 0) {
    const geometry = surface === "drum" ? this.drumAt(angle) : this.hopper;
    const before = this.clearanceQueries;
    const feature = this.queryFeature(geometry, center, radius, null, motion);
    return { clearanceM: feature.clearanceM, triangleQueries: this.clearanceQueries - before, rejected: this.clearanceRejects };
  }

  private fullClearance(particle: HybridParticle, pose: Pose, angle: number): ClearanceCache {
    const geometry = this.geometry(particle, pose);
    const drum = this.drumAt(angle);
    const spheres = worldSpheres(geometry);
    const drumFeatures: (SphereFeature | null)[] = [];
    const hopperFeatures: (SphereFeature | null)[] = [];
    let clearance = Infinity;
    for (const sphere of spheres) {
      const drumFeature = this.queryFeature(drum, sphere.center, sphere.radius);
      const hopperFeature = this.queryFeature(this.hopper, sphere.center, sphere.radius);
      drumFeatures.push(drumFeature);
      hopperFeatures.push(hopperFeature);
      clearance = Math.min(clearance, drumFeature.clearanceM, hopperFeature.clearanceM);
    }
    if (!Number.isFinite(clearance)) clearance = 0.002;
    return {
      position: pose.position,
      rotation: pose.rotation,
      drumAngle: angle,
      clearanceM: clearance,
      drum: drumFeatures,
      hopper: hopperFeatures,
    };
  }

  /** Refresh only the sphere features whose cached triangle or clearance bound is no longer safe. */
  private refreshClearance(particle: HybridParticle, pose: Pose, angle: number, cache: ClearanceCache, motion: number): ClearanceCache {
    const geometry = this.geometry(particle, pose);
    const drum = this.drumAt(angle);
    const previousDrumSurface = this.drumAt(cache.drumAngle);
    const spheres = worldSpheres(geometry);
    const previousSpheres = worldSpheres(this.geometry(particle, { position: cache.position, rotation: cache.rotation }));
    const margin = motion + 20e-6;
    const drumFeatures: SphereFeature[] = [];
    const hopperFeatures: SphereFeature[] = [];
    let clearance = Infinity;
    let usedLocal = false;
    for (let i = 0; i < spheres.length; i++) {
      const sphere = spheres[i];
      const previousCenter = previousSpheres[i]?.center ?? sphere.center;
      // Relative motion of this sphere, not the particle bound. A loose bound
      // forces containment tests for spheres that cannot have crossed the surface.
      const hopperMotion = this.distance(previousCenter, sphere.center);
      const drumMotion = this.distance(toSurfaceFrame(previousDrumSurface, previousCenter), toSurfaceFrame(drum, sphere.center));
      const previousDrum = cache.drum[i];
      const previousHopper = cache.hopper[i];
      let drumFeature: SphereFeature;
      let hopperFeature: SphereFeature;
      const drumLocal = previousDrum && previousDrum.triangle >= 0 ? this.localFeatureClearance(drum, sphere.center, sphere.radius, previousDrum, margin) : previousDrum && previousDrum.triangle < 0 && previousDrum.clearanceM - motion > 50e-6 ? previousDrum.clearanceM - motion : null;
      const hopperLocal = previousHopper && previousHopper.triangle >= 0 ? this.localFeatureClearance(this.hopper, sphere.center, sphere.radius, previousHopper, margin) : previousHopper && previousHopper.triangle < 0 && previousHopper.clearanceM - motion > 50e-6 ? previousHopper.clearanceM - motion : null;
      if (drumLocal !== null && previousDrum) {
        drumFeature = { triangle: previousDrum.triangle, clearanceM: drumLocal, centerInside: false };
        usedLocal = true;
      } else drumFeature = this.queryFeature(drum, sphere.center, sphere.radius, previousDrum, drumMotion);
      if (hopperLocal !== null && previousHopper) {
        hopperFeature = { triangle: previousHopper.triangle, clearanceM: hopperLocal, centerInside: false };
        usedLocal = true;
      } else hopperFeature = this.queryFeature(this.hopper, sphere.center, sphere.radius, previousHopper, hopperMotion);
      drumFeatures.push(drumFeature);
      hopperFeatures.push(hopperFeature);
      clearance = Math.min(clearance, drumFeature.clearanceM, hopperFeature.clearanceM);
    }
    if (usedLocal) this.localContactUpdates++;
    return { position: pose.position, rotation: pose.rotation, drumAngle: angle, clearanceM: clearance, drum: drumFeatures, hopper: hopperFeatures };
  }

  /**
   * Signed clearance, using the last verified pose when motion cannot consume
   * the remaining clearance, and local contact triangles when the contact feature is unchanged.
   */
  private clearanceOf(particle: HybridParticle, pose: Pose, angle: number, exact = false): { clearanceM: number; verified: boolean } {
    const cache = this.clearanceCache.get(particle.id);
    if (cache) {
      const motion = this.motionBound(particle, cache, pose, angle);
      // The cached clearance was measured at this pose. Reuse it for exact checks too.
      if (motion <= 1e-15) {
        this.clearanceSkips++;
        return { clearanceM: cache.clearanceM, verified: true };
      }
      if (!exact && cache.clearanceM - motion >= -ADMISSIBLE_M) {
        this.clearanceSkips++;
        return { clearanceM: cache.clearanceM - motion, verified: false };
      }
      const refreshed = this.refreshClearance(particle, pose, angle, cache, motion);
      this.clearanceCache.set(particle.id, refreshed);
      return { clearanceM: refreshed.clearanceM, verified: true };
    }
    const verified = this.fullClearance(particle, pose, angle);
    this.clearanceCache.set(particle.id, verified);
    return { clearanceM: verified.clearanceM, verified: true };
  }

  private localClearance(particle: HybridParticle, pose: Pose, angle: number, cache: ClearanceCache, motion: number): ClearanceCache | null {
    const geometry = this.geometry(particle, pose);
    const drum = this.drumAt(angle);
    const spheres = worldSpheres(geometry);
    if (spheres.length !== cache.drum.length || spheres.length !== cache.hopper.length) return null;
    let clearance = Infinity;
    const margin = motion + 20e-6;
    const drumFeatures: (SphereFeature | null)[] = [];
    const hopperFeatures: (SphereFeature | null)[] = [];
    for (let i = 0; i < spheres.length; i++) {
      const sphere = spheres[i];
      const drumFeature = cache.drum[i];
      const hopperFeature = cache.hopper[i];
      if (!drumFeature || !hopperFeature) {
        this.localFallback.missing++;
        return null;
      }
      const drumLocal = drumFeature.triangle < 0 ? drumFeature.clearanceM - motion : this.localFeatureClearance(drum, sphere.center, sphere.radius, drumFeature, margin);
      const hopperLocal = hopperFeature.triangle < 0 ? hopperFeature.clearanceM - motion : this.localFeatureClearance(this.hopper, sphere.center, sphere.radius, hopperFeature, margin);
      if (drumLocal === null || hopperLocal === null) {
        this.localFallback.edgeOrInside++;
        return null;
      }
      if (drumFeature.triangle < 0 && drumLocal <= 50e-6) {
        this.localFallback.farReached++;
        return null;
      }
      if (hopperFeature.triangle < 0 && hopperLocal <= 50e-6) {
        this.localFallback.farReached++;
        return null;
      }
      drumFeatures.push({ triangle: drumFeature.triangle, clearanceM: drumLocal, centerInside: false });
      hopperFeatures.push({ triangle: hopperFeature.triangle, clearanceM: hopperLocal, centerInside: false });
      clearance = Math.min(clearance, drumLocal, hopperLocal);
    }
    if (!Number.isFinite(clearance)) return null;
    return { position: pose.position, rotation: pose.rotation, drumAngle: angle, clearanceM: clearance, drum: drumFeatures, hopper: hopperFeatures };
  }

  static poseOf(particle: HybridParticle): Pose {
    const t = particle.body.translation();
    const r = particle.body.rotation();
    return { position: [t.x, t.y, t.z], rotation: [r.x, r.y, r.z, r.w] };
  }

  /** Store poses before the physics step so an inadmissible proposal can be limited. */
  capture(particles: HybridParticle[], angle: number, drumOmega: Vec3 = [0, 0, 0]) {
    this.previousAngle = angle;
    this.previousDrumOmega = drumOmega;
    this.previous.clear();
    this.previousMotion.clear();
    this.localVelocities.clear();
    this.lastLocalSolve = null;
    this.stepReactionAxial = 0;
    this.localReactionTorqueNm = 0;
    for (const particle of particles) {
      if (!particle.body.isEnabled()) continue;
      this.previous.set(particle.id, HybridJamming.poseOf(particle));
      const linvel = particle.body.linvel();
      const angvel = particle.body.angvel();
      this.previousMotion.set(particle.id, { linvel: [linvel.x, linvel.y, linvel.z], angvel: [angvel.x, angvel.y, angvel.z] });
    }
  }

  private slerp(a: Quat, b: Quat, t: number): Quat {
    let [bx, by, bz, bw] = b;
    let cosine = a[0] * bx + a[1] * by + a[2] * bz + a[3] * bw;
    if (cosine < 0) {
      bx = -bx; by = -by; bz = -bz; bw = -bw;
      cosine = -cosine;
    }
    if (cosine > 0.9995) {
      const q: Quat = [a[0] + (bx - a[0]) * t, a[1] + (by - a[1]) * t, a[2] + (bz - a[2]) * t, a[3] + (bw - a[3]) * t];
      const n = Math.hypot(...q) || 1;
      return q.map((v) => v / n) as Quat;
    }
    const theta = Math.acos(Math.max(-1, Math.min(1, cosine)));
    const s = Math.sin(theta);
    const wa = Math.sin((1 - t) * theta) / s;
    const wb = Math.sin(t * theta) / s;
    return [a[0] * wa + bx * wb, a[1] * wa + by * wb, a[2] * wa + bz * wb, a[3] * wa + bw * wb];
  }

  private interpolate(a: Pose, b: Pose, t: number): Pose {
    return {
      position: a.position.map((v, i) => v + (b.position[i] - v) * t) as Vec3,
      rotation: this.slerp(a.rotation, b.rotation, t),
    };
  }

  private distance(a: Vec3, b: Vec3) {
    return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
  }

  private fractionAlong(particle: HybridParticle, from: Pose, to: Pose, surfaces: SurfaceGeometry[]): number {
    if (this.exceedsAdmissible(particle, from, surfaces)) return 0;
    let low = 0;
    let high = 1;
    let invalid = false;
    for (let i = 1; i <= 12; i++) {
      const f = i / 12;
      if (this.exceedsAdmissible(particle, this.interpolate(from, to, f), surfaces)) {
        high = f;
        invalid = true;
        break;
      }
      low = f;
    }
    if (!invalid) return 1;
    for (let i = 0; i < 16; i++) {
      const mid = (low + high) / 2;
      if (this.exceedsAdmissible(particle, this.interpolate(from, to, mid), surfaces)) high = mid;
      else low = mid;
    }
    return low;
  }

  private slidingTargets(particle: HybridParticle, before: Pose, proposed: Pose, surfaces: SurfaceGeometry[]): Pose[] {
    const contacts = this.contactsWithin(particle, before, surfaces, 20e-6, 20e-6);
    const displacement: Vec3 = [
      proposed.position[0] - before.position[0],
      proposed.position[1] - before.position[1],
      proposed.position[2] - before.position[2],
    ];
    for (let iteration = 0; iteration < 6; iteration++) {
      for (const contact of contacts) {
        const n = contact.normal;
        const into = displacement[0] * n[0] + displacement[1] * n[1] + displacement[2] * n[2];
        if (into < 0) {
          displacement[0] -= into * n[0];
          displacement[1] -= into * n[1];
          displacement[2] -= into * n[2];
        }
      }
    }
    const shifted: Vec3 = [before.position[0] + displacement[0], before.position[1] + displacement[1], before.position[2] + displacement[2]];
    return [
      proposed,
      { position: shifted, rotation: proposed.rotation },
      { position: shifted, rotation: before.rotation },
      { position: before.position, rotation: proposed.rotation },
    ];
  }

  /** Best admissible pose reachable along the proposed movement or sliding along contact surfaces. */
  /** Move a particle out along its penetrating contacts until the pose is admissible. */
  private separate(particle: HybridParticle, pose: Pose, surfaces: SurfaceGeometry[]): Pose {
    let current = pose;
    for (let iteration = 0; iteration < 4; iteration++) {
      const penetration = this.penetration(particle, current, surfaces);
      if (penetration <= ADMISSIBLE_M) return current;
      const contacts = this.contactsWithin(particle, current, surfaces, 20e-6, 20e-6)
        .filter((contact) => contact.clearance < -ADMISSIBLE_M);
      if (contacts.length === 0) return current;
      let dx = 0, dy = 0, dz = 0;
      for (const contact of contacts) {
        const push = -contact.clearance - ADMISSIBLE_M + 0.2e-6;
        dx += contact.normal[0] * push;
        dy += contact.normal[1] * push;
        dz += contact.normal[2] * push;
      }
      current = {
        position: [current.position[0] + dx, current.position[1] + dy, current.position[2] + dz],
        rotation: current.rotation,
      };
    }
    return current;
  }

  private feasiblePose(particle: HybridParticle, before: Pose, proposed: Pose, surfaces: SurfaceGeometry[]): Pose {
    if (this.exceedsAdmissible(particle, before, surfaces)) return this.separate(particle, before, surfaces);
    let best = before;
    let bestMove = 0;
    const proposedMove = this.distance(before.position, proposed.position);
    for (const candidate of this.slidingTargets(particle, before, proposed, surfaces)) {
      const fraction = this.fractionAlong(particle, before, candidate, surfaces);
      const pose = this.interpolate(before, candidate, fraction);
      const move = this.distance(before.position, pose.position);
      if (move <= proposedMove + 1e-12 && move > bestMove && !this.exceedsAdmissible(particle, pose, surfaces)) {
        best = pose;
        bestMove = move;
      }
    }
    return best;
  }

  private immovable(particle: HybridParticle) {
    return particle.locked === true || particle.body.isFixed?.() === true;
  }

  private applyPose(particle: HybridParticle, pose: Pose) {
    if (this.immovable(particle)) return;
    particle.body.setTranslation({ x: pose.position[0], y: pose.position[1], z: pose.position[2] }, true);
    particle.body.setRotation({ x: pose.rotation[0], y: pose.rotation[1], z: pose.rotation[2], w: pose.rotation[3] }, true);
  }

  private removeInwardVelocity(particle: HybridParticle, pose: Pose, surfaces: SurfaceGeometry[]) {
    if (this.immovable(particle)) return;
    const contacts = this.contactsWithin(particle, pose, surfaces, 20e-6, 0);
    const velocity = particle.body.linvel();
    let vx = velocity.x, vy = velocity.y, vz = velocity.z;
    for (let iteration = 0; iteration < 4; iteration++) {
      for (const contact of contacts) {
        const n = contact.normal;
        const inward = vx * n[0] + vy * n[1] + vz * n[2];
        if (inward >= 0) continue;
        vx -= inward * n[0];
        vy -= inward * n[1];
        vz -= inward * n[2];
      }
    }
    particle.body.setLinvel({ x: vx, y: vy, z: vz }, true);
  }

  /** A fragment is isolated when no other particle is in contact with it. */
  private isolatedFragment(particle: HybridParticle, pose: Pose, particles: HybridParticle[], poses: Map<number, Pose>) {
    const geometry = this.geometry(particle, pose);
    for (const other of particles) {
      if (other.id === particle.id || !other.body.isEnabled()) continue;
      const otherPose = this.previous.get(other.id) ?? poses.get(other.id);
      if (!otherPose) continue;
      if (this.distance(pose.position, otherPose.position) > particle.boundRadius + other.boundRadius + 20e-6) continue;
      if (particlePairClearance(geometry, this.geometry(other, otherPose)).clearance <= 5e-6) return false;
    }
    return true;
  }

  private neighbors(particle: HybridParticle, particles: HybridParticle[], poses: Map<number, Pose>): ParticleGeometry[] {
    const pose = poses.get(particle.id);
    if (!pose) return [];
    const reach = particle.boundRadius + 0.004;
    const result: ParticleGeometry[] = [];
    for (const other of particles) {
      if (other.id === particle.id || !other.body.isEnabled()) continue;
      const otherPose = poses.get(other.id);
      if (!otherPose) continue;
      if (this.distance(pose.position, otherPose.position) > reach + other.boundRadius) continue;
      result.push(this.geometry(other, otherPose));
    }
    return result;
  }

  private classifyEscape(
    particle: HybridParticle,
    pose: Pose,
    current: SurfaceGeometry[],
    proposed: SurfaceGeometry[],
    neighbors: ParticleGeometry[],
    direction: number,
  ): { outcome: EscapeOutcome; classification: JamClassification } {
    const neighborKey = neighbors.map((n) => `${n.id}:${n.position.map((v) => v.toFixed(6)).join(",")}`).join(";");
    const key = `${pose.position.map((v) => v.toFixed(7)).join(",")}:${pose.rotation.map((v) => v.toFixed(6)).join(",")}:${proposed[0].motion.kind === "rotation" ? proposed[0].motion.angle.toFixed(7) : ""}:${direction}:${neighborKey}`;
    const cached = this.escapeCache.get(particle.id);
    if (cached && cached.key === key) return cached;
    this.escapeAnalyses++;
    const escape = analyzeEscape(this.geometry(particle, pose), proposed, neighbors, {
      toleranceM: LIMIT_M,
      axialDirection: [0, 0, 1],
      axialReachM: 0.01,
      initialSurfaces: current,
      locked: this.immovable(particle),
    });
    const classification: JamClassification = escape.outcome === "geometrically-blocked"
      ? "Geometric obstruction"
      : escape.outcome === "unresolved"
        ? "Unresolved"
        : "Displaceable debris";
    const result = { key, outcome: escape.outcome, classification };
    this.escapeCache.set(particle.id, result);
    return result;
  }

  /**
   * Evaluate the state produced by the physics step. Called after the step and
   * before outlet crossings are counted.
   */
  resolve(
    particles: HybridParticle[],
    drum: {
      rotation(): { x: number; y: number; z: number; w: number };
      angvel(): { x: number; y: number; z: number };
      setRotation(rotation: { x: number; y: number; z: number; w: number }, wake: boolean): void;
      setAngvel(velocity: { x: number; y: number; z: number }, wake: boolean): void;
    },
    proposedAngle: number,
    timeS: number,
    commandedAngle: number,
    rotating: boolean,
  ): HybridStepReport {
    const started = performance.now();
    const events: HybridEvent[] = [];
    const previousAngle = this.previousAngle;
    let acceptedAngle = proposedAngle;
    const proposedSurfaces = [this.drumAt(proposedAngle), this.hopper];
    const currentSurfaces = [this.drumAt(previousAngle), this.hopper];
    const proposedPoses = new Map<number, Pose>();
    const active = particles.filter((particle) => particle.body.isEnabled());
    for (const particle of active) proposedPoses.set(particle.id, HybridJamming.poseOf(particle));

    const scanStarted = performance.now();
    const invalid: HybridParticle[] = [];
    for (const particle of active) {
      const pose = proposedPoses.get(particle.id)!;
      if (this.distanceFromMechanism(pose) ) continue;
      let measured = this.penetration(particle, pose, proposedSurfaces, false);
      // Within 1 µm of the limit, refresh from the mesh so a cached bound cannot hide a violation.
      if (measured > 9e-6) measured = this.penetration(particle, pose, proposedSurfaces, true);
      if (measured > ADMISSIBLE_M) invalid.push(particle);
    }
    if (this.profile) this.profile.clearanceScanMs += performance.now() - scanStarted;

    const acceptedPoses = new Map<number, Pose>();
    const corrected = new Set<number>();
    const blocking: { particle: HybridParticle; classification: JamClassification; escape: EscapeOutcome }[] = [];
    let unresolved = 0;
    const direction = Math.sign(proposedAngle - previousAngle);

    const correctionStarted = performance.now();
    for (const particle of invalid) {
      const before = this.previous.get(particle.id) ?? proposedPoses.get(particle.id)!;
      const proposed = proposedPoses.get(particle.id)!;
      const previousAtProposedDrum = this.penetration(particle, before, proposedSurfaces);
      const drumMoved = Math.abs(proposedAngle - previousAngle) > 1e-12;

      // A fixed or locked particle cannot be moved to recover an admissible pose.
      // If the proposed drum angle penetrates it, the drum must stop.
      if (this.immovable(particle)) {
        acceptedPoses.set(particle.id, before);
        if (rotating && drumMoved && previousAtProposedDrum > ADMISSIBLE_M) {
          blocking.push({ particle, classification: "Geometric obstruction", escape: "geometrically-blocked" });
          this.lastStates.set(particle.id, { classification: "Geometric obstruction", escape: "geometrically-blocked" });
        } else if (previousAtProposedDrum > ADMISSIBLE_M || this.penetration(particle, proposed, proposedSurfaces) > ADMISSIBLE_M) {
          unresolved++;
          this.unresolvedIds.add(particle.id);
          this.lastStates.set(particle.id, { classification: "Unresolved", escape: "unresolved" });
        }
        continue;
      }

      if (!rotating || !drumMoved || previousAtProposedDrum <= ADMISSIBLE_M) {
        const pose = this.feasiblePose(particle, before, proposed, proposedSurfaces);
        acceptedPoses.set(particle.id, pose);
        corrected.add(particle.id);
        if (this.penetration(particle, pose, proposedSurfaces) > ADMISSIBLE_M) {
          // An already invalid pose is not preserved. Keep the pose with less penetration
          // only when no admissible pose was found, and record the particle as unresolved.
          const previousPenetration = this.penetration(particle, before, proposedSurfaces);
          const correctedPenetration = this.penetration(particle, pose, proposedSurfaces);
          acceptedPoses.set(particle.id, correctedPenetration < previousPenetration ? pose : before);
          this.unresolvedIds.add(particle.id);
        }
        this.lastStates.set(particle.id, { classification: "Displaceable debris", escape: null });
        continue;
      }

      // An isolated fragment is corrected by a local contact solve from the pre-step state.
      // Fragments touching other particles are left for a later collective solve.
      // Rapier's post-step pose and impulses are not reused, and the pose is not
      // steered toward a geometric escape orientation.
      if (particle.kind === "debris" && this.localContact310 && this.isolatedFragment(particle, before, active, proposedPoses)) {
        const motion = this.previousMotion.get(particle.id);
        if (motion) {
          const inertia = particle.body.principalInertia();
          const frame = particle.body.principalInertiaLocalFrame();
          const gravityDirection = this.params.gravityDirection;
          const gravityLength = Math.hypot(gravityDirection[0], gravityDirection[1], gravityDirection[2]) || 1;
          const solveStarted = performance.now();
          const solved = solveLocalRigidContact(
            this.geometry(particle, before),
            {
              pose: before,
              linvel: motion.linvel,
              angvel: motion.angvel,
              massKg: particle.massKg,
              principalInertia: [inertia.x, inertia.y, inertia.z],
              inertiaFrame: [frame.x, frame.y, frame.z, frame.w],
            },
            {
              axis: this.axis,
              pivot: this.pivot,
              previousAngle,
              proposedAngle,
              omega: this.previousDrumOmega,
              inertiaAxis: this.drumInertiaAxis,
            },
            proposedSurfaces,
            [],
            this.params.timestepS,
            [
              (gravityDirection[0] / gravityLength) * this.params.gravity,
              (gravityDirection[1] / gravityLength) * this.params.gravity,
              (gravityDirection[2] / gravityLength) * this.params.gravity,
            ],
            this.params.angularDamping,
            (this.params.frictionDebris + this.params.frictionPelletRotor) / 2,
            (this.params.frictionDebris + this.params.frictionPelletHousing) / 2,
            this.params.frictionDebris,
          );
          this.localSolveTimeMs += performance.now() - solveStarted;
          this.localSolveAttempts++;
          this.localSolveIds.add(particle.id);
          this.lastLocalSolve = solved;
          const solvedPenetration = this.penetration(particle, solved.pose, proposedSurfaces, true);
          // The stated acceptance limit is 10 µm. The local solve is kept when the
          // STL pose remains within that limit.
          if (solved.penetrationM <= LIMIT_M && solvedPenetration <= LIMIT_M) {
            this.localSolveSuccesses++;
            const solvedAxial = solved.drumOmega[0] * this.axis[0] + solved.drumOmega[1] * this.axis[1] + solved.drumOmega[2] * this.axis[2];
            const stepAxial = (proposedAngle - previousAngle) / this.params.timestepS;
            this.stepReactionAxial += solvedAxial - stepAxial;
            acceptedPoses.set(particle.id, solved.pose);
            corrected.add(particle.id);
            this.localVelocities.set(particle.id, { linvel: solved.linvel, angvel: solved.angvel, drumOmega: solved.drumOmega });
            this.lastStates.set(particle.id, { classification: "Displaceable debris", escape: null });
            continue;
          }
          this.localSolveFailures++;
        }
      }

      // Recover an admissible pose from the physics step before a geometric escape
      // search. Escape analysis is only needed when the particle cannot stay
      // within the penetration limit, and it is too expensive to run on every
      // ordinary contact step.
      if (this.penetration(particle, proposed, proposedSurfaces) <= ADMISSIBLE_M) {
        acceptedPoses.set(particle.id, proposed);
        this.lastStates.set(particle.id, { classification: "Displaceable debris", escape: null });
        continue;
      }
      const local = this.feasiblePose(particle, before, proposed, proposedSurfaces);
      if (this.penetration(particle, local, proposedSurfaces) <= ADMISSIBLE_M && this.distance(before.position, local.position) > 1e-12) {
        acceptedPoses.set(particle.id, local);
        corrected.add(particle.id);
        this.lastStates.set(particle.id, { classification: "Displaceable debris", escape: null });
        continue;
      }
      // The proposed drum angle interferes with the particle at its previous pose.
      // Ask whether a mechanically admissible particle movement exists before limiting the drum.
      const escape = this.classifyEscape(particle, before, currentSurfaces, proposedSurfaces, this.neighbors(particle, active, proposedPoses), direction);
      this.lastStates.set(particle.id, { classification: escape.classification, escape: escape.outcome });
      if (escape.outcome === "escapable" && this.penetration(particle, proposed, proposedSurfaces) <= ADMISSIBLE_M) {
        acceptedPoses.set(particle.id, proposed);
        continue;
      }
      // A geometric escape is not a realized motion. Do not move the particle onto
      // that path. If the physics step did not produce an admissible pose, the
      // mechanical feasibility of the escape remains unresolved.
      let classification = escape.classification;
      if (escape.outcome === "escapable") {
        classification = "Unresolved";
        unresolved++;
        this.unresolvedIds.add(particle.id);
        this.lastStates.set(particle.id, { classification, escape: escape.outcome });
      } else if (escape.outcome === "unresolved") {
        unresolved++;
        this.unresolvedIds.add(particle.id);
      }
      blocking.push({ particle, classification, escape: escape.outcome });
    }

    let drumConstrained = false;
    if (blocking.length > 0) {
      let low = 0;
      let high = 1;
      const jointValid = (fraction: number) => {
        const angle = previousAngle + (proposedAngle - previousAngle) * fraction;
        const surfaces = [this.drumAt(angle), this.hopper];
        for (const item of blocking) {
          const before = this.previous.get(item.particle.id) ?? proposedPoses.get(item.particle.id)!;
          const proposed = proposedPoses.get(item.particle.id)!;
          const pose = this.immovable(item.particle) ? before : this.interpolate(before, proposed, fraction);
          if (this.penetration(item.particle, pose, surfaces) > ADMISSIBLE_M) return false;
        }
        return true;
      };
      if (jointValid(0) || blocking.every((item) => this.penetration(item.particle, this.previous.get(item.particle.id)!, currentSurfaces) <= ADMISSIBLE_M)) {
        for (let i = 1; i <= 12; i++) {
          const f = i / 12;
          if (!jointValid(f)) {
            high = f;
            break;
          }
          low = f;
        }
        for (let i = 0; i < 16; i++) {
          const mid = (low + high) / 2;
          if (jointValid(mid)) low = mid;
          else high = mid;
        }
      } else {
        low = 0;
      }
      acceptedAngle = previousAngle + (proposedAngle - previousAngle) * low;
      drumConstrained = Math.abs(acceptedAngle - proposedAngle) > 1e-12;
      const limitedSurfaces = [this.drumAt(acceptedAngle), this.hopper];
      for (const item of blocking) {
        const before = this.previous.get(item.particle.id) ?? proposedPoses.get(item.particle.id)!;
        const proposed = proposedPoses.get(item.particle.id)!;
        let pose = this.immovable(item.particle) ? before : this.interpolate(before, proposed, low);
        const sliding = this.immovable(item.particle) ? before : this.feasiblePose(item.particle, before, proposed, limitedSurfaces);
        if (
          this.distance(before.position, sliding.position) <= this.distance(before.position, proposed.position) + 1e-12 &&
          this.distance(before.position, sliding.position) > this.distance(before.position, pose.position) &&
          this.penetration(item.particle, sliding, limitedSurfaces) <= ADMISSIBLE_M
        ) pose = sliding;
        if (this.penetration(item.particle, pose, limitedSurfaces) > ADMISSIBLE_M && this.penetration(item.particle, before, limitedSurfaces) <= this.penetration(item.particle, pose, limitedSurfaces)) {
          pose = before;
        }
        acceptedPoses.set(item.particle.id, pose);
        corrected.add(item.particle.id);
      }
    }

    const acceptedSurfaces = [this.drumAt(acceptedAngle), this.hopper];
    // Drum limitation changes the surface seen by every particle. Recheck particles
    // that were admissible at the proposed angle.
    if (drumConstrained) {
      for (const particle of active) {
        if (acceptedPoses.has(particle.id)) continue;
        const pose = proposedPoses.get(particle.id)!;
        if (this.distanceFromMechanism(pose)) continue;
        if (this.penetration(particle, pose, acceptedSurfaces) <= ADMISSIBLE_M) continue;
        const before = this.previous.get(particle.id) ?? pose;
        acceptedPoses.set(particle.id, this.immovable(particle) ? before : this.feasiblePose(particle, before, pose, acceptedSurfaces));
        corrected.add(particle.id);
      }
    }
    if (this.profile) this.profile.correctionMs += performance.now() - correctionStarted;

    const rollbackStarted = performance.now();
    for (const particle of active) {
      const pose = acceptedPoses.get(particle.id);
      if (!pose) continue;
      const proposed = proposedPoses.get(particle.id)!;
      if (this.distance(pose.position, proposed.position) > 1e-12 || pose.rotation.some((v, i) => Math.abs(v - proposed.rotation[i]) > 1e-12)) {
        this.applyPose(particle, pose);
        if (!this.immovable(particle)) this.particleCorrections++;
      }
      if (this.immovable(particle)) continue;
      const local = this.localVelocities.get(particle.id);
      if (local) {
        particle.body.setLinvel({ x: local.linvel[0], y: local.linvel[1], z: local.linvel[2] }, true);
        particle.body.setAngvel({ x: local.angvel[0], y: local.angvel[1], z: local.angvel[2] }, true);
      } else if (corrected.has(particle.id)) this.removeInwardVelocity(particle, pose, acceptedSurfaces);
    }
    if (this.localVelocities.size > 0) this.localSolveSteps++;
    if (this.stepReactionAxial !== 0 && !drumConstrained) {
      // The drum angle already includes Rapier's step. Apply only the local
      // solver reaction to angular velocity for the following step.
      const current = drum.angvel();
      const reaction = this.stepReactionAxial;
      const impulseNms = reaction * this.drumInertiaAxis;
      const torqueNm = impulseNms / this.params.timestepS;
      this.localReactionImpulseNms += impulseNms;
      this.localReactionImpulsePeakNms = Math.max(this.localReactionImpulsePeakNms, Math.abs(impulseNms));
      this.localReactionTorquePeakNm = Math.max(this.localReactionTorquePeakNm, Math.abs(torqueNm));
      this.localReactionTorqueNm = torqueNm;
      drum.setAngvel({
        x: current.x + this.axis[0] * reaction,
        y: current.y + this.axis[1] * reaction,
        z: current.z + this.axis[2] * reaction,
      }, true);
    }

    if (drumConstrained) {
      const q = drum.rotation();
      // Rotation is about the configured axis. Rebuild it from the accepted angle.
      const half = acceptedAngle / 2;
      const s = Math.sin(half);
      drum.setRotation({ x: this.axis[0] * s, y: this.axis[1] * s, z: this.axis[2] * s, w: Math.cos(half) }, true);
      void q;
      const angular = drum.angvel();
      const axial = angular.x * this.axis[0] + angular.y * this.axis[1] + angular.z * this.axis[2];
      if (Math.sign(axial) === direction && direction !== 0) drum.setAngvel({ x: 0, y: 0, z: 0 }, true);
      this.drumConstraints++;
    }
    if (this.profile) {
      this.profile.rollbackMs += performance.now() - rollbackStarted;
      this.profile.steps++;
    }

    const verifyStarted = performance.now();
    let maximumPenetration = 0;
    for (const particle of active) {
      const pose = acceptedPoses.get(particle.id) ?? proposedPoses.get(particle.id)!;
      if (this.distanceFromMechanism(pose)) continue;
      maximumPenetration = Math.max(maximumPenetration, this.penetration(particle, pose, acceptedSurfaces, false));
    }
    if (this.profile) this.profile.clearanceScanMs += performance.now() - verifyStarted;
    this.maximumPenetrationM = Math.max(this.maximumPenetrationM, maximumPenetration);

    const constrainedIds = blocking.map((item) => item.particle.id);
    for (const item of blocking) {
      if (!drumConstrained) continue;
      if (item.classification !== "Geometric obstruction" && item.classification !== "Frictional binding") continue;
      const pose = acceptedPoses.get(item.particle.id) ?? proposedPoses.get(item.particle.id)!;
      const existing = this.trapped.get(item.particle.id);
      this.trapped.set(item.particle.id, {
        id: item.particle.id,
        kind: item.particle.kind,
        positionMm: pose.position.map((v) => v * 1000) as Vec3,
        classification: item.classification,
        firstTimeS: existing?.firstTimeS ?? timeS,
        lastTimeS: timeS,
        penetrationUm: this.penetration(item.particle, pose, acceptedSurfaces) * 1e6,
      });
    }

    const verifiedObstruction = blocking.some((item) => item.classification === "Geometric obstruction");
    if (drumConstrained && verifiedObstruction && !this.obstruction) {
      this.obstruction = true;
      this.obstructionStart = timeS;
      const event: HybridEvent = {
        type: "obstruction detected",
        timeS,
        commandedAngleDeg: commandedAngle * 180 / Math.PI,
        actualAngleDeg: acceptedAngle * 180 / Math.PI,
        proposedAngleDeg: proposedAngle * 180 / Math.PI,
        particleIds: constrainedIds,
        penetrationUm: maximumPenetration * 1e6,
      };
      this.events.push(event);
      events.push(event);
    } else if (drumConstrained && !verifiedObstruction) {
      const event: HybridEvent = {
        type: "unresolved",
        timeS,
        commandedAngleDeg: commandedAngle * 180 / Math.PI,
        actualAngleDeg: acceptedAngle * 180 / Math.PI,
        proposedAngleDeg: proposedAngle * 180 / Math.PI,
        particleIds: constrainedIds,
        penetrationUm: maximumPenetration * 1e6,
      };
      this.events.push(event);
      events.push(event);
    } else if (!drumConstrained && this.obstruction) {
      this.obstruction = false;
      const duration = timeS - this.obstructionStart;
      this.obstructionDurationS += duration;
      const event: HybridEvent = {
        type: "obstruction released",
        timeS,
        durationS: duration,
        commandedAngleDeg: commandedAngle * 180 / Math.PI,
        actualAngleDeg: acceptedAngle * 180 / Math.PI,
        proposedAngleDeg: proposedAngle * 180 / Math.PI,
        particleIds: constrainedIds,
        penetrationUm: maximumPenetration * 1e6,
      };
      this.events.push(event);
      events.push(event);
    }

    const analyzerMs = performance.now() - started;
    this.analyzerTimeMs += analyzerMs;
    return {
      drumConstrained,
      obstruction: this.obstruction,
      particleCorrections: corrected.size,
      constrainedParticleIds: constrainedIds,
      events,
      maximumPenetrationUm: maximumPenetration * 1e6,
      analyzerMs,
      escapeAnalyses: this.escapeAnalyses,
      unresolved,
    };
  }

  private distanceFromMechanism(pose: Pose) {
    return pose.position[0] < -0.25 || pose.position[0] > 0.3 || Math.abs(pose.position[1]) > 0.3 || Math.abs(pose.position[2]) > 0.3;
  }

  acceptedAngle(drum: { rotation(): { x: number; y: number; z: number; w: number } }) {
    const q = drum.rotation();
    return twistAngle([q.x, q.y, q.z, q.w], this.axis);
  }

  get obstructionActive() {
    return this.obstruction;
  }

  audit(particles: HybridParticle[], angle: number): HybridParticleState[] {
    const surfaces = [this.drumAt(angle), this.hopper];
    const rows: HybridParticleState[] = [];
    for (const particle of particles) {
      if (!particle.body.isEnabled()) continue;
      const pose = HybridJamming.poseOf(particle);
      const drumPenetration = Math.max(0, -particleClearance(this.geometry(particle, pose), [surfaces[0]]));
      const hopperPenetration = Math.max(0, -particleClearance(this.geometry(particle, pose), [this.hopper]));
      const penetration = Math.max(drumPenetration, hopperPenetration);
      const drumClearance = particleClearance(this.geometry(particle, pose), [surfaces[0]]);
      const hopperClearance = particleClearance(this.geometry(particle, pose), [this.hopper]);
      const nearDrum = drumClearance <= 20e-6;
      const nearHopper = hopperClearance <= 20e-6;
      const state = this.lastStates.get(particle.id);
      let classification: JamClassification = state?.classification ?? "Free";
      if (!state && penetration <= LIMIT_M) classification = "Free";
      const contact = classification === "Geometric obstruction" || classification === "Frictional binding"
        ? "potential mechanical entrapment"
        : nearDrum || nearHopper || penetration > 0
          ? "ordinary surface contact"
          : "none";
      rows.push({
        id: particle.id,
        kind: particle.kind,
        positionMm: pose.position.map((v) => v * 1000) as Vec3,
        penetrationUm: penetration * 1e6,
        drumPenetrationUm: drumPenetration * 1e6,
        hopperPenetrationUm: hopperPenetration * 1e6,
        classification,
        escape: state?.escape ?? null,
        contact,
      });
    }
    return rows;
  }

  bound(particle: HybridParticle) {
    return particleBoundRadius(this.geometry(particle, HybridJamming.poseOf(particle)));
  }
}

export function assertDrumHopperCollisionExcluded(drumColliders: ColliderGroups[], hopperColliders: ColliderGroups[], particleColliders: ColliderGroups[]) {
  if (drumColliders.length === 0 || hopperColliders.length === 0) throw new Error("Drum or hopper colliders are missing");
  for (const drum of drumColliders) {
    for (const hopper of hopperColliders) {
      if (collisionGroupsInteract(drum.collisionGroups(), hopper.collisionGroups())) {
        throw new Error("Startup assertion failed: direct drum–hopper collisions are not excluded");
      }
    }
  }
  for (const particle of particleColliders.slice(0, 1)) {
    const drumContact = drumColliders.every((drum) => collisionGroupsInteract(drum.collisionGroups(), particle.collisionGroups()));
    const hopperContact = hopperColliders.every((hopper) => collisionGroupsInteract(hopper.collisionGroups(), particle.collisionGroups()));
    if (!drumContact || !hopperContact) throw new Error("Startup assertion failed: particles cannot collide with the drum and hopper");
  }
  return {
    drumGroups: drumColliders.map((c) => c.collisionGroups()),
    hopperGroups: hopperColliders.map((c) => c.collisionGroups()),
    expectedDrumGroups: collisionGroups.drum,
    expectedHopperGroups: collisionGroups.hopper,
    directDrumHopperCollisionExcluded: true,
    particlesCollideWithDrumAndHopper: true,
  };
}
