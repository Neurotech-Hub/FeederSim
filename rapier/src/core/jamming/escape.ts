import type { Quat, Vec3 } from "../types";
import { solveLinearProgram } from "./contact";
import { particleSurfaceContacts } from "./geometry";
import {
  PENETRATION_LIMIT_M,
  particleBoundRadius,
  particleClearance,
  particlePairClearance,
  rotateParticle,
  withPose,
  withSurfaceMotion,
  worldSpheres,
  type ParticleGeometry,
  type SurfaceGeometry,
} from "./geometry";

export type EscapeOutcome = "escapable" | "geometrically-blocked" | "unresolved";

export interface EscapeResult {
  outcome: EscapeOutcome;
  /** Directions in which a feasible displacement was found. */
  directions: Vec3[];
  /** Feasible pose found by the search, if any. */
  pose: { position: Vec3; rotation: Quat } | null;
  displacementM: number;
  minimumClearanceM: number;
  testedPoses: number;
  reason: string;
}

const DIRECTIONS: Vec3[] = (() => {
  const list: Vec3[] = [];
  for (const x of [-1, 0, 1])
    for (const y of [-1, 0, 1])
      for (const z of [-1, 0, 1]) {
        if (x === 0 && y === 0 && z === 0) continue;
        const n = Math.hypot(x, y, z);
        list.push([x / n, y / n, z / n]);
      }
  return list;
})();

const ROTATION_AXES: Vec3[] = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];

function poseClearance(particle: ParticleGeometry, surfaces: SurfaceGeometry[], neighbors: ParticleGeometry[]): number {
  let clearance = particleClearance(particle, surfaces);
  const ownRadius = particleBoundRadius(particle);
  for (const neighbor of neighbors) {
    if (neighbor.id === particle.id) continue;
    const lowerBound = Math.hypot(
      neighbor.position[0] - particle.position[0],
      neighbor.position[1] - particle.position[1],
      neighbor.position[2] - particle.position[2],
    ) - ownRadius - particleBoundRadius(neighbor);
    if (lowerBound >= clearance) continue;
    clearance = Math.min(clearance, particlePairClearance(particle, neighbor).clearance);
  }
  return clearance;
}

function interpolateSurfaces(from: SurfaceGeometry[], to: SurfaceGeometry[], fraction: number): SurfaceGeometry[] {
  return from.map((surface, i) => {
    const target = to[i] ?? surface;
    if (surface.motion.kind === "rotation" && target.motion.kind === "rotation") {
      return withSurfaceMotion(surface, { ...target.motion, angle: surface.motion.angle + (target.motion.angle - surface.motion.angle) * fraction });
    }
    if (surface.motion.kind === "translation" && target.motion.kind === "translation") {
      const a = surface.motion.offset;
      const b = target.motion.offset;
      return withSurfaceMotion(surface, {
        kind: "translation",
        offset: [a[0] + (b[0] - a[0]) * fraction, a[1] + (b[1] - a[1]) * fraction, a[2] + (b[2] - a[2]) * fraction],
      });
    }
    return fraction >= 1 ? target : surface;
  });
}

function pathClear(
  particle: ParticleGeometry,
  targetPosition: Vec3,
  targetRotation: Quat,
  surfaces: SurfaceGeometry[],
  neighbors: ParticleGeometry[],
  tolerance: number,
  initialSurfaces?: SurfaceGeometry[],
): boolean {
  const samples = 40;
  for (let i = 1; i <= samples; i++) {
    const t = i / samples;
    const position: Vec3 = [
      particle.position[0] + (targetPosition[0] - particle.position[0]) * t,
      particle.position[1] + (targetPosition[1] - particle.position[1]) * t,
      particle.position[2] + (targetPosition[2] - particle.position[2]) * t,
    ];
    // Rotation interpolation is linear in the quaternion components and renormalized.
    let rotation: Quat = [
      particle.rotation[0] + (targetRotation[0] - particle.rotation[0]) * t,
      particle.rotation[1] + (targetRotation[1] - particle.rotation[1]) * t,
      particle.rotation[2] + (targetRotation[2] - particle.rotation[2]) * t,
      particle.rotation[3] + (targetRotation[3] - particle.rotation[3]) * t,
    ];
    const n = Math.hypot(...rotation) || 1;
    rotation = [rotation[0] / n, rotation[1] / n, rotation[2] / n, rotation[3] / n];
    // Drum and particle movement are evaluated together. Penetration beyond the
    // specified limit is rejected even if penetration was present earlier.
    const pathSurfaces = initialSurfaces ? interpolateSurfaces(initialSurfaces, surfaces, t) : surfaces;
    if (poseClearance(withPose(particle, position, rotation), pathSurfaces, neighbors) < -tolerance - 1e-12) return false;
  }
  return true;
}

/**
 * Search for a feasible particle pose at the supplied surface configuration.
 *
 * Translation, rotation, sliding along contacts, and axial movement are sampled.
 * Neighboring particles constrain the displacement. A pose is accepted only when
 * the path from the current pose stays within the penetration tolerance, so
 * passage through a surface cannot count as escape.
 */
export function analyzeEscape(
  particle: ParticleGeometry,
  surfaces: SurfaceGeometry[],
  neighbors: ParticleGeometry[] = [],
  options: {
    toleranceM?: number;
    searchRadiusM?: number;
    axialDirection?: Vec3;
    axialReachM?: number;
    slidingDirections?: Vec3[];
    /** Surface configuration at the start of the proposed drum movement. */
    initialSurfaces?: SurfaceGeometry[];
    /** Keep the particle at its current position and orientation. */
    locked?: boolean;
  } = {},
): EscapeResult {
  const tolerance = options.toleranceM ?? PENETRATION_LIMIT_M;
  let tested = 0;
  const currentClearance = poseClearance(particle, surfaces, neighbors);
  tested++;
  if (currentClearance >= -tolerance) {
    return {
      outcome: "escapable",
      directions: [],
      pose: { position: particle.position, rotation: particle.rotation },
      displacementM: 0,
      minimumClearanceM: currentClearance,
      testedPoses: tested,
      reason: "The current particle pose remains within the penetration limit at this surface configuration.",
    };
  }

  if (options.locked) {
    return {
      outcome: "geometrically-blocked",
      directions: [],
      pose: null,
      displacementM: 0,
      minimumClearanceM: currentClearance,
      testedPoses: tested,
      reason: "The particle is locked in its initial position and orientation, and the proposed surface configuration penetrates it beyond the penetration limit.",
    };
  }

  let bound = 0;
  for (const sphere of worldSpheres(particle)) bound = Math.max(bound, sphere.radius);
  const radius = options.searchRadiusM ?? Math.max(bound * 2, 4 * Math.abs(currentClearance));
  const directions = [...DIRECTIONS];
  if (options.axialDirection) {
    const a = options.axialDirection;
    const n = Math.hypot(...a) || 1;
    directions.push([a[0] / n, a[1] / n, a[2] / n], [-a[0] / n, -a[1] / n, -a[2] / n]);
  }
  for (const d of options.slidingDirections ?? []) directions.push(d);

  const steps = [0.25, 0.5, 1, 1.5, 2].map((f) => f * radius / 2);
  const feasible: { direction: Vec3; position: Vec3; rotation: Quat; distance: number; clearance: number }[] = [];

  const consider = (position: Vec3, rotation: Quat, direction: Vec3, distance: number) => {
    tested++;
    const candidate = withPose(particle, position, rotation);
    const clearance = poseClearance(candidate, surfaces, neighbors);
    if (clearance < -tolerance) return;
    if (!pathClear(particle, position, rotation, surfaces, neighbors, tolerance, options.initialSurfaces)) return;
    feasible.push({ direction, position, rotation, distance, clearance });
  };

  for (const direction of directions) {
    for (const distance of steps) {
      consider(
        [
          particle.position[0] + direction[0] * distance,
          particle.position[1] + direction[1] * distance,
          particle.position[2] + direction[2] * distance,
        ],
        particle.rotation,
        direction,
        distance,
      );
    }
  }

  // Rotation about the particle centre, including rotation combined with translation.
  if (particle.spheres.length > 4) {
    for (const axis of ROTATION_AXES) {
      for (const angleDeg of [-30, -15, -5, 5, 15, 30]) {
        const rotation = rotateParticle(particle.rotation, axis, (angleDeg * Math.PI) / 180);
        consider(particle.position, rotation, axis, 0);
        for (const direction of DIRECTIONS.filter((_, i) => i % 3 === 0)) {
          const distance = steps[1];
          consider(
            [
              particle.position[0] + direction[0] * distance,
              particle.position[1] + direction[1] * distance,
              particle.position[2] + direction[2] * distance,
            ],
            rotation,
            direction,
            distance,
          );
        }
      }
    }
  }

  // Axial movement toward an outlet can require travelling farther than the local search radius.
  // Follow each axial direction in increments and accept it only if the whole path stays admissible.
  if (feasible.length === 0 && options.axialDirection) {
    const a = options.axialDirection;
    const n = Math.hypot(...a) || 1;
    const axial: Vec3[] = [[a[0] / n, a[1] / n, a[2] / n], [-a[0] / n, -a[1] / n, -a[2] / n]];
    const increment = Math.max(bound * 0.5, 1e-5);
    const reach = options.axialReachM ?? 0.01;
    for (const direction of axial) {
      let position: Vec3 = [...particle.position];
      let travelled = 0;
      let clear = true;
      while (travelled < reach) {
        const next: Vec3 = [
          position[0] + direction[0] * increment,
          position[1] + direction[1] * increment,
          position[2] + direction[2] * increment,
        ];
        tested++;
        const clearance = poseClearance(withPose(particle, next, particle.rotation), surfaces, neighbors);
        if (clearance < -tolerance) {
          clear = false;
          break;
        }
        position = next;
        travelled += increment;
        // Leaving the constraining surfaces ends the axial path successfully.
        if (clearance > bound) {
          feasible.push({ direction, position, rotation: particle.rotation, distance: travelled, clearance });
          break;
        }
      }
      if (!clear) continue;
    }
  }

  if (feasible.length > 0) {
    feasible.sort((a, b) => a.distance - b.distance || b.clearance - a.clearance);
    const best = feasible[0];
    return {
      outcome: "escapable",
      directions: feasible.map((f) => f.direction),
      pose: { position: best.position, rotation: best.rotation },
      displacementM: best.distance,
      minimumClearanceM: best.clearance,
      testedPoses: tested,
      reason: "A feasible displacement reaches a pose within the penetration limit without crossing a surface.",
    };
  }

  // Failure of the sampled search does not by itself establish obstruction.
  // Certify blockage from the contact constraints: a motion is blocked only when
  // no translation, and for a compound particle no rotation, can avoid moving
  // into at least one contacting surface.
  const certificate = certifyBlockage(particle, surfaces, neighbors, tolerance);
  if (certificate === "blocked") {
    return {
      outcome: "geometrically-blocked",
      directions: [],
      pose: null,
      displacementM: 0,
      minimumClearanceM: currentClearance,
      testedPoses: tested,
      reason: "The contact normals exclude every infinitesimal translation and rotation, so the particle is geometrically blocked.",
    };
  }
  if (certificate === "movable") {
    return {
      outcome: "unresolved",
      directions: [],
      pose: null,
      displacementM: 0,
      minimumClearanceM: currentClearance,
      testedPoses: tested,
      reason: "The contact constraints admit an infinitesimal motion, but the search did not find a path to a pose within the penetration limit.",
    };
  }

  return {
    outcome: "unresolved",
    directions: [],
    pose: null,
    displacementM: 0,
    minimumClearanceM: currentClearance,
    testedPoses: tested,
    reason: "The sampled search found no escape, and the contact constraints did not establish whether the particle is blocked.",
  };
}

/**
 * Check whether the active contacts leave any infinitesimal rigid motion
 * that does not move into a contacting surface.
 *
 * Returns "blocked" when every motion violates a contact, "movable" when a
 * motion satisfies every contact, and "unknown" when there are no active contacts.
 */
export function certifyBlockage(
  particle: ParticleGeometry,
  surfaces: SurfaceGeometry[],
  neighbors: ParticleGeometry[],
  tolerance: number,
): "blocked" | "movable" | "unknown" {
  const constraints: { normal: Vec3; arm: Vec3; required: number }[] = [];
  const spheres = worldSpheres(particle);
  for (const surface of surfaces) {
    const { contacts } = particleSurfaceContacts(particle, surface, Math.max(tolerance, 1e-6));
    for (const contact of contacts) {
      if (contact.clearance > Math.max(tolerance, 1e-6)) continue;
      const sphere = spheres[contact.sphere] ?? { center: particle.position };
      constraints.push({
        normal: contact.normal,
        arm: [
          sphere.center[0] - particle.position[0],
          sphere.center[1] - particle.position[1],
          sphere.center[2] - particle.position[2],
        ],
        required: -contact.clearance,
      });
    }
  }
  for (const neighbor of neighbors) {
    if (neighbor.id === particle.id) continue;
    const pair = particlePairClearance(particle, neighbor);
    if (pair.clearance > Math.max(tolerance, 1e-6)) continue;
    constraints.push({
      normal: pair.normal,
      arm: [pair.point[0] - particle.position[0], pair.point[1] - particle.position[1], pair.point[2] - particle.position[2]],
      required: -pair.clearance,
    });
  }
  if (constraints.length === 0) return "unknown";

  const compound = particle.spheres.length > 4;
  let motionLimit = 0;
  for (const sphere of spheres) motionLimit = Math.max(motionLimit, sphere.radius);
  motionLimit = Math.max(motionLimit, 1e-5);
  const dimensions = compound ? 6 : 3;
  // Variables: velocity components, angular velocity components, and margin s.
  // Maximize s subject to constraint_i · motion >= s and -1 <= motion_k <= 1.
  const variableCount = dimensions + 1;
  const rows: number[][] = [];
  const rhs: number[] = [];
  for (const constraint of constraints) {
    const n = constraint.normal;
    const rotational = compound
      ? [
          constraint.arm[1] * n[2] - constraint.arm[2] * n[1],
          constraint.arm[2] * n[0] - constraint.arm[0] * n[2],
          constraint.arm[0] * n[1] - constraint.arm[1] * n[0],
        ]
      : [];
    // n · motion >= required + s  <=>  -n · motion + s <= -required
    const row = Array(variableCount).fill(0);
    row[0] = -n[0];
    row[1] = -n[1];
    row[2] = -n[2];
    for (let k = 0; k < rotational.length; k++) row[3 + k] = -rotational[k];
    row[dimensions] = 1;
    rows.push(row);
    rhs.push(-constraint.required);
  }
  for (let k = 0; k < dimensions; k++) {
    const upper = Array(variableCount).fill(0);
    upper[k] = 1;
    rows.push(upper);
    rhs.push(k < 3 ? motionLimit : 1);
    const lower = Array(variableCount).fill(0);
    lower[k] = -1;
    rows.push(lower);
    rhs.push(k < 3 ? motionLimit : 1);
  }
  // Convert inequalities to equalities with slack variables, allowing signed motion variables
  // by writing each motion component as difference of two nonnegative variables.
  const signed = dimensions + 1;
  const slackCount = rows.length;
  const total = 2 * signed + slackCount;
  const A = rows.map((row, i) => {
    const expanded = Array(total).fill(0);
    for (let k = 0; k < signed; k++) {
      expanded[2 * k] = row[k];
      expanded[2 * k + 1] = -row[k];
    }
    expanded[2 * signed + i] = 1;
    return expanded;
  });
  const cost = Array(total).fill(0);
  cost[2 * dimensions] = -1;
  cost[2 * dimensions + 1] = 1;
  const solution = solveLinearProgram(A, rhs, cost);
  if (!solution) return "unknown";
  const margin = solution.x[2 * dimensions] - solution.x[2 * dimensions + 1];
  if (margin < -1e-7) return "blocked";
  return "movable";
}
