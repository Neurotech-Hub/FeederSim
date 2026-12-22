import type { Vec3 } from "../types";
import { neighborContacts, solveEquilibrium, type ContactInput, type EquilibriumResult } from "./contact";
import { classifyCondition, type ClassificationResult, type JamClassification } from "./classify";
import { analyzeEscape, type EscapeResult } from "./escape";
import {
  PENETRATION_LIMIT_M,
  findCandidates,
  particleClearance,
  particleSurfaceContacts,
  penetration,
  withSurfaceMotion,
  particleBoundRadius,
  type ParticleGeometry,
  type SurfaceContact,
  type SurfaceGeometry,
  type SurfaceMotion,
} from "./geometry";

export * from "./geometry";
export * from "./escape";
export * from "./contact";
export * from "./classify";

export interface AnalyzerOptions {
  gravity: Vec3;
  drumAxis: Vec3;
  drumPivot: Vec3;
  rotationDirection: number;
  availableTorqueNm: number;
  /** Distance within which a particle is considered near a surface. */
  proximityM: number;
  contactDistanceM: number;
  penetrationLimitM: number;
  particleFriction: number;
  axialDirection?: Vec3;
  /** Number of bisection steps used to locate the last admissible fraction of the proposed movement. */
  bisectionIterations?: number;
  /** Distance searched along the axial direction. */
  axialReachM?: number;
  /** Particles held at their current position and orientation for a validation control. */
  lockedParticleIds?: number[];
}

export interface ParticleAnalysis {
  particleId: number;
  kind: ParticleGeometry["kind"];
  classification: JamClassification;
  behavior: string;
  penetrationM: number;
  contacts: SurfaceContact[];
  escape: EscapeResult | null;
  equilibrium: EquilibriumResult | null;
  resistanceTorqueNm: number;
  resistanceBoundsNm: [number, number];
  uncertain: boolean;
  /** Last actuator configuration along the proposed increment that remains admissible, as a fraction from 0 to 1. */
  admissibleFraction: number;
}

export interface AnalyzerResult {
  particles: ParticleAnalysis[];
  candidates: number;
  classification: JamClassification;
  admissibleFraction: number;
  resistanceTorqueNm: number;
  stallsMotor: boolean;
}

function interpolateMotion(from: SurfaceMotion, to: SurfaceMotion, fraction: number): SurfaceMotion {
  if (from.kind === "rotation" && to.kind === "rotation") {
    return { ...to, angle: from.angle + (to.angle - from.angle) * fraction };
  }
  if (from.kind === "translation" && to.kind === "translation") {
    return {
      kind: "translation",
      offset: [
        from.offset[0] + (to.offset[0] - from.offset[0]) * fraction,
        from.offset[1] + (to.offset[1] - from.offset[1]) * fraction,
        from.offset[2] + (to.offset[2] - from.offset[2]) * fraction,
      ],
    };
  }
  return fraction >= 1 ? to : from;
}

export function surfacesAt(current: SurfaceGeometry[], proposed: SurfaceGeometry[], fraction: number): SurfaceGeometry[] {
  return current.map((surface, i) => {
    const target = proposed[i] ?? surface;
    return withSurfaceMotion(surface, interpolateMotion(surface.motion, target.motion, fraction));
  });
}

/** Uniform spatial grid used to find particles near a candidate. */
class ParticleNeighborhood {
  private cell: number;
  private cells = new Map<string, ParticleGeometry[]>();
  private radii = new Map<number, number>();

  constructor(particles: ParticleGeometry[]) {
    let largest = 0;
    for (const particle of particles) {
      const radius = particleBoundRadius(particle);
      this.radii.set(particle.id, radius);
      largest = Math.max(largest, radius);
    }
    this.cell = Math.max(largest * 2, 0.001);
    for (const particle of particles) {
      const key = this.key(particle.position);
      const list = this.cells.get(key);
      if (list) list.push(particle);
      else this.cells.set(key, [particle]);
    }
  }

  private key(position: Vec3): string {
    return `${Math.floor(position[0] / this.cell)},${Math.floor(position[1] / this.cell)},${Math.floor(position[2] / this.cell)}`;
  }

  near(particle: ParticleGeometry, movementReach: number): ParticleGeometry[] {
    const ownRadius = this.radii.get(particle.id) ?? particleBoundRadius(particle);
    let largestOther = 0;
    for (const radius of this.radii.values()) largestOther = Math.max(largestOther, radius);
    const reach = ownRadius + largestOther + movementReach;
    const rings = Math.ceil(reach / this.cell);
    const ci = Math.floor(particle.position[0] / this.cell);
    const cj = Math.floor(particle.position[1] / this.cell);
    const ck = Math.floor(particle.position[2] / this.cell);
    const found: ParticleGeometry[] = [];
    for (let i = ci - rings; i <= ci + rings; i++)
      for (let j = cj - rings; j <= cj + rings; j++)
        for (let k = ck - rings; k <= ck + rings; k++) {
          const list = this.cells.get(`${i},${j},${k}`);
          if (!list) continue;
          for (const other of list) {
            if (other.id === particle.id) continue;
            const distance = Math.hypot(
              other.position[0] - particle.position[0],
              other.position[1] - particle.position[1],
              other.position[2] - particle.position[2],
            );
            if (distance <= ownRadius + (this.radii.get(other.id) ?? 0) + movementReach) found.push(other);
          }
        }
    return found;
  }
}

function collectContacts(particle: ParticleGeometry, surfaces: SurfaceGeometry[], distance: number): SurfaceContact[] {
  const contacts: SurfaceContact[] = [];
  for (const surface of surfaces) contacts.push(...particleSurfaceContacts(particle, surface, distance).contacts);
  return contacts;
}

function slidingDirections(contacts: SurfaceContact[]): Vec3[] {
  const directions: Vec3[] = [];
  for (const contact of contacts) {
    const n = contact.normal;
    const helper: Vec3 = Math.abs(n[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
    const t1: Vec3 = [n[1] * helper[2] - n[2] * helper[1], n[2] * helper[0] - n[0] * helper[2], n[0] * helper[1] - n[1] * helper[0]];
    const l = Math.hypot(...t1) || 1;
    const a: Vec3 = [t1[0] / l, t1[1] / l, t1[2] / l];
    const b: Vec3 = [n[1] * a[2] - n[2] * a[1], n[2] * a[0] - n[0] * a[2], n[0] * a[1] - n[1] * a[0]];
    directions.push(a, [-a[0], -a[1], -a[2]], b, [-b[0], -b[1], -b[2]]);
  }
  return directions;
}

/**
 * Evaluate candidate particles at the proposed actuator configuration.
 * The admissible fraction is the largest portion of the proposed increment
 * for which every candidate remains mechanically admissible.
 */
export function analyzeJamming(
  particles: ParticleGeometry[],
  currentSurfaces: SurfaceGeometry[],
  proposedSurfaces: SurfaceGeometry[],
  options: AnalyzerOptions,
): AnalyzerResult {
  const candidates = findCandidates(particles, currentSurfaces, options.proximityM);
  const candidateIds = new Set(candidates.map((p) => p.id));
  // Particles that only become close during the proposed movement are candidates too.
  for (const particle of findCandidates(particles, proposedSurfaces, options.proximityM)) {
    if (!candidateIds.has(particle.id)) {
      candidates.push(particle);
      candidateIds.add(particle.id);
    }
  }

  const analyses: ParticleAnalysis[] = [];
  const neighborhood = new ParticleNeighborhood(particles);
  for (const candidate of candidates) {
    const particle = candidate;
    // Only particles that can reach the candidate's possible movement are constraints.
    const movementReach = Math.max(particleBoundRadius(particle) * 2, options.axialDirection ? (options.axialReachM ?? 0.01) : 0);
    const neighbors = neighborhood.near(particle, movementReach);
    const evaluate = (fraction: number) => {
      const surfaces = surfacesAt(currentSurfaces, proposedSurfaces, fraction);
      const contacts = collectContacts(particle, surfaces, options.contactDistanceM);
      const currentPenetration = penetration(particle, surfaces);
      for (const neighbor of neighbors) {
        // Neighbor overlap is included through the escape clearance.
      }
      const clearance = particleClearance(particle, surfaces);
      const interference = clearance < -options.penetrationLimitM;
      const escape = interference || currentPenetration > options.penetrationLimitM
        ? analyzeEscape(particle, surfaces, neighbors, {
            toleranceM: options.penetrationLimitM,
            axialDirection: options.axialDirection,
            slidingDirections: slidingDirections(contacts),
            initialSurfaces: currentSurfaces,
            axialReachM: options.axialReachM,
            locked: options.lockedParticleIds?.includes(particle.id) ?? false,
          })
        : null;
      const contactBlocked = false;

      const contactInputs: ContactInput[] = contacts.map((contact) => ({ ...contact, particle: particle.id }));
      contactInputs.push(...neighborContacts(particle, neighbors, options.contactDistanceM, options.particleFriction));
      const equilibrium = contactInputs.length
        ? solveEquilibrium({
            bodies: [{ id: particle.id, center: particle.position, massKg: particle.massKg }],
            contacts: contactInputs,
            gravity: options.gravity,
            drumAxis: options.drumAxis,
            drumPivot: options.drumPivot,
            rotationDirection: options.rotationDirection,
            availableTorqueNm: options.availableTorqueNm,
          })
        : null;
      const classification: ClassificationResult = classifyCondition({
        candidate: true,
        interference: interference || contactBlocked,
        penetrationM: Math.max(0, -clearance),
        penetrationLimitM: options.penetrationLimitM,
        escape,
        equilibrium,
        availableTorqueNm: options.availableTorqueNm,
        contacts,
      });
      return { surfaces, contacts, clearance, interference, escape, equilibrium, classification };
    };

    const proposed = evaluate(1);
    let admissibleFraction = 1;
    if (proposed.classification.classification === "Geometric obstruction" || proposed.classification.classification === "Unresolved") {
      // Refine the increment by bisection to find the last admissible configuration.
      let low = 0;
      let high = 1;
      const atStart = evaluate(0);
      if (atStart.classification.classification === "Geometric obstruction") {
        admissibleFraction = 0;
      } else {
        for (let i = 0; i < (options.bisectionIterations ?? 16); i++) {
          const mid = (low + high) / 2;
          const result = evaluate(mid);
          if (result.classification.classification === "Geometric obstruction" || result.classification.classification === "Unresolved") high = mid;
          else low = mid;
        }
        admissibleFraction = low;
      }
    }

    analyses.push({
      particleId: particle.id,
      kind: particle.kind,
      classification: proposed.classification.classification,
      behavior: proposed.classification.behavior,
      penetrationM: Math.max(0, -proposed.clearance),
      contacts: proposed.contacts,
      escape: proposed.escape,
      equilibrium: proposed.equilibrium,
      resistanceTorqueNm: proposed.classification.resistanceTorqueNm,
      resistanceBoundsNm: proposed.classification.resistanceBoundsNm,
      uncertain: proposed.classification.uncertain,
      admissibleFraction,
    });
  }

  const priority: JamClassification[] = ["Geometric obstruction", "Unresolved", "Frictional binding", "Displaceable debris", "Free"];
  let classification: JamClassification = "Free";
  for (const name of priority) {
    if (analyses.some((a) => a.classification === name)) {
      classification = name;
      break;
    }
  }
  const admissibleFraction = analyses.length ? Math.min(...analyses.map((a) => a.admissibleFraction)) : 1;
  const resistanceTorqueNm = analyses.reduce((sum, a) => sum + a.resistanceTorqueNm, 0);
  const geometric = classification === "Geometric obstruction";
  const frictionalStall = analyses.some(
    (a) => a.classification === "Frictional binding" && a.resistanceBoundsNm[0] > options.availableTorqueNm,
  );

  return {
    particles: analyses,
    candidates: candidates.length,
    classification,
    admissibleFraction,
    resistanceTorqueNm,
    stallsMotor: geometric || frictionalStall,
  };
}

export const defaultAnalyzerOptions = {
  proximityM: 0.0002,
  contactDistanceM: 20e-6,
  penetrationLimitM: PENETRATION_LIMIT_M,
};
