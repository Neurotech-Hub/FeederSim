import { cross, dot } from "../math";
import type { Vec3 } from "../types";
import { particlePairClearance, type ParticleGeometry, type SurfaceContact } from "./geometry";

/**
 * Quasi-static contact equilibrium.
 *
 * Contact forces satisfy nonpenetration, represented by nonnegative normal
 * forces, and Coulomb friction, represented by a friction pyramid.
 * The solution with the smallest total contact-force magnitude is preferred,
 * which avoids the large opposing internal forces that can appear in an
 * underdetermined contact system. When the equilibrium admits a range of
 * drum torques, the range is reported as bounds.
 */

export interface ContactInput extends SurfaceContact {
  /** Particle receiving the contact force. */
  particle: number;
  /** Neighbouring particle on the other side of this contact, if any. */
  otherParticle?: number;
}

export interface BodyEquilibrium {
  id: number;
  center: Vec3;
  massKg: number;
  /** External force other than contact and gravity, such as an actuator load applied to this body. */
  externalForce?: Vec3;
}

export interface EquilibriumProblem {
  bodies: BodyEquilibrium[];
  contacts: ContactInput[];
  gravity: Vec3;
  drumAxis: Vec3;
  drumPivot: Vec3;
  /** Direction of commanded drum rotation. Resistance opposing it is positive. */
  rotationDirection: number;
  availableTorqueNm: number;
}

export interface ContactForceResult {
  contact: ContactInput;
  /** Force exerted by the contact on the particle. */
  forceOnParticle: Vec3;
  normalForceN: number;
  tangentialForceN: number;
}

export interface EquilibriumResult {
  feasible: boolean;
  contacts: ContactForceResult[];
  /** Torque exerted on the drum by particle contacts, about the drum axis. */
  drumTorqueNm: number;
  /** Resistance opposing commanded rotation. */
  resistanceTorqueNm: number;
  resistanceBoundsNm: [number, number];
  underdetermined: boolean;
  forceResidualN: number;
  provisional: true;
  note: string;
}

interface Variable {
  contact: number;
  direction: Vec3;
}

function tangentBasis(n: Vec3): [Vec3, Vec3] {
  const helper: Vec3 = Math.abs(n[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
  const t1 = cross(n, helper);
  const l1 = Math.hypot(...t1) || 1;
  const a: Vec3 = [t1[0] / l1, t1[1] / l1, t1[2] / l1];
  const t2 = cross(n, a);
  return [a, t2];
}

/**
 * Two-phase simplex for min c·x subject to A x = b and x >= 0.
 * Returns null when the constraints are infeasible.
 */
export function solveLinearProgram(A: number[][], b: number[], c: number[]): { x: number[]; objective: number } | null {
  const m = A.length;
  if (m === 0) return { x: c.map(() => 0), objective: 0 };
  const n = c.length;
  const rows = A.map((row, i) => {
    const sign = b[i] < 0 ? -1 : 1;
    return [...row.map((v) => v * sign), ...Array.from({ length: m }, (_, j) => (j === i ? 1 : 0))];
  });
  const rhs = b.map((v) => Math.abs(v));
  const basis = Array.from({ length: m }, (_, i) => n + i);
  const total = n + m;

  const pivot = (row: number, col: number) => {
    const p = rows[row][col];
    for (let j = 0; j < total; j++) rows[row][j] /= p;
    rhs[row] /= p;
    for (let i = 0; i < m; i++) {
      if (i === row) continue;
      const factor = rows[i][col];
      if (factor === 0) continue;
      for (let j = 0; j < total; j++) rows[i][j] -= factor * rows[row][j];
      rhs[i] -= factor * rhs[row];
    }
    basis[row] = col;
  };

  const optimize = (cost: number[]) => {
    for (let iteration = 0; iteration < 20000; iteration++) {
      // Reduced costs.
      let entering = -1;
      let best = -1e-10;
      for (let j = 0; j < total; j++) {
        if (basis.includes(j) && cost === phaseCost) {
          // basis membership is handled through reduced cost below
        }
        let reduced = cost[j];
        for (let i = 0; i < m; i++) reduced -= cost[basis[i]] * rows[i][j];
        if (reduced < best) {
          best = reduced;
          entering = j;
        }
      }
      if (entering < 0) return true;
      let leaving = -1;
      let ratio = Infinity;
      for (let i = 0; i < m; i++) {
        if (rows[i][entering] > 1e-12) {
          const r = rhs[i] / rows[i][entering];
          if (r < ratio - 1e-15 || (Math.abs(r - ratio) <= 1e-15 && leaving >= 0 && basis[i] < basis[leaving])) {
            ratio = r;
            leaving = i;
          }
        }
      }
      if (leaving < 0) return false;
      pivot(leaving, entering);
    }
    return false;
  };

  const phaseCost = [...Array(n).fill(0), ...Array(m).fill(1)];
  if (!optimize(phaseCost)) return null;
  let artificial = 0;
  for (let i = 0; i < m; i++) if (basis[i] >= n) artificial += rhs[i];
  const scale = 1 + rhs.reduce((s, v) => s + Math.abs(v), 0);
  if (artificial > 1e-8 * scale) return null;

  // Remove artificial variables from the basis where possible, and prevent them from re-entering.
  for (let j = n; j < total; j++) {
    for (let i = 0; i < m; i++) if (basis[i] !== j) rows[i][j] = 0;
  }
  const objectiveCost = [...c, ...Array(m).fill(1e6)];
  if (!optimize(objectiveCost)) {
    // Unbounded objective. The feasible set is nonempty, so report the current solution.
  }
  const x = Array(n).fill(0);
  for (let i = 0; i < m; i++) if (basis[i] < n) x[basis[i]] = Math.max(0, rhs[i]);
  return { x, objective: x.reduce((sum, v, j) => sum + v * c[j], 0) };
}

export function solveEquilibrium(problem: EquilibriumProblem): EquilibriumResult {
  const bodyIndex = new Map(problem.bodies.map((body, i) => [body.id, i]));
  const variables: Variable[] = [];
  problem.contacts.forEach((contact, index) => {
    variables.push({ contact: index, direction: [...contact.normal] as Vec3 });
    if (contact.friction > 0) {
      const [t1, t2] = tangentBasis(contact.normal);
      const mu = contact.friction;
      // Four pyramid edges. Their combination spans the friction cone approximation.
      for (const tangent of [t1, [-t1[0], -t1[1], -t1[2]] as Vec3, t2, [-t2[0], -t2[1], -t2[2]] as Vec3]) {
        const d: Vec3 = [
          contact.normal[0] + mu * tangent[0],
          contact.normal[1] + mu * tangent[1],
          contact.normal[2] + mu * tangent[2],
        ];
        variables.push({ contact: index, direction: d });
      }
    }
  });

  const equations = problem.bodies.length * 6;
  const A: number[][] = Array.from({ length: equations }, () => Array(variables.length).fill(0));
  const b = Array(equations).fill(0);

  problem.bodies.forEach((body, i) => {
    const weight: Vec3 = [problem.gravity[0] * body.massKg, problem.gravity[1] * body.massKg, problem.gravity[2] * body.massKg];
    const external = body.externalForce ?? [0, 0, 0];
    b[i * 6] = -(weight[0] + external[0]);
    b[i * 6 + 1] = -(weight[1] + external[1]);
    b[i * 6 + 2] = -(weight[2] + external[2]);
  });

  const torqueCoefficient = Array(variables.length).fill(0);
  variables.forEach((variable, column) => {
    const contact = problem.contacts[variable.contact];
    const owner = bodyIndex.get(contact.particle);
    if (owner !== undefined) {
      const body = problem.bodies[owner];
      for (let k = 0; k < 3; k++) A[owner * 6 + k][column] += variable.direction[k];
      const arm: Vec3 = [contact.point[0] - body.center[0], contact.point[1] - body.center[1], contact.point[2] - body.center[2]];
      const moment = cross(arm, variable.direction);
      for (let k = 0; k < 3; k++) A[owner * 6 + 3 + k][column] += moment[k];
    }
    if (contact.otherParticle !== undefined) {
      const other = bodyIndex.get(contact.otherParticle);
      if (other !== undefined) {
        const body = problem.bodies[other];
        for (let k = 0; k < 3; k++) A[other * 6 + k][column] -= variable.direction[k];
        const arm: Vec3 = [contact.point[0] - body.center[0], contact.point[1] - body.center[1], contact.point[2] - body.center[2]];
        const moment = cross(arm, variable.direction);
        for (let k = 0; k < 3; k++) A[other * 6 + 3 + k][column] -= moment[k];
      }
    }
    if (contact.role === "drum" || contact.role === "actuator") {
      // Force on the drum is opposite to the force on the particle.
      const lever: Vec3 = [
        contact.point[0] - problem.drumPivot[0],
        contact.point[1] - problem.drumPivot[1],
        contact.point[2] - problem.drumPivot[2],
      ];
      const torque = cross(lever, [-variable.direction[0], -variable.direction[1], -variable.direction[2]]);
      torqueCoefficient[column] = dot(torque, problem.drumAxis);
    }
  });

  // Drop moment equations for bodies whose contacts all pass through the centre?
  // Keep them: friction can produce torque on a sphere.

  const magnitudeCost = variables.map((variable) => Math.hypot(...variable.direction));
  const solution = solveLinearProgram(A, b, magnitudeCost);
  const empty: EquilibriumResult = {
    feasible: false,
    contacts: [],
    drumTorqueNm: 0,
    resistanceTorqueNm: 0,
    resistanceBoundsNm: [0, 0],
    underdetermined: false,
    forceResidualN: Infinity,
    provisional: true,
    note: "No contact-force distribution satisfies equilibrium with nonpenetration and Coulomb friction.",
  };
  if (!solution) return empty;

  const minimum = solveLinearProgram(A, b, torqueCoefficient);
  const maximum = solveLinearProgram(A, b, torqueCoefficient.map((v) => -v));
  const torqueMin = minimum ? minimum.objective : 0;
  const torqueMax = maximum ? -maximum.objective : 0;

  const forces = problem.contacts.map((contact) => ({
    contact,
    forceOnParticle: [0, 0, 0] as Vec3,
    normalForceN: 0,
    tangentialForceN: 0,
  }));
  variables.forEach((variable, column) => {
    const value = solution.x[column];
    const force = forces[variable.contact].forceOnParticle;
    force[0] += variable.direction[0] * value;
    force[1] += variable.direction[1] * value;
    force[2] += variable.direction[2] * value;
  });
  for (const force of forces) {
    const n = force.contact.normal;
    force.normalForceN = dot(force.forceOnParticle, n);
    const tx = force.forceOnParticle[0] - n[0] * force.normalForceN;
    const ty = force.forceOnParticle[1] - n[1] * force.normalForceN;
    const tz = force.forceOnParticle[2] - n[2] * force.normalForceN;
    force.tangentialForceN = Math.hypot(tx, ty, tz);
  }

  let residual = 0;
  for (let row = 0; row < equations; row++) {
    let value = -b[row];
    for (let column = 0; column < variables.length; column++) value += A[row][column] * solution.x[column];
    residual = Math.max(residual, Math.abs(value));
  }

  const drumTorque = torqueCoefficient.reduce((sum, coefficient, column) => sum + coefficient * solution.x[column], 0);
  const direction = problem.rotationDirection || 1;
  const resistance = -direction * drumTorque;
  const resistanceCandidates = [-direction * torqueMin, -direction * torqueMax].sort((a, c) => a - c) as [number, number];
  const spread = Math.abs(torqueMax - torqueMin);
  const underdetermined = spread > 1e-6 * (1 + Math.max(Math.abs(torqueMin), Math.abs(torqueMax)));

  return {
    feasible: true,
    contacts: forces,
    drumTorqueNm: drumTorque,
    resistanceTorqueNm: resistance,
    resistanceBoundsNm: resistanceCandidates,
    underdetermined,
    forceResidualN: residual,
    provisional: true,
    note: underdetermined
      ? "Contact forces are underdetermined. The resistance is reported as feasible bounds. Estimates are provisional until compared with physical measurements."
      : "Estimated binding forces are provisional until compared with physical measurements.",
  };
}

/** Contacts between neighbouring particles, with the normal pointing toward the first particle. */
export function neighborContacts(particle: ParticleGeometry, neighbors: ParticleGeometry[], contactDistance: number, friction: number): ContactInput[] {
  const contacts: ContactInput[] = [];
  for (const neighbor of neighbors) {
    if (neighbor.id === particle.id) continue;
    const pair = particlePairClearance(particle, neighbor);
    if (pair.clearance > contactDistance) continue;
    contacts.push({
      particle: particle.id,
      otherParticle: neighbor.id,
      surface: `particle-${neighbor.id}`,
      role: "obstacle",
      sphere: 0,
      point: pair.point,
      normal: pair.normal,
      clearance: pair.clearance,
      friction,
    });
  }
  return contacts;
}
