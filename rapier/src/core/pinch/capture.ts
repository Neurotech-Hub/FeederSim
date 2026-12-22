import { cross, dot, normalize, quatFromAxisAngle, quatMul } from "../math";
import type { Vec3 } from "../types";
import { bodySize, generateContacts } from "./loadpath";
import { mat3MulVec, worldInertia, type Mat3 } from "./shapes";
import type { PinchBody } from "./solve";
import type { PinchSurface } from "./surfaces";

/**
 * Admissible poses for bodies handed to the pinch solver from Rapier.
 *
 * Rapier holds bodies with tens of micrometres of contact overlap. The penalty solver would read
 * that overlap as compression and push back with it, so it must be removed before the first
 * solve, never solved through. The correction is the smallest mass-weighted rigid displacement of
 * the captured bodies, along contact normals, that leaves every contact within `margin` open:
 * against the surfaces, the driver, each other and every neighbouring body, which stays put.
 * It is a small complementarity problem, solved by projected Gauss–Seidel and repeated with the
 * contacts regenerated at the displaced poses. If no such displacement is found, or it is larger
 * than allowed, the capture is reported as infeasible and nothing is changed.
 */

export interface CorrectionOptions {
  s: number;
  /** Contacts within this distance of touching are kept from penetrating. */
  margin: number;
  /** Penetration accepted after correction. */
  tolerance: number;
  /** Largest displacement of any point of a corrected body. */
  maxDisplacement: number;
  gravity: Vec3;
  outerIterations?: number;
  pgsIterations?: number;
}

export interface CorrectionResult {
  feasible: boolean;
  reason: string | null;
  /** Corrected copies of all bodies. Only the movable ones differ. */
  bodies: PinchBody[];
  initialPenetration: number;
  /** Deepest initial penetration of the movable bodies, per surface, or "fragment" for body pairs. */
  initialBySurface: Record<string, number>;
  finalPenetration: number;
  /** Largest displacement of any point of a corrected body: translation plus rotation × size. */
  maxDisplacement: number;
  /** Change in gravitational potential energy. Kinetic energy is not changed. */
  potentialEnergyChangeJ: number;
  outerIterations: number;
  pgsIterations: number;
}

function invert3(m: Mat3): Mat3 {
  const [a, b, c, d, e, f, g, h, i] = m;
  const A = e * i - f * h;
  const B = -(d * i - f * g);
  const C = d * h - e * g;
  const det = a * A + b * B + c * C;
  const k = 1 / det;
  return [A * k, -(b * i - c * h) * k, (b * f - c * e) * k, B * k, (a * i - c * g) * k, -(a * f - c * d) * k, C * k, -(a * h - b * g) * k, (a * e - b * d) * k];
}

export function correctPenetration(bodies: PinchBody[], movable: number[], surfaces: PinchSurface[], options: CorrectionOptions): CorrectionResult {
  const outerIterations = options.outerIterations ?? 8;
  const pgsIterations = options.pgsIterations ?? 4000;
  const moving = new Set(movable);
  const work = bodies.map((b) => ({ ...b, position: [...b.position] as Vec3, rotation: [...b.rotation] as PinchBody["rotation"] }));
  const sizes = bodies.map(bodySize);
  let initialPenetration = 0;
  const initialBySurface: Record<string, number> = {};
  let pgsTotal = 0;
  let outer = 0;
  let penetration = 0;
  let reason: string | null = null;

  const relevantContacts = () =>
    generateContacts(work, surfaces, options.s, options.margin, 0).filter((c) => moving.has(c.a) || (c.b !== null && moving.has(c.b)));

  for (outer = 0; outer <= outerIterations; outer++) {
    const contacts = relevantContacts();
    penetration = Math.max(0, ...contacts.map((c) => -c.gap));
    if (outer === 0) {
      initialPenetration = penetration;
      for (const c of contacts) {
        if (c.gap >= 0) continue;
        const key = c.surface ?? "fragment";
        initialBySurface[key] = Math.max(initialBySurface[key] ?? 0, -c.gap);
      }
    }
    if (penetration <= options.tolerance) break;
    if (outer === outerIterations) {
      reason = "penetration remains after the last correction pass";
      break;
    }

    // Rows: gap rate of each contact against the 6 velocities of each movable side.
    const inverseInertia = new Map<number, Mat3>();
    for (const i of movable) inverseInertia.set(i, invert3(worldInertia(work[i].inertia, work[i].rotation)));
    const rows = contacts.map((c) => {
      const sides: { body: number; linear: Vec3; angular: Vec3; wLinear: Vec3; wAngular: Vec3 }[] = [];
      const side = (body: number, sign: number) => {
        if (!moving.has(body)) return;
        const linear: Vec3 = [sign * c.normal[0], sign * c.normal[1], sign * c.normal[2]];
        const arm: Vec3 = [c.point[0] - work[body].position[0], c.point[1] - work[body].position[1], c.point[2] - work[body].position[2]];
        const angular = cross(arm, linear);
        sides.push({ body, linear, angular, wLinear: [linear[0] / work[body].massKg, linear[1] / work[body].massKg, linear[2] / work[body].massKg], wAngular: mat3MulVec(inverseInertia.get(body)!, angular) });
      };
      side(c.a, 1);
      if (c.b !== null) side(c.b, -1);
      const diagonal = sides.reduce((s, q) => s + dot(q.linear, q.wLinear) + dot(q.angular, q.wAngular), 0);
      // Aim slightly past contact so the linearization error of one pass is covered.
      return { sides, diagonal, target: -c.gap + 0.1 * options.tolerance, lambda: 0 };
    });
    const du = new Map<number, { linear: Vec3; angular: Vec3 }>();
    for (const i of movable) du.set(i, { linear: [0, 0, 0], angular: [0, 0, 0] });
    const rate = (row: (typeof rows)[number]) => row.sides.reduce((s, q) => s + dot(q.linear, du.get(q.body)!.linear) + dot(q.angular, du.get(q.body)!.angular), 0);
    let converged = false;
    for (let it = 0; it < pgsIterations; it++) {
      pgsTotal++;
      let worst = 0;
      for (const row of rows) {
        if (row.diagonal <= 0) continue;
        const violation = row.target - rate(row);
        const next = Math.max(0, row.lambda + violation / row.diagonal);
        const delta = next - row.lambda;
        row.lambda = next;
        if (delta !== 0) {
          for (const q of row.sides) {
            const d = du.get(q.body)!;
            for (let k = 0; k < 3; k++) {
              d.linear[k] += q.wLinear[k] * delta;
              d.angular[k] += q.wAngular[k] * delta;
            }
          }
        }
      }
      for (const row of rows) if (row.diagonal > 0) worst = Math.max(worst, row.target - rate(row));
      if (worst <= 0.01 * options.tolerance) {
        converged = true;
        break;
      }
    }
    if (!converged) {
      reason = "no displacement along the contact normals clears every contact";
      break;
    }
    for (const i of movable) {
      const d = du.get(i)!;
      const b = work[i];
      b.position = [b.position[0] + d.linear[0], b.position[1] + d.linear[1], b.position[2] + d.linear[2]];
      const angle = Math.hypot(d.angular[0], d.angular[1], d.angular[2]);
      if (angle > 0) {
        const q = quatMul(quatFromAxisAngle(normalize(d.angular), angle), b.rotation);
        const n = Math.hypot(q[0], q[1], q[2], q[3]);
        b.rotation = [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
      }
    }
  }
  const finalPenetration = Math.max(0, ...relevantContacts().map((c) => -c.gap));
  let maxDisplacement = 0;
  let potentialEnergyChangeJ = 0;
  for (const i of movable) {
    const a = bodies[i];
    const b = work[i];
    const shift: Vec3 = [b.position[0] - a.position[0], b.position[1] - a.position[1], b.position[2] - a.position[2]];
    const na = Math.hypot(...a.rotation);
    const nb = Math.hypot(...b.rotation);
    const w = Math.abs(a.rotation[0] * b.rotation[0] + a.rotation[1] * b.rotation[1] + a.rotation[2] * b.rotation[2] + a.rotation[3] * b.rotation[3]) / (na * nb);
    const angle = 2 * Math.acos(Math.min(1, w));
    maxDisplacement = Math.max(maxDisplacement, Math.hypot(...shift) + angle * sizes[i]);
    potentialEnergyChangeJ -= a.massKg * dot(options.gravity, shift);
  }
  if (!reason && finalPenetration > options.tolerance) reason = "penetration remains after correction";
  if (!reason && maxDisplacement > options.maxDisplacement) reason = "correction larger than allowed";
  return {
    feasible: reason === null,
    reason,
    bodies: work,
    initialPenetration,
    initialBySurface,
    finalPenetration,
    maxDisplacement,
    potentialEnergyChangeJ,
    outerIterations: outer,
    pgsIterations: pgsTotal,
  };
}
