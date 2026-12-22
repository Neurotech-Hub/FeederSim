import { cross, dot, quatConjugate, quatFromAxisAngle, quatMul, rotateByQuat } from "../math";
import type { Quat, Vec3 } from "../types";
import { mat3MulVec, polyhedronSignedDistance, worldInertia, type Mat3, type PinchShape } from "./shapes";
import { driverPointRate, type PinchDriver, type PinchSurface } from "./surfaces";

/**
 * Local contact solve for a small cluster of rigid fragments between the drum and the hopper.
 *
 * Model and assumptions (see docs/pinch-solver.md):
 * - Each fragment has six degrees of freedom; the driver (the drum, or a fixture actuator) has one.
 *   Fixed surfaces and locked bodies do not move.
 * - Normal contact is compressive only, with an explicit linear compliance:
 *   f_n = k_n · max(0, −gap). k_n is a numerical regularization, not a material property.
 *   Statically determinate reactions do not depend on it; indeterminate ones do, and are flagged.
 * - Friction is Coulomb with an elastic stick regime (tangential stiffness k_t) and a
 *   return-mapped slip regime, |f_t| ≤ μ f_n, so sticking and sliding are both represented.
 * - The step is implicit (backward Euler) in every body's inertia. With pinch-level contact
 *   stiffness the inertial terms are many orders of magnitude below the contact forces, so a
 *   clamped fragment satisfies quasi-static force and moment balance; a fragment with no
 *   equilibrium moves according to its inertia instead of diverging.
 * - The driver was already advanced by a predictor (Rapier's step for the drum, or the fixture
 *   controller) under the motor torque limit. The solve applies the pinch contact impulse to the
 *   driver implicitly: I (s − s_pred) / dt² equals the generalized contact force.
 */

export interface PinchBody {
  id: number;
  shape: PinchShape;
  massKg: number;
  /** Inertia tensor about the centre of mass in the body frame. */
  inertia: Mat3;
  position: Vec3;
  rotation: Quat;
  linvel: Vec3;
  angvel: Vec3;
  /** Locked and fixed bodies are never moved. */
  locked: boolean;
}

export interface PinchDriverInput {
  driver: PinchDriver;
  /** Driver coordinate at the start of the step, before the predictor. */
  start: number;
  /** Coordinate after the predictor. */
  proposed: number;
  /** Driver rate after the predictor. */
  rate: number;
  /** An immovable driver, for blocked-actuator controls. */
  locked?: boolean;
}

export interface PinchSettings {
  dt: number;
  gravity: Vec3;
  normalStiffness: number;
  tangentialStiffness: number;
  /** Contacts are tracked within this distance of touching. */
  margin: number;
  /** Friction between two fragments. Fragment–surface friction comes from the surface. */
  bodyFriction: number;
  maxIterations: number;
  /**
   * Relative residual tolerance, against the largest contact force. The residual is also accepted
   * at the round-off floor of the penalty force: 16 ε × stiffness × coordinate magnitude.
   */
  relativeTolerance: number;
}

export const defaultPinchSettings: Omit<PinchSettings, "dt" | "gravity" | "bodyFriction"> = {
  normalStiffness: 1e8,
  tangentialStiffness: 1e8,
  margin: 20e-6,
  maxIterations: 40,
  relativeTolerance: 1e-6,
};

export interface TangentialState {
  key: string;
  normal: Vec3;
  spring: Vec3;
}

export interface PinchContactReport {
  bodyA: number;
  bodyB: number | null;
  surface: string | null;
  role: PinchSurface["role"] | "fragment";
  point: Vec3;
  normal: Vec3;
  gap: number;
  normalForceN: number;
  tangentialForceN: Vec3;
  sliding: boolean;
}

export interface PinchSolveResult {
  converged: boolean;
  iterations: number;
  bodies: { id: number; position: Vec3; rotation: Quat; linvel: Vec3; angvel: Vec3 }[];
  driverCoordinate: number;
  driverRate: number;
  /** s − s_pred: the correction the contact impulse makes to the predicted driver motion. */
  driverCorrection: number;
  /** Generalized contact force on the driver: N·m about the axis for rotation, N for translation. */
  driverContactForce: number;
  contacts: PinchContactReport[];
  maxPenetrationM: number;
  residual: { force: number; torque: number; driver: number; scale: number; roundoff: number };
  /** Largest |m a| over the fragments. Small against the contact forces means quasi-static. */
  inertialForceN: number;
  activeContacts: number;
  constraintRank: number;
  /** More active constraint rows (normals, and tangents of sticking contacts) than independent directions. */
  indeterminate: boolean;
  states: TangentialState[];
}

interface Contact {
  key: string;
  a: number;
  b: number | null;
  surface: PinchSurface | null;
  point: Vec3;
  normal: Vec3;
  gap: number;
  friction: number;
}

interface Evaluated {
  contact: Contact;
  /** Contact force on body A. */
  force: Vec3;
  fn: number;
  sliding: boolean;
  spring: Vec3;
  /** Tangent stiffness, 3×3, row-major: dF = −K dδ. */
  K: number[];
}

function sub(a: Vec3, b: Vec3): Vec3 {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}
function addv(a: Vec3, b: Vec3): Vec3 {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}
function scalev(a: Vec3, s: number): Vec3 {
  return [a[0] * s, a[1] * s, a[2] * s];
}
function norm(a: Vec3) {
  return Math.hypot(a[0], a[1], a[2]);
}
function normalizeQuat(q: Quat): Quat {
  const n = Math.hypot(q[0], q[1], q[2], q[3]) || 1;
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
}
function rotationVector(q: Quat): Vec3 {
  let [x, y, z, w] = q;
  if (w < 0) {
    x = -x;
    y = -y;
    z = -z;
    w = -w;
  }
  const s = Math.hypot(x, y, z);
  if (s < 1e-15) return [2 * x, 2 * y, 2 * z];
  const angle = 2 * Math.atan2(s, w);
  return [(x / s) * angle, (y / s) * angle, (z / s) * angle];
}
function applyRotation(q: Quat, phi: Vec3): Quat {
  const angle = norm(phi);
  if (angle < 1e-18) return q;
  return normalizeQuat(quatMul(quatFromAxisAngle(phi, angle), q));
}

/** Dense solve of A x = b with partial pivoting and symmetric diagonal scaling. A is overwritten. */
export function solveDense(A: number[][], b: number[]): number[] | null {
  const n = b.length;
  const d = A.map((row, i) => 1 / Math.sqrt(Math.max(Math.abs(row[i]), 1e-300)));
  const M = A.map((row, i) => row.map((v, j) => v * d[i] * d[j]));
  const r = b.map((v, i) => v * d[i]);
  for (let k = 0; k < n; k++) {
    let p = k;
    for (let i = k + 1; i < n; i++) if (Math.abs(M[i][k]) > Math.abs(M[p][k])) p = i;
    if (Math.abs(M[p][k]) < 1e-300) return null;
    [M[k], M[p]] = [M[p], M[k]];
    [r[k], r[p]] = [r[p], r[k]];
    for (let i = k + 1; i < n; i++) {
      const f = M[i][k] / M[k][k];
      if (f === 0) continue;
      for (let j = k; j < n; j++) M[i][j] -= f * M[k][j];
      r[i] -= f * r[k];
    }
  }
  const x = new Array<number>(n).fill(0);
  for (let i = n - 1; i >= 0; i--) {
    let s = r[i];
    for (let j = i + 1; j < n; j++) s -= M[i][j] * x[j];
    x[i] = s / M[i][i];
  }
  return x.map((v, i) => v * d[i]);
}

function rank(rows: number[][], tolerance = 1e-9): number {
  const basis: number[][] = [];
  for (const row of rows) {
    const v = [...row];
    for (const b of basis) {
      const p = v.reduce((s, x, i) => s + x * b[i], 0);
      for (let i = 0; i < v.length; i++) v[i] -= p * b[i];
    }
    const length = Math.sqrt(v.reduce((s, x) => s + x * x, 0));
    if (length > tolerance) basis.push(v.map((x) => x / length));
  }
  return basis.length;
}

interface Configuration {
  positions: Vec3[];
  rotations: Quat[];
  s: number;
}

/**
 * Solve one step for the bodies in a cluster. Bodies must include every fragment that
 * touches the cluster; unsupported neighbours are the caller's responsibility to exclude
 * by not activating the solver.
 */
export function solvePinch(
  bodies: PinchBody[],
  surfaces: PinchSurface[],
  driverInput: PinchDriverInput | null,
  settings: PinchSettings,
  previousStates: TangentialState[] = [],
): PinchSolveResult {
  const dt = settings.dt;
  const free = bodies.map((b) => !b.locked);
  const offsets: number[] = [];
  let n = 0;
  for (const b of bodies) {
    offsets.push(b.locked ? -1 : n);
    if (!b.locked) n += 6;
  }
  const driverFree = driverInput !== null && !driverInput.locked;
  const driverIndex = driverFree ? n : -1;
  if (driverFree) n += 1;
  const driver = driverInput?.driver ?? null;

  const X: Configuration = {
    positions: bodies.map((b) => [...b.position] as Vec3),
    rotations: bodies.map((b) => [...b.rotation] as Quat),
    s: driverInput ? driverInput.proposed : 0,
  };
  const start: Configuration = {
    positions: bodies.map((b) => [...b.position] as Vec3),
    rotations: bodies.map((b) => [...b.rotation] as Quat),
    s: driverInput ? driverInput.start : 0,
  };
  const previous = new Map<string, TangentialState[]>();
  for (const state of previousStates) {
    const list = previous.get(state.key) ?? [];
    list.push(state);
    previous.set(state.key, list);
  }
  const lengths = bodies.map((b) => {
    if (b.shape.kind === "spheres") {
      let r = 0;
      for (let i = 0; i < b.shape.spheres.length; i += 4) r = Math.max(r, Math.hypot(b.shape.spheres[i], b.shape.spheres[i + 1], b.shape.spheres[i + 2]) + b.shape.spheres[i + 3]);
      return r;
    }
    return Math.max(...b.shape.vertices.map(norm));
  });

  const contactPointsOf = (i: number, conf: Configuration): { center: Vec3; radius: number; index: number }[] => {
    const b = bodies[i];
    const out: { center: Vec3; radius: number; index: number }[] = [];
    const P = conf.positions[i];
    const Q = conf.rotations[i];
    if (b.shape.kind === "spheres") {
      const s = b.shape.spheres;
      for (let k = 0; k < s.length; k += 4) out.push({ center: addv(P, rotateByQuat(Q, [s[k], s[k + 1], s[k + 2]])), radius: s[k + 3], index: k / 4 });
    } else {
      b.shape.contactPoints.forEach((p, k) => out.push({ center: addv(P, rotateByQuat(Q, p)), radius: 0, index: k }));
    }
    return out;
  };

  const generate = (conf: Configuration): Contact[] => {
    const contacts: Contact[] = [];
    const points = bodies.map((_, i) => contactPointsOf(i, conf));
    bodies.forEach((_, i) => {
      for (const p of points[i]) {
        for (const surface of surfaces) {
          // A locked body against a fixed surface moves nothing; against a driven surface it still loads the driver.
          if (!free[i] && !surface.driven) continue;
          for (const hit of surface.query(p.center, p.radius, settings.margin, conf.s)) {
            contacts.push({ key: `${bodies[i].id}:${p.index}:${surface.name}`, a: i, b: null, surface, point: hit.point, normal: hit.normal, gap: hit.gap, friction: surface.friction });
          }
        }
      }
    });
    for (let i = 0; i < bodies.length; i++) {
      for (let j = 0; j < bodies.length; j++) {
        if (i === j || (!free[i] && !free[j])) continue;
        const A = bodies[i];
        const B = bodies[j];
        if (A.shape.kind === "spheres" && B.shape.kind === "spheres") {
          if (j < i) continue;
          for (const pa of points[i]) {
            for (const pb of points[j]) {
              const d = sub(pa.center, pb.center);
              const dist = norm(d);
              const gap = dist - pa.radius - pb.radius;
              if (gap > settings.margin || dist < 1e-15) continue;
              const normal = scalev(d, 1 / dist);
              contacts.push({ key: `${A.id}:${pa.index}:b${B.id}:${pb.index}`, a: i, b: j, surface: null, point: addv(pb.center, scalev(normal, pb.radius + gap / 2)), normal, gap, friction: settings.bodyFriction });
            }
          }
        } else if (B.shape.kind === "polyhedron") {
          // Points of A against the faces of B.
          for (const pa of points[i]) {
            const sd = polyhedronSignedDistance(B.shape, conf.positions[j], conf.rotations[j], pa.center);
            const gap = sd.distance - pa.radius;
            if (gap > settings.margin) continue;
            contacts.push({ key: `${A.id}:${pa.index}:b${B.id}`, a: i, b: j, surface: null, point: sub(pa.center, scalev(sd.normal, pa.radius)), normal: sd.normal, gap, friction: settings.bodyFriction });
          }
        }
      }
    }
    return contacts;
  };

  /** Displacement of the material point p of body i over the step. */
  const bodyDisplacement = (i: number, conf: Configuration, p: Vec3): Vec3 => {
    if (!free[i]) return [0, 0, 0];
    const phi = rotationVector(quatMul(conf.rotations[i], quatConjugate(start.rotations[i])));
    return addv(sub(conf.positions[i], start.positions[i]), cross(phi, sub(p, conf.positions[i])));
  };

  const evaluate = (contact: Contact, conf: Configuration, gapShift = 0, delta: Vec3 | null = null): Evaluated => {
    const n = contact.normal;
    const gap = contact.gap + gapShift;
    const kn = settings.normalStiffness;
    const kt = settings.tangentialStiffness;
    const fn = kn * Math.max(0, -gap);
    const K = new Array<number>(9).fill(0);
    if (fn <= 0) return { contact, force: [0, 0, 0], fn: 0, sliding: false, spring: [0, 0, 0], K };
    for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) K[r * 3 + c] = kn * n[r] * n[c];
    // A frictionless contact carries no tangential force or stiffness and adds no sticking constraint rows.
    if (contact.friction <= 0) return { contact, force: scalev(n, fn), fn, sliding: true, spring: [0, 0, 0], K };
    // Relative displacement of A against B (or the surface) over the step.
    let rel = delta;
    if (!rel) {
      rel = bodyDisplacement(contact.a, conf, contact.point);
      if (contact.b !== null) rel = sub(rel, bodyDisplacement(contact.b, conf, contact.point));
      else if (contact.surface?.driven && driver) rel = sub(rel, scalev(driverPointRate(driver, contact.point), conf.s - start.s));
    }
    const prior = (previous.get(contact.key) ?? []).find((state) => dot(state.normal, n) > Math.cos((30 * Math.PI) / 180));
    let spring: Vec3 = prior ? prior.spring : [0, 0, 0];
    spring = sub(spring, scalev(n, dot(spring, n)));
    const tangential = sub(rel, scalev(n, dot(rel, n)));
    const trial = addv(spring, tangential);
    const trialForce = kt * norm(trial);
    const limit = contact.friction * fn;
    let ft: Vec3;
    let sliding = false;
    let stored: Vec3;
    if (trialForce <= limit || trialForce === 0) {
      ft = scalev(trial, -kt);
      stored = trial;
      for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) K[r * 3 + c] += kt * ((r === c ? 1 : 0) - n[r] * n[c]);
    } else {
      sliding = true;
      const dir = scalev(trial, 1 / norm(trial));
      ft = scalev(dir, -limit);
      stored = scalev(dir, limit / kt);
      // d(dir)/dδ = (I − n nᵀ − dir dirᵀ) / |trial|, so the slip tangent is limit / |trial| = g k_t.
      const g = limit / trialForce;
      for (let r = 0; r < 3; r++)
        for (let c = 0; c < 3; c++) {
          K[r * 3 + c] += g * kt * ((r === c ? 1 : 0) - n[r] * n[c] - dir[r] * dir[c]);
          // Slip force follows the normal force: df_t = −μ dir df_n, df_n = −k_n n·dδ.
          K[r * 3 + c] -= contact.friction * kn * dir[r] * n[c];
        }
    }
    return { contact, force: addv(scalev(n, fn), ft), fn, sliding, spring: stored, K };
  };

  /** Rows of the contact Jacobian: dδ = J dX, as three rows of length n. */
  const jacobian = (contact: Contact, conf: Configuration): number[][] => {
    const J = [new Array<number>(n).fill(0), new Array<number>(n).fill(0), new Array<number>(n).fill(0)];
    const put = (i: number, sign: number) => {
      const o = offsets[i];
      if (o < 0) return;
      const r = sub(contact.point, conf.positions[i]);
      // dδ = dx + dφ × r = dx − [r]× dφ
      const rx = [
        [0, -r[2], r[1]],
        [r[2], 0, -r[0]],
        [-r[1], r[0], 0],
      ];
      for (let k = 0; k < 3; k++) {
        J[k][o + k] += sign;
        for (let m = 0; m < 3; m++) J[k][o + 3 + m] -= sign * rx[k][m];
      }
    };
    put(contact.a, 1);
    if (contact.b !== null) put(contact.b, -1);
    else if (contact.surface?.driven && driver && driverIndex >= 0) {
      const v = driverPointRate(driver, contact.point);
      for (let k = 0; k < 3; k++) J[k][driverIndex] -= v[k];
    }
    return J;
  };

  const residualOf = (conf: Configuration, evaluated: Evaluated[]) => {
    const R = new Array<number>(n).fill(0);
    let maxForce = 0;
    let inertial = 0;
    bodies.forEach((b, i) => {
      const o = offsets[i];
      if (o < 0) return;
      const dx = sub(conf.positions[i], start.positions[i]);
      const accel = scalev(sub(dx, scalev(b.linvel, dt)), 1 / (dt * dt));
      inertial = Math.max(inertial, b.massKg * norm(accel));
      const f = addv(scalev(settings.gravity, b.massKg), scalev(accel, -b.massKg));
      const phi = rotationVector(quatMul(conf.rotations[i], quatConjugate(start.rotations[i])));
      const Iw = worldInertia(b.inertia, conf.rotations[i]);
      const angular = mat3MulVec(Iw, scalev(sub(phi, scalev(b.angvel, dt)), 1 / (dt * dt)));
      for (let k = 0; k < 3; k++) {
        R[o + k] += f[k];
        R[o + 3 + k] -= angular[k];
      }
    });
    let driverForce = 0;
    for (const e of evaluated) {
      maxForce = Math.max(maxForce, norm(e.force));
      const add = (i: number, sign: number) => {
        const o = offsets[i];
        if (o < 0) return;
        const r = sub(e.contact.point, conf.positions[i]);
        const t = cross(r, e.force);
        for (let k = 0; k < 3; k++) {
          R[o + k] += sign * e.force[k];
          R[o + 3 + k] += sign * t[k];
        }
      };
      add(e.contact.a, 1);
      if (e.contact.b !== null) add(e.contact.b, -1);
      else if (e.contact.surface?.driven && driver) driverForce -= dot(driverPointRate(driver, e.contact.point), e.force);
    }
    if (driverIndex >= 0 && driverInput) R[driverIndex] = driverForce - (driver!.inertia * (conf.s - driverInput.proposed)) / (dt * dt);
    return { R, maxForce, inertial, driverForce };
  };

  const measure = (R: number[]) => {
    let force = 0;
    let torque = 0;
    let drv = 0;
    bodies.forEach((_, i) => {
      const o = offsets[i];
      if (o < 0) return;
      for (let k = 0; k < 3; k++) {
        force = Math.max(force, Math.abs(R[o + k]));
        torque = Math.max(torque, Math.abs(R[o + 3 + k]) / Math.max(lengths[i], 1e-9));
      }
    });
    if (driverIndex >= 0) drv = Math.abs(R[driverIndex]) / (driver!.kind === "rotation" ? driverLever : 1);
    return { force, torque, driver: drv, max: Math.max(force, torque, drv) };
  };

  // Penalty forces cannot resolve below the stiffness times the round-off of the contact coordinates.
  let coordinateScale = driverInput && driver?.kind === "translation" ? Math.abs(driverInput.proposed) : 0;
  bodies.forEach((b, i) => (coordinateScale = Math.max(coordinateScale, norm(b.position) + lengths[i])));
  const roundoffForce = 16 * Number.EPSILON * coordinateScale * Math.max(settings.normalStiffness, settings.tangentialStiffness);
  let driverLever = 1;
  let iterations = 0;
  let converged = false;
  let contacts = generate(X);
  let evaluated = contacts.map((c) => evaluate(c, X));
  let residual = residualOf(X, evaluated);
  let scale = 0;
  for (iterations = 0; iterations < settings.maxIterations; iterations++) {
    if (driver?.kind === "rotation") {
      const levers = contacts.filter((c) => c.surface?.driven).map((c) => norm(cross(driver.axis, sub(c.point, driver.pivot))));
      driverLever = levers.length ? Math.max(...levers) : 1;
    }
    const weights = bodies.reduce((s, b) => s + (b.locked ? 0 : b.massKg * norm(settings.gravity)), 0);
    scale = Math.max(residual.maxForce, weights, 1e-12);
    const m = measure(residual.R);
    if (m.max <= settings.relativeTolerance * scale + Math.max(roundoffForce, 1e-12)) {
      converged = true;
      break;
    }
    if (n === 0) {
      converged = true;
      break;
    }
    // Tangent matrix: −dR/dX = Σ Jᵀ K J + M/dt².
    const A = Array.from({ length: n }, () => new Array<number>(n).fill(0));
    bodies.forEach((b, i) => {
      const o = offsets[i];
      if (o < 0) return;
      const Iw = worldInertia(b.inertia, X.rotations[i]);
      for (let k = 0; k < 3; k++) {
        A[o + k][o + k] += b.massKg / (dt * dt);
        for (let m2 = 0; m2 < 3; m2++) A[o + 3 + k][o + 3 + m2] += Iw[k * 3 + m2] / (dt * dt);
      }
    });
    if (driverIndex >= 0) A[driverIndex][driverIndex] += driver!.inertia / (dt * dt);
    const jacobians = evaluated.map((e) => jacobian(e.contact, X));
    evaluated.forEach((e, c) => {
      if (e.fn <= 0) return;
      const J = jacobians[c];
      const KJ = [0, 1, 2].map((r) => {
        const row = new Array<number>(n).fill(0);
        for (let q = 0; q < 3; q++) {
          const k = e.K[r * 3 + q];
          if (k === 0) continue;
          for (let col = 0; col < n; col++) row[col] += k * J[q][col];
        }
        return row;
      });
      for (let r = 0; r < 3; r++)
        for (let i = 0; i < n; i++) {
          const jr = J[r][i];
          if (jr === 0) continue;
          for (let col = 0; col < n; col++) A[i][col] += jr * KJ[r][col];
        }
    });
    const step = solveDense(A, residual.R);
    if (!step) break;
    // Backtracking on the linearized contact model around the current configuration.
    const norm0 = m.max;
    let alpha = 1;
    let accepted: Configuration | null = null;
    for (let tries = 0; tries < 12; tries++) {
      const trial = advance(X, step, alpha);
      const linear = evaluated.map((e, c) => {
        const J = jacobians[c];
        const dd: Vec3 = [0, 0, 0];
        for (let k = 0; k < 3; k++) for (let col = 0; col < n; col++) dd[k] += J[k][col] * step[col] * alpha;
        const prior = relativeDisplacement(e.contact, X);
        return evaluate(e.contact, trial, dot(dd, e.contact.normal), addv(prior, dd));
      });
      const trialResidual = residualOf(trial, linear);
      if (measure(trialResidual.R).max < norm0 || tries === 11) {
        accepted = trial;
        break;
      }
      alpha /= 2;
    }
    X.positions = accepted!.positions;
    X.rotations = accepted!.rotations;
    X.s = accepted!.s;
    contacts = generate(X);
    evaluated = contacts.map((c) => evaluate(c, X));
    residual = residualOf(X, evaluated);
  }

  function relativeDisplacement(contact: Contact, conf: Configuration): Vec3 {
    let rel = bodyDisplacement(contact.a, conf, contact.point);
    if (contact.b !== null) rel = sub(rel, bodyDisplacement(contact.b, conf, contact.point));
    else if (contact.surface?.driven && driver) rel = sub(rel, scalev(driverPointRate(driver, contact.point), conf.s - start.s));
    return rel;
  }

  function advance(conf: Configuration, step: number[], alpha: number): Configuration {
    const next: Configuration = { positions: conf.positions.map((p) => [...p] as Vec3), rotations: conf.rotations.map((q) => [...q] as Quat), s: conf.s };
    bodies.forEach((_, i) => {
      const o = offsets[i];
      if (o < 0) return;
      next.positions[i] = addv(conf.positions[i], [step[o] * alpha, step[o + 1] * alpha, step[o + 2] * alpha]);
      next.rotations[i] = applyRotation(conf.rotations[i], [step[o + 3] * alpha, step[o + 4] * alpha, step[o + 5] * alpha]);
    });
    if (driverIndex >= 0) next.s = conf.s + step[driverIndex] * alpha;
    return next;
  }

  const active = evaluated.filter((e) => e.fn > 0);
  // Constraint rows: the normal of every active contact, plus both tangents of sticking contacts.
  // More rows than independent directions means the force distribution depends on the compliance.
  const constraintRows: number[][] = [];
  for (const e of active) {
    const J = jacobian(e.contact, X);
    const project = (d: Vec3) => J[0].map((_, col) => d[0] * J[0][col] + d[1] * J[1][col] + d[2] * J[2][col]);
    constraintRows.push(project(e.contact.normal));
    if (!e.sliding) {
      const helper: Vec3 = Math.abs(e.contact.normal[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
      const t1 = cross(e.contact.normal, helper);
      const t1n = scalev(t1, 1 / norm(t1));
      constraintRows.push(project(t1n), project(cross(e.contact.normal, t1n)));
    }
  }
  const movable = constraintRows.filter((row) => row.some((v) => v !== 0));
  const constraintRank = movable.length ? rank(movable) : 0;
  const final = measure(residual.R);
  const driverRate = driverInput ? driverInput.rate + (X.s - driverInput.proposed) / dt : 0;
  return {
    converged,
    iterations,
    bodies: bodies.map((b, i) => {
      if (!free[i]) return { id: b.id, position: b.position, rotation: b.rotation, linvel: [0, 0, 0] as Vec3, angvel: [0, 0, 0] as Vec3 };
      const phi = rotationVector(quatMul(X.rotations[i], quatConjugate(start.rotations[i])));
      return { id: b.id, position: X.positions[i], rotation: X.rotations[i], linvel: scalev(sub(X.positions[i], start.positions[i]), 1 / dt), angvel: scalev(phi, 1 / dt) };
    }),
    driverCoordinate: driverFree ? X.s : driverInput ? driverInput.start : 0,
    driverRate: driverFree ? driverRate : 0,
    driverCorrection: driverInput ? X.s - driverInput.proposed : 0,
    driverContactForce: residual.driverForce,
    contacts: evaluated
      .filter((e) => e.fn > 0)
      .map((e) => ({
        bodyA: bodies[e.contact.a].id,
        bodyB: e.contact.b === null ? null : bodies[e.contact.b].id,
        surface: e.contact.surface?.name ?? null,
        role: e.contact.surface?.role ?? "fragment",
        point: e.contact.point,
        normal: e.contact.normal,
        gap: e.contact.gap,
        normalForceN: e.fn,
        tangentialForceN: sub(e.force, scalev(e.contact.normal, e.fn)),
        sliding: e.sliding,
      })),
    maxPenetrationM: Math.max(0, ...contacts.map((c) => -c.gap)),
    residual: { force: final.force, torque: final.torque, driver: final.driver, scale, roundoff: roundoffForce },
    inertialForceN: residual.inertial,
    activeContacts: active.length,
    constraintRank,
    indeterminate: movable.length > constraintRank,
    states: active.map((e) => ({ key: e.contact.key, normal: e.contact.normal, spring: e.spring })),
  };
}
