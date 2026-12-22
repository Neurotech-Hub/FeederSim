import { cross, dot, quatFromAxisAngle, quatMul, rotateByQuat } from "../math";
import type { Quat, Vec3 } from "../types";
import { mat3MulVec, polyhedronSignedDistance, worldInertia, type Mat3 } from "./shapes";
import type { PinchBody, PinchDriverInput, PinchSettings, PinchSolveResult, TangentialState } from "./solve";
import { driverPointRate, type PinchSurface } from "./surfaces";

/**
 * Local contact solve for a small cluster of rigid fragments, as a linear complementarity
 * problem solved exactly by pivoting.
 *
 * Model (replaces the penalty Newton of solve.ts, with the same inputs and result):
 * - Each fragment has six degrees of freedom; the driver has one, with its inertia. Fixed
 *   surfaces and locked bodies do not move.
 * - The step is semi-implicit at the velocity level: contact geometry (points, normals, gaps) is
 *   taken at the start of the step, and the impulses make the end-of-step gap rates complementary.
 *   Open contacts within the margin are included, so a contact can close, stay open or separate.
 * - Normal contact keeps the explicit compliance of the penalty model: at rest the penetration is
 *   f_n / k_n. Friction is Coulomb over an 8-sided pyramid inscribed in the cone, with the same
 *   elastic stick (k_t) carried between steps, so contacts stick, slip or separate exactly.
 * - The problem is the Stewart–Trinkle LCP with these compliances, solved by Lemke's method with a
 *   lexicographic ratio test. Pivoting is exact in the mass ratio between the driver and the
 *   fragments, which defeats iterative solvers. The solution is verified for feasibility and
 *   complementarity; a failure is reported as not converged and must not be applied.
 * - Coplanar contact points of one body against one surface or body are reduced to the corners of
 *   their footprint. Penetration after the step is measured on every point.
 */

const DIRECTIONS = 8;
/** Relative perturbation of the scaled right-hand side that breaks degenerate ties. */
const PERTURBATION = 1e-10;
/** Sign tolerance of the exact re-solve, relative to the largest scaled impulse and gap rate. */
const POLISH_TOLERANCE = 1e-9;
/** Principal pivots allowed from the previous step's active set, and from a Lemke basis. */
const WARM_FLIPS = 40;
const POLISH_FLIPS = 200;
/** Diagonal added to the scaled problem (unit diagonal) to guide Lemke when it fails on the problem itself. */
const LEMKE_REGULARIZATION = [0, 1e-8, 1e-6];
/**
 * Accepted violation of feasibility and complementarity, relative to the largest gap rate and the
 * largest normal impulse. At the 125 µs step 1e-7 of the gap rate is well under a picometre.
 */
const VERIFY_TOLERANCE = 1e-7;

/** Tangential state, plus the variables of the contact that were active, to warm-start the next step. */
export interface LcpState extends TangentialState {
  active?: number[];
}

export interface LcpSolveResult extends PinchSolveResult {
  /** Contact forces act at the start-of-step configuration, so balance is checked there. */
  frame: "start";
  lcp: {
    size: number;
    generatedContacts: number;
    reducedContacts: number;
    /** How the active set was found: "trivial", "warm", or "lemke" with its guiding diagonal. */
    method: string;
    /** The previous step's active set was tried and did not hold. */
    warmFailed: boolean;
    /** Lemke pivots, and principal pivots of the exact re-solves. */
    pivots: number;
    flips: number;
    /** Termination of the last Lemke run, if any. */
    lemkeStatus: string;
    status: "solved" | "failed" | "unverified";
    feasibility: number;
    complementarity: number;
    tolerance: number;
  };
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

const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const addv = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const scalev = (a: Vec3, s: number): Vec3 => [a[0] * s, a[1] * s, a[2] * s];
const norm = (a: Vec3) => Math.hypot(a[0], a[1], a[2]);

function invert3(m: Mat3): Mat3 {
  const [a, b, c, d, e, f, g, h, i] = m;
  const A = e * i - f * h;
  const B = -(d * i - f * g);
  const C = d * h - e * g;
  const k = 1 / (a * A + b * B + c * C);
  return [A * k, -(b * i - c * h) * k, (b * f - c * e) * k, B * k, (a * i - c * g) * k, -(a * f - c * d) * k, C * k, -(a * h - b * g) * k, (a * e - b * d) * k];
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

/**
 * Lemke's complementary pivoting for w = M z + q, w, z ≥ 0, wᵀz = 0, with covering vector 1 and
 * a lexicographic ratio test against cycling. M is row-major L×L.
 */
export function lemke(M: Float64Array, q: Float64Array, L: number, maxPivots = 50 * L + 100) {
  const z = new Float64Array(L);
  if (L === 0 || Math.min(...q) >= 0) return { z, pivots: 0, status: "trivial" as const };
  const C = 2 * L + 2;
  const Z0 = 2 * L;
  const RHS = 2 * L + 1;
  const T = new Float64Array(L * C);
  for (let i = 0; i < L; i++) {
    T[i * C + i] = 1;
    for (let j = 0; j < L; j++) T[i * C + L + j] = -M[i * L + j];
    T[i * C + Z0] = -1;
    T[i * C + RHS] = q[i];
  }
  const basis = Array.from({ length: L }, (_, i) => i);
  let small = false;
  const pivot = (r: number, col: number) => {
    const p = T[r * C + col];
    let colMax = 0;
    for (let i = 0; i < L; i++) colMax = Math.max(colMax, Math.abs(T[i * C + col]));
    if (Math.abs(p) < 1e-4 * colMax) small = true;
    for (let j = 0; j < C; j++) T[r * C + j] /= p;
    for (let i = 0; i < L; i++) {
      if (i === r) continue;
      const f = T[i * C + col];
      if (f === 0) continue;
      for (let j = 0; j < C; j++) T[i * C + j] -= f * T[r * C + j];
    }
    const leaving = basis[r];
    basis[r] = col;
    return leaving;
  };
  /**
   * Rebuilds the tableau from the basis, B⁻¹ [I | −M | −1 | q], by Gauss–Jordan elimination with
   * partial pivoting. Pivots of the size of the contact compliance (about 1e-9 of the inverse mass)
   * otherwise amplify the rounding of every later update.
   */
  const refactor = () => {
    const W = C + L;
    const A = new Float64Array(L * W);
    for (let i = 0; i < L; i++) {
      basis.forEach((v, k) => (A[i * W + k] = v < L ? (v === i ? 1 : 0) : v < 2 * L ? -M[i * L + (v - L)] : -1));
      A[i * W + L + i] = 1;
      for (let j = 0; j < L; j++) A[i * W + L + L + j] = -M[i * L + j];
      A[i * W + L + Z0] = -1;
      A[i * W + L + RHS] = q[i];
    }
    for (let k = 0; k < L; k++) {
      let p = k;
      for (let i = k + 1; i < L; i++) if (Math.abs(A[i * W + k]) > Math.abs(A[p * W + k])) p = i;
      if (A[p * W + k] === 0) return false;
      if (p !== k) for (let j = 0; j < W; j++) [A[k * W + j], A[p * W + j]] = [A[p * W + j], A[k * W + j]];
      const d = A[k * W + k];
      for (let j = k; j < W; j++) A[k * W + j] /= d;
      for (let i = 0; i < L; i++) {
        if (i === k) continue;
        const f = A[i * W + k];
        if (f === 0) continue;
        for (let j = k; j < W; j++) A[i * W + j] -= f * A[k * W + j];
      }
    }
    // Row k of the reduced system belongs to the k-th basic variable.
    const order = [...basis];
    for (let k = 0; k < L; k++) {
      basis[k] = order[k];
      for (let j = 0; j < C; j++) T[k * C + j] = A[k * W + L + j];
    }
    small = false;
    return true;
  };
  let r0 = 0;
  for (let i = 1; i < L; i++) if (q[i] < q[r0]) r0 = i;
  let leaving = pivot(r0, Z0);
  let pivots = 1;
  let sinceRefactor = 0;
  while (pivots < maxPivots) {
    if (small || ++sinceRefactor >= 50) {
      if (!refactor()) return { z, pivots, status: "singular" as const };
      sinceRefactor = 0;
    }
    const entering = leaving < L ? leaving + L : leaving - L;
    let colMax = 0;
    for (let i = 0; i < L; i++) colMax = Math.max(colMax, Math.abs(T[i * C + entering]));
    const tol = 1e-12 * Math.max(colMax, 1e-300);
    let best = -1;
    let bestRatio = Infinity;
    for (let i = 0; i < L; i++) {
      const d = T[i * C + entering];
      if (d <= tol) continue;
      const ratio = Math.max(T[i * C + RHS], 0) / d;
      if (best < 0 || ratio < bestRatio - 1e-12 * Math.max(Math.abs(bestRatio), 1e-300)) {
        best = i;
        bestRatio = ratio;
        continue;
      }
      if (ratio > bestRatio + 1e-12 * Math.max(Math.abs(bestRatio), 1e-300)) continue;
      // Tie: let z0 leave if it can; otherwise lexicographic on the rows of the basis inverse.
      if (basis[i] === Z0) {
        best = i;
        bestRatio = ratio;
        continue;
      }
      if (basis[best] === Z0) continue;
      const db = T[best * C + entering];
      for (let j = 0; j < L; j++) {
        const a = T[i * C + j] / d;
        const b = T[best * C + j] / db;
        if (Math.abs(a - b) <= 1e-14 * Math.max(Math.abs(a), Math.abs(b), 1e-300)) continue;
        if (a < b) {
          best = i;
          bestRatio = ratio;
        }
        break;
      }
    }
    if (best < 0) return { z, pivots, status: "ray" as const };
    leaving = pivot(best, entering);
    pivots++;
    if (leaving === Z0) {
      if (!refactor()) return { z, pivots, status: "singular" as const };
      const basic = new Uint8Array(L);
      for (let i = 0; i < L; i++) {
        if (basis[i] < L || basis[i] >= 2 * L) continue;
        z[basis[i] - L] = Math.max(T[i * C + RHS], 0);
        basic[basis[i] - L] = 1;
      }
      return { z, pivots, status: "solved" as const, basic };
    }
  }
  return { z, pivots, status: "pivot-limit" as const };
}

/** Solves the principal system M_AA z_A = −q_A by Gaussian elimination with partial pivoting. */
function solveActive(M: Float64Array, q: Float64Array, L: number, active: number[]): Float64Array | null {
  const k = active.length;
  const A = new Float64Array(k * (k + 1));
  active.forEach((i, r) => {
    active.forEach((j, c) => (A[r * (k + 1) + c] = M[i * L + j]));
    A[r * (k + 1) + k] = -q[i];
  });
  for (let c = 0; c < k; c++) {
    let p = c;
    for (let r = c + 1; r < k; r++) if (Math.abs(A[r * (k + 1) + c]) > Math.abs(A[p * (k + 1) + c])) p = r;
    if (A[p * (k + 1) + c] === 0) return null;
    if (p !== c) for (let j = 0; j <= k; j++) [A[c * (k + 1) + j], A[p * (k + 1) + j]] = [A[p * (k + 1) + j], A[c * (k + 1) + j]];
    for (let r = c + 1; r < k; r++) {
      const f = A[r * (k + 1) + c] / A[c * (k + 1) + c];
      if (f === 0) continue;
      for (let j = c; j <= k; j++) A[r * (k + 1) + j] -= f * A[c * (k + 1) + j];
    }
  }
  const z = new Float64Array(L);
  for (let r = k - 1; r >= 0; r--) {
    let s = A[r * (k + 1) + k];
    for (let j = r + 1; j < k; j++) s -= A[r * (k + 1) + j] * z[active[j]];
    z[active[r]] = s / A[r * (k + 1) + r];
  }
  return z;
}

/**
 * Principal pivoting from a starting active set: solve the active system exactly, then move the
 * most violated variable in or out of the set, until z ≥ 0 and w ≥ 0 within `relative` of the
 * largest z and the largest |q|.
 */
export function polishLcp(M: Float64Array, q: Float64Array, L: number, start: ArrayLike<boolean | number>, relative: number, maxFlips = 40) {
  const inSet = Array.from(start, (v) => Number(v) > 0);
  let qmax = 1e-300;
  for (let i = 0; i < L; i++) qmax = Math.max(qmax, Math.abs(q[i]));
  let z: Float64Array = new Float64Array(L);
  for (let flips = 0; flips <= maxFlips; flips++) {
    const active = inSet.map((a, i) => (a ? i : -1)).filter((i) => i >= 0);
    const solved = solveActive(M, q, L, active);
    if (!solved) return { z, flips, ok: false };
    z = solved;
    let zmax = 1e-300;
    for (let i = 0; i < L; i++) zmax = Math.max(zmax, z[i]);
    let worst = 1;
    let flip = -1;
    for (let i = 0; i < L; i++) {
      let violation: number;
      if (inSet[i]) violation = -z[i] / (relative * zmax);
      else {
        let w = q[i];
        for (let j = 0; j < L; j++) w += M[i * L + j] * z[j];
        violation = -w / (relative * qmax);
      }
      if (violation > worst) {
        worst = violation;
        flip = i;
      }
    }
    if (flip < 0) return { z, flips, ok: true };
    inSet[flip] = !inSet[flip];
  }
  return { z, flips: maxFlips, ok: false };
}

/** 2D convex hull indices (monotone chain) of points given in a tangent frame. */
function hull2d(points: [number, number][]): number[] {
  const idx = points.map((_, i) => i).sort((i, j) => points[i][0] - points[j][0] || points[i][1] - points[j][1]);
  if (idx.length <= 2) return idx;
  // Points within float32 rounding of an edge (shapes are stored in float32) count as on it.
  let extent = 0;
  for (const p of points) for (const o of points) extent = Math.max(extent, Math.abs(p[0] - o[0]), Math.abs(p[1] - o[1]));
  const flat = 1e-6 * extent * extent;
  const crossz = (o: number, a: number, b: number) => (points[a][0] - points[o][0]) * (points[b][1] - points[o][1]) - (points[a][1] - points[o][1]) * (points[b][0] - points[o][0]);
  const lower: number[] = [];
  for (const i of idx) {
    while (lower.length >= 2 && crossz(lower[lower.length - 2], lower[lower.length - 1], i) <= flat) lower.pop();
    lower.push(i);
  }
  const upper: number[] = [];
  for (const i of [...idx].reverse()) {
    while (upper.length >= 2 && crossz(upper[upper.length - 2], upper[upper.length - 1], i) <= flat) upper.pop();
    upper.push(i);
  }
  return [...lower.slice(0, -1), ...upper.slice(0, -1)];
}

function tangentFrame(n: Vec3): [Vec3, Vec3] {
  const helper: Vec3 = Math.abs(n[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
  const t = sub(helper, scalev(n, dot(helper, n)));
  const t1 = scalev(t, 1 / norm(t));
  return [t1, cross(n, t1)];
}

export function solvePinchLcp(
  bodies: PinchBody[],
  surfaces: PinchSurface[],
  driverInput: PinchDriverInput | null,
  settings: PinchSettings,
  previousStates: TangentialState[] = [],
): LcpSolveResult {
  const dt = settings.dt;
  const kn = settings.normalStiffness;
  const kt = settings.tangentialStiffness;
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
  const s0 = driverInput ? driverInput.start : 0;

  const previous = new Map<string, TangentialState[]>();
  for (const state of previousStates) previous.set(state.key, [...(previous.get(state.key) ?? []), state]);
  const lengths = bodies.map((b) => {
    if (b.shape.kind === "spheres") {
      let r = 0;
      for (let i = 0; i < b.shape.spheres.length; i += 4) r = Math.max(r, Math.hypot(b.shape.spheres[i], b.shape.spheres[i + 1], b.shape.spheres[i + 2]) + b.shape.spheres[i + 3]);
      return r;
    }
    return Math.max(...b.shape.vertices.map(norm));
  });

  const generate = (positions: Vec3[], rotations: Quat[], s: number, margin: number): Contact[] => {
    const contacts: Contact[] = [];
    const points = bodies.map((b, i) => {
      const out: { center: Vec3; radius: number; index: number }[] = [];
      if (b.shape.kind === "spheres") {
        const sp = b.shape.spheres;
        for (let k = 0; k < sp.length; k += 4) out.push({ center: addv(positions[i], rotateByQuat(rotations[i], [sp[k], sp[k + 1], sp[k + 2]])), radius: sp[k + 3], index: k / 4 });
      } else {
        b.shape.contactPoints.forEach((p, k) => out.push({ center: addv(positions[i], rotateByQuat(rotations[i], p)), radius: 0, index: k }));
      }
      return out;
    });
    bodies.forEach((_, i) => {
      for (const p of points[i]) {
        for (const surface of surfaces) {
          // A locked body against a fixed surface moves nothing; against a driven surface it still loads the driver.
          if (!free[i] && !surface.driven) continue;
          for (const hit of surface.query(p.center, p.radius, margin, s)) {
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
              if (gap > margin || dist < 1e-15) continue;
              const nrm = scalev(d, 1 / dist);
              contacts.push({ key: `${A.id}:${pa.index}:b${B.id}:${pb.index}`, a: i, b: j, surface: null, point: addv(pb.center, scalev(nrm, pb.radius + gap / 2)), normal: nrm, gap, friction: settings.bodyFriction });
            }
          }
        } else if (B.shape.kind === "polyhedron") {
          for (const pa of points[i]) {
            const sd = polyhedronSignedDistance(B.shape, positions[j], rotations[j], pa.center);
            const gap = sd.distance - pa.radius;
            if (gap > margin) continue;
            contacts.push({ key: `${A.id}:${pa.index}:b${B.id}`, a: i, b: j, surface: null, point: sub(pa.center, scalev(sd.normal, pa.radius)), normal: sd.normal, gap, friction: settings.bodyFriction });
          }
        }
      }
    }
    return contacts;
  };

  /** Footprint corners of each set of coplanar points on one body pair. */
  const reduce = (contacts: Contact[]): Contact[] => {
    const groups: Contact[][] = [];
    for (const c of contacts) {
      const g = groups.find((list) => list[0].a === c.a && list[0].b === c.b && list[0].surface === c.surface && dot(list[0].normal, c.normal) > 1 - 1e-9);
      if (g) g.push(c);
      else groups.push([c]);
    }
    const out: Contact[] = [];
    for (const g of groups) {
      if (g.length <= 4) {
        out.push(...g);
        continue;
      }
      // Against a plane the gap is linear over the footprint, so the deepest point is a corner.
      const [t1, t2] = tangentFrame(g[0].normal);
      for (const i of hull2d(g.map((c) => [dot(c.point, t1), dot(c.point, t2)] as [number, number]))) out.push(g[i]);
    }
    return out;
  };

  const startPositions = bodies.map((b) => [...b.position] as Vec3);
  const startRotations = bodies.map((b) => [...b.rotation] as Quat);
  const generated = generate(startPositions, startRotations, s0, settings.margin);
  const contacts = reduce(generated);

  // Inverse mass, applied to a generalized impulse row.
  const inverseInertia = bodies.map((b) => (b.locked ? null : invert3(worldInertia(b.inertia, b.rotation))));
  const applyInverseMass = (row: Float64Array) => {
    const w = new Float64Array(n);
    bodies.forEach((b, i) => {
      const o = offsets[i];
      if (o < 0) return;
      for (let k = 0; k < 3; k++) w[o + k] = row[o + k] / b.massKg;
      const t = mat3MulVec(inverseInertia[i]!, [row[o + 3], row[o + 4], row[o + 5]]);
      for (let k = 0; k < 3; k++) w[o + 3 + k] = t[k];
    });
    if (driverIndex >= 0) w[driverIndex] = row[driverIndex] / driver!.inertia;
    return w;
  };
  /** Rate of the gap (or tangential slip) along `dir` at a contact, as a row over the velocities. */
  const rowOf = (c: Contact, dir: Vec3) => {
    const row = new Float64Array(n);
    const put = (i: number, sign: number) => {
      const o = offsets[i];
      if (o < 0) return;
      const t = cross(sub(c.point, startPositions[i]), dir);
      for (let k = 0; k < 3; k++) {
        row[o + k] += sign * dir[k];
        row[o + 3 + k] += sign * t[k];
      }
    };
    put(c.a, 1);
    if (c.b !== null) put(c.b, -1);
    else if (c.surface?.driven && driver && driverIndex >= 0) row[driverIndex] -= dot(dir, driverPointRate(driver, c.point));
    return row;
  };
  const vFree = new Float64Array(n);
  bodies.forEach((b, i) => {
    const o = offsets[i];
    if (o < 0) return;
    for (let k = 0; k < 3; k++) {
      vFree[o + k] = b.linvel[k] + dt * settings.gravity[k];
      vFree[o + 3 + k] = b.angvel[k];
    }
  });
  if (driverIndex >= 0) vFree[driverIndex] = driverInput!.rate;
  const dotn = (a: Float64Array, b: Float64Array) => {
    let s = 0;
    for (let i = 0; i < n; i++) s += a[i] * b[i];
    return s;
  };

  // Variables per contact: normal impulse, then for frictional contacts the pyramid impulses and the slip rate.
  interface Var {
    contact: number;
    kind: "n" | "beta" | "gamma";
    dir: number;
  }
  const vars: Var[] = [];
  const frames = contacts.map((c) => tangentFrame(c.normal));
  const directions = contacts.map((_, ci) => {
    const [t1, t2] = frames[ci];
    return Array.from({ length: DIRECTIONS }, (_, k) => addv(scalev(t1, Math.cos((2 * Math.PI * k) / DIRECTIONS)), scalev(t2, Math.sin((2 * Math.PI * k) / DIRECTIONS))));
  });
  const priors = contacts.map((c) => (previous.get(c.key) ?? []).find((state) => dot(state.normal, c.normal) > Math.cos((30 * Math.PI) / 180)) as LcpState | undefined);
  const springs = contacts.map((c, ci) => {
    const spring = priors[ci] ? priors[ci]!.spring : ([0, 0, 0] as Vec3);
    return sub(spring, scalev(c.normal, dot(spring, c.normal)));
  });
  /** Offset of a variable within its contact: normal 0, pyramid 1..8, slip rate 9. */
  const local = (v: { kind: string; dir: number }) => (v.kind === "n" ? 0 : v.kind === "beta" ? 1 + v.dir : 1 + DIRECTIONS);
  const rows: Float64Array[] = [];
  const weighted: Float64Array[] = [];
  contacts.forEach((c, ci) => {
    vars.push({ contact: ci, kind: "n", dir: -1 });
    rows.push(rowOf(c, c.normal));
    if (c.friction > 0) {
      for (let k = 0; k < DIRECTIONS; k++) {
        vars.push({ contact: ci, kind: "beta", dir: k });
        rows.push(rowOf(c, directions[ci][k]));
      }
      vars.push({ contact: ci, kind: "gamma", dir: -1 });
      rows.push(new Float64Array(n));
    }
  });
  for (const r of rows) weighted.push(applyInverseMass(r));
  const L = vars.length;
  const M = new Float64Array(L * L);
  const q = new Float64Array(L);
  for (let i = 0; i < L; i++) {
    const vi = vars[i];
    const c = contacts[vi.contact];
    if (vi.kind === "gamma") {
      for (let j = 0; j < L; j++) {
        const vj = vars[j];
        if (vj.contact !== vi.contact) continue;
        if (vj.kind === "n") M[i * L + j] = c.friction;
        else if (vj.kind === "beta") M[i * L + j] = -1;
      }
      continue;
    }
    for (let j = 0; j < L; j++) {
      const vj = vars[j];
      if (vj.kind === "gamma") {
        if (vi.kind === "beta" && vj.contact === vi.contact) M[i * L + j] = 1;
        continue;
      }
      let value = dotn(rows[i], weighted[j]);
      if (vj.contact === vi.contact) {
        if (vi.kind === "n" && vj.kind === "n") value += 1 / (kn * dt * dt);
        if (vi.kind === "beta" && vj.kind === "beta") value += dot(directions[vi.contact][vi.dir], directions[vj.contact][vj.dir]) / (kt * dt * dt);
      }
      M[i * L + j] = value;
    }
    q[i] = dotn(rows[i], vFree) + (vi.kind === "n" ? c.gap / dt : dot(directions[vi.contact][vi.dir], springs[vi.contact]) / dt);
  }

  // Symmetric scaling to unit diagonal on the impulse variables; slip rates take the reciprocal of their contact's pyramid scale.
  const S = new Float64Array(L);
  for (let i = 0; i < L; i++) if (vars[i].kind !== "gamma") S[i] = 1 / Math.sqrt(Math.max(M[i * L + i], 1e-300));
  for (let i = 0; i < L; i++) {
    if (vars[i].kind !== "gamma") continue;
    let sum = 0;
    let count = 0;
    for (let j = 0; j < L; j++) if (vars[j].contact === vars[i].contact && vars[j].kind === "beta") (sum += 1 / S[j]), count++;
    S[i] = count ? sum / count : 1;
  }
  const Ms = new Float64Array(L * L);
  const qs = new Float64Array(L);
  for (let i = 0; i < L; i++) {
    qs[i] = S[i] * q[i];
    for (let j = 0; j < L; j++) Ms[i * L + j] = S[i] * M[i * L + j] * S[j];
  }
  // Contacts resting without tangential load are degenerate (impulse and slack both zero). A
  // perturbation far below the verification tolerance separates the ties.
  let qsMax = 0;
  for (let i = 0; i < L; i++) qsMax = Math.max(qsMax, Math.abs(qs[i]));
  const perturbed = qs.map((v, i) => v + PERTURBATION * qsMax * (1 + ((i * 0.6180339887498949) % 1)));
  // The answer is always an exact solve of the unperturbed problem on an active set, with principal
  // pivoting for remaining sign errors. The active set comes from the previous step if that holds;
  // otherwise from Lemke, whose updates lose accuracy at compliance-sized pivots, first on the
  // problem itself and then with a slightly raised diagonal that only guides the active set.
  let zFinal: Float64Array | null = null;
  let method = "";
  let pivots = 0;
  let flips = 0;
  let lemkeStatus = "";
  const warm = vars.map((v) => priors[v.contact]?.active?.includes(local(v)) ?? false);
  if (L === 0 || Math.min(...qs) >= 0) {
    zFinal = new Float64Array(L);
    method = "trivial";
  }
  if (!zFinal && warm.some(Boolean)) {
    const p = polishLcp(Ms, qs, L, warm, POLISH_TOLERANCE, WARM_FLIPS);
    flips += p.flips;
    if (p.ok) (zFinal = p.z), (method = "warm");
  }
  for (const regularization of LEMKE_REGULARIZATION) {
    if (zFinal) break;
    let guide = Ms;
    if (regularization > 0) {
      guide = Float64Array.from(Ms);
      for (let i = 0; i < L; i++) if (vars[i].kind !== "gamma") guide[i * L + i] += regularization;
    }
    const solved = lemke(guide, perturbed, L);
    pivots += solved.pivots;
    lemkeStatus = solved.status;
    if (solved.status !== "solved" && solved.status !== "trivial") continue;
    // Start from Lemke's basis: degenerate problems keep many basic variables at zero.
    const p = polishLcp(Ms, qs, L, ("basic" in solved && solved.basic) || solved.z, POLISH_TOLERANCE, POLISH_FLIPS);
    flips += p.flips;
    if (p.ok) (zFinal = p.z), (method = `lemke${regularization ? ` +${regularization}` : ""}`);
  }
  const z = new Float64Array(L);
  if (zFinal) for (let i = 0; i < L; i++) z[i] = S[i] * zFinal[i];

  // Verify against the unperturbed problem in physical units: gap and slip rates in m/s, impulses in N·s.
  let speed = 1e-12;
  let impulseScale = 1e-30;
  for (let i = 0; i < L; i++) if (vars[i].kind !== "gamma") speed = Math.max(speed, Math.abs(q[i]));
  for (let i = 0; i < L; i++) if (vars[i].kind === "n") impulseScale = Math.max(impulseScale, z[i]);
  const tolSpeed = VERIFY_TOLERANCE * speed;
  const tolImpulse = VERIFY_TOLERANCE * impulseScale;
  let feasibility = 0;
  let complementarity = 0;
  for (let i = 0; i < L; i++) {
    let w = q[i];
    for (let j = 0; j < L; j++) w += M[i * L + j] * z[j];
    const [tz, tw] = vars[i].kind === "gamma" ? [tolSpeed, tolImpulse] : [tolImpulse, tolSpeed];
    feasibility = Math.max(feasibility, -w / tw, -z[i] / tz);
    complementarity = Math.max(complementarity, Math.min(z[i] / tz, w / tw));
  }
  const tolerance = 1;
  const verified = zFinal !== null && feasibility <= tolerance && complementarity <= tolerance;
  const status = zFinal === null ? "failed" : verified ? "solved" : "unverified";
  const warmFailed = warm.some(Boolean) && method !== "warm";
  for (let i = 0; i < L; i++) z[i] = Math.max(z[i], 0);
  const v = Float64Array.from(vFree);
  for (let i = 0; i < L; i++) {
    if (vars[i].kind === "gamma" || z[i] === 0) continue;
    for (let k = 0; k < n; k++) v[k] += weighted[i][k] * z[i];
  }

  // Integrate.
  const endPositions = startPositions.map((p) => [...p] as Vec3);
  const endRotations = startRotations.map((r) => [...r] as Quat);
  const outBodies = bodies.map((b, i) => {
    const o = offsets[i];
    if (o < 0) return { id: b.id, position: b.position, rotation: b.rotation, linvel: [0, 0, 0] as Vec3, angvel: [0, 0, 0] as Vec3 };
    const linvel: Vec3 = [v[o], v[o + 1], v[o + 2]];
    const angvel: Vec3 = [v[o + 3], v[o + 4], v[o + 5]];
    endPositions[i] = addv(b.position, scalev(linvel, dt));
    const angle = norm(angvel) * dt;
    if (angle > 0) {
      const qn = quatMul(quatFromAxisAngle(angvel, angle), b.rotation);
      const m = Math.hypot(qn[0], qn[1], qn[2], qn[3]);
      endRotations[i] = [qn[0] / m, qn[1] / m, qn[2] / m, qn[3] / m];
    }
    return { id: b.id, position: endPositions[i], rotation: endRotations[i], linvel, angvel };
  });
  const driverRate = driverFree ? v[driverIndex] : 0;
  const sEnd = driverFree ? s0 + dt * driverRate : s0;

  // Contact forces.
  const impulse = contacts.map(() => ({ n: 0, t: [0, 0, 0] as Vec3, gamma: 0 }));
  vars.forEach((vv, i) => {
    const imp = impulse[vv.contact];
    if (vv.kind === "n") imp.n = z[i];
    else if (vv.kind === "beta") imp.t = addv(imp.t, scalev(directions[vv.contact][vv.dir], z[i]));
    else imp.gamma = z[i];
  });
  let driverContactForce = 0;
  let maxForce = 0;
  const reports = [];
  const states: LcpState[] = [];
  const activeSets = contacts.map(() => [] as number[]);
  vars.forEach((vv, i) => (z[i] > 0 ? activeSets[vv.contact].push(local(vv)) : null));
  const constraintRows: number[][] = [];
  let active = 0;
  for (let ci = 0; ci < contacts.length; ci++) {
    const c = contacts[ci];
    const imp = impulse[ci];
    const fn = imp.n / dt;
    const ft = scalev(imp.t, 1 / dt);
    const force = addv(scalev(c.normal, fn), ft);
    if (c.surface?.driven && driver) driverContactForce -= dot(driverPointRate(driver, c.point), force);
    if (fn <= 0) continue;
    active++;
    maxForce = Math.max(maxForce, norm(force));
    const sliding = c.friction <= 0 || imp.gamma > 0;
    reports.push({
      bodyA: bodies[c.a].id,
      bodyB: c.b === null ? null : bodies[c.b].id,
      surface: c.surface?.name ?? null,
      role: c.surface?.role ?? ("fragment" as const),
      point: c.point,
      normal: c.normal,
      gap: c.gap,
      normalForceN: fn,
      tangentialForceN: ft,
      sliding,
    });
    states.push({ key: c.key, normal: c.normal, spring: c.friction > 0 ? scalev(ft, -1 / kt) : [0, 0, 0], active: activeSets[ci] });
    const project = (d: Vec3) => Array.from(rowOf(c, d));
    constraintRows.push(project(c.normal));
    if (!sliding) constraintRows.push(project(frames[ci][0]), project(frames[ci][1]));
  }
  const movable = constraintRows.filter((row) => row.some((x) => x !== 0));
  const constraintRank = movable.length ? rank(movable) : 0;

  // Momentum residual of the applied impulses, and the inertial force, per body.
  let force = 0;
  let torque = 0;
  let inertial = 0;
  bodies.forEach((b, i) => {
    const o = offsets[i];
    if (o < 0) return;
    let F = scalev(settings.gravity, b.massKg);
    let Tq: Vec3 = [0, 0, 0];
    for (let ci = 0; ci < contacts.length; ci++) {
      const c = contacts[ci];
      const sign = c.a === i ? 1 : c.b === i ? -1 : 0;
      if (!sign) continue;
      const f = scalev(addv(scalev(c.normal, impulse[ci].n), impulse[ci].t), sign / dt);
      F = addv(F, f);
      Tq = addv(Tq, cross(sub(c.point, startPositions[i]), f));
    }
    const dv: Vec3 = [v[o] - b.linvel[0], v[o + 1] - b.linvel[1], v[o + 2] - b.linvel[2]];
    const dw: Vec3 = [v[o + 3] - b.angvel[0], v[o + 4] - b.angvel[1], v[o + 5] - b.angvel[2]];
    const ma = scalev(dv, b.massKg / dt);
    inertial = Math.max(inertial, norm(ma));
    force = Math.max(force, norm(sub(F, ma)));
    torque = Math.max(torque, norm(sub(Tq, mat3MulVec(worldInertia(b.inertia, b.rotation), scalev(dw, 1 / dt)))) / Math.max(lengths[i], 1e-9));
  });
  let driverResidual = 0;
  if (driverIndex >= 0) driverResidual = Math.abs(driverContactForce - (driver!.inertia * (driverRate - driverInput!.rate)) / dt);

  let coordinateScale = driverInput && driver?.kind === "translation" ? Math.abs(driverInput.proposed) : 0;
  bodies.forEach((b, i) => (coordinateScale = Math.max(coordinateScale, norm(b.position) + lengths[i])));
  const roundoffForce = 16 * Number.EPSILON * coordinateScale * Math.max(kn, kt);
  const after = generate(endPositions, endRotations, sEnd, settings.margin);

  return {
    converged: verified,
    iterations: pivots + flips,
    bodies: outBodies,
    driverCoordinate: sEnd,
    driverRate,
    driverCorrection: driverInput ? sEnd - driverInput.proposed : 0,
    driverContactForce,
    contacts: reports,
    maxPenetrationM: Math.max(0, ...after.map((c) => -c.gap)),
    residual: { force, torque, driver: driverResidual, scale: Math.max(maxForce, 1e-12), roundoff: roundoffForce },
    inertialForceN: inertial,
    activeContacts: active,
    constraintRank,
    indeterminate: movable.length > constraintRank,
    states,
    frame: "start",
    lcp: { size: L, generatedContacts: generated.length, reducedContacts: contacts.length, method, warmFailed, pivots, flips, lemkeStatus, status, feasibility, complementarity, tolerance },
  };
}
