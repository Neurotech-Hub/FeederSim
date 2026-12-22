import { cross, dot, rotateByQuat } from "../math";
import type { Vec3 } from "../types";
import { polyhedronSignedDistance } from "./shapes";
import { solveDense, type PinchBody } from "./solve";
import { driverPointRate, type PinchDriver, type PinchSurface } from "./surfaces";

/**
 * Ownership test for the pinch solver: is there a potential compressive load path from the
 * driver (the drum, or a fixture actuator) to fixed support (the hopper, fixed surfaces and
 * locked bodies) through the fragment network, counting contacts that are about to close?
 *
 * Posed over a short horizon in which the driver advances by `advance`. Linearized about the
 * current poses, the fragments can get out of the way if some displacement keeps every contact
 * gap non-negative while the driver advances. By Farkas' lemma that fails exactly when there are
 * compressive contact forces, each inside its friction cone, that hold every fragment in force and
 * moment equilibrium, resist the driver with unit generalized force, and satisfy
 * Σ λ·gap ≤ advance: the driver cannot advance that far without closing a loaded chain.
 * Contacts already touching have zero gap, so a chain that is closed now is found at any advance.
 *
 * Friction is associative in this dual, so a frictional contact would dilate: sliding on a closed
 * floor contact would "close" an open ceiling far above it. The test is therefore run twice:
 * with friction (circumscribed pyramids) over closed contacts, those within the solver margin,
 * and without friction over every candidate contact, where the gap budget is exact. A frictional
 * chain that is still open is found once it closes to within the margin, as is a chain through an
 * open surface edge or vertex, whose gap is not linear over the horizon.
 *
 * Gravity and inertia are left out: the test is about load transmission, not weight. The
 * decision is geometric and never depends on whether a pinch solve converged. If either
 * feasibility solve stops before its optimum, the cluster counts as loaded.
 */

export interface LoadPathOptions {
  driver: PinchDriver | null;
  /** Driver coordinate. */
  s: number;
  /** Driver advance over the horizon, in driver coordinate units, signed with the drive direction. */
  advance: number;
  /** Contacts with a gap up to this distance are candidates. */
  reach: number;
  /** Contacts within this distance count as closed, as in the solver. */
  margin: number;
  /** Friction between two fragments. Fragment–surface friction comes from the surface. */
  bodyFriction: number;
  /** Residual, per unit driver load, below which a load path exists. */
  tolerance?: number;
  /** Edges of the friction pyramid. */
  pyramidEdges?: number;
}

export interface LoadPathContact {
  a: number;
  b: number | null;
  surface: string | null;
  driven: boolean;
  point: Vec3;
  normal: Vec3;
  gap: number;
  friction: number;
}

export interface LoadPathCluster {
  /** Indices into the bodies array. */
  bodies: number[];
  loadPath: boolean;
  /** Which test found the path, or "undetermined" when a test stopped before its optimum. */
  via: "closed-frictional" | "imminent-frictionless" | "undetermined" | null;
  /** Smallest feasibility residual of the two tests. Zero, to round-off, when a load path exists. */
  residual: number;
  /** Contacts carrying the path, by force per unit driver load. Empty without a path. */
  carrying: { a: number; b: number | null; surface: string | null; gap: number; normal: Vec3; point: Vec3; force: number }[];
  contacts: number;
  /** Candidate contacts open by more than the margin. */
  imminentContacts: number;
  driverContacts: number;
  supportContacts: number;
}

export interface LoadPathResult {
  clusters: LoadPathCluster[];
  /** Per body: true when it belongs to a cluster with a load path. Locked bodies are false. */
  loaded: boolean[];
  contacts: LoadPathContact[];
}

const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const add = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const scale = (a: Vec3, s: number): Vec3 => [a[0] * s, a[1] * s, a[2] * s];
const len = (a: Vec3) => Math.hypot(a[0], a[1], a[2]);

function bodyPoints(b: PinchBody) {
  const out: { center: Vec3; radius: number }[] = [];
  if (b.shape.kind === "spheres") {
    const s = b.shape.spheres;
    for (let k = 0; k < s.length; k += 4) out.push({ center: add(b.position, rotateByQuat(b.rotation, [s[k], s[k + 1], s[k + 2]])), radius: s[k + 3] });
  } else {
    for (const p of b.shape.contactPoints) out.push({ center: add(b.position, rotateByQuat(b.rotation, p)), radius: 0 });
  }
  return out;
}

export function bodySize(b: PinchBody) {
  if (b.shape.kind === "spheres") {
    let r = 0;
    for (let i = 0; i < b.shape.spheres.length; i += 4) r = Math.max(r, Math.hypot(b.shape.spheres[i], b.shape.spheres[i + 1], b.shape.spheres[i + 2]) + b.shape.spheres[i + 3]);
    return r;
  }
  return Math.max(...b.shape.vertices.map(len));
}

/** Lawson–Hanson non-negative least squares: min |A x − y| with x ≥ 0. A is given by columns. */
export function nnls(columns: number[][], y: number[], maxIterations = 3 * columns.length + 30) {
  const m = y.length;
  const n = columns.length;
  const x = new Array<number>(n).fill(0);
  const passive = new Array<boolean>(n).fill(false);
  const residualOf = (v: number[]) => {
    const r = [...y];
    for (let j = 0; j < n; j++) if (v[j] !== 0) for (let i = 0; i < m; i++) r[i] -= columns[j][i] * v[j];
    return r;
  };
  const colDot = (j: number, r: number[]) => {
    let s = 0;
    for (let i = 0; i < m; i++) s += columns[j][i] * r[i];
    return s;
  };
  const solvePassive = () => {
    const idx: number[] = [];
    for (let j = 0; j < n; j++) if (passive[j]) idx.push(j);
    const G = idx.map((a) => idx.map((b) => colDot(a, columns[b])));
    const rhs = idx.map((a) => colDot(a, y));
    const trace = G.reduce((s, row, i) => s + row[i], 0);
    for (let i = 0; i < idx.length; i++) G[i][i] += 1e-14 * Math.max(trace, 1e-300);
    const z = solveDense(G, rhs) ?? new Array<number>(idx.length).fill(0);
    const full = new Array<number>(n).fill(0);
    idx.forEach((j, k) => (full[j] = z[k]));
    return full;
  };
  const yNorm = Math.sqrt(y.reduce((s, v) => s + v * v, 0));
  const colNorm = Math.max(1e-300, ...columns.map((c) => Math.sqrt(c.reduce((s, v) => s + v * v, 0))));
  const threshold = 1e-12 * Math.max(yNorm, 1e-300) * colNorm;
  let iterations = 0;
  for (; iterations < maxIterations; iterations++) {
    const r = residualOf(x);
    let best = -1;
    let bestW = threshold;
    for (let j = 0; j < n; j++) {
      if (passive[j]) continue;
      const w = colDot(j, r);
      if (w > bestW) {
        bestW = w;
        best = j;
      }
    }
    if (best < 0) break;
    passive[best] = true;
    for (let inner = 0; inner < 3 * n; inner++) {
      const z = solvePassive();
      let alpha = Infinity;
      for (let j = 0; j < n; j++) if (passive[j] && z[j] <= 0) alpha = Math.min(alpha, x[j] / (x[j] - z[j]));
      if (alpha === Infinity) {
        for (let j = 0; j < n; j++) x[j] = passive[j] ? z[j] : 0;
        break;
      }
      for (let j = 0; j < n; j++) {
        if (!passive[j]) continue;
        x[j] += alpha * (z[j] - x[j]);
        if (x[j] <= 1e-15 * Math.max(1, Math.abs(z[j]))) {
          x[j] = 0;
          passive[j] = false;
        }
      }
    }
  }
  const r = residualOf(x);
  return { x, residual: Math.sqrt(r.reduce((s, v) => s + v * v, 0)), iterations };
}

/**
 * Contacts within `reach` between free bodies and surfaces, and between bodies (points of one
 * against the faces or spheres of the other). `admit` can reject surface contacts beyond `margin`.
 */
export function generateContacts(
  bodies: PinchBody[],
  surfaces: PinchSurface[],
  s: number,
  reach: number,
  bodyFriction: number,
  admit?: (surface: PinchSurface, center: Vec3, radius: number, normal: Vec3, gap: number) => boolean,
  margin = 0,
): LoadPathContact[] {
  const points = bodies.map(bodyPoints);
  const contacts: LoadPathContact[] = [];
  bodies.forEach((body, i) => {
    if (body.locked) return;
    for (const p of points[i]) {
      for (const surface of surfaces) {
        for (const hit of surface.query(p.center, p.radius, reach, s)) {
          if (admit && hit.gap > margin && !admit(surface, p.center, p.radius, hit.normal, hit.gap)) continue;
          contacts.push({ a: i, b: null, surface: surface.name, driven: surface.driven, point: hit.point, normal: hit.normal, gap: hit.gap, friction: surface.friction });
        }
      }
    }
  });
  for (let i = 0; i < bodies.length; i++) {
    for (let j = 0; j < bodies.length; j++) {
      if (i === j || (bodies[i].locked && bodies[j].locked)) continue;
      const B = bodies[j];
      if (bodies[i].shape.kind === "spheres" && B.shape.kind === "spheres") {
        if (j < i) continue;
        for (const pa of points[i]) {
          for (const pb of points[j]) {
            const d = sub(pa.center, pb.center);
            const dist = len(d);
            const gap = dist - pa.radius - pb.radius;
            if (gap > reach || dist < 1e-15) continue;
            const normal = scale(d, 1 / dist);
            contacts.push({ a: i, b: j, surface: null, driven: false, point: add(pb.center, scale(normal, pb.radius + gap / 2)), normal, gap, friction: bodyFriction });
          }
        }
      } else if (B.shape.kind === "polyhedron") {
        for (const pa of points[i]) {
          const sd = polyhedronSignedDistance(B.shape, B.position, B.rotation, pa.center);
          const gap = sd.distance - pa.radius;
          if (gap > reach) continue;
          contacts.push({ a: i, b: j, surface: null, driven: false, point: sub(pa.center, scale(sd.normal, pa.radius)), normal: sd.normal, gap, friction: bodyFriction });
        }
      }
    }
  }
  // A locked body is support, like a fixed surface: put the free body on the A side.
  return contacts.map((c) => (c.b !== null && bodies[c.a].locked ? { ...c, a: c.b, b: c.a, normal: scale(c.normal, -1) } : c));
}

export function findLoadPaths(bodies: PinchBody[], surfaces: PinchSurface[], options: LoadPathOptions): LoadPathResult {
  const tolerance = options.tolerance ?? 1e-6;
  const edges = options.pyramidEdges ?? 8;
  const reach = Math.max(options.reach, 1e-12);
  /**
   * An open contact's gap is used linearly over a displacement of up to `reach`, which only holds
   * where the surface is planar there. Near an edge the distance curves away, so an edge-rounded
   * normal far from the edge would read as a wall. Probe the gap at tangential offsets of `reach`.
   */
  const planar = (surface: PinchSurface, center: Vec3, radius: number, normal: Vec3, gap: number) => {
    const helper: Vec3 = Math.abs(normal[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
    const t = sub(helper, scale(normal, dot(helper, normal)));
    const t1 = scale(t, 1 / len(t));
    const t2 = cross(normal, t1);
    for (const dir of [t1, t2, scale(t1, -1), scale(t2, -1)]) {
      const hits = surface.query(add(center, scale(dir, reach)), radius, 2 * reach + Math.abs(gap), options.s);
      if (!hits.some((h) => Math.abs(h.gap - gap) <= 1e-3 * reach && dot(h.normal, normal) > 1 - 1e-9)) return false;
    }
    return true;
  };
  const oriented = generateContacts(bodies, surfaces, options.s, reach, options.bodyFriction, planar, options.margin);

  // Clusters: free bodies joined by candidate contacts between free bodies.
  const parent = bodies.map((_, i) => i);
  const find = (i: number): number => (parent[i] === i ? i : (parent[i] = find(parent[i])));
  for (const c of oriented) if (c.b !== null && !bodies[c.b].locked) parent[find(c.a)] = find(c.b);
  const groups = new Map<number, number[]>();
  bodies.forEach((b, i) => {
    if (b.locked) return;
    const root = find(i);
    groups.set(root, [...(groups.get(root) ?? []), i]);
  });

  const direction = Math.sign(options.advance);
  const sizes = bodies.map(bodySize);

  /** Feasibility of a load path through `set`, with or without friction. */
  const test = (members: number[], set: LoadPathContact[], frictional: boolean) => {
    const offset = new Map<number, number>();
    members.forEach((b, k) => offset.set(b, 6 * k));
    // Rows: equilibrium of each member, the unit driver load, and the gap budget.
    const loadRow = 6 * members.length;
    const gapRow = loadRow + 1;
    const rows = gapRow + 1;
    const weight = 1e3;
    const columns: number[][] = [];
    let driven = false;
    const owners: number[] = [];
    for (const [ci, c] of set.entries()) {
      if (c.driven) driven = true;
      const n = c.normal;
      const generators: Vec3[] = [];
      if (!frictional || c.friction <= 0) generators.push(n);
      else {
        const helper: Vec3 = Math.abs(n[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
        const t = sub(helper, scale(n, dot(helper, n)));
        const t1 = scale(t, 1 / len(t));
        const t2 = cross(n, t1);
        const mu = c.friction / Math.cos(Math.PI / edges);
        for (let k = 0; k < edges; k++) {
          const th = (2 * Math.PI * k) / edges;
          generators.push(add(n, add(scale(t1, mu * Math.cos(th)), scale(t2, mu * Math.sin(th)))));
        }
      }
      for (const g of generators) {
        const col = new Array<number>(rows).fill(0);
        const put = (b: number, sign: number) => {
          const o = offset.get(b);
          if (o === undefined) return;
          const tq = cross(sub(c.point, bodies[b].position), g);
          for (let k = 0; k < 3; k++) {
            col[o + k] += sign * g[k];
            col[o + 3 + k] += (sign * tq[k]) / Math.max(sizes[b], 1e-9);
          }
        };
        put(c.a, 1);
        if (c.b !== null) put(c.b, -1);
        if (c.driven && options.driver) col[loadRow] = weight * direction * dot(driverPointRate(options.driver, c.point), g);
        // A penetrating contact is closed. A negative gap would buy budget for every other contact.
        col[gapRow] = (weight * Math.max(c.gap, 0)) / reach;
        columns.push(col);
        owners.push(ci);
      }
    }
    if (!driven || direction === 0) return { loadPath: false, residual: Infinity, optimal: true, carrying: [] };
    // Slack for the gap budget: Σ λ·gap + slack = |advance|.
    const slack = new Array<number>(rows).fill(0);
    slack[gapRow] = weight;
    columns.push(slack);
    const y = new Array<number>(rows).fill(0);
    y[loadRow] = weight;
    y[gapRow] = (weight * Math.abs(options.advance)) / reach;
    const maxIterations = 3 * columns.length + 30;
    const fit = nnls(columns, y, maxIterations);
    const force = new Map<number, number>();
    owners.forEach((ci, j) => fit.x[j] > 0 && force.set(ci, (force.get(ci) ?? 0) + fit.x[j]));
    const carrying = [...force.entries()]
      .sort((p, q) => q[1] - p[1])
      .map(([ci, f]) => ({ a: bodies[set[ci].a].id, b: set[ci].b === null ? null : bodies[set[ci].b!].id, surface: set[ci].surface, gap: set[ci].gap, normal: set[ci].normal, point: set[ci].point, force: f }));
    return { loadPath: fit.residual <= tolerance, residual: fit.residual, optimal: fit.iterations < maxIterations, carrying };
  };

  const loaded = bodies.map(() => false);
  const clusters: LoadPathCluster[] = [];
  for (const members of groups.values()) {
    const inCluster = new Set(members);
    const mine = oriented.filter((c) => inCluster.has(c.a));
    const closed = mine.filter((c) => c.gap <= options.margin);
    const withFriction = test(members, closed, true);
    const imminent = withFriction.loadPath ? null : test(members, mine, false);
    // An undetermined test keeps the cluster with the solver: no release without a proof.
    const undetermined = !withFriction.optimal || (imminent !== null && !imminent.optimal);
    const loadPath = withFriction.loadPath || (imminent?.loadPath ?? false) || undetermined;
    if (loadPath) for (const b of members) loaded[b] = true;
    clusters.push({
      bodies: members,
      loadPath,
      via: withFriction.loadPath ? "closed-frictional" : imminent?.loadPath ? "imminent-frictionless" : undetermined ? "undetermined" : null,
      residual: Math.min(withFriction.residual, imminent?.residual ?? Infinity),
      carrying: loadPath ? (withFriction.loadPath ? withFriction.carrying : (imminent?.carrying ?? [])) : [],
      contacts: mine.length,
      imminentContacts: mine.length - closed.length,
      driverContacts: mine.filter((c) => c.driven).length,
      supportContacts: mine.filter((c) => !c.driven && (c.b === null || bodies[c.b].locked)).length,
    });
  }
  return { clusters, loaded, contacts: oriented };
}

/**
 * The bodies as they would be after the driver advances by `advance` over `time`, for testing
 * whether a load path is about to form. A cluster the driver touches is carried rigidly with the
 * driver's motion at its centre of mass; any other free body moves at its own velocity. Testing
 * this configuration, as well as the current one, captures a cluster before its chain closes.
 */
export function predictedBodies(bodies: PinchBody[], now: LoadPathResult, driver: PinchDriver | null, advance: number, time: number, margin: number): PinchBody[] {
  const touching = new Set(now.contacts.filter((c) => c.driven && c.gap <= margin).map((c) => c.a));
  const carried = new Set<number>();
  for (const c of now.clusters) if (c.bodies.some((b) => touching.has(b))) for (const b of c.bodies) carried.add(b);
  return bodies.map((b, i) => {
    if (b.locked) return b;
    const shift = carried.has(i) && driver ? scale(driverPointRate(driver, b.position), advance) : scale(b.linvel, time);
    return { ...b, position: add(b.position, shift) };
  });
}
