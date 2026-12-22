import type { MeshData, Vec3 } from "./types";

/**
 * Independent geometric clearance check between the drum and the hopper.
 * It uses the triangle meshes directly and does not use Rapier collision queries.
 *
 * At each sampled drum angle it checks:
 * - whether any drum triangle intersects any hopper triangle, including coplanar overlap;
 * - whether a drum vertex lies inside the closed hopper solid, or a hopper vertex inside the drum solid;
 * - the smallest distance between the two surfaces.
 *
 * Between sampled angles, the drum surface can move by at most
 * (largest drum radius from the rotation axis) × (angle step).
 * If the sampled clearance exceeds that movement, the surfaces remain separated
 * throughout the interval between samples. Intervals that cannot be bounded this way
 * are subdivided.
 */

type V = [number, number, number];

export interface ClearanceOptions {
  axis: Vec3;
  pivotM: Vec3;
  /** Additional fixed meshes that belong to the housing, such as axial closure disks. */
  extraHousing?: MeshData[];
  angleStepDeg?: number;
  fullTurnDeg?: number;
  /** Distances above this value are reported as "at least" this value. */
  searchDistanceM?: number;
}

export interface ClearanceAngleResult {
  angleDeg: number;
  minimumDistanceMm: number;
  intersectingTrianglePairs: number;
  drumVerticesInsideHopper: number;
  hopperVerticesInsideDrum: number;
  locationMm: [number, number, number] | null;
}

export interface ClearanceReport {
  clear: boolean;
  minimumDistanceMm: number;
  minimumDistanceAngleDeg: number;
  minimumDistanceLocationMm: [number, number, number] | null;
  anglesChecked: number;
  anglesWithIntersection: number[];
  anglesWithContainment: number[];
  unresolvedIntervals: number;
  maximumSurfaceMotionBetweenSamplesMm: number;
  angleStepDeg: number;
  durationMs: number;
  samples: ClearanceAngleResult[];
}

const sub = (a: V, b: V): V => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const dot = (a: V, b: V) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a: V, b: V): V => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const len = (a: V) => Math.hypot(a[0], a[1], a[2]);

function trianglesOf(mesh: MeshData): V[][] {
  const out: V[][] = [];
  const v = mesh.vertices;
  for (let i = 0; i + 8 < v.length; i += 9) {
    out.push([
      [v[i], v[i + 1], v[i + 2]],
      [v[i + 3], v[i + 4], v[i + 5]],
      [v[i + 6], v[i + 7], v[i + 8]],
    ]);
  }
  return out;
}

function rotateAroundAxis(p: V, axis: V, pivot: V, angle: number): V {
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  const r = sub(p, pivot);
  const kxr = cross(axis, r);
  const kd = dot(axis, r) * (1 - c);
  return [
    pivot[0] + r[0] * c + kxr[0] * s + axis[0] * kd,
    pivot[1] + r[1] * c + kxr[1] * s + axis[1] * kd,
    pivot[2] + r[2] * c + kxr[2] * s + axis[2] * kd,
  ];
}

function pointTriangleDistance(p: V, a: V, b: V, c: V): number {
  const ab = sub(b, a), ac = sub(c, a), ap = sub(p, a);
  const d1 = dot(ab, ap), d2 = dot(ac, ap);
  if (d1 <= 0 && d2 <= 0) return len(ap);
  const bp = sub(p, b);
  const d3 = dot(ab, bp), d4 = dot(ac, bp);
  if (d3 >= 0 && d4 <= d3) return len(bp);
  const vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) {
    const t = d1 / (d1 - d3);
    return len(sub(p, [a[0] + ab[0] * t, a[1] + ab[1] * t, a[2] + ab[2] * t]));
  }
  const cp = sub(p, c);
  const d5 = dot(ab, cp), d6 = dot(ac, cp);
  if (d6 >= 0 && d5 <= d6) return len(cp);
  const vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) {
    const t = d2 / (d2 - d6);
    return len(sub(p, [a[0] + ac[0] * t, a[1] + ac[1] * t, a[2] + ac[2] * t]));
  }
  const va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
    const t = (d4 - d3) / (d4 - d3 + (d5 - d6));
    return len(sub(p, [b[0] + (c[0] - b[0]) * t, b[1] + (c[1] - b[1]) * t, b[2] + (c[2] - b[2]) * t]));
  }
  const denom = 1 / (va + vb + vc);
  const v = vb * denom;
  const w = vc * denom;
  return len(sub(p, [a[0] + ab[0] * v + ac[0] * w, a[1] + ab[1] * v + ac[1] * w, a[2] + ab[2] * v + ac[2] * w]));
}

function segmentSegmentDistance(p1: V, q1: V, p2: V, q2: V): number {
  const d1 = sub(q1, p1), d2 = sub(q2, p2), r = sub(p1, p2);
  const a = dot(d1, d1), e = dot(d2, d2), f = dot(d2, r);
  let s = 0, t = 0;
  const eps = 1e-30;
  if (a <= eps && e <= eps) return len(r);
  if (a <= eps) {
    t = Math.min(1, Math.max(0, f / e));
  } else {
    const c = dot(d1, r);
    if (e <= eps) {
      s = Math.min(1, Math.max(0, -c / a));
    } else {
      const b = dot(d1, d2);
      const denom = a * e - b * b;
      s = denom > eps ? Math.min(1, Math.max(0, (b * f - c * e) / denom)) : 0;
      t = (b * s + f) / e;
      if (t < 0) {
        t = 0;
        s = Math.min(1, Math.max(0, -c / a));
      } else if (t > 1) {
        t = 1;
        s = Math.min(1, Math.max(0, (b - c) / a));
      }
    }
  }
  return len([
    p1[0] + d1[0] * s - (p2[0] + d2[0] * t),
    p1[1] + d1[1] * s - (p2[1] + d2[1] * t),
    p1[2] + d1[2] * s - (p2[2] + d2[2] * t),
  ]);
}

/** Intersection of segment p-q with triangle, including endpoints. */
function segmentHitsTriangle(p: V, q: V, tri: V[], tolerance: number): boolean {
  const [a, b, c] = tri;
  const d = sub(q, p);
  const e1 = sub(b, a), e2 = sub(c, a);
  const h = cross(d, e2);
  const det = dot(e1, h);
  if (Math.abs(det) < 1e-24) return false;
  const inv = 1 / det;
  const s = sub(p, a);
  const u = inv * dot(s, h);
  if (u < -tolerance || u > 1 + tolerance) return false;
  const qq = cross(s, e1);
  const v = inv * dot(d, qq);
  if (v < -tolerance || u + v > 1 + tolerance) return false;
  const t = inv * dot(e2, qq);
  return t >= -tolerance && t <= 1 + tolerance;
}

function orient2(a: [number, number], b: [number, number], c: [number, number]) {
  return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
}

function segmentsCross2(a: [number, number], b: [number, number], c: [number, number], d: [number, number]) {
  const o1 = orient2(a, b, c), o2 = orient2(a, b, d), o3 = orient2(c, d, a), o4 = orient2(c, d, b);
  if (((o1 > 0 && o2 < 0) || (o1 < 0 && o2 > 0)) && ((o3 > 0 && o4 < 0) || (o3 < 0 && o4 > 0))) return true;
  const on = (p: [number, number], q: [number, number], r: [number, number], o: number) =>
    Math.abs(o) <= 1e-18 &&
    r[0] >= Math.min(p[0], q[0]) - 1e-15 && r[0] <= Math.max(p[0], q[0]) + 1e-15 &&
    r[1] >= Math.min(p[1], q[1]) - 1e-15 && r[1] <= Math.max(p[1], q[1]) + 1e-15;
  return on(a, b, c, o1) || on(a, b, d, o2) || on(c, d, a, o3) || on(c, d, b, o4);
}

function pointInTriangle2(p: [number, number], t: [number, number][]) {
  const o1 = orient2(t[0], t[1], p), o2 = orient2(t[1], t[2], p), o3 = orient2(t[2], t[0], p);
  const neg = o1 < 0 || o2 < 0 || o3 < 0;
  const pos = o1 > 0 || o2 > 0 || o3 > 0;
  return !(neg && pos);
}

function coplanarOverlap(t1: V[], t2: V[], normal: V): boolean {
  const ax = Math.abs(normal[0]), ay = Math.abs(normal[1]), az = Math.abs(normal[2]);
  const project = (p: V): [number, number] => (ax >= ay && ax >= az ? [p[1], p[2]] : ay >= az ? [p[0], p[2]] : [p[0], p[1]]);
  const a = t1.map(project), b = t2.map(project);
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      if (segmentsCross2(a[i], a[(i + 1) % 3], b[j], b[(j + 1) % 3])) return true;
    }
  }
  return pointInTriangle2(a[0], b) || pointInTriangle2(b[0], a);
}

function trianglesIntersect(t1: V[], t2: V[]): boolean {
  const n1 = cross(sub(t1[1], t1[0]), sub(t1[2], t1[0]));
  const n2 = cross(sub(t2[1], t2[0]), sub(t2[2], t2[0]));
  const l1 = len(n1), l2 = len(n2);
  if (l1 === 0 || l2 === 0) return false;
  const planeDistance = Math.max(...t2.map((p) => Math.abs(dot(n1, sub(p, t1[0]))) / l1));
  const parallel = len(cross(n1, n2)) <= 1e-9 * l1 * l2;
  if (parallel && planeDistance <= 1e-9) return coplanarOverlap(t1, t2, n1);
  const edges = (t: V[]): [V, V][] => [[t[0], t[1]], [t[1], t[2]], [t[2], t[0]]];
  for (const [p, q] of edges(t1)) if (segmentHitsTriangle(p, q, t2, 1e-9)) return true;
  for (const [p, q] of edges(t2)) if (segmentHitsTriangle(p, q, t1, 1e-9)) return true;
  return false;
}

function triangleDistance(t1: V[], t2: V[]): number {
  let best = Infinity;
  for (const p of t1) best = Math.min(best, pointTriangleDistance(p, t2[0], t2[1], t2[2]));
  for (const p of t2) best = Math.min(best, pointTriangleDistance(p, t1[0], t1[1], t1[2]));
  const e1: [V, V][] = [[t1[0], t1[1]], [t1[1], t1[2]], [t1[2], t1[0]]];
  const e2: [V, V][] = [[t2[0], t2[1]], [t2[1], t2[2]], [t2[2], t2[0]]];
  for (const [a, b] of e1) for (const [c, d] of e2) best = Math.min(best, segmentSegmentDistance(a, b, c, d));
  return best;
}

interface BvhNode {
  lo: V;
  hi: V;
  left: BvhNode | null;
  right: BvhNode | null;
  items: number[];
}

/** Bounding-volume hierarchy over triangles, used for proximity and ray queries. */
class Bvh {
  readonly root: BvhNode;
  private triLo: V[] = [];
  private triHi: V[] = [];
  constructor(readonly tris: V[][]) {
    tris.forEach((t) => {
      const [lo, hi] = bounds(t);
      this.triLo.push(lo);
      this.triHi.push(hi);
    });
    this.root = this.build(tris.map((_, i) => i));
  }

  private build(items: number[]): BvhNode {
    const lo: V = [Infinity, Infinity, Infinity];
    const hi: V = [-Infinity, -Infinity, -Infinity];
    for (const i of items) for (let k = 0; k < 3; k++) {
      lo[k] = Math.min(lo[k], this.triLo[i][k]);
      hi[k] = Math.max(hi[k], this.triHi[i][k]);
    }
    if (items.length <= 8) return { lo, hi, left: null, right: null, items };
    const size = [hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]];
    const axis = size[0] >= size[1] && size[0] >= size[2] ? 0 : size[1] >= size[2] ? 1 : 2;
    const sorted = items.slice().sort((a, b) => this.triLo[a][axis] + this.triHi[a][axis] - (this.triLo[b][axis] + this.triHi[b][axis]));
    const mid = sorted.length >> 1;
    return { lo, hi, left: this.build(sorted.slice(0, mid)), right: this.build(sorted.slice(mid)), items: [] };
  }

  /** Triangles whose boxes come within margin of the query box. */
  candidates(lo: V, hi: V, margin: number, out: number[] = []): number[] {
    const stack = [this.root];
    while (stack.length) {
      const node = stack.pop()!;
      if (
        node.lo[0] - margin > hi[0] || node.hi[0] + margin < lo[0] ||
        node.lo[1] - margin > hi[1] || node.hi[1] + margin < lo[1] ||
        node.lo[2] - margin > hi[2] || node.hi[2] + margin < lo[2]
      ) continue;
      if (!node.left || !node.right) {
        for (const i of node.items) out.push(i);
      } else {
        stack.push(node.left, node.right);
      }
    }
    return out;
  }

  /** Triangles whose boxes are crossed by the ray from origin along direction, for t >= 0. */
  rayCandidates(origin: V, direction: V, out: number[] = []): number[] {
    const inv: V = [1 / direction[0], 1 / direction[1], 1 / direction[2]];
    const stack = [this.root];
    while (stack.length) {
      const node = stack.pop()!;
      let tmin = 0;
      let tmax = Infinity;
      for (let k = 0; k < 3; k++) {
        let t1 = (node.lo[k] - origin[k]) * inv[k];
        let t2 = (node.hi[k] - origin[k]) * inv[k];
        if (t1 > t2) [t1, t2] = [t2, t1];
        tmin = Math.max(tmin, t1);
        tmax = Math.min(tmax, t2);
      }
      if (tmin > tmax) continue;
      if (!node.left || !node.right) {
        for (const i of node.items) out.push(i);
      } else {
        stack.push(node.left, node.right);
      }
    }
    return out;
  }
}

function bounds(t: V[]): [V, V] {
  return [
    [Math.min(t[0][0], t[1][0], t[2][0]), Math.min(t[0][1], t[1][1], t[2][1]), Math.min(t[0][2], t[1][2], t[2][2])],
    [Math.max(t[0][0], t[1][0], t[2][0]), Math.max(t[0][1], t[1][1], t[2][1]), Math.max(t[0][2], t[1][2], t[2][2])],
  ];
}

function pointBounds(tris: V[][]): [V, V] {
  const lo: V = [Infinity, Infinity, Infinity];
  const hi: V = [-Infinity, -Infinity, -Infinity];
  for (const t of tris) for (const p of t) for (let k = 0; k < 3; k++) {
    lo[k] = Math.min(lo[k], p[k]);
    hi[k] = Math.max(hi[k], p[k]);
  }
  return [lo, hi];
}

function inside(p: V, bvh: Bvh): boolean {
  const d: V = [0.3713907, 0.5291123, 0.7630199];
  let hits = 0;
  for (const i of bvh.rayCandidates(p, d)) {
    const tri = bvh.tris[i];
    const [a, b, c] = tri;
    const e1 = sub(b, a), e2 = sub(c, a);
    const h = cross(d, e2);
    const det = dot(e1, h);
    if (Math.abs(det) < 1e-24) continue;
    const inv = 1 / det;
    const s = sub(p, a);
    const u = inv * dot(s, h);
    if (u < 0 || u > 1) continue;
    const q = cross(s, e1);
    const v = inv * dot(d, q);
    if (v < 0 || u + v > 1) continue;
    if (inv * dot(e2, q) > 1e-12) hits++;
  }
  return hits % 2 === 1;
}

export function checkRotationalClearance(drum: MeshData, hopper: MeshData, options: ClearanceOptions): ClearanceReport {
  const started = performance.now();
  const axisLength = len(options.axis);
  const axis: V = [options.axis[0] / axisLength, options.axis[1] / axisLength, options.axis[2] / axisLength];
  const pivot: V = [options.pivotM[0], options.pivotM[1], options.pivotM[2]];
  const angleStepDeg = options.angleStepDeg ?? 5;
  const fullTurn = options.fullTurnDeg ?? 360;
  const search = options.searchDistanceM ?? 0.001;

  const drumBase = trianglesOf(drum);
  const hopperTris = trianglesOf(hopper);
  const housing = [...hopperTris, ...(options.extraHousing ?? []).flatMap(trianglesOf)];
  const housingGrid = new Bvh(housing);
  // Containment uses the closed hopper mesh. Axial closure disks are open surfaces,
  // so ray parity against them does not describe a solid; they remain part of the
  // intersection and distance checks.
  const hopperBvh = new Bvh(hopperTris);

  let maxRadius = 0;
  for (const t of drumBase) {
    for (const p of t) {
      const r = sub(p, pivot);
      const along = dot(r, axis);
      maxRadius = Math.max(maxRadius, Math.sqrt(Math.max(0, dot(r, r) - along * along)));
    }
  }

  const evaluate = (angleDeg: number): ClearanceAngleResult => {
    const angle = (angleDeg * Math.PI) / 180;
    const drumTris = drumBase.map((t) => t.map((p) => rotateAroundAxis(p, axis, pivot, angle)));
    let minimum = search;
    let location: V | null = null;
    let intersections = 0;
    for (const t of drumTris) {
      const [lo, hi] = bounds(t);
      for (const j of housingGrid.candidates(lo, hi, Math.min(minimum, search))) {
        const other = housing[j];
        if (trianglesIntersect(t, other)) {
          intersections++;
          minimum = 0;
          location = t[0];
          continue;
        }
        const [olo, ohi] = bounds(other);
        let gap = 0;
        for (let k = 0; k < 3; k++) gap = Math.max(gap, lo[k] - ohi[k], olo[k] - hi[k]);
        if (gap >= minimum) continue;
        const d = triangleDistance(t, other);
        if (d < minimum) {
          minimum = d;
          location = [(t[0][0] + t[1][0] + t[2][0]) / 3, (t[0][1] + t[1][1] + t[2][1]) / 3, (t[0][2] + t[1][2] + t[2][2]) / 3];
        }
      }
    }

    let drumInside = 0;
    let hopperInside = 0;
    if (intersections === 0) {
      const drumVertices = new Map<string, V>();
      for (const t of drumTris) for (const p of t) drumVertices.set(`${p[0].toFixed(9)},${p[1].toFixed(9)},${p[2].toFixed(9)}`, p);
      // Containment only matters for vertices near the other part; test vertices inside its bounding box.
      const hb = pointBounds(hopperTris);
      for (const p of drumVertices.values()) {
        if (p[0] < hb[0][0] || p[1] < hb[0][1] || p[2] < hb[0][2] || p[0] > hb[1][0] || p[1] > hb[1][1] || p[2] > hb[1][2]) continue;
        if (inside(p, hopperBvh)) drumInside++;
      }
      const db = pointBounds(drumTris);
      const hopperVertices = new Map<string, V>();
      for (const t of housing) for (const p of t) {
        if (p[0] < db[0][0] || p[1] < db[0][1] || p[2] < db[0][2] || p[0] > db[1][0] || p[1] > db[1][1] || p[2] > db[1][2]) continue;
        hopperVertices.set(`${p[0].toFixed(9)},${p[1].toFixed(9)},${p[2].toFixed(9)}`, p);
      }
      const drumBvh = new Bvh(drumTris);
      for (const p of hopperVertices.values()) if (inside(p, drumBvh)) hopperInside++;
    }

    return {
      angleDeg: +angleDeg.toFixed(4),
      minimumDistanceMm: +(minimum * 1000).toFixed(4),
      intersectingTrianglePairs: intersections,
      drumVerticesInsideHopper: drumInside,
      hopperVerticesInsideDrum: hopperInside,
      locationMm: location ? [+(location[0] * 1000).toFixed(3), +(location[1] * 1000).toFixed(3), +(location[2] * 1000).toFixed(3)] : null,
    };
  };

  const cache = new Map<number, ClearanceAngleResult>();
  const at = (angle: number) => {
    const key = +angle.toFixed(6);
    let result = cache.get(key);
    if (!result) {
      result = evaluate(key);
      cache.set(key, result);
    }
    return result;
  };

  let unresolved = 0;
  const motion = (stepDeg: number) => maxRadius * (stepDeg * Math.PI) / 180;
  const cover = (a: number, b: number, depth: number) => {
    const ra = at(a), rb = at(b);
    const lower = Math.min(ra.minimumDistanceMm, rb.minimumDistanceMm) / 1000;
    const intersects = ra.intersectingTrianglePairs + rb.intersectingTrianglePairs > 0;
    if (intersects) return;
    if (lower > motion(b - a)) return;
    if (depth >= 6 || b - a < 0.05) {
      if (lower > 0) unresolved++;
      return;
    }
    const mid = (a + b) / 2;
    cover(a, mid, depth + 1);
    cover(mid, b, depth + 1);
  };

  for (let a = 0; a < fullTurn - 1e-9; a += angleStepDeg) cover(a, Math.min(fullTurn, a + angleStepDeg), 0);
  at(fullTurn);

  const samples = [...cache.values()].sort((x, y) => x.angleDeg - y.angleDeg);
  let minSample = samples[0];
  for (const s of samples) if (s.minimumDistanceMm < minSample.minimumDistanceMm) minSample = s;
  const anglesWithIntersection = samples.filter((s) => s.intersectingTrianglePairs > 0).map((s) => s.angleDeg);
  const anglesWithContainment = samples.filter((s) => s.drumVerticesInsideHopper + s.hopperVerticesInsideDrum > 0).map((s) => s.angleDeg);

  return {
    clear: anglesWithIntersection.length === 0 && anglesWithContainment.length === 0 && minSample.minimumDistanceMm > 0 && unresolved === 0,
    minimumDistanceMm: minSample.minimumDistanceMm,
    minimumDistanceAngleDeg: minSample.angleDeg,
    minimumDistanceLocationMm: minSample.locationMm,
    anglesChecked: samples.length,
    anglesWithIntersection,
    anglesWithContainment,
    unresolvedIntervals: unresolved,
    maximumSurfaceMotionBetweenSamplesMm: +(motion(angleStepDeg) * 1000).toFixed(4),
    angleStepDeg,
    durationMs: Math.round(performance.now() - started),
    samples,
  };
}
