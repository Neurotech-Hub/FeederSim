import type { MeshData } from "./types";

/**
 * Uniform grid over mesh triangles for point-in-solid tests and distance queries.
 * Coordinates are metres.
 */
export class TriangleIndex {
  private cell: number;
  private min: [number, number, number];
  private dims: [number, number, number];
  private cells: Map<number, number[]>;
  private visitStamp: Uint32Array;
  private visitId = 0;
  private triangleBounds: Float32Array;
  readonly vertices: Float32Array;
  readonly triangleCount: number;
  boundsMin: [number, number, number] = [0, 0, 0];
  boundsMax: [number, number, number] = [0, 0, 0];

  constructor(meshes: MeshData[], cell = 0.002) {
    let count = 0;
    for (const m of meshes) count += m.triangleCount;
    this.vertices = new Float32Array(count * 9);
    let offset = 0;
    for (const m of meshes) {
      this.vertices.set(m.vertices, offset);
      offset += m.vertices.length;
    }
    this.triangleCount = count;
    this.visitStamp = new Uint32Array(count);
    this.triangleBounds = new Float32Array(count * 6);
    for (let t = 0; t < count; t++) {
      const o = t * 9;
      for (let k = 0; k < 3; k++) {
        this.triangleBounds[t * 6 + k] = Math.min(this.vertices[o + k], this.vertices[o + 3 + k], this.vertices[o + 6 + k]);
        this.triangleBounds[t * 6 + 3 + k] = Math.max(this.vertices[o + k], this.vertices[o + 3 + k], this.vertices[o + 6 + k]);
      }
    }
    this.cell = cell;
    this.min = [Infinity, Infinity, Infinity];
    const max: [number, number, number] = [-Infinity, -Infinity, -Infinity];
    for (let i = 0; i < this.vertices.length; i += 3) {
      for (let k = 0; k < 3; k++) {
        this.min[k] = Math.min(this.min[k], this.vertices[i + k]);
        max[k] = Math.max(max[k], this.vertices[i + k]);
      }
    }
    if (count === 0) {
      this.min = [0, 0, 0];
      max[0] = max[1] = max[2] = 0;
    }
    this.boundsMin = [...this.min];
    this.boundsMax = [...max];
    this.dims = [0, 1, 2].map((k) => Math.max(1, Math.ceil((max[k] - this.min[k]) / cell) + 1)) as [number, number, number];
    this.cells = new Map();
    for (let t = 0; t < count; t++) {
      const o = t * 9;
      const lo = [0, 1, 2].map((k) => Math.min(this.vertices[o + k], this.vertices[o + 3 + k], this.vertices[o + 6 + k]));
      const hi = [0, 1, 2].map((k) => Math.max(this.vertices[o + k], this.vertices[o + 3 + k], this.vertices[o + 6 + k]));
      const i0 = this.cellIndex(lo[0], 0), i1 = this.cellIndex(hi[0], 0);
      const j0 = this.cellIndex(lo[1], 1), j1 = this.cellIndex(hi[1], 1);
      const k0 = this.cellIndex(lo[2], 2), k1 = this.cellIndex(hi[2], 2);
      for (let i = i0; i <= i1; i++)
        for (let j = j0; j <= j1; j++)
          for (let k = k0; k <= k1; k++) {
            const key = this.key(i, j, k);
            let list = this.cells.get(key);
            if (!list) {
              list = [];
              this.cells.set(key, list);
            }
            list.push(t);
          }
    }
  }

  private cellIndex(value: number, axis: number): number {
    return Math.max(0, Math.min(this.dims[axis] - 1, Math.floor((value - this.min[axis]) / this.cell)));
  }

  private key(i: number, j: number, k: number): number {
    return (i * this.dims[1] + j) * this.dims[2] + k;
  }

  /** Ray-parity test along a fixed skewed direction. Works for closed meshes. */
  inside(x: number, y: number, z: number): boolean {
    const dx = 0.3713907, dy = 0.5291123, dz = 0.7630199;
    let hits = 0;
    const v = this.vertices;
    // Visit cells along the ray using all triangles whose cells intersect the ray's bounding slab is complex.
    // The meshes are small enough that a candidate set from cells near the ray is gathered by stepping.
    const seen = new Set<number>();
    const length = 0.2;
    const steps = Math.ceil(length / (this.cell * 0.5));
    for (let s = 0; s <= steps; s++) {
      const t = (s / steps) * length;
      const px = x + dx * t, py = y + dy * t, pz = z + dz * t;
      const ci = Math.floor((px - this.min[0]) / this.cell);
      const cj = Math.floor((py - this.min[1]) / this.cell);
      const ck = Math.floor((pz - this.min[2]) / this.cell);
      for (let di = -1; di <= 1; di++)
        for (let dj = -1; dj <= 1; dj++)
          for (let dk = -1; dk <= 1; dk++) {
            const i = ci + di, j = cj + dj, k = ck + dk;
            if (i < 0 || j < 0 || k < 0 || i >= this.dims[0] || j >= this.dims[1] || k >= this.dims[2]) continue;
            const list = this.cells.get(this.key(i, j, k));
            if (!list) continue;
            for (const tri of list) seen.add(tri);
          }
    }
    for (const tri of seen) {
      if (rayHitsTriangle(x, y, z, dx, dy, dz, v, tri * 9)) hits++;
    }
    return hits % 2 === 1;
  }

  /**
   * Same ray-parity test as inside(), with the ray followed cell by cell.
   * Every triangle the ray can cross is stored in a cell the ray passes through,
   * so the candidate set contains the triangles tested by inside().
   */
  insideAlongRay(x: number, y: number, z: number): boolean {
    const dx = 0.3713907, dy = 0.5291123, dz = 0.7630199;
    const length = 0.2;
    let hits = 0;
    const visit = ++this.visitId;
    const seen = this.visitStamp;
    const v = this.vertices;
    let i = Math.floor((x - this.min[0]) / this.cell);
    let j = Math.floor((y - this.min[1]) / this.cell);
    let k = Math.floor((z - this.min[2]) / this.cell);
    const stepI = dx > 0 ? 1 : -1;
    const stepJ = dy > 0 ? 1 : -1;
    const stepK = dz > 0 ? 1 : -1;
    const nextBoundary = (index: number, origin: number, direction: number, axis: number, step: number) => {
      const boundary = this.min[axis] + (index + (step > 0 ? 1 : 0)) * this.cell;
      return (boundary - origin) / direction;
    };
    let tMaxI = nextBoundary(i, x, dx, 0, stepI);
    let tMaxJ = nextBoundary(j, y, dy, 1, stepJ);
    let tMaxK = nextBoundary(k, z, dz, 2, stepK);
    const deltaI = this.cell / Math.abs(dx);
    const deltaJ = this.cell / Math.abs(dy);
    const deltaK = this.cell / Math.abs(dz);
    let travelled = 0;
    const testCell = (ci: number, cj: number, ck: number) => {
      if (ci < 0 || cj < 0 || ck < 0 || ci >= this.dims[0] || cj >= this.dims[1] || ck >= this.dims[2]) return;
      const list = this.cells.get(this.key(ci, cj, ck));
      if (!list) return;
      for (const tri of list) {
        if (seen[tri] === visit) continue;
        seen[tri] = visit;
        if (rayHitsTriangle(x, y, z, dx, dy, dz, v, tri * 9)) hits++;
      }
    };
    testCell(i, j, k);
    let guard = 0;
    while (travelled <= length && guard++ < 100000) {
      const next = Math.min(tMaxI, tMaxJ, tMaxK);
      const tie = 1e-12;
      if (Math.abs(tMaxI - next) <= tie) { i += stepI; tMaxI += deltaI; }
      if (Math.abs(tMaxJ - next) <= tie) { j += stepJ; tMaxJ += deltaJ; }
      if (Math.abs(tMaxK - next) <= tie) { k += stepK; tMaxK += deltaK; }
      travelled = next;
      if (travelled > length) break;
      // Stop once the ray has left the mesh bounds and cannot re-enter.
      if (
        (i < -1 && stepI < 0) || (j < -1 && stepJ < 0) || (k < -1 && stepK < 0) ||
        (i > this.dims[0] && stepI > 0) || (j > this.dims[1] && stepJ > 0) || (k > this.dims[2] && stepK > 0)
      ) break;
      testCell(i, j, k);
    }
    return hits % 2 === 1;
  }

  /** Distance from a point to the nearest triangle surface, searching outward by rings. */
  distance(x: number, y: number, z: number, maxDistance = 0.01): number {
    let best = maxDistance;
    const ci = Math.floor((x - this.min[0]) / this.cell);
    const cj = Math.floor((y - this.min[1]) / this.cell);
    const ck = Math.floor((z - this.min[2]) / this.cell);
    const maxRing = Math.ceil(maxDistance / this.cell) + 1;
    const seen = new Set<number>();
    for (let ring = 0; ring <= maxRing; ring++) {
      if (ring > 0 && (ring - 1) * this.cell > best) break;
      for (let i = ci - ring; i <= ci + ring; i++)
        for (let j = cj - ring; j <= cj + ring; j++)
          for (let k = ck - ring; k <= ck + ring; k++) {
            if (Math.max(Math.abs(i - ci), Math.abs(j - cj), Math.abs(k - ck)) !== ring) continue;
            if (i < 0 || j < 0 || k < 0 || i >= this.dims[0] || j >= this.dims[1] || k >= this.dims[2]) continue;
            const list = this.cells.get(this.key(i, j, k));
            if (!list) continue;
            for (const tri of list) {
              if (seen.has(tri)) continue;
              seen.add(tri);
              const d = pointTriangleDistance(x, y, z, this.vertices, tri * 9);
              if (d < best) best = d;
            }
          }
    }
    return best;
  }

  /**
   * Nearest point on the triangle surface, with the triangle index.
   * Returns null when no triangle lies within maxDistance.
   */
  closestPoint(
    x: number,
    y: number,
    z: number,
    maxDistance = 0.01,
  ): { distance: number; point: [number, number, number]; triangle: number } | null {
    let best = maxDistance;
    let bestPoint: [number, number, number] | null = null;
    let bestTriangle = -1;
    const ci = Math.floor((x - this.min[0]) / this.cell);
    const cj = Math.floor((y - this.min[1]) / this.cell);
    const ck = Math.floor((z - this.min[2]) / this.cell);
    const maxRing = Math.ceil(maxDistance / this.cell) + 1;
    const visit = ++this.visitId;
    const seen = this.visitStamp;
    for (let ring = 0; ring <= maxRing; ring++) {
      if (ring > 0 && (ring - 1) * this.cell > best) break;
      for (let i = ci - ring; i <= ci + ring; i++)
        for (let j = cj - ring; j <= cj + ring; j++)
          for (let k = ck - ring; k <= ck + ring; k++) {
            if (Math.max(Math.abs(i - ci), Math.abs(j - cj), Math.abs(k - ck)) !== ring) continue;
            if (i < 0 || j < 0 || k < 0 || i >= this.dims[0] || j >= this.dims[1] || k >= this.dims[2]) continue;
            const list = this.cells.get(this.key(i, j, k));
            if (!list) continue;
            for (const tri of list) {
              if (seen[tri] === visit) continue;
              seen[tri] = visit;
              const b = tri * 6;
              const bx = Math.max(this.triangleBounds[b] - x, 0, x - this.triangleBounds[b + 3]);
              const by = Math.max(this.triangleBounds[b + 1] - y, 0, y - this.triangleBounds[b + 4]);
              const bz = Math.max(this.triangleBounds[b + 2] - z, 0, z - this.triangleBounds[b + 5]);
              if (bx * bx + by * by + bz * bz >= best * best) continue;
              const point = closestPointOnTriangle(x, y, z, this.vertices, tri * 9);
              const d = Math.hypot(point[0] - x, point[1] - y, point[2] - z);
              if (d < best) {
                best = d;
                bestPoint = point;
                bestTriangle = tri;
              }
            }
          }
    }
    if (!bestPoint) return null;
    return { distance: best, point: bestPoint, triangle: bestTriangle };
  }

  /** Normal of a triangle from its vertex winding. */
  triangleNormal(triangle: number): [number, number, number] {
    const o = triangle * 9;
    const v = this.vertices;
    const ux = v[o + 3] - v[o], uy = v[o + 4] - v[o + 1], uz = v[o + 5] - v[o + 2];
    const wx = v[o + 6] - v[o], wy = v[o + 7] - v[o + 1], wz = v[o + 8] - v[o + 2];
    const nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx;
    const n = Math.hypot(nx, ny, nz) || 1;
    return [nx / n, ny / n, nz / n];
  }

  /**
   * Triangles whose cells overlap the box around a point. Used to collect
   * nearby contact surfaces rather than only the single nearest triangle.
   */
  trianglesNear(x: number, y: number, z: number, radius: number): number[] {
    const i0 = Math.floor((x - radius - this.min[0]) / this.cell);
    const i1 = Math.floor((x + radius - this.min[0]) / this.cell);
    const j0 = Math.floor((y - radius - this.min[1]) / this.cell);
    const j1 = Math.floor((y + radius - this.min[1]) / this.cell);
    const k0 = Math.floor((z - radius - this.min[2]) / this.cell);
    const k1 = Math.floor((z + radius - this.min[2]) / this.cell);
    const found = new Set<number>();
    for (let i = Math.max(0, i0); i <= Math.min(this.dims[0] - 1, i1); i++)
      for (let j = Math.max(0, j0); j <= Math.min(this.dims[1] - 1, j1); j++)
        for (let k = Math.max(0, k0); k <= Math.min(this.dims[2] - 1, k1); k++) {
          const list = this.cells.get(this.key(i, j, k));
          if (!list) continue;
          for (const tri of list) found.add(tri);
        }
    return [...found];
  }
}

function rayHitsTriangle(ox: number, oy: number, oz: number, dx: number, dy: number, dz: number, v: Float32Array, o: number): boolean {
  const ax = v[o], ay = v[o + 1], az = v[o + 2];
  const e1x = v[o + 3] - ax, e1y = v[o + 4] - ay, e1z = v[o + 5] - az;
  const e2x = v[o + 6] - ax, e2y = v[o + 7] - ay, e2z = v[o + 8] - az;
  const px = dy * e2z - dz * e2y, py = dz * e2x - dx * e2z, pz = dx * e2y - dy * e2x;
  const det = e1x * px + e1y * py + e1z * pz;
  if (Math.abs(det) < 1e-18) return false;
  const inv = 1 / det;
  const tx = ox - ax, ty = oy - ay, tz = oz - az;
  const u = (tx * px + ty * py + tz * pz) * inv;
  if (u < 0 || u > 1) return false;
  const qx = ty * e1z - tz * e1y, qy = tz * e1x - tx * e1z, qz = tx * e1y - ty * e1x;
  const vv = (dx * qx + dy * qy + dz * qz) * inv;
  if (vv < 0 || u + vv > 1) return false;
  const t = (e2x * qx + e2y * qy + e2z * qz) * inv;
  return t > 1e-12;
}

export function closestPointOnTriangle(px: number, py: number, pz: number, v: Float32Array, o: number): [number, number, number] {
  const ax = v[o], ay = v[o + 1], az = v[o + 2];
  const bx = v[o + 3], by = v[o + 4], bz = v[o + 5];
  const cx = v[o + 6], cy = v[o + 7], cz = v[o + 8];
  const abx = bx - ax, aby = by - ay, abz = bz - az;
  const acx = cx - ax, acy = cy - ay, acz = cz - az;
  const apx = px - ax, apy = py - ay, apz = pz - az;
  const d1 = abx * apx + aby * apy + abz * apz;
  const d2 = acx * apx + acy * apy + acz * apz;
  if (d1 <= 0 && d2 <= 0) return [ax, ay, az];
  const bpx = px - bx, bpy = py - by, bpz = pz - bz;
  const d3 = abx * bpx + aby * bpy + abz * bpz;
  const d4 = acx * bpx + acy * bpy + acz * bpz;
  if (d3 >= 0 && d4 <= d3) return [bx, by, bz];
  const vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) {
    const t = d1 / (d1 - d3);
    return [ax + abx * t, ay + aby * t, az + abz * t];
  }
  const cpx = px - cx, cpy = py - cy, cpz = pz - cz;
  const d5 = abx * cpx + aby * cpy + abz * cpz;
  const d6 = acx * cpx + acy * cpy + acz * cpz;
  if (d6 >= 0 && d5 <= d6) return [cx, cy, cz];
  const vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) {
    const t = d2 / (d2 - d6);
    return [ax + acx * t, ay + acy * t, az + acz * t];
  }
  const va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
    const t = (d4 - d3) / (d4 - d3 + (d5 - d6));
    return [bx + (cx - bx) * t, by + (cy - by) * t, bz + (cz - bz) * t];
  }
  const denom = 1 / (va + vb + vc);
  const vv = vb * denom;
  const ww = vc * denom;
  return [ax + abx * vv + acx * ww, ay + aby * vv + acy * ww, az + abz * vv + acz * ww];
}

function pointTriangleDistance(px: number, py: number, pz: number, v: Float32Array, o: number): number {
  const ax = v[o], ay = v[o + 1], az = v[o + 2];
  const bx = v[o + 3], by = v[o + 4], bz = v[o + 5];
  const cx = v[o + 6], cy = v[o + 7], cz = v[o + 8];
  const abx = bx - ax, aby = by - ay, abz = bz - az;
  const acx = cx - ax, acy = cy - ay, acz = cz - az;
  const apx = px - ax, apy = py - ay, apz = pz - az;
  const d1 = abx * apx + aby * apy + abz * apz;
  const d2 = acx * apx + acy * apy + acz * apz;
  if (d1 <= 0 && d2 <= 0) return Math.hypot(apx, apy, apz);
  const bpx = px - bx, bpy = py - by, bpz = pz - bz;
  const d3 = abx * bpx + aby * bpy + abz * bpz;
  const d4 = acx * bpx + acy * bpy + acz * bpz;
  if (d3 >= 0 && d4 <= d3) return Math.hypot(bpx, bpy, bpz);
  const vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) {
    const t = d1 / (d1 - d3);
    return Math.hypot(apx - abx * t, apy - aby * t, apz - abz * t);
  }
  const cpx = px - cx, cpy = py - cy, cpz = pz - cz;
  const d5 = abx * cpx + aby * cpy + abz * cpz;
  const d6 = acx * cpx + acy * cpy + acz * cpz;
  if (d6 >= 0 && d5 <= d6) return Math.hypot(cpx, cpy, cpz);
  const vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) {
    const t = d2 / (d2 - d6);
    return Math.hypot(apx - acx * t, apy - acy * t, apz - acz * t);
  }
  const va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
    const t = (d4 - d3) / (d4 - d3 + (d5 - d6));
    return Math.hypot(bpx + (cx - bx) * t, bpy + (cy - by) * t, bpz + (cz - bz) * t);
  }
  const denom = 1 / (va + vb + vc);
  const vv = vb * denom;
  const ww = vc * denom;
  return Math.hypot(apx - abx * vv - acx * ww, apy - aby * vv - acy * ww, apz - abz * vv - acz * ww);
}
