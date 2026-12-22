import { cross, dot, quatConjugate, rotateByQuat } from "../math";
import type { Quat, Vec3 } from "../types";

/**
 * Collision shapes used by the pinch solver, in the body frame with the origin at
 * the centre of mass. Production fragments are the same sphere compounds Rapier uses.
 * Convex polyhedra are used only by the analytic fixtures.
 */
export type PinchShape =
  | { kind: "spheres"; spheres: Float32Array }
  | {
      kind: "polyhedron";
      vertices: Vec3[];
      faces: { normal: Vec3; offset: number; indices: number[] }[];
      /**
       * Vertices plus points along each edge. Contacts are generated at these points,
       * so edge–edge contact between two polyhedra is approximated by edge samples.
       */
      contactPoints: Vec3[];
    };

export type Mat3 = [number, number, number, number, number, number, number, number, number];

export function mat3Identity(): Mat3 {
  return [1, 0, 0, 0, 1, 0, 0, 0, 1];
}

export function mat3MulVec(m: Mat3, v: Vec3): Vec3 {
  return [m[0] * v[0] + m[1] * v[1] + m[2] * v[2], m[3] * v[0] + m[4] * v[1] + m[5] * v[2], m[6] * v[0] + m[7] * v[1] + m[8] * v[2]];
}

/** Body-frame inertia tensor rotated into the world frame: R I Rᵀ. */
export function worldInertia(bodyInertia: Mat3, rotation: Quat): Mat3 {
  const cols = [rotateByQuat(rotation, [1, 0, 0]), rotateByQuat(rotation, [0, 1, 0]), rotateByQuat(rotation, [0, 0, 1])];
  const R: Mat3 = [cols[0][0], cols[1][0], cols[2][0], cols[0][1], cols[1][1], cols[2][1], cols[0][2], cols[1][2], cols[2][2]];
  const out: Mat3 = [0, 0, 0, 0, 0, 0, 0, 0, 0];
  for (let i = 0; i < 3; i++)
    for (let j = 0; j < 3; j++) {
      let s = 0;
      for (let a = 0; a < 3; a++) for (let b = 0; b < 3; b++) s += R[i * 3 + a] * bodyInertia[a * 3 + b] * R[j * 3 + b];
      out[i * 3 + j] = s;
    }
  return out;
}

/** Inertia tensor from Rapier's principal values and principal frame (relative to the body frame). */
export function inertiaFromPrincipal(principal: Vec3, frame: Quat): Mat3 {
  const diag: Mat3 = [principal[0], 0, 0, 0, principal[1], 0, 0, 0, principal[2]];
  return worldInertia(diag, frame);
}

/**
 * Mass properties of a sphere compound with the same r³ mass split DispenserSimulation uses.
 * Returns spheres shifted so the centre of mass is at the origin, plus the shift applied.
 */
export function sphereCompoundMass(spheres: Float32Array, massKg: number) {
  let weight = 0;
  const com: Vec3 = [0, 0, 0];
  for (let i = 0; i < spheres.length; i += 4) {
    const w = spheres[i + 3] ** 3;
    weight += w;
    for (let k = 0; k < 3; k++) com[k] += spheres[i + k] * w;
  }
  for (let k = 0; k < 3; k++) com[k] /= weight;
  const shifted = new Float32Array(spheres.length);
  const I: Mat3 = [0, 0, 0, 0, 0, 0, 0, 0, 0];
  for (let i = 0; i < spheres.length; i += 4) {
    const r = spheres[i + 3];
    const m = (massKg * r ** 3) / weight;
    const d: Vec3 = [spheres[i] - com[0], spheres[i + 1] - com[1], spheres[i + 2] - com[2]];
    shifted.set([d[0], d[1], d[2], r], i);
    const dd = dot(d, d);
    for (let a = 0; a < 3; a++)
      for (let b = 0; b < 3; b++) I[a * 3 + b] += m * ((a === b ? dd : 0) - d[a] * d[b]) + (a === b ? 0.4 * m * r * r : 0);
  }
  return { spheres: shifted, centerOfMass: com, inertia: I };
}

/**
 * Convex polyhedron from vertices and outward-wound triangular faces.
 * Mass properties come from a tetrahedral decomposition at the given density.
 * Vertices are re-centred on the centre of mass.
 */
export function convexPolyhedron(vertices: Vec3[], triangles: [number, number, number][], densityKgM3: number, edgeSamples = 3) {
  const ref = vertices.reduce<Vec3>((s, v) => [s[0] + v[0] / vertices.length, s[1] + v[1] / vertices.length, s[2] + v[2] / vertices.length], [0, 0, 0]);
  let volume = 0;
  const com: Vec3 = [0, 0, 0];
  const tets: { a: Vec3; b: Vec3; c: Vec3; v: number }[] = [];
  for (const [i, j, k] of triangles) {
    const a: Vec3 = [vertices[i][0] - ref[0], vertices[i][1] - ref[1], vertices[i][2] - ref[2]];
    const b: Vec3 = [vertices[j][0] - ref[0], vertices[j][1] - ref[1], vertices[j][2] - ref[2]];
    const c: Vec3 = [vertices[k][0] - ref[0], vertices[k][1] - ref[1], vertices[k][2] - ref[2]];
    const v = dot(a, cross(b, c)) / 6;
    if (!(v > 0)) throw new Error("Polyhedron faces must be wound outward around an interior reference point.");
    volume += v;
    for (let n = 0; n < 3; n++) com[n] += (v * (a[n] + b[n] + c[n])) / 4;
    tets.push({ a, b, c, v });
  }
  for (let n = 0; n < 3; n++) com[n] /= volume;
  const massKg = densityKgM3 * volume;
  // Second moments of each tetrahedron (origin vertex at the reference point).
  const C: Mat3 = [0, 0, 0, 0, 0, 0, 0, 0, 0];
  for (const { a, b, c, v } of tets) {
    for (let p = 0; p < 3; p++)
      for (let q = 0; q < 3; q++) {
        const s = a[p] * a[q] + b[p] * b[q] + c[p] * c[q] + (a[p] + b[p] + c[p]) * (a[q] + b[q] + c[q]);
        C[p * 3 + q] += (densityKgM3 * v * s) / 20;
      }
  }
  // Shift covariance to the centre of mass, then convert to the inertia tensor.
  for (let p = 0; p < 3; p++) for (let q = 0; q < 3; q++) C[p * 3 + q] -= massKg * com[p] * com[q];
  const trace = C[0] + C[4] + C[8];
  const inertia: Mat3 = [trace - C[0], -C[1], -C[2], -C[3], trace - C[4], -C[5], -C[6], -C[7], trace - C[8]];
  const centered = vertices.map<Vec3>((v) => [v[0] - ref[0] - com[0], v[1] - ref[1] - com[1], v[2] - ref[2] - com[2]]);
  const faces = triangles.map(([i, j, k]) => {
    const e1: Vec3 = [centered[j][0] - centered[i][0], centered[j][1] - centered[i][1], centered[j][2] - centered[i][2]];
    const e2: Vec3 = [centered[k][0] - centered[i][0], centered[k][1] - centered[i][1], centered[k][2] - centered[i][2]];
    const n = cross(e1, e2);
    const len = Math.hypot(n[0], n[1], n[2]);
    const normal: Vec3 = [n[0] / len, n[1] / len, n[2] / len];
    return { normal, offset: dot(normal, centered[i]), indices: [i, j, k] };
  });
  for (const face of faces) {
    for (const v of centered) if (dot(face.normal, v) - face.offset > 1e-12) throw new Error("Polyhedron is not convex.");
  }
  const contactPoints: Vec3[] = centered.map((v) => [...v] as Vec3);
  const edges = new Set<string>();
  for (const [i, j, k] of triangles) {
    for (const [a, b] of [[i, j], [j, k], [k, i]]) {
      const key = a < b ? `${a}-${b}` : `${b}-${a}`;
      if (edges.has(key)) continue;
      edges.add(key);
      for (let s = 1; s <= edgeSamples; s++) {
        const t = s / (edgeSamples + 1);
        contactPoints.push([
          centered[a][0] + t * (centered[b][0] - centered[a][0]),
          centered[a][1] + t * (centered[b][1] - centered[a][1]),
          centered[a][2] + t * (centered[b][2] - centered[a][2]),
        ]);
      }
    }
  }
  const shape: PinchShape = { kind: "polyhedron", vertices: centered, faces, contactPoints };
  return { shape, massKg, volumeM3: volume, inertia };
}

/** Signed distance of a world point from a convex polyhedron body: positive outside. */
export function polyhedronSignedDistance(
  shape: Extract<PinchShape, { kind: "polyhedron" }>,
  position: Vec3,
  rotation: Quat,
  point: Vec3,
): { distance: number; normal: Vec3 } {
  const local = rotateByQuat(quatConjugate(rotation), [point[0] - position[0], point[1] - position[1], point[2] - position[2]]);
  let best = -Infinity;
  let normal: Vec3 = [1, 0, 0];
  for (const face of shape.faces) {
    const d = dot(face.normal, local) - face.offset;
    if (d > best) {
      best = d;
      normal = face.normal;
    }
  }
  return { distance: best, normal: rotateByQuat(rotation, normal) };
}
