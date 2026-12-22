import { quatConjugate, rotateByQuat } from "../math";
import { TriangleIndex, closestPointOnTriangle } from "../spatial";
import type { MeshData, Quat, Vec3 } from "../types";

/**
 * Geometric queries against the actual collision surfaces.
 * These queries use triangle meshes directly and do not use Rapier contact manifolds.
 */

export const PENETRATION_LIMIT_M = 10e-6;

export interface SpherePartWorld {
  center: Vec3;
  radius: number;
}

export interface ParticleGeometry {
  id: number;
  kind: "pellet" | "debris" | "sphere";
  position: Vec3;
  rotation: Quat;
  /** Sphere centres and radii in the particle frame: x, y, z, radius. */
  spheres: Float32Array;
  massKg: number;
}

export type SurfaceMotion =
  | { kind: "fixed" }
  | { kind: "rotation"; axis: Vec3; pivot: Vec3; angle: number }
  | { kind: "translation"; offset: Vec3 };

export interface SurfaceGeometry {
  name: string;
  role: "drum" | "hopper" | "actuator" | "obstacle";
  index: TriangleIndex;
  motion: SurfaceMotion;
  friction: number;
}

export interface SurfaceContact {
  surface: string;
  role: SurfaceGeometry["role"];
  sphere: number;
  /** Contact point on the surface, world coordinates. */
  point: Vec3;
  /** Unit normal pointing from the surface toward the particle. */
  normal: Vec3;
  /** Surface distance minus sphere radius. Negative means penetration. */
  clearance: number;
  friction: number;
}

const meshIndexCache = new WeakMap<MeshData, Map<string, TriangleIndex>>();
let meshIndexesBuilt = 0;

/** Number of triangle acceleration structures constructed since the process started. */
export function meshIndexBuildCount(): number {
  return meshIndexesBuilt;
}

function cachedTriangleIndex(meshes: MeshData[], cell: number): TriangleIndex {
  const first = meshes[0];
  if (!first) return new TriangleIndex(meshes, cell);
  let byKey = meshIndexCache.get(first);
  if (!byKey) {
    byKey = new Map();
    meshIndexCache.set(first, byKey);
  }
  const key = `${cell}|${meshes.length}|${meshes.map((mesh) => mesh.triangleCount).join(",")}`;
  const cached = byKey.get(key);
  const previousMeshes = combinedMeshCache.get(`${key}|${meshesIdentity(first)}`);
  if (cached && (meshes.length === 1 || (previousMeshes && previousMeshes.length === meshes.length && previousMeshes.every((mesh, i) => mesh === meshes[i])))) return cached;
  const index = new TriangleIndex(meshes, cell);
  meshIndexesBuilt++;
  byKey.set(key, index);
  combinedMeshCache.set(`${key}|${meshesIdentity(first)}`, meshes);
  return index;
}

const combinedMeshCache = new Map<string, MeshData[]>();
const meshIds = new WeakMap<MeshData, number>();
let nextMeshId = 1;
function meshesIdentity(mesh: MeshData): number {
  let id = meshIds.get(mesh);
  if (id === undefined) {
    id = nextMeshId++;
    meshIds.set(mesh, id);
  }
  return id;
}

export function surfaceFromMesh(
  name: string,
  role: SurfaceGeometry["role"],
  meshes: MeshData[],
  friction: number,
  motion: SurfaceMotion = { kind: "fixed" },
  cell = 0.001,
): SurfaceGeometry {
  // Queries transform points into the component's local coordinates, so the
  // acceleration structure stays valid while the drum rotates.
  return { name, role, index: cachedTriangleIndex(meshes, cell), motion, friction };
}

/** Box mesh whose faces are the collision surface. Coordinates are metres. */
export function boxMesh(name: string, min: Vec3, max: Vec3): MeshData {
  const [x0, y0, z0] = min;
  const [x1, y1, z1] = max;
  const corners: Vec3[] = [
    [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
    [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
  ];
  // Outward winding for each face.
  const faces = [
    [0, 2, 1], [0, 3, 2],
    [4, 5, 6], [4, 6, 7],
    [0, 1, 5], [0, 5, 4],
    [3, 7, 6], [3, 6, 2],
    [0, 4, 7], [0, 7, 3],
    [1, 2, 6], [1, 6, 5],
  ];
  const vertices = new Float32Array(faces.length * 9);
  faces.forEach((face, i) => {
    face.forEach((corner, j) => vertices.set(corners[corner], i * 9 + j * 3));
  });
  const indices = new Uint32Array(faces.length * 3);
  for (let i = 0; i < indices.length; i++) indices[i] = i;
  return { vertices, indices, triangleCount: faces.length, name };
}

function rotateAroundAxis(p: Vec3, axis: Vec3, pivot: Vec3, angle: number): Vec3 {
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  const r: Vec3 = [p[0] - pivot[0], p[1] - pivot[1], p[2] - pivot[2]];
  const kxr: Vec3 = [
    axis[1] * r[2] - axis[2] * r[1],
    axis[2] * r[0] - axis[0] * r[2],
    axis[0] * r[1] - axis[1] * r[0],
  ];
  const kd = (axis[0] * r[0] + axis[1] * r[1] + axis[2] * r[2]) * (1 - c);
  return [
    pivot[0] + r[0] * c + kxr[0] * s + axis[0] * kd,
    pivot[1] + r[1] * c + kxr[1] * s + axis[1] * kd,
    pivot[2] + r[2] * c + kxr[2] * s + axis[2] * kd,
  ];
}

function rotateDirection(v: Vec3, axis: Vec3, angle: number): Vec3 {
  return rotateAroundAxis(v, axis, [0, 0, 0], angle);
}

/** Transform a world point into the surface's reference coordinates. */
export function toSurfaceFrame(surface: SurfaceGeometry, p: Vec3): Vec3 {
  const motion = surface.motion;
  if (motion.kind === "fixed") return p;
  if (motion.kind === "translation") return [p[0] - motion.offset[0], p[1] - motion.offset[1], p[2] - motion.offset[2]];
  return rotateAroundAxis(p, motion.axis, motion.pivot, -motion.angle);
}

/** Transform a point from the surface's reference coordinates into world coordinates. */
export function toWorldFrame(surface: SurfaceGeometry, p: Vec3): Vec3 {
  const motion = surface.motion;
  if (motion.kind === "fixed") return p;
  if (motion.kind === "translation") return [p[0] + motion.offset[0], p[1] + motion.offset[1], p[2] + motion.offset[2]];
  return rotateAroundAxis(p, motion.axis, motion.pivot, motion.angle);
}

function directionToWorld(surface: SurfaceGeometry, v: Vec3): Vec3 {
  const motion = surface.motion;
  if (motion.kind === "rotation") return rotateDirection(v, motion.axis, motion.angle);
  return v;
}

const sphereCache = new WeakMap<ParticleGeometry, { pose: number[]; spheres: SpherePartWorld[] }>();

export function worldSpheres(particle: ParticleGeometry): SpherePartWorld[] {
  const [px, py, pz] = particle.position;
  const [qx, qy, qz, qw] = particle.rotation;
  const cached = sphereCache.get(particle);
  if (
    cached &&
    cached.pose[0] === px && cached.pose[1] === py && cached.pose[2] === pz &&
    cached.pose[3] === qx && cached.pose[4] === qy && cached.pose[5] === qz && cached.pose[6] === qw
  ) return cached.spheres;
  const spheres: SpherePartWorld[] = [];
  for (let i = 0; i + 3 < particle.spheres.length; i += 4) {
    const x = particle.spheres[i], y = particle.spheres[i + 1], z = particle.spheres[i + 2];
    // Rotate the local sphere centre by the particle quaternion.
    const tx = 2 * (qy * z - qz * y);
    const ty = 2 * (qz * x - qx * z);
    const tz = 2 * (qx * y - qy * x);
    spheres.push({
      center: [
        px + x + qw * tx + (qy * tz - qz * ty),
        py + y + qw * ty + (qz * tx - qx * tz),
        pz + z + qw * tz + (qx * ty - qy * tx),
      ],
      radius: particle.spheres[i + 3],
    });
  }
  sphereCache.set(particle, { pose: [px, py, pz, qx, qy, qz, qw], spheres });
  return spheres;
}

const boundRadiusCache = new WeakMap<Float32Array, number>();

export function particleBoundRadius(particle: ParticleGeometry): number {
  const cached = boundRadiusCache.get(particle.spheres);
  if (cached !== undefined) return cached;
  let radius = 0;
  for (let i = 0; i + 3 < particle.spheres.length; i += 4) {
    radius = Math.max(radius, Math.hypot(particle.spheres[i], particle.spheres[i + 1], particle.spheres[i + 2]) + particle.spheres[i + 3]);
  }
  boundRadiusCache.set(particle.spheres, radius);
  return radius;
}

export function withPose(particle: ParticleGeometry, position: Vec3, rotation: Quat): ParticleGeometry {
  return { ...particle, position, rotation };
}

export function rotateParticle(rotation: Quat, axis: Vec3, angle: number): Quat {
  const s = Math.sin(angle / 2);
  const n = Math.hypot(axis[0], axis[1], axis[2]) || 1;
  const delta: Quat = [(axis[0] / n) * s, (axis[1] / n) * s, (axis[2] / n) * s, Math.cos(angle / 2)];
  const [ax, ay, az, aw] = delta;
  const [bx, by, bz, bw] = rotation;
  return [
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
    aw * bw - ax * bx - ay * by - az * bz,
  ];
}

export function inverseRotation(q: Quat): Quat {
  return quatConjugate(q);
}

interface SphereSurfaceQuery {
  clearance: number;
  point: Vec3;
  normal: Vec3;
  triangle: number;
}

const insideCache = new WeakMap<TriangleIndex, Map<string, boolean>>();

function pointInside(
  surface: SurfaceGeometry,
  local: Vec3,
  knownClosest?: { distance: number; point: [number, number, number]; triangle: number } | null,
): boolean {
  let cache = insideCache.get(surface.index);
  if (!cache) {
    cache = new Map();
    insideCache.set(surface.index, cache);
  }
  const lo = surface.index.boundsMin;
  const hi = surface.index.boundsMax;
  // A point outside the mesh box cannot be inside the solid.
  if (local[0] < lo[0] || local[1] < lo[1] || local[2] < lo[2] || local[0] > hi[0] || local[1] > hi[1] || local[2] > hi[2]) return false;
  const key = `${Math.round(local[0] * 1e7)},${Math.round(local[1] * 1e7)},${Math.round(local[2] * 1e7)}`;
  const known = cache.get(key);
  if (known !== undefined) return known;
  const closest = knownClosest !== undefined ? knownClosest : surface.index.closestPoint(local[0], local[1], local[2], 0.02);
  // The side of the nearest triangle's normal can disagree with containment,
  // including where that triangle's winding differs from the surrounding surface.
  // Ray parity against the closed mesh determines whether the point is inside.
  void closest;
  const inside = surface.index.inside(local[0], local[1], local[2]);
  if (cache.size > 200000) cache.clear();
  cache.set(key, inside);
  return inside;
}

/** Signed clearance between one sphere and one surface. */
export function sphereSurfaceClearance(
  surface: SurfaceGeometry,
  center: Vec3,
  radius: number,
  search: number,
): SphereSurfaceQuery | null {
  const local = toSurfaceFrame(surface, center);
  const closest = surface.index.closestPoint(local[0], local[1], local[2], search + radius);
  if (!closest && search + radius < 0.01) {
    // Far from the surface: containment is only relevant close to it, and the ray test is expensive.
    const far = surface.index.closestPoint(local[0], local[1], local[2], 0.01);
    if (!far) return null;
  }
  // Reuse the nearest-point query when it searched at least as far as the inside test.
  const inside = pointInside(surface, local, search + radius >= 0.02 || closest ? closest : undefined);
  if (!closest) {
    if (!inside) return null;
    return { clearance: -radius - search, point: center, normal: [0, 1, 0], triangle: -1 };
  }
  const point = toWorldFrame(surface, closest.point);
  let normal: Vec3;
  if (closest.distance > 1e-12) {
    normal = [(center[0] - point[0]) / closest.distance, (center[1] - point[1]) / closest.distance, (center[2] - point[2]) / closest.distance];
    if (inside) normal = [-normal[0], -normal[1], -normal[2]];
  } else {
    const n = directionToWorld(surface, surface.index.triangleNormal(closest.triangle));
    normal = inside ? [-n[0], -n[1], -n[2]] : n;
  }
  const signed = inside ? -closest.distance : closest.distance;
  return { clearance: signed - radius, point, normal, triangle: closest.triangle };
}

/** Contacts and minimum clearance of a particle against one surface. */
export function particleSurfaceContacts(
  particle: ParticleGeometry,
  surface: SurfaceGeometry,
  contactDistance: number,
  sphereMask?: boolean[],
): { minimumClearance: number; contacts: SurfaceContact[] } {
  let minimumClearance = Infinity;
  const contacts: SurfaceContact[] = [];
  const spheres = worldSpheres(particle);
  spheres.forEach((sphere, sphereIndex) => {
    if (sphereMask && sphereMask[sphereIndex] === false) return;
    const local = toSurfaceFrame(surface, sphere.center);
    const reach = sphere.radius + contactDistance;
    const nearest = sphereSurfaceClearance(surface, sphere.center, sphere.radius, contactDistance + sphere.radius);
    if (nearest) minimumClearance = Math.min(minimumClearance, nearest.clearance);
    if (!nearest || nearest.clearance > contactDistance) return;

    // Nearby triangles can form distinct contacts, for example at a corner or on opposing faces.
    const triangles = surface.index.trianglesNear(local[0], local[1], local[2], reach);
    const seenNormals: Vec3[] = [];
    const inside = pointInside(surface, local);
    for (const triangle of triangles) {
      const pointLocal = closestPointOnTriangle(local[0], local[1], local[2], surface.index.vertices, triangle * 9);
      const distance = Math.hypot(pointLocal[0] - local[0], pointLocal[1] - local[1], pointLocal[2] - local[2]);
      const signed = inside ? -distance : distance;
      const clearance = signed - sphere.radius;
      if (clearance > contactDistance) continue;
      const point = toWorldFrame(surface, pointLocal);
      let normal: Vec3;
      if (distance > 1e-12) {
        normal = [
          (sphere.center[0] - point[0]) / distance,
          (sphere.center[1] - point[1]) / distance,
          (sphere.center[2] - point[2]) / distance,
        ];
        if (inside) normal = [-normal[0], -normal[1], -normal[2]];
      } else {
        const n = directionToWorld(surface, surface.index.triangleNormal(triangle));
        normal = inside ? [-n[0], -n[1], -n[2]] : n;
      }
      if (seenNormals.some((n) => n[0] * normal[0] + n[1] * normal[1] + n[2] * normal[2] > 0.985)) continue;
      seenNormals.push(normal);
      contacts.push({
        surface: surface.name,
        role: surface.role,
        sphere: sphereIndex,
        point,
        normal,
        clearance,
        friction: surface.friction,
      });
    }
    if (nearest.clearance <= contactDistance && !contacts.some((c) => c.sphere === sphereIndex && c.surface === surface.name && Math.abs(c.clearance - nearest.clearance) <= 1e-9)) {
      contacts.push({
        surface: surface.name,
        role: surface.role,
        sphere: sphereIndex,
        point: nearest.point,
        normal: nearest.normal,
        clearance: nearest.clearance,
        friction: surface.friction,
      });
    }
  });
  return { minimumClearance, contacts };
}

export function particleClearance(particle: ParticleGeometry, surfaces: SurfaceGeometry[]): number {
  let minimum = Infinity;
  for (const surface of surfaces) {
    for (const sphere of worldSpheres(particle)) {
      const query = sphereSurfaceClearance(surface, sphere.center, sphere.radius, sphere.radius + 0.002);
      if (query) minimum = Math.min(minimum, query.clearance);
    }
  }
  return minimum;
}

export function penetration(particle: ParticleGeometry, surfaces: SurfaceGeometry[]): number {
  return Math.max(0, -particleClearance(particle, surfaces));
}

/** Clearance between two compound particles. Negative means overlap. */
export function particlePairClearance(a: ParticleGeometry, b: ParticleGeometry): { clearance: number; point: Vec3; normal: Vec3 } {
  let clearance = Infinity;
  let point: Vec3 = a.position;
  let normal: Vec3 = [1, 0, 0];
  const spheresA = worldSpheres(a);
  const spheresB = worldSpheres(b);
  for (const sa of spheresA) {
    for (const sb of spheresB) {
      const dx = sa.center[0] - sb.center[0];
      const dy = sa.center[1] - sb.center[1];
      const dz = sa.center[2] - sb.center[2];
      // A sphere pair cannot improve the minimum when its squared centre distance
      // already exceeds the distance allowed by the current minimum clearance.
      const limit = clearance + sa.radius + sb.radius;
      if (limit > 0 && dx * dx + dy * dy + dz * dz >= limit * limit) continue;
      const distance = Math.hypot(dx, dy, dz);
      const gap = distance - sa.radius - sb.radius;
      if (gap < clearance) {
        clearance = gap;
        const inv = distance > 1e-15 ? 1 / distance : 0;
        normal = distance > 1e-15 ? [dx * inv, dy * inv, dz * inv] : [1, 0, 0];
        point = [
          sb.center[0] + normal[0] * sb.radius,
          sb.center[1] + normal[1] * sb.radius,
          sb.center[2] + normal[2] * sb.radius,
        ];
      }
    }
  }
  return { clearance, point, normal };
}

export function withSurfaceMotion(surface: SurfaceGeometry, motion: SurfaceMotion): SurfaceGeometry {
  return { ...surface, motion };
}

/**
 * Particles whose geometry is close to both the drum and the hopper,
 * or close to an actuator and a constraining surface.
 * Proximity identifies candidates only. It does not establish jamming.
 */
export function findCandidates(
  particles: ParticleGeometry[],
  surfaces: SurfaceGeometry[],
  proximity: number,
): ParticleGeometry[] {
  return particles.filter((particle) => {
    const roles = new Set<string>();
    for (const surface of surfaces) {
      // Clearance alone is enough to decide proximity. Contact enumeration is deferred
      // until a candidate's proposed movement violates geometric clearance.
      let minimumClearance = Infinity;
      const localCenter = toSurfaceFrame(surface, particle.position);
      const bound = particleBoundRadius(particle);
      const lo = surface.index.boundsMin;
      const hi = surface.index.boundsMax;
      const outside = Math.hypot(
        Math.max(lo[0] - localCenter[0], 0, localCenter[0] - hi[0]),
        Math.max(lo[1] - localCenter[1], 0, localCenter[1] - hi[1]),
        Math.max(lo[2] - localCenter[2], 0, localCenter[2] - hi[2]),
      );
      if (outside - bound > proximity) continue;
      for (const sphere of worldSpheres(particle)) {
        // Search only far enough to decide whether the sphere is within the proximity distance.
        const query = sphereSurfaceClearance(surface, sphere.center, sphere.radius, sphere.radius + proximity);
        if (query) minimumClearance = Math.min(minimumClearance, query.clearance);
      }
      if (minimumClearance <= proximity) roles.add(surface.role === "actuator" ? "drum" : surface.role);
    }
    return roles.has("drum") && roles.has("hopper");
  });
}
