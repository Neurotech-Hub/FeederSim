import { Rng } from "./math";

/**
 * Points on the surface of a cylinder with filleted edges.
 * The cylinder axis is local Y, matching Rapier's cylinder axis.
 * Dimensions are metres.
 */
export function filletedCylinderPoints(diameter: number, height: number, fillet: number, segments = 32, filletSteps = 6): Float32Array {
  const radius = diameter / 2;
  const halfHeight = height / 2;
  const f = Math.min(fillet, radius, halfHeight);
  const profile: [number, number][] = [];
  const straightHalf = halfHeight - f;
  const filletCenterRadius = radius - f;

  // Bottom flat
  profile.push([0, -halfHeight]);
  profile.push([filletCenterRadius, -halfHeight]);
  // Bottom fillet
  for (let i = 1; i <= filletSteps; i++) {
    const a = -Math.PI / 2 + (i / filletSteps) * (Math.PI / 2);
    profile.push([filletCenterRadius + f * Math.cos(a), -straightHalf + f * Math.sin(a)]);
  }
  // Side
  profile.push([radius, straightHalf]);
  // Top fillet
  for (let i = 1; i <= filletSteps; i++) {
    const a = (i / filletSteps) * (Math.PI / 2);
    profile.push([filletCenterRadius + f * Math.cos(a), straightHalf + f * Math.sin(a)]);
  }
  profile.push([0, halfHeight]);

  const points: number[] = [];
  for (const [r, y] of profile) {
    if (r < 1e-12) {
      points.push(0, y, 0);
      continue;
    }
    for (let s = 0; s < segments; s++) {
      const a = (s / segments) * Math.PI * 2;
      points.push(r * Math.cos(a), y, r * Math.sin(a));
    }
  }
  return new Float32Array(points);
}

export function spherePoints(radius: number, segments = 12): Float32Array {
  const points: number[] = [];
  for (let i = 0; i <= segments; i++) {
    const phi = (i / segments) * Math.PI;
    for (let j = 0; j < segments; j++) {
      const theta = (j / segments) * Math.PI * 2;
      points.push(radius * Math.sin(phi) * Math.cos(theta), radius * Math.cos(phi), radius * Math.sin(phi) * Math.sin(theta));
    }
  }
  return new Float32Array(points);
}

/**
 * Irregular convex fragment. The longest extent of the hull equals `size`.
 * Points are distributed unevenly so the fragment is not spherical.
 */
export function irregularFragmentPoints(size: number, rng: Rng): Float32Array {
  const count = 9 + Math.floor(rng.next() * 6);
  const sx = rng.uniform(0.55, 1);
  const sy = rng.uniform(0.4, 0.9);
  const sz = rng.uniform(0.45, 1);
  const points: number[] = [];
  for (let i = 0; i < count; i++) {
    const z = rng.uniform(-1, 1);
    const a = rng.uniform(0, Math.PI * 2);
    const r = Math.sqrt(Math.max(0, 1 - z * z)) * rng.uniform(0.65, 1);
    points.push(r * Math.cos(a) * sx, r * Math.sin(a) * sy, z * sz);
  }
  // Include extreme points so the shape has corners.
  points.push(sx, rng.uniform(-0.2, 0.2), rng.uniform(-0.2, 0.2));
  points.push(-sx * rng.uniform(0.7, 1), rng.uniform(-0.3, 0.3), 0);
  let minX = Infinity, minY = Infinity, minZ = Infinity, maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity;
  for (let i = 0; i < points.length; i += 3) {
    minX = Math.min(minX, points[i]); maxX = Math.max(maxX, points[i]);
    minY = Math.min(minY, points[i + 1]); maxY = Math.max(maxY, points[i + 1]);
    minZ = Math.min(minZ, points[i + 2]); maxZ = Math.max(maxZ, points[i + 2]);
  }
  // Longest pairwise distance approximated by bounding diagonal is conservative;
  // scale the largest axis-aligned extent to the requested size.
  const extent = Math.max(maxX - minX, maxY - minY, maxZ - minZ);
  const scale = size / extent;
  const cx = (minX + maxX) / 2, cy = (minY + maxY) / 2, cz = (minZ + maxZ) / 2;
  for (let i = 0; i < points.length; i += 3) {
    points[i] = (points[i] - cx) * scale;
    points[i + 1] = (points[i + 1] - cy) * scale;
    points[i + 2] = (points[i + 2] - cz) * scale;
  }
  return new Float32Array(points);
}

export interface SpherePart {
  /** Centre in the particle frame, metres. Cylinder axis is local Y. */
  center: [number, number, number];
  radius: number;
}

/**
 * Overlapping spheres inside a filleted cylinder matching the pellet CAD surface.
 * Spheres on the fillet arcs reproduce the rounded edges. Each sphere stays inside the target surface.
 * Rapier 0.21 convex-hull colliders passed through the triangle-mesh housing in tests, while
 * sphere colliders remained contained, so pellets use this compound.
 */
export function filletedCylinderSpheres(diameter: number, height: number, fillet: number, ringCount: number): SpherePart[] {
  const radius = diameter / 2;
  const halfHeight = height / 2;
  const f = Math.min(fillet, radius * 0.95, halfHeight * 0.95);
  const spheres: SpherePart[] = [];
  const filletCenterRadius = radius - f;
  const filletCenterY = halfHeight - f;
  const endRadius = radius - f;
  for (const sign of [-1, 1]) {
    for (let k = 0; k < ringCount; k++) {
      const a = (2 * Math.PI * k) / ringCount;
      spheres.push({ center: [filletCenterRadius * Math.cos(a), sign * filletCenterY, filletCenterRadius * Math.sin(a)], radius: f });
    }
    if (endRadius > 1e-6) spheres.push({ center: [0, sign * (halfHeight - endRadius), 0], radius: endRadius });
  }
  const fillCount = Math.max(3, Math.floor(ringCount / 2));
  const fillRadial = 0.42 * radius;
  for (const sign of [-1, 1]) {
    const y = sign * 0.55 * halfHeight;
    // Radius limited by distance to the cylindrical side and the ends.
    const sphereRadius = Math.min(radius - fillRadial, halfHeight - Math.abs(y)) * 0.98;
    if (sphereRadius <= 0) continue;
    for (let k = 0; k < fillCount; k++) {
      const a = (2 * Math.PI * k) / fillCount + Math.PI / fillCount;
      spheres.push({ center: [fillRadial * Math.cos(a), y, fillRadial * Math.sin(a)], radius: sphereRadius });
    }
  }
  return spheres;
}

/**
 * Reduced sphere compound for a filleted-cylinder pellet.
 * The spheres stay inside the pellet surface. Eight spheres use two layers of four;
 * four spheres use two layers of two.
 */
export function simplifiedPelletSpheres(diameter: number, height: number, fillet: number, count: 4 | 8): SpherePart[] {
  const radius = diameter / 2;
  const halfHeight = height / 2;
  const f = Math.min(fillet, radius * 0.95, halfHeight * 0.95);
  const perLayer = count / 2;
  const sphereRadius = Math.min(f, halfHeight) * (count === 8 ? 1 : 1);
  const radial = Math.max(0, radius - sphereRadius);
  const y = Math.max(0, halfHeight - sphereRadius);
  const spheres: SpherePart[] = [];
  for (const sign of [-1, 1]) {
    for (let k = 0; k < perLayer; k++) {
      const a = (2 * Math.PI * k) / perLayer;
      spheres.push({ center: [radial * Math.cos(a), sign * y, radial * Math.sin(a)], radius: sphereRadius });
    }
  }
  return spheres;
}

/** Irregular fragment made from four overlapping spheres, with longest extent equal to `size`. */
export function irregularFragmentSpheres(size: number, rng: Rng): SpherePart[] {
  const local: SpherePart[] = [
    { center: [-0.22, 0, 0], radius: 0.27 },
    { center: [0.2, 0.04, 0.02], radius: 0.25 },
    { center: [0, 0.16, -0.03], radius: 0.22 },
    { center: [0.02, -0.1, 0.13], radius: 0.2 },
  ].map((s) => ({
    center: [
      s.center[0] * rng.uniform(0.85, 1.15),
      s.center[1] * rng.uniform(0.8, 1.2),
      s.center[2] * rng.uniform(0.8, 1.2),
    ] as [number, number, number],
    radius: s.radius * rng.uniform(0.9, 1.1),
  }));
  let longest = 0;
  for (let i = 0; i < local.length; i++) {
    for (let j = i + 1; j < local.length; j++) {
      const a = local[i], b = local[j];
      longest = Math.max(longest, Math.hypot(a.center[0] - b.center[0], a.center[1] - b.center[1], a.center[2] - b.center[2]) + a.radius + b.radius);
    }
  }
  const factor = 1 / longest;
  return local.map((s) => ({
    center: [s.center[0] * factor * size, s.center[1] * factor * size, s.center[2] * factor * size],
    radius: s.radius * factor * size,
  }));
}

export function spheresToPoints(spheres: SpherePart[]): Float32Array {
  const points: number[] = [];
  for (const s of spheres) points.push(s.center[0], s.center[1], s.center[2], s.radius);
  return new Float32Array(points);
}

export function spherePartsRadius(spheres: SpherePart[]): number {
  let r = 0;
  for (const s of spheres) r = Math.max(r, Math.hypot(...s.center) + s.radius);
  return r;
}

export function hullBoundsRadius(points: Float32Array): number {
  let r = 0;
  for (let i = 0; i < points.length; i += 3) r = Math.max(r, Math.hypot(points[i], points[i + 1], points[i + 2]));
  return r;
}

/** Approximate volume of a point set from its convex hull bounding dimensions, used only for debris mass. */
export function ellipsoidVolumeFromPoints(points: Float32Array): number {
  let minX = Infinity, minY = Infinity, minZ = Infinity, maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity;
  for (let i = 0; i < points.length; i += 3) {
    minX = Math.min(minX, points[i]); maxX = Math.max(maxX, points[i]);
    minY = Math.min(minY, points[i + 1]); maxY = Math.max(maxY, points[i + 1]);
    minZ = Math.min(minZ, points[i + 2]); maxZ = Math.max(maxZ, points[i + 2]);
  }
  const a = (maxX - minX) / 2, b = (maxY - minY) / 2, c = (maxZ - minZ) / 2;
  // Convex hull fills less than the ellipsoid of its bounding box; 0.8 approximates irregular fragments.
  return (4 / 3) * Math.PI * a * b * c * 0.8;
}
