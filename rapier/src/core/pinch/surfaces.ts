import { cross, dot, normalize } from "../math";
import type { Vec3 } from "../types";
import { particleSurfaceContacts, withSurfaceMotion, type SurfaceGeometry } from "../jamming/geometry";

/**
 * Surfaces the pinch solver contacts. A surface is either fixed or attached to the
 * single driver degree of freedom (the drum's rotation, or a fixture's translation).
 */
export interface PinchDriver {
  kind: "rotation" | "translation";
  /** Unit axis of rotation, or direction of travel. */
  axis: Vec3;
  /** Rotation pivot in metres. Unused for translation. */
  pivot: Vec3;
  /** Inertia about the axis (kg·m²) or mass along it (kg). */
  inertia: number;
}

export interface SurfacePoint {
  /** Closest point on the surface, world frame. */
  point: Vec3;
  /** Unit normal from the surface toward the query point. */
  normal: Vec3;
  /** Distance from the surface minus the query radius. Negative is penetration. */
  gap: number;
  /** Surface name. Persistent contacts are matched by surface, body point and normal direction. */
  feature: string;
}

export interface PinchSurface {
  name: string;
  role: "drum" | "hopper" | "actuator" | "obstacle";
  /** Effective contact friction coefficient with fragments. */
  friction: number;
  /** True when the surface moves with the driver. */
  driven: boolean;
  /** Contacts of a sphere (radius 0 for a point) within `margin` of the surface at driver coordinate `s`. */
  query(center: Vec3, radius: number, margin: number, s: number): SurfacePoint[];
}

/** Velocity of a driven surface point per unit driver rate. */
export function driverPointRate(driver: PinchDriver, point: Vec3): Vec3 {
  if (driver.kind === "translation") return driver.axis;
  return cross(driver.axis, [point[0] - driver.pivot[0], point[1] - driver.pivot[1], point[2] - driver.pivot[2]]);
}

function rotateAbout(p: Vec3, axis: Vec3, pivot: Vec3, angle: number): Vec3 {
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  const r: Vec3 = [p[0] - pivot[0], p[1] - pivot[1], p[2] - pivot[2]];
  const k = cross(axis, r);
  const d = dot(axis, r) * (1 - c);
  return [pivot[0] + r[0] * c + k[0] * s + axis[0] * d, pivot[1] + r[1] * c + k[1] * s + axis[1] * d, pivot[2] + r[2] * c + k[2] * s + axis[2] * d];
}

/**
 * One-sided analytic rectangle: points on the side the normal faces are outside.
 * Half-extents may be Infinity for an unbounded plane. The closest point is exact,
 * so contacts on the rectangle's edges have normals through the edge.
 */
export class RectSurface implements PinchSurface {
  readonly normal: Vec3;
  readonly u: Vec3;
  readonly v: Vec3;
  constructor(
    readonly name: string,
    readonly role: PinchSurface["role"],
    readonly friction: number,
    readonly center: Vec3,
    normal: Vec3,
    uAxis: Vec3,
    readonly halfU: number,
    readonly halfV: number,
    readonly driver: PinchDriver | null = null,
  ) {
    this.normal = normalize(normal);
    const u = normalize([uAxis[0] - this.normal[0] * dot(uAxis, this.normal), uAxis[1] - this.normal[1] * dot(uAxis, this.normal), uAxis[2] - this.normal[2] * dot(uAxis, this.normal)]);
    this.u = u;
    this.v = cross(this.normal, u);
  }

  get driven() {
    return this.driver !== null;
  }

  private posed(s: number) {
    const d = this.driver;
    if (!d || s === 0) return { c: this.center, n: this.normal, u: this.u, v: this.v };
    if (d.kind === "translation") return { c: [this.center[0] + d.axis[0] * s, this.center[1] + d.axis[1] * s, this.center[2] + d.axis[2] * s] as Vec3, n: this.normal, u: this.u, v: this.v };
    const zero: Vec3 = [0, 0, 0];
    return { c: rotateAbout(this.center, d.axis, d.pivot, s), n: rotateAbout(this.normal, d.axis, zero, s), u: rotateAbout(this.u, d.axis, zero, s), v: rotateAbout(this.v, d.axis, zero, s) };
  }

  query(center: Vec3, radius: number, margin: number, s: number): SurfacePoint[] {
    const { c, n, u, v } = this.posed(s);
    const rel: Vec3 = [center[0] - c[0], center[1] - c[1], center[2] - c[2]];
    const h = dot(rel, n);
    if (h < -radius - 4 * margin - 1e-3) return [];
    const a = Math.max(-this.halfU, Math.min(this.halfU, dot(rel, u)));
    const b = Math.max(-this.halfV, Math.min(this.halfV, dot(rel, v)));
    const point: Vec3 = [c[0] + u[0] * a + v[0] * b, c[1] + u[1] * a + v[1] * b, c[2] + u[2] * a + v[2] * b];
    const d: Vec3 = [center[0] - point[0], center[1] - point[1], center[2] - point[2]];
    const dist = Math.hypot(d[0], d[1], d[2]);
    let normal: Vec3;
    let signed: number;
    if (h <= 0 || dist < 1e-15) {
      // Behind the face or on it: one-sided contact along the face normal.
      normal = n;
      signed = h;
      if (Math.abs(dot(rel, u)) > this.halfU + radius || Math.abs(dot(rel, v)) > this.halfV + radius) return [];
    } else {
      normal = [d[0] / dist, d[1] / dist, d[2] / dist];
      signed = dist;
    }
    const gap = signed - radius;
    if (gap > margin) return [];
    return [{ point, normal, gap, feature: this.name }];
  }
}

/**
 * Triangle-mesh surface using the existing mesh queries. A driven mesh rotates with
 * the driver coordinate (the drum angle relative to `angleOffset`).
 */
export class MeshSurface implements PinchSurface {
  constructor(
    readonly name: string,
    readonly role: PinchSurface["role"],
    readonly friction: number,
    readonly geometry: SurfaceGeometry,
    readonly driver: PinchDriver | null = null,
    /** Mesh angle at driver coordinate zero. */
    public angleOffset = 0,
  ) {}

  get driven() {
    return this.driver !== null;
  }

  query(center: Vec3, radius: number, margin: number, s: number): SurfacePoint[] {
    const d = this.driver;
    const surface = d && d.kind === "rotation" ? withSurfaceMotion(this.geometry, { kind: "rotation", axis: d.axis, pivot: d.pivot, angle: this.angleOffset + s }) : this.geometry;
    const probeRadius = Math.max(radius, 1e-9);
    const probe = { id: -1, kind: "sphere" as const, position: center, rotation: [0, 0, 0, 1] as [number, number, number, number], spheres: new Float32Array([0, 0, 0, probeRadius]), massKg: 0 };
    const found = particleSurfaceContacts(probe, surface, margin);
    return found.contacts
      .filter((c) => c.clearance <= margin)
      .map((c) => ({ point: c.point, normal: c.normal, gap: c.clearance + probeRadius - radius, feature: this.name }));
  }
}
