import RAPIER from "@dimforge/rapier3d-compat";
import type { MeshData, RotorColliderMode } from "./types";

export interface RotorCollision {
  mode: RotorColliderMode;
  desc: RAPIER.ColliderDesc;
  partCount: number;
  buildMs: number;
  /** Convex pieces for display, each as triangle vertices. */
  displayParts: Float32Array[];
  note: string;
}

const cache = new Map<string, RotorCollision>();

export function collisionCacheKey(mesh: MeshData, mode: RotorColliderMode, identifier: string): string {
  return `${identifier}:${mode}:${mesh.triangleCount}:${mesh.vertices.length}`;
}

/**
 * Build one convex triangular prism per surface triangle. The outer face of each
 * prism is the original triangle, so the collision surface follows the CAD surface.
 * The prism extends inward, into the rotor solid.
 */
function prismCompound(mesh: MeshData, thickness: number): { desc: RAPIER.ColliderDesc; parts: Float32Array[] } {
  const shapes: RAPIER.Shape[] = [];
  const positions: RAPIER.Vector[] = [];
  const rotations: RAPIER.Rotation[] = [];
  const parts: Float32Array[] = [];
  const v = mesh.vertices;
  for (let i = 0; i < mesh.triangleCount; i++) {
    const o = i * 9;
    const a = [v[o], v[o + 1], v[o + 2]];
    const b = [v[o + 3], v[o + 4], v[o + 5]];
    const c = [v[o + 6], v[o + 7], v[o + 8]];
    const e1 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    const e2 = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    let nx = e1[1] * e2[2] - e1[2] * e2[1];
    let ny = e1[2] * e2[0] - e1[0] * e2[2];
    let nz = e1[0] * e2[1] - e1[1] * e2[0];
    const len = Math.hypot(nx, ny, nz);
    if (len < 1e-18) continue;
    nx /= len;
    ny /= len;
    nz /= len;
    const points = new Float32Array(18);
    [a, b, c].forEach((p, k) => {
      points.set(p, k * 6);
      points.set([p[0] - nx * thickness, p[1] - ny * thickness, p[2] - nz * thickness], k * 6 + 3);
    });
    const hull = RAPIER.ColliderDesc.convexHull(points);
    if (!hull) continue;
    shapes.push(hull.shape);
    positions.push({ x: 0, y: 0, z: 0 });
    rotations.push({ x: 0, y: 0, z: 0, w: 1 });
    parts.push(points);
  }
  if (shapes.length === 0) throw new Error("The rotor mesh produced no convex prism pieces.");
  return { desc: RAPIER.ColliderDesc.compound(shapes, positions, rotations), parts };
}

function compoundDisplay(desc: RAPIER.ColliderDesc): Float32Array[] {
  const shape = desc.shape;
  if (!(shape instanceof RAPIER.Compound)) return [];
  const parts: Float32Array[] = [];
  shape.shapes.forEach((sub, i) => {
    if (sub instanceof RAPIER.ConvexPolyhedron) {
      const p = shape.positions[i];
      const src = sub.vertices;
      const out = new Float32Array(src.length);
      for (let k = 0; k < src.length; k += 3) {
        out[k] = src[k] + p.x;
        out[k + 1] = src[k + 1] + p.y;
        out[k + 2] = src[k + 2] + p.z;
      }
      parts.push(out);
    }
  });
  return parts;
}

export function buildRotorCollision(mesh: MeshData, mode: RotorColliderMode, identifier: string): RotorCollision {
  const key = collisionCacheKey(mesh, mode, identifier);
  const cached = cache.get(key);
  if (cached) return cached;
  const start = performance.now();
  let result: RotorCollision;
  if (mode === "trimesh") {
    result = {
      mode,
      desc: RAPIER.ColliderDesc.trimesh(mesh.vertices, mesh.indices, RAPIER.TriMeshFlags.FIX_INTERNAL_EDGES),
      partCount: mesh.triangleCount,
      buildMs: 0,
      displayParts: [],
      note:
        "Rotor collision uses the original triangle mesh. Rapier's built-in convex decomposition moved the pocket floor, so the exact surface mesh is used as the collision mesh. The rotor remains a dynamic body.",
    };
  } else if (mode === "prism-compound") {
    const prism = prismCompound(mesh, 0.0004);
    result = {
      mode,
      desc: prism.desc,
      partCount: prism.parts.length,
      buildMs: 0,
      displayParts: prism.parts,
      note: "Rotor collision is a compound of convex triangular prisms whose outer faces are the original CAD triangles.",
    };
  } else {
    let desc: RAPIER.ColliderDesc | null = null;
    try {
      desc = RAPIER.ColliderDesc.convexDecomposition(mesh.vertices, mesh.indices, {
        concavity: 0.001,
        maxConvexHulls: 256,
        resolution: 128,
      });
    } catch (error) {
      throw new Error(`Convex decomposition failed: ${String(error)}`);
    }
    if (!desc) throw new Error("Convex decomposition produced no convex parts.");
    const parts = compoundDisplay(desc);
    result = {
      mode,
      desc,
      partCount: parts.length,
      buildMs: 0,
      displayParts: parts,
      note: "Rotor collision uses Rapier VHACD convex decomposition. Inspect the section view: this decomposition can change the pocket floor.",
    };
  }
  result.buildMs = performance.now() - start;
  cache.set(key, result);
  return result;
}

export function clearCollisionCache(): void {
  cache.clear();
}
