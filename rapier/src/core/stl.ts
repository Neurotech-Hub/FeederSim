import type { MeshData } from "./types";

const unitScale = { mm: 0.001, m: 1, in: 0.0254 } as const;

export function parseStl(buffer: ArrayBuffer, name: string, units: keyof typeof unitScale = "mm"): MeshData {
  const scale = unitScale[units];
  const view = new DataView(buffer);
  const bytes = new Uint8Array(buffer);
  if (buffer.byteLength >= 84) {
    const count = view.getUint32(80, true);
    if (84 + count * 50 === buffer.byteLength) {
      const vertices = new Float32Array(count * 9);
      const indices = new Uint32Array(count * 3);
      for (let i = 0; i < count; i++) {
        const offset = 84 + i * 50 + 12;
        for (let j = 0; j < 9; j++) vertices[i * 9 + j] = view.getFloat32(offset + j * 4, true) * scale;
        indices[i * 3] = i * 3;
        indices[i * 3 + 1] = i * 3 + 1;
        indices[i * 3 + 2] = i * 3 + 2;
      }
      return { vertices, indices, triangleCount: count, name };
    }
  }
  const text = new TextDecoder().decode(bytes);
  if (!/^\s*solid/i.test(text)) throw new Error(`${name} is not a recognized binary or ASCII STL file.`);
  const values: number[] = [];
  const re = /vertex\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)/g;
  let match: RegExpExecArray | null;
  while ((match = re.exec(text))) {
    values.push(Number(match[1]) * scale, Number(match[2]) * scale, Number(match[3]) * scale);
  }
  if (values.length === 0 || values.length % 9 !== 0) throw new Error(`${name} contains no complete STL triangles.`);
  const vertices = new Float32Array(values);
  const indices = new Uint32Array(values.length / 3);
  for (let i = 0; i < indices.length; i++) indices[i] = i;
  return { vertices, indices, triangleCount: indices.length / 3, name };
}

export interface MeshBounds {
  min: [number, number, number];
  max: [number, number, number];
  size: [number, number, number];
}

export function meshBounds(mesh: MeshData): MeshBounds {
  const min: [number, number, number] = [Infinity, Infinity, Infinity];
  const max: [number, number, number] = [-Infinity, -Infinity, -Infinity];
  for (let i = 0; i < mesh.vertices.length; i += 3) {
    for (let k = 0; k < 3; k++) {
      min[k] = Math.min(min[k], mesh.vertices[i + k]);
      max[k] = Math.max(max[k], mesh.vertices[i + k]);
    }
  }
  return { min, max, size: [max[0] - min[0], max[1] - min[1], max[2] - min[2]] };
}

export function signedVolume(mesh: MeshData): number {
  const v = mesh.vertices;
  let volume = 0;
  for (let i = 0; i < v.length; i += 9) {
    const ax = v[i], ay = v[i + 1], az = v[i + 2];
    const bx = v[i + 3], by = v[i + 4], bz = v[i + 5];
    const cx = v[i + 6], cy = v[i + 7], cz = v[i + 8];
    volume += ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx);
  }
  return volume / 6;
}

/** Weld coincident STL vertices so triangle edges can be shared. */
export function weldMesh(mesh: MeshData): { vertices: Float32Array; indices: Uint32Array } {
  const map = new Map<string, number>();
  const vertices: number[] = [];
  const indices = new Uint32Array(mesh.vertices.length / 3);
  for (let i = 0; i < mesh.vertices.length; i += 3) {
    const x = mesh.vertices[i], y = mesh.vertices[i + 1], z = mesh.vertices[i + 2];
    const key = `${Math.round(x * 1e8)},${Math.round(y * 1e8)},${Math.round(z * 1e8)}`;
    let index = map.get(key);
    if (index === undefined) {
      index = vertices.length / 3;
      map.set(key, index);
      vertices.push(x, y, z);
    }
    indices[i / 3] = index;
  }
  return { vertices: new Float32Array(vertices), indices };
}

export function meshQuality(mesh: MeshData) {
  const welded = weldMesh(mesh);
  const edges = new Map<string, number>();
  let degenerate = 0;
  const v = welded.vertices;
  for (let t = 0; t < welded.indices.length; t += 3) {
    const ids = [welded.indices[t], welded.indices[t + 1], welded.indices[t + 2]];
    const a = ids[0] * 3, b = ids[1] * 3, c = ids[2] * 3;
    const ux = v[b] - v[a], uy = v[b + 1] - v[a + 1], uz = v[b + 2] - v[a + 2];
    const wx = v[c] - v[a], wy = v[c + 1] - v[a + 1], wz = v[c + 2] - v[a + 2];
    const area2 = Math.hypot(uy * wz - uz * wy, uz * wx - ux * wz, ux * wy - uy * wx);
    if (area2 < 1e-18 || ids[0] === ids[1] || ids[1] === ids[2] || ids[0] === ids[2]) degenerate++;
    for (let e = 0; e < 3; e++) {
      const p = ids[e], q = ids[(e + 1) % 3];
      const key = p < q ? `${p}_${q}` : `${q}_${p}`;
      edges.set(key, (edges.get(key) ?? 0) + 1);
    }
  }
  let boundaryEdges = 0;
  let nonManifoldEdges = 0;
  for (const count of edges.values()) {
    if (count === 1) boundaryEdges++;
    else if (count > 2) nonManifoldEdges++;
  }
  return {
    triangles: mesh.triangleCount,
    uniqueVertices: welded.vertices.length / 3,
    degenerateTriangles: degenerate,
    boundaryEdges,
    nonManifoldEdges,
    closed: boundaryEdges === 0 && nonManifoldEdges === 0,
    signedVolumeMm3: signedVolume(mesh) * 1e9,
  };
}

/** Disk made of triangles, used to close the axial openings left by the absent motor and bearing. */
export function diskMesh(name: string, z: number, radius: number, segments = 64): MeshData {
  const vertices = new Float32Array(segments * 9);
  const indices = new Uint32Array(segments * 3);
  for (let i = 0; i < segments; i++) {
    const a0 = (i / segments) * Math.PI * 2;
    const a1 = ((i + 1) / segments) * Math.PI * 2;
    const o = i * 9;
    vertices.set([0, 0, z, radius * Math.cos(a0), radius * Math.sin(a0), z, radius * Math.cos(a1), radius * Math.sin(a1), z], o);
    indices[i * 3] = i * 3;
    indices[i * 3 + 1] = i * 3 + 1;
    indices[i * 3 + 2] = i * 3 + 2;
  }
  return { vertices, indices, triangleCount: segments, name };
}
