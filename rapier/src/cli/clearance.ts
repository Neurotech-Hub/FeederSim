import crypto from "node:crypto";
import fs from "node:fs";
import path from "node:path";
import { checkRotationalClearance, type ClearanceReport } from "../core/clearance";
import { defaultParams } from "../core/params";
import { diskMesh, parseStl } from "../core/stl";
import type { MeshData, Vec3 } from "../core/types";

/**
 * Checks drum-to-hopper geometric clearance through a full rotation for every
 * Hopper and Drum pair in ../3d. Results are cached by the hashes of the STL files
 * and the pair settings, so unchanged pairs are not recomputed. A pair whose files
 * change is checked again.
 *
 * Writes results/clearance/clearance.json and dist/parts/clearance.json when dist exists.
 * Exits with status 1 if any pair intersects or its clearance cannot be confirmed.
 */

const root = path.resolve(path.dirname(new URL(import.meta.url).pathname), "../..");
const projectRoot = path.resolve(root, "..");
const partsRoot = path.join(projectRoot, "3d");
const outDir = path.join(root, "results", "clearance");
const cacheDir = path.join(outDir, "cache");
fs.mkdirSync(cacheDir, { recursive: true });

interface PairFiles {
  id: string;
  name: string;
  drum: string;
  hopper: string;
  rotorCollider: string | null;
  settings: Record<string, unknown>;
}

function slug(name: string) {
  return name.toLowerCase().replace(/[^a-z0-9]+/g, "-").replace(/^-|-$/g, "") || "pair";
}

function discover(): PairFiles[] {
  const pairs: PairFiles[] = [];
  for (const entry of fs.readdirSync(partsRoot, { withFileTypes: true })) {
    if (!entry.isDirectory() || entry.name === "collision") continue;
    const folder = path.join(partsRoot, entry.name);
    const configPath = path.join(folder, "pair.json");
    const config = fs.existsSync(configPath) ? JSON.parse(fs.readFileSync(configPath, "utf8")) : {};
    const drum = path.join(folder, typeof config.drum === "string" ? config.drum : "Drum.stl");
    const hopper = path.join(folder, typeof config.hopper === "string" ? config.hopper : "Hopper.stl");
    if (!fs.existsSync(drum) || !fs.existsSync(hopper)) continue;
    const collider = typeof config.rotorColliderFile === "string" ? path.join(folder, config.rotorColliderFile) : null;
    pairs.push({
      id: slug(entry.name),
      name: typeof config.name === "string" && config.name.trim() ? config.name : entry.name,
      drum,
      hopper,
      rotorCollider: collider && fs.existsSync(collider) ? collider : null,
      settings: config.settings && typeof config.settings === "object" ? config.settings : {},
    });
  }
  return pairs.sort((a, b) => a.name.localeCompare(b.name));
}

function readMesh(file: string): { mesh: MeshData; hash: string } {
  const bytes = fs.readFileSync(file);
  const buffer = bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer;
  return { mesh: parseStl(buffer, path.basename(file), "mm"), hash: crypto.createHash("sha256").update(bytes).digest("hex") };
}

const force = process.argv.includes("--force");
const results: Record<string, unknown>[] = [];
let failed = false;

for (const pair of discover()) {
  const drum = readMesh(pair.drum);
  const hopper = readMesh(pair.hopper);
  const collider = pair.rotorCollider ? readMesh(pair.rotorCollider) : null;
  const axis = (Array.isArray(pair.settings.rotorAxis) ? pair.settings.rotorAxis : defaultParams.rotorAxis) as Vec3;
  const pivotMm = (Array.isArray(pair.settings.rotorPivotMm) ? pair.settings.rotorPivotMm : defaultParams.rotorPivotMm) as Vec3;
  const closeAxialEnds = typeof pair.settings.closeAxialEnds === "boolean" ? pair.settings.closeAxialEnds : defaultParams.closeAxialEnds;
  const key = crypto
    .createHash("sha256")
    .update(JSON.stringify({ version: 2, drum: drum.hash, hopper: hopper.hash, collider: collider?.hash ?? null, axis, pivotMm, closeAxialEnds }))
    .digest("hex");
  const cacheFile = path.join(cacheDir, `${pair.id}-${key}.json`);

  let report: { drum: ClearanceReport; collisionMesh: ClearanceReport | null };
  let cached = false;
  if (!force && fs.existsSync(cacheFile)) {
    report = JSON.parse(fs.readFileSync(cacheFile, "utf8"));
    cached = true;
  } else {
    const extraHousing = closeAxialEnds ? [diskMesh("bearing_end_closure", -0.031, 0.0066), diskMesh("motor_end_closure", 0.0289, 0.0082)] : [];
    const options = { axis, pivotM: [pivotMm[0] / 1000, pivotMm[1] / 1000, pivotMm[2] / 1000] as Vec3, extraHousing };
    report = {
      drum: checkRotationalClearance(drum.mesh, hopper.mesh, options),
      collisionMesh: collider ? checkRotationalClearance(collider.mesh, hopper.mesh, options) : null,
    };
    fs.writeFileSync(cacheFile, JSON.stringify(report));
  }

  const clear = report.drum.clear && (report.collisionMesh?.clear ?? true);
  if (!clear) failed = true;
  const summary = {
    id: pair.id,
    name: pair.name,
    drumSha256: drum.hash,
    hopperSha256: hopper.hash,
    rotorColliderSha256: collider?.hash ?? null,
    axis,
    pivotMm,
    axialClosuresIncluded: closeAxialEnds,
    clear,
    minimumDistanceMm: report.drum.minimumDistanceMm,
    minimumDistanceAngleDeg: report.drum.minimumDistanceAngleDeg,
    minimumDistanceLocationMm: report.drum.minimumDistanceLocationMm,
    anglesChecked: report.drum.anglesChecked,
    anglesWithIntersection: report.drum.anglesWithIntersection,
    anglesWithContainment: report.drum.anglesWithContainment,
    unresolvedIntervals: report.drum.unresolvedIntervals,
    collisionMesh: report.collisionMesh
      ? {
          clear: report.collisionMesh.clear,
          minimumDistanceMm: report.collisionMesh.minimumDistanceMm,
          anglesWithIntersection: report.collisionMesh.anglesWithIntersection,
          anglesWithContainment: report.collisionMesh.anglesWithContainment,
        }
      : null,
    cached,
    durationMs: report.drum.durationMs,
  };
  results.push(summary);
  console.log(
    `${clear ? "CLEAR" : "INTERFERENCE OR UNCONFIRMED"}  ${pair.name}: minimum clearance ${report.drum.minimumDistanceMm.toFixed(4)} mm at ${report.drum.minimumDistanceAngleDeg}°, ` +
      `${report.drum.anglesChecked} angles checked, intersecting angles: ${report.drum.anglesWithIntersection.length ? report.drum.anglesWithIntersection.join(", ") : "none"}, ` +
      `containment angles: ${report.drum.anglesWithContainment.length ? report.drum.anglesWithContainment.join(", ") : "none"}, unresolved intervals: ${report.drum.unresolvedIntervals}` +
      `${cached ? " (cached)" : ` (${report.drum.durationMs} ms)`}`,
  );
}

const output = {
  generated: new Date().toISOString(),
  method:
    "Triangle-mesh intersection, coplanar overlap, solid containment, and surface distance between the drum and hopper, sampled through a full 360° rotation. Intervals between samples are accepted when the sampled clearance exceeds the greatest distance the drum surface can move within the interval; otherwise the interval is subdivided.",
  passed: !failed,
  pairs: results,
};
fs.writeFileSync(path.join(outDir, "clearance.json"), JSON.stringify(output, null, 2));
const distParts = path.join(root, "dist", "parts");
if (fs.existsSync(distParts)) fs.writeFileSync(path.join(distParts, "clearance.json"), JSON.stringify(output, null, 2));
console.log(`Clearance report: ${path.join(outDir, "clearance.json")}`);
if (failed) process.exitCode = 1;
