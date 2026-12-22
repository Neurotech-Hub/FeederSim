/**
 * Hybrid validation, stage 3: frictionless force balance.
 *
 * A 0.300 mm sphere is held in the converging channel by a piston load.
 * The channel contacts are frictionless. The quasi-static contact analyzer
 * computes the floor and ceiling reactions, which are compared with the
 * analytical equilibrium, including the amplification caused by the shallow wedge.
 */
import fs from "node:fs";
import path from "node:path";
import {
  boxMesh,
  particleSurfaceContacts,
  solveEquilibrium,
  surfaceFromMesh,
  type ContactInput,
  type ParticleGeometry,
} from "../core/jamming";

const MM = 0.001;
const SPHERE_RADIUS = 0.15 * MM;
const ENTRANCE_GAP = 0.6 * MM;
const CHANNEL_LENGTH = 4 * MM;
const LOADS_N = [0.001, 0.01, 0.1, 1.1795195802051308];

function prismMesh(name: string, profile: [number, number][], z0: number, z1: number) {
  const vertices: number[] = [];
  const n = profile.length;
  for (let i = 0; i < n; i++) {
    const a = profile[i];
    const b = profile[(i + 1) % n];
    const p0 = [a[0], a[1], z0], p1 = [b[0], b[1], z0], p2 = [b[0], b[1], z1], p3 = [a[0], a[1], z1];
    vertices.push(...p0, ...p2, ...p1, ...p0, ...p3, ...p2);
  }
  for (const [z, flip] of [[z0, true], [z1, false]] as const) {
    for (let i = 1; i < n - 1; i++) {
      const a = profile[0], b = profile[i], c = profile[i + 1];
      const pa = [a[0], a[1], z], pb = [b[0], b[1], z], pc = [c[0], c[1], z];
      if (flip) vertices.push(...pa, ...pc, ...pb);
      else vertices.push(...pa, ...pb, ...pc);
    }
  }
  const indices = new Uint32Array(vertices.length / 3);
  for (let i = 0; i < indices.length; i++) indices[i] = i;
  return { vertices: new Float32Array(vertices), indices, triangleCount: indices.length / 3, name };
}

function channelSurface(minGap: number) {
  const thickness = 1 * MM;
  const zHalf = 2 * MM;
  const meshes = [boxMesh("floor", [-3 * MM, -thickness, -zHalf], [7 * MM, 0, zHalf])];
  const profile: [number, number][] = [
    [-3 * MM, ENTRANCE_GAP],
    [0, ENTRANCE_GAP],
    [CHANNEL_LENGTH, minGap],
    [7 * MM, minGap],
    [7 * MM, ENTRANCE_GAP + thickness],
    [-3 * MM, ENTRANCE_GAP + thickness],
  ];
  meshes.push(prismMesh("ceiling", [...profile].reverse(), -zHalf, zHalf));
  for (const sign of [-1, 1]) {
    meshes.push(boxMesh(`side-${sign}`, [-3 * MM, -thickness, Math.min(sign * 0.25 * MM, sign * 1.25 * MM)], [7 * MM, 2 * MM, Math.max(sign * 0.25 * MM, sign * 1.25 * MM)]));
  }
  return surfaceFromMesh("channel", "hopper", meshes, 0, { kind: "fixed" }, 0.0005);
}

function sphereAt(x: number, y: number): ParticleGeometry {
  return {
    id: 0,
    kind: "sphere",
    position: [x, y, 0],
    rotation: [0, 0, 0, 1],
    spheres: new Float32Array([0, 0, 0, SPHERE_RADIUS]),
    massKg: 1.1755102040816322e-8,
  };
}

const results = [];
const started = performance.now();
for (const minGapMm of [0.132, 0.2, 0.25]) {
  const minGap = minGapMm * MM;
  const slope = (ENTRANCE_GAP - minGap) / CHANNEL_LENGTH;
  const alpha = Math.atan(slope);
  const surface = channelSurface(minGap);
  // Place the sphere where it touches the floor and the inclined ceiling.
  const normalFactor = Math.hypot(1, slope);
  const gapAtContact = SPHERE_RADIUS + SPHERE_RADIUS * normalFactor;
  const x = (ENTRANCE_GAP - gapAtContact) / slope;
  const particle = sphereAt(x, SPHERE_RADIUS);
  const contacts: ContactInput[] = particleSurfaceContacts(particle, surface, 2e-6).contacts
    .filter((contact) => Math.abs(contact.normal[2]) < 0.5)
    .map((contact) => ({ ...contact, friction: 0, particle: 0 }));

  for (const loadN of LOADS_N) {
    for (const gravity of [0, 9.81]) {
      const equilibrium = solveEquilibrium({
        bodies: [{ id: 0, center: particle.position, massKg: particle.massKg, externalForce: [loadN, 0, 0] }],
        contacts,
        gravity: [0, -gravity, 0],
        drumAxis: [0, 0, 1],
        drumPivot: [0, 0, 0],
        rotationDirection: 1,
        availableTorqueNm: loadN * 0.007,
      });
      const weight = particle.massKg * gravity;
      const analyticalCeiling = loadN / Math.sin(alpha);
      const analyticalFloor = analyticalCeiling * Math.cos(alpha) + weight;
      let ceiling = 0;
      let floor = 0;
      let tangential = 0;
      for (const force of equilibrium.contacts) {
        tangential = Math.max(tangential, force.tangentialForceN);
        if (force.contact.normal[1] > 0.5) floor += force.normalForceN;
        else if (force.contact.normal[1] < -0.5) ceiling += force.normalForceN;
      }
      const ceilingError = Math.abs(ceiling - analyticalCeiling) / analyticalCeiling;
      const floorError = Math.abs(floor - analyticalFloor) / analyticalFloor;
      const passed = equilibrium.feasible && ceilingError <= 0.05 && floorError <= 0.05 && tangential <= 1e-9 * Math.max(1, loadN);
      results.push({
        minimumGapMm: minGapMm,
        wedgeAngleDeg: (alpha * 180) / Math.PI,
        appliedLoadN: loadN,
        gravityMPerS2: gravity,
        sphereXMm: x / MM,
        contacts: contacts.map((contact) => ({
          normal: contact.normal,
          clearanceUm: contact.clearance * 1e6,
          friction: contact.friction,
        })),
        feasible: equilibrium.feasible,
        analyzerCeilingForceN: ceiling,
        analyticalCeilingForceN: analyticalCeiling,
        ceilingRelativeError: ceilingError,
        analyzerFloorForceN: floor,
        analyticalFloorForceN: analyticalFloor,
        floorRelativeError: floorError,
        ceilingAmplification: ceiling / loadN,
        analyticalAmplification: 1 / Math.sin(alpha),
        maximumTangentialForceN: tangential,
        forceResidualN: equilibrium.forceResidualN,
        passed,
      });
    }
  }
}

const passed = results.every((result) => result.passed);
const report = {
  generated: new Date().toISOString(),
  stage: 3,
  passed,
  description: "Frictionless quasi-static force balance of a sphere in the converging channel, compared with analytical equilibrium.",
  acceptance: "Floor and ceiling reactions agree with the frictionless analytical equilibrium within 5%, including the amplification of the applied load by the shallow wedge. Tangential contact forces are zero.",
  runtimeMs: performance.now() - started,
  results,
};
const outDir = path.resolve("results/jamming/hybrid");
fs.mkdirSync(outDir, { recursive: true });
fs.writeFileSync(path.join(outDir, "stage-3.json"), JSON.stringify(report, null, 2));
for (const r of results) {
  console.log([
    `gap ${r.minimumGapMm} mm`,
    `angle ${r.wedgeAngleDeg.toFixed(3)}°`,
    `load ${r.appliedLoadN} N`,
    `gravity ${r.gravityMPerS2}`,
    `ceiling ${r.analyzerCeilingForceN.toExponential(4)} vs ${r.analyticalCeilingForceN.toExponential(4)} N`,
    `floor ${r.analyzerFloorForceN.toExponential(4)} vs ${r.analyticalFloorForceN.toExponential(4)} N`,
    `amplification ${r.ceilingAmplification.toFixed(3)} vs ${r.analyticalAmplification.toFixed(3)}`,
    `error ${(100 * Math.max(r.ceilingRelativeError, r.floorRelativeError)).toFixed(3)}%`,
    `tangential ${r.maximumTangentialForceN.toExponential(2)} N`,
    `contacts ${r.contacts.length}`,
    r.passed ? "passed" : "failed",
  ].join(" | "));
}
console.log(`stage 3 passed: ${passed} | runtime ${report.runtimeMs.toFixed(0)} ms`);
if (!passed) process.exitCode = 1;
