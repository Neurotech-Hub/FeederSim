// Compares body mass, centre of mass and principal inertia for per-sphere and compound particle colliders.
// Principal moments are sorted because Rapier does not return them in a fixed axis order.
import fs from "node:fs";
import path from "node:path";
import { DispenserSimulation, initRapier } from "../../../src/core/simulation";
import { mergeParams } from "../../../src/core/params";
import { parseStl } from "../../../src/core/stl";

const load = (file: string) => {
  const bytes = fs.readFileSync(file);
  return parseStl(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer, path.basename(file), "mm");
};
const pair = JSON.parse(fs.readFileSync(path.resolve("../3d/Failure Mode/pair.json"), "utf8"));
const geometry = { rotor: load("../3d/Failure Mode/Drum.stl"), hopper: load("../3d/Failure Mode/Hopper.stl"), rotorId: "drum", hopperId: "hopper" };
await initRapier();
// Cyclic Jacobi rotations for a symmetric 3x3 matrix; returns sorted eigenvalues.
const eigenvalues = (input: number[][]) => {
  const a = input.map((row) => [...row]);
  for (let sweep = 0; sweep < 50; sweep++) {
    for (const [p, q] of [[0, 1], [0, 2], [1, 2]]) {
      if (Math.abs(a[p][q]) < 1e-30) continue;
      const theta = (a[q][q] - a[p][p]) / (2 * a[p][q]);
      const t = Math.sign(theta || 1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
      const cs = 1 / Math.sqrt(t * t + 1);
      const sn = t * cs;
      for (let k = 0; k < 3; k++) {
        const akp = a[k][p], akq = a[k][q];
        a[k][p] = cs * akp - sn * akq;
        a[k][q] = sn * akp + cs * akq;
      }
      for (let k = 0; k < 3; k++) {
        const apk = a[p][k], aqk = a[q][k];
        a[p][k] = cs * apk - sn * aqk;
        a[q][k] = sn * apk + cs * aqk;
      }
    }
  }
  return [a[0][0], a[1][1], a[2][2]].sort((p, q) => p - q);
};
const measure = (compoundColliders: "none" | "all", pelletCollider?: string) => {
  const sim = new DispenserSimulation(geometry, mergeParams({ ...pair.settings, pelletCount: 3, debrisCount: 3, seed: 1, recordReplay: false, compoundColliders, ...(pelletCollider ? { pelletCollider } : {}) }));
  return sim.particles.map((particle) => {
    const b = particle.body;
    const com = b.localCom();
    const inertia = b.principalInertia();
    const s = particle.info.spheres;
    const balls = Array.from({ length: s.length / 4 }, (_, i) => ({ c: [s[4 * i], s[4 * i + 1], s[4 * i + 2]], r: s[4 * i + 3] }));
    const r3 = balls.reduce((sum, ball) => sum + ball.r ** 3, 0);
    const m = balls.map((ball) => (b.mass() * ball.r ** 3) / r3);
    const c = [0, 1, 2].map((k) => balls.reduce((sum, ball, i) => sum + m[i] * ball.c[k], 0) / b.mass());
    const analyticTrace = balls.reduce((sum, ball, i) => sum + m[i] * (1.2 * ball.r ** 2 + 2 * ((ball.c[0] - c[0]) ** 2 + (ball.c[1] - c[1]) ** 2 + (ball.c[2] - c[2]) ** 2)), 0);
    const tensor = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
    balls.forEach((ball, i) => {
      const d = [0, 1, 2].map((k) => ball.c[k] - c[k]);
      const dd = d[0] ** 2 + d[1] ** 2 + d[2] ** 2;
      for (let p = 0; p < 3; p++) for (let q = 0; q < 3; q++) tensor[p][q] += m[i] * ((p === q ? 0.4 * ball.r ** 2 + dd : 0) - d[p] * d[q]);
    });
    return { kind: particle.info.kind, colliders: b.numColliders(), mass: b.mass(), com: [com.x, com.y, com.z], inertia: [inertia.x, inertia.y, inertia.z].sort((p, q) => p - q), analyticTrace, analytic: eigenvalues(tensor) };
  });
};
const rel = (a: number, b: number) => Math.abs(a - b) / Math.max(Math.abs(a), Math.abs(b), 1e-30);
for (const pelletCollider of [undefined, "spheres-8"]) {
  const a = measure("none", pelletCollider);
  const b = measure("all", pelletCollider);
  a.forEach((x, i) => {
    const y = b[i];
    const comErrUm = Math.hypot(...x.com.map((v, k) => v - y.com[k])) * 1e6;
    const inertiaRel = Math.max(...x.inertia.map((v, k) => rel(v, y.inertia[k])));
    console.log(`${pelletCollider ?? "spheres-38"} ${x.kind} colliders ${x.colliders}->${y.colliders} massRel ${rel(x.mass, y.mass).toExponential(2)} comErr ${comErrUm.toExponential(2)} um inertiaRel ${inertiaRel.toExponential(2)} traceVsAnalytic per-sphere ${rel(x.inertia.reduce((p, q) => p + q), x.analyticTrace).toExponential(2)} compound ${rel(y.inertia.reduce((p, q) => p + q), x.analyticTrace).toExponential(2)} momentsVsAnalytic per-sphere ${Math.max(...x.inertia.map((v, k) => rel(v, x.analytic[k]))).toExponential(2)} compound ${Math.max(...y.inertia.map((v, k) => rel(v, x.analytic[k]))).toExponential(2)}`);
  });
}
