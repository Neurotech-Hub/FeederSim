/**
 * Isolated check of the earlier convex-hull versus trimesh containment problem, run before any
 * bulk use of angular fragments in Rapier.
 *
 * An irregular debris fragment is built two ways from the same seed, as DispenserSimulation
 * builds them: a Rapier convex hull of irregularFragmentPoints, and the default compound of
 * separate ball colliders from irregularFragmentSpheres. Each is dropped onto a fixed 2 mm
 * trimesh slab with the housing material, settled, then pressed into it with a ramped load.
 * The world uses the Failure Mode integration settings.
 *
 * Fails if a hull escapes (centre of mass below the slab surface) where the sphere compound of
 * the same fragment stays contained, or if the hull's penetration under load is above 10 µm and
 * more than twice the compound's.
 *
 *   npx tsx src/cli/pinch-hull-containment.ts [--out results/pinch/gate-a/hull-containment.json]
 */
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import RAPIER from "@dimforge/rapier3d-compat";
import { initRapier } from "../core/simulation";
import { boxMesh } from "../core/jamming/geometry";
import { Rng, rotateByQuat } from "../core/math";
import { irregularFragmentPoints, irregularFragmentSpheres } from "../core/shapes";
import type { Quat, Vec3 } from "../core/types";
import { browserParams } from "./architecture-benchmark";

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "../..");
const MM = 0.001;
const SIZES_MM = [0.3, 0.8, 1.5];
const SEEDS = [1, 2, 3];
/** Gravity alone, then extra load from about ten fragment weights up to a light pellet pile. */
const LOADS_N = [0, 1e-6, 1e-5, 1e-4, 1e-3];
const DROP_CLEARANCE = 0.3 * MM;
const SETTLE_S = 0.15;
const RAMP_S = 0.05;
const HOLD_S = 0.15;
const PENETRATION_LIMIT_UM = 10;

type Shape = "convex-hull" | "sphere-compound";

function arg(name: string, fallback?: string) {
  const i = process.argv.indexOf(`--${name}`);
  return i >= 0 ? process.argv[i + 1] : fallback;
}

function runCase(p: ReturnType<typeof browserParams>["params"], sizeMm: number, seed: number, shape: Shape, loadN: number) {
  const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
  world.lengthUnit = p.lengthUnitM;
  world.timestep = p.timestepS;
  world.numSolverIterations = p.solverIterations;
  world.numInternalPgsIterations = p.internalPgsIterations;
  world.integrationParameters.normalizedAllowedLinearError = p.normalizedAllowedLinearError;
  world.integrationParameters.normalizedPredictionDistance = 0.002;
  world.integrationParameters.contact_natural_frequency = p.contactNaturalFrequency;
  world.maxCcdSubsteps = p.ccd ? 2 : 0;

  const slab = boxMesh("slab", [-5 * MM, -2 * MM, -5 * MM], [5 * MM, 0, 5 * MM]);
  world.createCollider(
    RAPIER.ColliderDesc.trimesh(slab.vertices, slab.indices, RAPIER.TriMeshFlags.FIX_INTERNAL_EDGES)
      .setFriction(Math.max(0, 2 * p.frictionPelletHousing - p.frictionPelletPellet))
      .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Average)
      .setRestitution(Math.max(0, 2 * p.restitutionPelletHopper - p.restitutionPelletPellet))
      .setRestitutionCombineRule(RAPIER.CoefficientCombineRule.Average),
    world.createRigidBody(RAPIER.RigidBodyDesc.fixed()),
  );

  // Same draw order as DispenserSimulation's debrisSpec: hull points, then spheres, from one generator.
  const rng = new Rng(seed);
  const size = sizeMm * MM;
  const hull = irregularFragmentPoints(size, rng);
  const spheres = irregularFragmentSpheres(size, rng);
  const rotation = rng.quaternion() as Quat;
  let volume = 0;
  for (const s of spheres) volume += (4 / 3) * Math.PI * s.radius ** 3;
  if (spheres.length > 1) volume *= 0.7;
  const pelletVolume = Math.PI * ((p.pelletDiameterMm * MM) / 2) ** 2 * p.pelletHeightMm * MM;
  const massKg = (p.pelletMassKg / pelletVolume) * volume;

  const lowestPoint = (position: Vec3, q: Quat) => {
    let lowest = Infinity;
    if (shape === "convex-hull") {
      for (let i = 0; i < hull.length; i += 3) lowest = Math.min(lowest, position[1] + rotateByQuat(q, [hull[i], hull[i + 1], hull[i + 2]])[1]);
    } else {
      for (const s of spheres) lowest = Math.min(lowest, position[1] + rotateByQuat(q, s.center)[1] - s.radius);
    }
    return lowest;
  };
  const startY = DROP_CLEARANCE - lowestPoint([0, 0, 0], rotation);
  const body = world.createRigidBody(
    RAPIER.RigidBodyDesc.dynamic()
      .setTranslation(0, startY, 0)
      .setRotation({ x: rotation[0], y: rotation[1], z: rotation[2], w: rotation[3] })
      .setLinearDamping(p.linearDamping)
      .setAngularDamping(p.angularDamping)
      .setCcdEnabled(p.ccd)
      .setCanSleep(false),
  );
  const material = (desc: RAPIER.ColliderDesc) =>
    desc
      .setFriction(p.frictionDebris)
      .setRestitution(Math.max(0, 2 * p.restitutionDebris - p.restitutionPelletPellet))
      .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Average)
      .setRestitutionCombineRule(RAPIER.CoefficientCombineRule.Average);
  if (shape === "convex-hull") {
    const desc = RAPIER.ColliderDesc.convexHull(hull);
    if (!desc) throw new Error(`convex hull failed for size ${sizeMm} seed ${seed}`);
    world.createCollider(material(desc).setMass(massKg), body);
  } else {
    const r3 = spheres.reduce((s, b) => s + b.radius ** 3, 0);
    for (const s of spheres) {
      world.createCollider(material(RAPIER.ColliderDesc.ball(s.radius).setTranslation(s.center[0], s.center[1], s.center[2]).setMass((massKg * s.radius ** 3) / r3)), body);
    }
  }

  const settleSteps = Math.round(SETTLE_S / p.timestepS);
  const loadSteps = Math.round((RAMP_S + HOLD_S) / p.timestepS);
  const holdStart = settleSteps + Math.round(RAMP_S / p.timestepS);
  let maxPenetration = 0;
  let holdPenetration = 0;
  let settlePenetration = 0;
  let escaped = false;
  let unstable = false;
  for (let step = 1; step <= settleSteps + loadSteps; step++) {
    body.resetForces(true);
    if (step > settleSteps && loadN > 0) {
      const t = (step - settleSteps) * p.timestepS;
      body.addForce({ x: 0, y: -loadN * Math.min(1, t / RAMP_S), z: 0 }, true);
    }
    world.step();
    const tr = body.translation();
    const rot = body.rotation();
    if (!Number.isFinite(tr.y)) {
      unstable = true;
      break;
    }
    const penetration = Math.max(0, -lowestPoint([tr.x, tr.y, tr.z], [rot.x, rot.y, rot.z, rot.w]));
    maxPenetration = Math.max(maxPenetration, penetration);
    if (step === settleSteps) settlePenetration = penetration;
    if (step > holdStart) holdPenetration = Math.max(holdPenetration, penetration);
    if (tr.y < 0) escaped = true;
  }
  const finalY = body.translation().y;
  world.free();
  return {
    sizeMm,
    seed,
    shape,
    loadN,
    massKg,
    weightN: massKg * 9.81,
    hullPoints: hull.length / 3,
    spheres: spheres.length,
    escaped: escaped || unstable,
    unstable,
    finalCentreYMm: finalY / MM,
    settlePenetrationUm: settlePenetration * 1e6,
    holdPenetrationUm: holdPenetration * 1e6,
    maxPenetrationUm: maxPenetration * 1e6,
  };
}

/**
 * Minimal reproducer: a 0.8 mm hull dropped 0.8 mm onto a trimesh slab or a cuboid, at real size
 * and scaled 100×, with the production integration settings and with Rapier's defaults.
 */
function scaleProbe(p: ReturnType<typeof browserParams>["params"], target: "trimesh" | "cuboid", scale: number, production: boolean) {
  const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
  world.timestep = p.timestepS;
  if (production) {
    world.lengthUnit = p.lengthUnitM;
    world.numSolverIterations = p.solverIterations;
    world.integrationParameters.normalizedAllowedLinearError = p.normalizedAllowedLinearError;
    world.integrationParameters.normalizedPredictionDistance = 0.002;
    world.integrationParameters.contact_natural_frequency = p.contactNaturalFrequency;
  }
  const s = MM * scale;
  const slab = boxMesh("slab", [-5 * s, -2 * s, -5 * s], [5 * s, 0, 5 * s]);
  const fixed = world.createRigidBody(RAPIER.RigidBodyDesc.fixed());
  world.createCollider(
    target === "trimesh"
      ? RAPIER.ColliderDesc.trimesh(slab.vertices, slab.indices, RAPIER.TriMeshFlags.FIX_INTERNAL_EDGES)
      : RAPIER.ColliderDesc.cuboid(5 * s, 1 * s, 5 * s).setTranslation(0, -1 * s, 0),
    fixed,
  );
  const body = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(0, 0.8 * s, 0).setCanSleep(false));
  const collider = world.createCollider(RAPIER.ColliderDesc.convexHull(irregularFragmentPoints(0.8 * s, new Rng(1)))!.setMass(1e-8 * scale ** 3), body);
  for (let i = 0; i < 2000; i++) world.step();
  let contactPairs = 0;
  world.contactPairsWith(collider, () => contactPairs++);
  const finalY = body.translation().y / s;
  world.free();
  return { target, scale, settings: production ? "failure-mode" : "rapier-default", held: finalY > 0, finalCentreYmmEquivalent: finalY, contactPairs };
}

async function main() {
  await initRapier();
  const started = performance.now();
  const { params } = browserParams("Failure Mode", { pelletCount: 0, debrisCount: 0 });
  const probes = [];
  for (const production of [true, false]) for (const target of ["trimesh", "cuboid"] as const) for (const scale of [1, 100]) probes.push(scaleProbe(params, target, scale, production));
  const results = [];
  for (const sizeMm of SIZES_MM) for (const seed of SEEDS) for (const loadN of LOADS_N) for (const shape of ["convex-hull", "sphere-compound"] as Shape[]) results.push(runCase(params, sizeMm, seed, shape, loadN));

  const comparisons = [];
  for (const hull of results.filter((r) => r.shape === "convex-hull")) {
    const compound = results.find((r) => r.shape === "sphere-compound" && r.sizeMm === hull.sizeMm && r.seed === hull.seed && r.loadN === hull.loadN)!;
    const escapesWhereCompoundHolds = hull.escaped && !compound.escaped;
    const deeper = hull.holdPenetrationUm > PENETRATION_LIMIT_UM && hull.holdPenetrationUm > 2 * compound.holdPenetrationUm;
    comparisons.push({
      sizeMm: hull.sizeMm,
      seed: hull.seed,
      loadN: hull.loadN,
      hullEscaped: hull.escaped,
      compoundEscaped: compound.escaped,
      hullHoldPenetrationUm: hull.holdPenetrationUm,
      compoundHoldPenetrationUm: compound.holdPenetrationUm,
      failed: escapesWhereCompoundHolds || deeper,
    });
  }
  const passed = comparisons.every((c) => !c.failed);
  const report = {
    generated: new Date().toISOString(),
    description: "Convex hull versus sphere compound for the same irregular debris fragment, dropped onto and pressed into a fixed trimesh slab with Failure Mode integration settings.",
    acceptance: "No hull escapes where the sphere compound of the same fragment stays contained, and no hull penetration under load above 10 µm that is also more than twice the compound's.",
    settings: {
      timestepS: params.timestepS,
      solverIterations: params.solverIterations,
      internalPgsIterations: params.internalPgsIterations,
      lengthUnitM: params.lengthUnitM,
      contactNaturalFrequencyHz: params.contactNaturalFrequency,
      ccd: params.ccd,
      slabThicknessMm: 2,
      dropClearanceMm: DROP_CLEARANCE / MM,
      settleS: SETTLE_S,
      rampS: RAMP_S,
      holdS: HOLD_S,
    },
    passed,
    runtimeS: (performance.now() - started) / 1000,
    scaleProbe: probes,
    comparisons,
    results,
  };
  const out = path.resolve(root, arg("out", "results/pinch/gate-a/hull-containment.json")!);
  fs.mkdirSync(path.dirname(out), { recursive: true });
  fs.writeFileSync(out, JSON.stringify(report, null, 2) + "\n");
  for (const c of comparisons) {
    console.log(
      `${String(c.sizeMm).padEnd(4)} mm seed ${c.seed} load ${String(c.loadN).padEnd(6)} N | hull ${c.hullEscaped ? "ESCAPED" : "held"} ${c.hullHoldPenetrationUm.toFixed(2)} µm | compound ${c.compoundEscaped ? "ESCAPED" : "held"} ${c.compoundHoldPenetrationUm.toFixed(2)} µm | ${c.failed ? "FAIL" : "ok"}`,
    );
  }
  for (const probe of probes) console.log(`probe ${probe.target.padEnd(7)} ×${String(probe.scale).padEnd(3)} ${probe.settings.padEnd(14)} | ${probe.held ? "held" : "fell through"} | contact pairs ${probe.contactPairs}`);
  console.log(`hull containment ${passed ? "PASSED" : "FAILED"} | ${report.runtimeS.toFixed(1)} s`);
}

void main();
