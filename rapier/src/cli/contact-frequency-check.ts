/**
 * Contact-frequency check with the loaded primitive used by the jamming work:
 * a 0.3 mm debris-density sphere pressed with RigidBody.addForce() against a
 * triangle-mesh blocker, as the hopper is in production. The same sphere and
 * load are run against a fixed, a stationary kinematic, and a fully locked
 * dynamic blocker at two widely separated contact natural frequencies.
 *
 * The script also builds DispenserSimulation with the Failure Mode settings the
 * browser worker uses and reports the softness stored in that world, with the
 * body type of the hopper and the drum.
 *
 *   npx tsx src/cli/contact-frequency-check.ts [--out results/pinch/contact-frequency-check.json]
 */
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import RAPIER from "@dimforge/rapier3d-compat";
import { DispenserSimulation, initRapier } from "../core/simulation";
import { boxMesh } from "../core/jamming/geometry";
import { browserParams } from "./architecture-benchmark";

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "../..");
const MM = 0.001;
const RADIUS = 0.15 * MM;
const RAMP_S = 0.2;
const HOLD_S = 0.3;
const EQUILIBRIUM_S = 0.1;
const FREQUENCIES_HZ = [30, 8000];
// The sphere weighs about 0.1 µN. Loads span its weight up to the wedge load used by the pinch fixture.
const PRIMITIVES = {
  "debris-sphere": { loadsN: [1e-7, 1e-6, 1e-5, 1e-4, 0.001, 0.1, 1.18] },
  "cuboid-1g": { loadsN: [0.001, 0.1, 1.18] },
} as const;
type Primitive = keyof typeof PRIMITIVES;

type BlockerKind = "fixed" | "kinematic" | "locked-dynamic";

function arg(name: string, fallback?: string) {
  const i = process.argv.indexOf(`--${name}`);
  return i >= 0 ? process.argv[i + 1] : fallback;
}

function softness(world: RAPIER.World) {
  // Layout of the serialized IntegrationParameters in rapier3d-compat 0.21.0.
  const snap = world.takeSnapshot();
  const view = new DataView(snap.buffer, snap.byteOffset, snap.byteLength);
  return {
    contactNaturalFrequencyHz: view.getFloat32(20, true),
    contactDampingRatio: view.getFloat32(24, true),
    staticContactNaturalFrequencyHz: view.getFloat32(28, true),
    staticContactDampingRatio: view.getFloat32(32, true),
  };
}

function groups(membership: number, filter: number): number {
  return (((membership & 0xffff) << 16) | (filter & 0xffff)) >>> 0;
}

function run(primitive: Primitive, kind: BlockerKind, loadN: number, frequencyHz: number, production: ReturnType<typeof browserParams>["params"]) {
  const p = production;
  const world = new RAPIER.World({ x: 0, y: 0, z: 0 });
  world.lengthUnit = p.lengthUnitM;
  world.timestep = p.timestepS;
  world.numSolverIterations = p.solverIterations;
  world.numInternalPgsIterations = p.internalPgsIterations;
  world.integrationParameters.normalizedAllowedLinearError = p.normalizedAllowedLinearError;
  world.integrationParameters.normalizedPredictionDistance = 0.002;
  world.integrationParameters.contact_natural_frequency = frequencyHz;
  world.maxCcdSubsteps = p.ccd ? 2 : 0;
  const stored = softness(world);
  const events = new RAPIER.EventQueue(true);

  const BLOCKER = 0x0001;
  const SPHERE = 0x0004;
  const blockerDesc =
    kind === "fixed"
      ? RAPIER.RigidBodyDesc.fixed()
      : kind === "kinematic"
        ? RAPIER.RigidBodyDesc.kinematicPositionBased()
        : RAPIER.RigidBodyDesc.dynamic().enabledTranslations(false, false, false).enabledRotations(false, false, false).setCanSleep(false);
  const blocker = world.createRigidBody(blockerDesc);
  const mesh = boxMesh("blocker", [0, -1 * MM, -1 * MM], [2 * MM, 1 * MM, 1 * MM]);
  const housingFriction = Math.max(0, 2 * p.frictionPelletHousing - p.frictionPelletPellet);
  const blockerCollider = world.createCollider(
    RAPIER.ColliderDesc.trimesh(mesh.vertices, mesh.indices, RAPIER.TriMeshFlags.FIX_INTERNAL_EDGES)
      .setMass(0.001)
      .setFriction(housingFriction)
      .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Average)
      .setActiveEvents(RAPIER.ActiveEvents.CONTACT_FORCE_EVENTS)
      .setContactForceEventThreshold(0)
      .setCollisionGroups(groups(BLOCKER, SPHERE)),
    blocker,
  );

  // Debris density as DispenserSimulation computes it for a single-sphere fragment.
  const pelletVolume = Math.PI * ((p.pelletDiameterMm * MM) / 2) ** 2 * p.pelletHeightMm * MM;
  const isSphere = primitive === "debris-sphere";
  const massKg = isSphere ? (p.pelletMassKg / pelletVolume) * (4 / 3) * Math.PI * RADIUS ** 3 : 0.001;
  const halfExtent = isSphere ? RADIUS : 1 * MM;
  const gap = 0.005 * MM;
  const sphere = world.createRigidBody(
    RAPIER.RigidBodyDesc.dynamic()
      .setTranslation(-halfExtent - gap, 0, 0)
      .enabledTranslations(true, false, false)
      .enabledRotations(false, false, false)
      .setCcdEnabled(p.ccd)
      .setCanSleep(false),
  );
  const sphereCollider = world.createCollider(
    (isSphere ? RAPIER.ColliderDesc.ball(RADIUS) : RAPIER.ColliderDesc.cuboid(halfExtent, 0.5 * MM, 0.5 * MM))
      .setMass(massKg)
      .setFriction(p.frictionDebris)
      .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Average)
      .setActiveEvents(RAPIER.ActiveEvents.CONTACT_FORCE_EVENTS)
      .setContactForceEventThreshold(0)
      .setCollisionGroups(groups(SPHERE, BLOCKER)),
    sphere,
  );

  const steps = Math.round((RAMP_S + HOLD_S) / p.timestepS);
  const eqSteps = Math.round(EQUILIBRIUM_S / p.timestepS);
  let maxOverlap = 0;
  let eqOverlap = 0;
  let eqForce = 0;
  let unstable = false;
  for (let step = 1; step <= steps; step++) {
    const t = step * p.timestepS;
    sphere.resetForces(true);
    sphere.addForce({ x: loadN * Math.min(1, t / RAMP_S), y: 0, z: 0 }, true);
    if (kind === "kinematic") blocker.setNextKinematicTranslation({ x: 0, y: 0, z: 0 });
    world.step(events);
    let force = 0;
    events.drainContactForceEvents((event) => {
      const h = [event.collider1(), event.collider2()];
      if (h.includes(blockerCollider.handle) && h.includes(sphereCollider.handle)) force += event.totalForceMagnitude();
    });
    const x = sphere.translation().x;
    if (!Number.isFinite(x)) {
      unstable = true;
      break;
    }
    const overlap = Math.max(0, x + halfExtent);
    maxOverlap = Math.max(maxOverlap, overlap);
    if (step > steps - eqSteps) {
      eqOverlap += overlap / eqSteps;
      eqForce += force / eqSteps;
    }
  }
  const passedThrough = sphere.translation().x - halfExtent > 0;
  const result = {
    primitive,
    blocker: kind,
    blockerBodyType: blocker.bodyType(),
    frequencyHz,
    storedSoftness: stored,
    loadN,
    massKg,
    unstable,
    passedThrough,
    equilibriumOverlapUm: eqOverlap * 1e6,
    maximumOverlapUm: maxOverlap * 1e6,
    reactionN: eqForce,
    reactionFraction: eqForce / loadN,
  };
  world.free();
  events.free();
  return result;
}

function productionWorld(pairName: string, hybridJamming: boolean) {
  const { params, geometry } = browserParams(pairName, { pelletCount: 0, debrisCount: 0, hybridJamming });
  const sim = new DispenserSimulation(geometry, params);
  const hopperBody = sim.hopperColliders[0].parent();
  const out = {
    pair: pairName,
    hybridJamming,
    timestepS: params.timestepS,
    contactNaturalFrequencyParam: params.contactNaturalFrequency,
    storedSoftness: softness(sim.world),
    hopperBodyType: hopperBody?.isFixed() ? "fixed" : hopperBody?.isKinematic() ? "kinematic" : "dynamic",
    drumBodyType: sim.rotorBody.isFixed() ? "fixed" : sim.rotorBody.isKinematic() ? "kinematic" : "dynamic",
  };
  sim.free();
  return out;
}

async function main() {
  await initRapier();
  const pkg = JSON.parse(fs.readFileSync(path.join(root, "node_modules/@dimforge/rapier3d-compat/package.json"), "utf8"));
  const { params } = browserParams("Failure Mode", { pelletCount: 0, debrisCount: 0 });
  const results = [];
  for (const primitive of Object.keys(PRIMITIVES) as Primitive[]) {
    for (const frequencyHz of FREQUENCIES_HZ) {
      for (const kind of ["fixed", "kinematic", "locked-dynamic"] as BlockerKind[]) {
        for (const loadN of PRIMITIVES[primitive].loadsN) results.push(run(primitive, kind, loadN, frequencyHz, params));
      }
    }
  }
  const report = {
    generated: new Date().toISOString(),
    rapierPackage: `${pkg.name}@${pkg.version}`,
    description:
      "0.3 mm debris-density sphere loaded with addForce against a trimesh blocker (fixed, stationary kinematic, locked dynamic), Failure Mode production integration settings, gravity off, no joints.",
    settings: {
      timestepS: params.timestepS,
      solverIterations: params.solverIterations,
      internalPgsIterations: params.internalPgsIterations,
      lengthUnitM: params.lengthUnitM,
      allowedLinearErrorUm: params.normalizedAllowedLinearError * params.lengthUnitM * 1e6,
      rampS: RAMP_S,
      holdS: HOLD_S,
    },
    production: [productionWorld("Failure Mode", false), productionWorld("Failure Mode", true), productionWorld("Crowned - Loose Fit", false)],
    results,
  };
  const out = arg("out", path.join(root, "results/pinch/contact-frequency-check.json"))!;
  fs.mkdirSync(path.dirname(out), { recursive: true });
  fs.writeFileSync(out, JSON.stringify(report, null, 2) + "\n");
  console.log(`${report.rapierPackage}`);
  for (const w of report.production) console.log(`production ${w.pair} hybrid=${w.hybridJamming}: dt ${w.timestepS}, stored contact ${w.storedSoftness.contactNaturalFrequencyHz} Hz, static ${w.storedSoftness.staticContactNaturalFrequencyHz} Hz, hopper ${w.hopperBodyType}, drum ${w.drumBodyType}`);
  for (const r of results) {
    console.log(
      `${r.primitive.padEnd(13)} | ${String(r.frequencyHz).padStart(5)} Hz | ${r.blocker.padEnd(14)} | ${r.loadN} N | eq overlap ${r.equilibriumOverlapUm.toFixed(3)} µm | max ${r.maximumOverlapUm.toFixed(3)} µm | reaction ${(r.reactionFraction * 100).toFixed(2)}% | ${r.unstable ? "UNSTABLE" : r.reactionFraction < 0.5 ? "passed through" : r.passedThrough ? "held, fully embedded" : "held"}`,
    );
  }
}

void main();
