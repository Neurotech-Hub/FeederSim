/**
 * Gate A: analytic load transmission through the pinch solver.
 *
 * Analytic surfaces only, no Rapier. A force-limited actuator (a plate on a translation
 * driver with a constant drive force) pushes a 0.300 mm sphere into the converging channel
 * of the hybrid stage-3 fixture: a frictionless 6.673° wedge with a 0.132 mm minimum gap.
 * Reactions are summed from the reported contacts and compared with the analytic
 * equilibrium. Force and moment balance are recomputed per body from those contacts.
 *
 * Controls: direct compression, a larger gap that passes, lateral escape, unload and
 * reverse release, an immovable (locked) blocker, and empty runs.
 * Fragment tests: 1, 2 and 3 angular (box) fragments with friction, each with a blocked
 * and an escapable channel, reporting residuals and stiffness sensitivity.
 *
 * Fragment runs use the ownership handoff. Every step, a load-path test decides per cluster
 * whether a compressive path runs from the actuator to the channel. Clusters with one are
 * solved by the pinch solver; the rest are released to a Rapier world with the Failure Mode
 * integration settings and materials. A solve that does not converge, or leaves more than
 * 10 µm of penetration or an unbalanced body, is not applied: the run stops as unresolved.
 * Released fragments are checked for escape, for crossing the channel walls, and for energy
 * gained beyond the actuator's work on them.
 *
 *   npx tsx src/cli/pinch-gate-a.ts [--out results/pinch/gate-a]
 */
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import RAPIER from "@dimforge/rapier3d-compat";
import { initRapier } from "../core/simulation";
import { cross, dot, quatFromAxisAngle, rotateByQuat } from "../core/math";
import type { Quat, Vec3 } from "../core/types";
import { correctPenetration } from "../core/pinch/capture";
import { solvePinchLcp } from "../core/pinch/lcp";
import { findLoadPaths, predictedBodies } from "../core/pinch/loadpath";
import { convexPolyhedron, mat3MulVec, polyhedronSignedDistance, worldInertia, type Mat3 } from "../core/pinch/shapes";
import { defaultPinchSettings, type PinchBody, type PinchDriverInput, type PinchSettings, type PinchSolveResult, type TangentialState } from "../core/pinch/solve";
import { RectSurface, type PinchDriver, type PinchSurface } from "../core/pinch/surfaces";
import { browserParams } from "./architecture-benchmark";

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "../..");
const MM = 0.001;
/** Sphere shapes are stored as float32, so the analytic setup uses the stored radius. */
const RADIUS = Math.fround(0.15 * MM);
const ENTRANCE_GAP = 0.6 * MM;
const CHANNEL_LENGTH = 4 * MM;
const THROAT_END = 7 * MM;
const MIN_GAP = 0.132 * MM;
const SPHERE_MASS = 1.1755102040816322e-8;
const DENSITY = SPHERE_MASS / ((4 / 3) * Math.PI * RADIUS ** 3);
/** The stage-3 load, the drum's stall torque over its lever arm. */
const FULL_LOAD = 1.1795195802051308;
const LOADS_N = [0.001, 0.1, FULL_LOAD];
/** Failure Mode timestep. */
const DT = 125e-6;
const G = 9.81;
const ACTUATOR_MASS = 0.01;
const PENETRATION_LIMIT = 10e-6;
const REACTION_TOLERANCE = 0.05;
const BALANCE_TOLERANCE = 1e-4;
/** Rim speed at the lever arm that turns the 34.3 mN·m torque limit into FULL_LOAD, at 15 rpm. */
const RIM_SPEED = ((15 * 2 * Math.PI) / 60) * (0.0343 / FULL_LOAD);
/** Debris against the housing averages to 0.5; debris against debris is 0.6. */
const FRAGMENT_SURFACE_FRICTION = 0.5;
const FRAGMENT_BODY_FRICTION = 0.6;

function arg(name: string, fallback?: string) {
  const i = process.argv.indexOf(`--${name}`);
  return i >= 0 ? process.argv[i + 1] : fallback;
}

const add = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const scale = (a: Vec3, s: number): Vec3 => [a[0] * s, a[1] * s, a[2] * s];
const len = (a: Vec3) => Math.hypot(a[0], a[1], a[2]);

function channel(minGap: number, friction: number, options: { ceilingHalfWidth?: number; sideWallZ?: number } = {}) {
  const slope = (ENTRANCE_GAP - minGap) / CHANNEL_LENGTH;
  const alpha = Math.atan(slope);
  const halfV = options.ceilingHalfWidth ?? Infinity;
  const surfaces: PinchSurface[] = [
    new RectSurface("floor", "hopper", friction, [2 * MM, 0, 0], [0, 1, 0], [1, 0, 0], Infinity, Infinity),
    new RectSurface("ceiling-entry", "hopper", friction, [-1.5 * MM, ENTRANCE_GAP, 0], [0, -1, 0], [1, 0, 0], 1.5 * MM, halfV),
    new RectSurface(
      "ceiling-incline",
      "hopper",
      friction,
      [CHANNEL_LENGTH / 2, (ENTRANCE_GAP + minGap) / 2, 0],
      [-Math.sin(alpha), -Math.cos(alpha), 0],
      [Math.cos(alpha), -Math.sin(alpha), 0],
      CHANNEL_LENGTH / 2 / Math.cos(alpha),
      halfV,
    ),
    new RectSurface("ceiling-throat", "hopper", friction, [(CHANNEL_LENGTH + THROAT_END) / 2, minGap, 0], [0, -1, 0], [1, 0, 0], (THROAT_END - CHANNEL_LENGTH) / 2, halfV),
  ];
  if (options.sideWallZ !== undefined) {
    for (const sign of [-1, 1]) {
      surfaces.push(new RectSurface(sign < 0 ? "side-minus" : "side-plus", "hopper", friction, [2 * MM, ENTRANCE_GAP / 2, sign * options.sideWallZ], [0, 0, -sign], [1, 0, 0], Infinity, Infinity));
    }
  }
  return { surfaces, slope, alpha };
}

function actuator(axis: Vec3, at: Vec3, friction: number) {
  const driver: PinchDriver = { kind: "translation", axis, pivot: [0, 0, 0], inertia: ACTUATOR_MASS };
  const u: Vec3 = Math.abs(axis[1]) > 0.9 ? [1, 0, 0] : [0, 1, 0];
  return { surface: new RectSurface("actuator", "actuator", friction, at, axis, u, Infinity, Infinity, driver), driver };
}

function sphereBody(id: number, position: Vec3, locked = false): PinchBody {
  const I = 0.4 * SPHERE_MASS * RADIUS * RADIUS;
  return { id, shape: { kind: "spheres", spheres: new Float32Array([0, 0, 0, RADIUS]) }, massKg: SPHERE_MASS, inertia: [I, 0, 0, 0, I, 0, 0, 0, I], position, rotation: [0, 0, 0, 1], linvel: [0, 0, 0], angvel: [0, 0, 0], locked };
}

/** Box fragment from half extents, yawed about +y. The yaw is baked into the vertices. */
function boxFragment(id: number, half: Vec3, yawDeg: number, center: Vec3): PinchBody & { analyticInertia: Vec3; half: Vec3 } {
  const q = quatFromAxisAngle([0, 1, 0], (yawDeg * Math.PI) / 180);
  const vertices: Vec3[] = [];
  for (let i = 0; i < 8; i++) vertices.push(rotateByQuat(q, [(i & 1 ? 1 : -1) * half[0], (i & 2 ? 1 : -1) * half[1], (i & 4 ? 1 : -1) * half[2]]));
  const quads = [[0, 2, 6, 4], [1, 3, 7, 5], [0, 1, 5, 4], [2, 3, 7, 6], [0, 1, 3, 2], [4, 5, 7, 6]];
  const triangles: [number, number, number][] = [];
  for (const [a, b, c, d] of quads) {
    for (const tri of [[a, b, c], [a, c, d]] as [number, number, number][]) {
      const n = cross(sub(vertices[tri[1]], vertices[tri[0]]), sub(vertices[tri[2]], vertices[tri[0]]));
      triangles.push(dot(n, vertices[tri[0]]) < 0 ? [tri[0], tri[2], tri[1]] : tri);
    }
  }
  const poly = convexPolyhedron(vertices, triangles, DENSITY, 3);
  const m = poly.massKg;
  const analyticInertia: Vec3 = [(m * (half[1] ** 2 + half[2] ** 2)) / 3, (m * (half[0] ** 2 + half[2] ** 2)) / 3, (m * (half[0] ** 2 + half[1] ** 2)) / 3];
  return { id, shape: poly.shape, massKg: m, inertia: poly.inertia, position: center, rotation: [0, 0, 0, 1], linvel: [0, 0, 0], angvel: [0, 0, 0], locked: false, analyticInertia, half };
}

function settings(gravity: number, overrides: Partial<PinchSettings> = {}): PinchSettings {
  return { ...defaultPinchSettings, dt: DT, gravity: [0, -gravity, 0], bodyFriction: 0, ...overrides };
}

interface Rig {
  bodies: PinchBody[];
  surfaces: PinchSurface[];
  driver: PinchDriver | null;
  s: number;
  v: number;
  states: TangentialState[];
  settings: PinchSettings;
  /** Speed cap for the actuator. The drive force stays limited to the commanded force. */
  maxRate?: number;
}

function rig(bodies: PinchBody[], surfaces: PinchSurface[], driver: PinchDriver | null, s: PinchSettings): Rig {
  return { bodies, surfaces, driver, s: 0, v: 0, states: [], settings: s };
}

interface Before {
  position: Vec3;
  rotation: Quat;
  linvel: Vec3;
  angvel: Vec3;
}

const snapshot = (b: PinchBody): Before => ({ position: [...b.position] as Vec3, rotation: [...b.rotation] as Quat, linvel: [...b.linvel] as Vec3, angvel: [...b.angvel] as Vec3 });

/**
 * Net force and moment on each free body from the reported contacts, gravity and inertia. A solve
 * that applies its forces at the start-of-step pose is checked at that pose.
 */
function balanceOf(r: Rig, result: PinchSolveResult & { frame?: "start" }, before: Before[]) {
  let force = 0;
  let moment = 0;
  let staticForce = 0;
  let maxContact = 0;
  for (const c of result.contacts) maxContact = Math.max(maxContact, Math.hypot(c.normalForceN, len(c.tangentialForceN)));
  r.bodies.forEach((b, i) => {
    if (b.locked) return;
    const pose = result.frame === "start" ? before[i] : b;
    let F: Vec3 = scale(r.settings.gravity, b.massKg);
    let T: Vec3 = [0, 0, 0];
    for (const c of result.contacts) {
      const f = add(scale(c.normal, c.normalForceN), c.tangentialForceN);
      const sign = c.bodyA === b.id ? 1 : c.bodyB === b.id ? -1 : 0;
      if (!sign) continue;
      F = add(F, scale(f, sign));
      T = add(T, scale(cross(sub(c.point, pose.position), f), sign));
    }
    const inertial = scale(sub(b.linvel, before[i].linvel), b.massKg / r.settings.dt);
    const angular = mat3MulVec(worldInertia(b.inertia, pose.rotation), scale(sub(b.angvel, before[i].angvel), 1 / r.settings.dt));
    const lever = b.shape.kind === "spheres" ? RADIUS : Math.max(...b.shape.vertices.map(len));
    force = Math.max(force, len(sub(F, inertial)));
    moment = Math.max(moment, len(sub(T, angular)) / lever);
    staticForce = Math.max(staticForce, len(F));
  });
  const reference = Math.max(maxContact, 1e-12);
  // Balance cannot be resolved below the solver's floating-point floor at these coordinates and stiffnesses.
  const allowed = BALANCE_TOLERANCE * reference + result.residual.roundoff;
  return {
    netForceN: force,
    netMomentOverLeverN: moment,
    staticImbalanceN: staticForce,
    relativeForce: force / reference,
    relativeMoment: moment / reference,
    roundoffN: result.residual.roundoff,
    forceBalanced: force <= allowed,
    momentBalanced: moment <= allowed,
  };
}

function step(r: Rig, driveForceN: number) {
  const before = r.bodies.map(snapshot);
  let input: PinchDriverInput | null = null;
  if (r.driver) {
    let drive = driveForceN;
    if (r.maxRate !== undefined) {
      const servo = (r.driver.inertia * (Math.sign(driveForceN) * r.maxRate - r.v)) / r.settings.dt;
      drive = Math.max(-Math.abs(driveForceN), Math.min(Math.abs(driveForceN), servo));
    }
    const rate = r.v + (drive * r.settings.dt) / r.driver.inertia;
    input = { driver: r.driver, start: r.s, proposed: r.s + rate * r.settings.dt, rate };
  }
  const started = performance.now();
  const result = solvePinchLcp(r.bodies, r.surfaces, input, r.settings, r.states);
  const solveMs = performance.now() - started;
  result.bodies.forEach((b, i) => {
    const body = r.bodies[i];
    if (body.locked) return;
    body.position = b.position;
    body.rotation = b.rotation;
    body.linvel = b.linvel;
    body.angvel = b.angvel;
  });
  if (r.driver) {
    r.s = result.driverCoordinate;
    r.v = result.driverRate;
  }
  r.states = result.states;
  return { result, balance: balanceOf(r, result, before), solveMs };
}

function extentX(b: PinchBody): [number, number] {
  if (b.shape.kind === "spheres") return [b.position[0] - RADIUS, b.position[0] + RADIUS];
  const xs = b.shape.vertices.map((v) => rotateByQuat(b.rotation, v)[0] + b.position[0]);
  return [Math.min(...xs), Math.max(...xs)];
}

interface RunOptions {
  maxSteps?: number;
  minSteps?: number;
  /** Stop when this returns true. Defaults to the actuator at rest at the drive force. */
  done?: (r: Rig, result: PinchSolveResult) => boolean;
}

function forcesBy(result: PinchSolveResult) {
  const out = { ceiling: 0, floor: 0, actuator: 0, side: 0, fragment: 0, blocker: 0, ceilingTangential: 0 };
  for (const c of result.contacts) {
    if (c.surface?.startsWith("ceiling")) {
      out.ceiling += c.normalForceN;
      out.ceilingTangential += len(c.tangentialForceN);
    } else if (c.surface === "floor") out.floor += c.normalForceN;
    else if (c.surface === "actuator") out.actuator += c.normalForceN;
    else if (c.surface?.startsWith("side")) out.side += c.normalForceN;
    else out.fragment += c.normalForceN;
  }
  return out;
}

function run(r: Rig, driveForceN: number, options: RunOptions = {}) {
  const maxSteps = options.maxSteps ?? 6000;
  const minSteps = options.minSteps ?? 20;
  const restAt = (rr: Rig, res: PinchSolveResult) =>
    rr.driver !== null &&
    Math.abs(res.driverContactForce + driveForceN) <= 1e-6 * Math.max(Math.abs(driveForceN), 1e-12) &&
    Math.abs(rr.v) < 1e-6 &&
    rr.bodies.every((b) => b.locked || len(b.linvel) < 1e-6);
  const done = options.done ?? restAt;
  let last: ReturnType<typeof step> | null = null;
  let steps = 0;
  let unconverged = 0;
  let maxPenetration = 0;
  let maxRelativeForce = 0;
  let maxRelativeMoment = 0;
  let forceUnbalanced = 0;
  let momentUnbalanced = 0;
  let maxIterations = 0;
  let solveMs = 0;
  let peakCeiling = 0;
  let maxFrontX = -Infinity;
  let maxStepTravel = 0;
  let finished = false;
  for (steps = 1; steps <= maxSteps; steps++) {
    last = step(r, driveForceN);
    const res = last.result;
    if (!res.converged) unconverged++;
    maxIterations = Math.max(maxIterations, res.iterations);
    maxPenetration = Math.max(maxPenetration, res.maxPenetrationM);
    maxRelativeForce = Math.max(maxRelativeForce, last.balance.relativeForce);
    maxRelativeMoment = Math.max(maxRelativeMoment, last.balance.relativeMoment);
    if (!last.balance.forceBalanced) forceUnbalanced++;
    if (!last.balance.momentBalanced) momentUnbalanced++;
    solveMs += last.solveMs;
    peakCeiling = Math.max(peakCeiling, forcesBy(res).ceiling);
    for (const b of r.bodies) {
      if (b.locked) continue;
      maxFrontX = Math.max(maxFrontX, b.position[0]);
      maxStepTravel = Math.max(maxStepTravel, len(b.linvel) * r.settings.dt);
    }
    if (steps >= minSteps && done(r, res)) {
      finished = true;
      break;
    }
  }
  steps = Math.min(steps, maxSteps);
  return {
    finished,
    steps,
    unconverged,
    maxIterations,
    maxPenetrationUm: maxPenetration * 1e6,
    maxRelativeForceImbalance: maxRelativeForce,
    maxRelativeMomentImbalance: maxRelativeMoment,
    forceUnbalancedSteps: forceUnbalanced,
    momentUnbalancedSteps: momentUnbalanced,
    meanSolveUs: (1000 * solveMs) / steps,
    peakCeilingN: peakCeiling,
    maxCentreXMm: maxFrontX / MM,
    maxStepTravelUm: maxStepTravel * 1e6,
    final: last!,
  };
}

function summarize(result: PinchSolveResult) {
  return {
    converged: result.converged,
    iterations: result.iterations,
    activeContacts: result.activeContacts,
    constraintRank: result.constraintRank,
    indeterminate: result.indeterminate,
    residual: result.residual,
    inertialForceN: result.inertialForceN,
    driverContactForceN: result.driverContactForce,
    maxPenetrationUm: result.maxPenetrationM * 1e6,
  };
}

const rel = (a: number, b: number) => Math.abs(a - b) / Math.max(Math.abs(b), 1e-300);

// ---------------------------------------------------------------- sphere tests

function sphereWedgeStart(minGap: number) {
  const slope = (ENTRANCE_GAP - minGap) / CHANNEL_LENGTH;
  return (ENTRANCE_GAP - (RADIUS + RADIUS * Math.hypot(1, slope))) / slope;
}

/** Analytic sphere–incline clearance, independent of the surface queries. */
function inclineClearance(p: Vec3, minGap: number) {
  const slope = (ENTRANCE_GAP - minGap) / CHANNEL_LENGTH;
  const alpha = Math.atan(slope);
  if (p[0] <= CHANNEL_LENGTH) return (ENTRANCE_GAP - slope * p[0] - p[1]) * Math.cos(alpha) - RADIUS;
  return minGap - p[1] - RADIUS;
}

function sphereWedge(loadN: number, gravity: number, kn = defaultPinchSettings.normalStiffness) {
  const { surfaces, alpha } = channel(MIN_GAP, 0);
  const x0 = sphereWedgeStart(MIN_GAP);
  const sphere = sphereBody(0, [x0, RADIUS, 0]);
  const act = actuator([1, 0, 0], [x0 - RADIUS, RADIUS, 0], 0);
  const r = rig([sphere], [...surfaces, act.surface], act.driver, settings(gravity, { normalStiffness: kn }));
  const out = run(r, loadN);
  const res = out.final.result;
  const f = forcesBy(res);
  const weight = SPHERE_MASS * gravity;
  const analyticCeiling = loadN / Math.sin(alpha);
  const analyticFloor = loadN / Math.tan(alpha) + weight;
  const clearance = inclineClearance(sphere.position, MIN_GAP);
  const floorClearance = sphere.position[1] - RADIUS;
  const independentPenetrationUm = Math.max(0, -clearance, -floorClearance) * 1e6;
  const checks = {
    settled: out.finished,
    allConverged: out.unconverged === 0,
    ceilingWithin5pct: rel(f.ceiling, analyticCeiling) <= REACTION_TOLERANCE,
    floorWithin5pct: rel(f.floor, analyticFloor) <= REACTION_TOLERANCE,
    actuatorWithin5pct: rel(f.actuator, loadN) <= REACTION_TOLERANCE,
    amplifiesLoad: f.ceiling / loadN > 2 && rel(f.ceiling / loadN, 1 / Math.sin(alpha)) <= REACTION_TOLERANCE,
    forceBalance: out.final.balance.forceBalanced,
    momentBalance: out.final.balance.momentBalanced,
    penetrationUnder10um: out.maxPenetrationUm < PENETRATION_LIMIT * 1e6 && independentPenetrationUm < PENETRATION_LIMIT * 1e6,
    noCrossing: out.maxCentreXMm * MM < CHANNEL_LENGTH,
  };
  return {
    test: "sphere-wedge",
    loadN,
    gravityMPerS2: gravity,
    normalStiffnessNPerM: kn,
    wedgeAngleDeg: (alpha * 180) / Math.PI,
    startXMm: x0 / MM,
    finalPositionMm: sphere.position.map((v) => v / MM),
    ceilingN: f.ceiling,
    analyticCeilingN: analyticCeiling,
    ceilingError: rel(f.ceiling, analyticCeiling),
    floorN: f.floor,
    analyticFloorN: analyticFloor,
    floorError: rel(f.floor, analyticFloor),
    actuatorN: f.actuator,
    amplification: f.ceiling / loadN,
    analyticAmplification: 1 / Math.sin(alpha),
    maxCeilingTangentialN: f.ceilingTangential,
    balance: out.final.balance,
    independentPenetrationUm,
    run: { ...out, final: undefined },
    solve: summarize(res),
    checks,
    passed: Object.values(checks).every(Boolean),
  };
}

function directCompression(loadN: number, gravity: number) {
  const floor = new RectSurface("floor", "hopper", 0, [0, 0, 0], [0, 1, 0], [1, 0, 0], Infinity, Infinity);
  const sphere = sphereBody(0, [0, RADIUS, 0]);
  const act = actuator([0, -1, 0], [0, 2 * RADIUS, 0], 0);
  const r = rig([sphere], [floor, act.surface], act.driver, settings(gravity));
  const out = run(r, loadN);
  const f = forcesBy(out.final.result);
  const weight = SPHERE_MASS * gravity;
  const checks = {
    settled: out.finished,
    allConverged: out.unconverged === 0,
    floorWithin5pct: rel(f.floor, loadN + weight) <= REACTION_TOLERANCE,
    actuatorWithin5pct: rel(f.actuator, loadN) <= REACTION_TOLERANCE,
    forceBalance: out.final.balance.forceBalanced,
    momentBalance: out.final.balance.momentBalanced,
    penetrationUnder10um: out.maxPenetrationUm < PENETRATION_LIMIT * 1e6,
  };
  return {
    test: "direct-compression",
    loadN,
    gravityMPerS2: gravity,
    floorN: f.floor,
    analyticFloorN: loadN + weight,
    floorError: rel(f.floor, loadN + weight),
    actuatorN: f.actuator,
    balance: out.final.balance,
    run: { ...out, final: undefined },
    solve: summarize(out.final.result),
    checks,
    passed: Object.values(checks).every(Boolean),
  };
}

// ---------------------------------------------------------------- controls

function largerGap(minGapMm: number) {
  const minGap = minGapMm * MM;
  const { surfaces } = channel(minGap, 0);
  const x0 = sphereWedgeStart(MIN_GAP);
  const sphere = sphereBody(0, [x0, RADIUS, 0]);
  const act = actuator([1, 0, 0], [x0 - RADIUS, RADIUS, 0], 0);
  const r = rig([sphere], [...surfaces, act.surface], act.driver, settings(G));
  const out = run(r, FULL_LOAD, { maxSteps: 4000, done: (rr) => extentX(rr.bodies[0])[0] > CHANNEL_LENGTH });
  const checks = { passedThroat: out.finished, allConverged: out.unconverged === 0, penetrationUnder10um: out.maxPenetrationUm < PENETRATION_LIMIT * 1e6 };
  return { control: "larger-gap-passes", minGapMm, loadN: FULL_LOAD, finalXMm: sphere.position[0] / MM, run: { ...out, final: undefined }, checks, passed: Object.values(checks).every(Boolean) };
}

function lateralEscape() {
  const halfWidth = 0.1 * MM;
  const z = 0.13 * MM;
  const { surfaces, slope, alpha } = channel(MIN_GAP, 0, { ceilingHalfWidth: halfWidth });
  const dPlane = Math.sqrt(RADIUS ** 2 - (z - halfWidth) ** 2);
  const x0 = (ENTRANCE_GAP - RADIUS - dPlane / Math.cos(alpha)) / slope;
  const sphere = sphereBody(0, [x0, RADIUS, z]);
  const act = actuator([1, 0, 0], [x0 - RADIUS, RADIUS, 0], 0);
  const r = rig([sphere], [...surfaces, act.surface], act.driver, settings(G));
  const out = run(r, FULL_LOAD, { maxSteps: 4000, done: (rr) => extentX(rr.bodies[0])[0] > CHANNEL_LENGTH });
  const clearedLaterally = Math.abs(sphere.position[2]) - RADIUS > halfWidth - 1e-9;
  const checks = { escapedPastThroat: out.finished, clearedLaterally, allConverged: out.unconverged === 0, penetrationUnder10um: out.maxPenetrationUm < PENETRATION_LIMIT * 1e6 };
  return {
    control: "lateral-escape",
    ceilingHalfWidthMm: halfWidth / MM,
    startPositionMm: [x0 / MM, RADIUS / MM, z / MM],
    finalPositionMm: sphere.position.map((v) => v / MM),
    run: { ...out, final: undefined },
    checks,
    passed: Object.values(checks).every(Boolean),
  };
}

function unloadAndReverse() {
  const { surfaces } = channel(MIN_GAP, 0);
  const x0 = sphereWedgeStart(MIN_GAP);
  const sphere = sphereBody(0, [x0, RADIUS, 0]);
  const act = actuator([1, 0, 0], [x0 - RADIUS, RADIUS, 0], 0);
  const r = rig([sphere], [...surfaces, act.surface], act.driver, settings(G));
  const loaded = run(r, FULL_LOAD);
  const loadedForces = forcesBy(loaded.final.result);
  const always = () => false;
  const unloaded = run(r, 0, { maxSteps: 400, done: always });
  const unloadedForces = forcesBy(unloaded.final.result);
  const reversed = run(r, -0.1, { maxSteps: 400, done: always });
  const reversedForces = forcesBy(reversed.final.result);
  const weight = SPHERE_MASS * G;
  const checks = {
    loadedSettled: loaded.finished,
    allConverged: loaded.unconverged + unloaded.unconverged + reversed.unconverged === 0,
    unloadReleasesCeiling: unloadedForces.ceiling <= 1e-6 * loadedForces.ceiling,
    reverseReleasesCeiling: reversedForces.ceiling === 0,
    reverseSeparatesActuator: reversedForces.actuator === 0,
    floorCarriesOnlyWeight: rel(reversedForces.floor, weight) <= REACTION_TOLERANCE,
  };
  return {
    control: "unload-and-reverse-release",
    loaded: { ceilingN: loadedForces.ceiling, floorN: loadedForces.floor, actuatorN: loadedForces.actuator },
    afterUnload: { steps: unloaded.steps, ceilingN: unloadedForces.ceiling, floorN: unloadedForces.floor, actuatorN: unloadedForces.actuator },
    afterReverse: { steps: reversed.steps, ceilingN: reversedForces.ceiling, floorN: reversedForces.floor, actuatorN: reversedForces.actuator, weightN: weight, actuatorRetractMm: r.s / MM },
    finalPositionMm: sphere.position.map((v) => v / MM),
    checks,
    passed: Object.values(checks).every(Boolean),
  };
}

function immovableBlocker() {
  const floor = new RectSurface("floor", "hopper", 0, [0, 0, 0], [0, 1, 0], [1, 0, 0], Infinity, Infinity);
  const x0 = 2 * MM;
  const blocker = sphereBody(1, [x0 + 2 * RADIUS, RADIUS, 0], true);
  const blockerStart = [...blocker.position];
  const sphere = sphereBody(0, [x0, RADIUS, 0]);
  const act = actuator([1, 0, 0], [x0 - RADIUS, RADIUS, 0], 0);
  const r = rig([sphere, blocker], [floor, act.surface], act.driver, settings(G));
  const out = run(r, FULL_LOAD);
  const f = forcesBy(out.final.result);
  const weight = SPHERE_MASS * G;
  const checks = {
    settled: out.finished,
    allConverged: out.unconverged === 0,
    blockerReactionWithin5pct: rel(f.fragment, FULL_LOAD) <= REACTION_TOLERANCE,
    floorCarriesWeight: rel(f.floor, weight) <= REACTION_TOLERANCE,
    blockerNotMoved: blocker.position.every((v, i) => v === blockerStart[i]),
    forceBalance: out.final.balance.forceBalanced,
    penetrationUnder10um: out.maxPenetrationUm < PENETRATION_LIMIT * 1e6,
  };
  return { control: "immovable-blocker", blockerReactionN: f.fragment, floorN: f.floor, weightN: weight, run: { ...out, final: undefined }, checks, passed: Object.values(checks).every(Boolean) };
}

function emptyRuns() {
  const steps = 200;
  const force = 0.1;
  const act = actuator([1, 0, 0], [0, 0, 0], 0);
  const empty = rig([], [act.surface], act.driver, settings(G));
  let contacts = 0;
  let unconverged = 0;
  for (let k = 0; k < steps; k++) {
    const res = step(empty, force).result;
    contacts += res.contacts.length;
    if (!res.converged) unconverged++;
  }
  // Semi-implicit Euler from rest under a constant force.
  const a = force / ACTUATOR_MASS;
  const expectedS = (a * DT * DT * steps * (steps + 1)) / 2;

  const floor = new RectSurface("floor", "hopper", 0, [0, 0, 0], [0, 1, 0], [1, 0, 0], Infinity, Infinity);
  const height = 1 * MM;
  const sphere = sphereBody(0, [0, height, 0]);
  const free = rig([sphere], [floor], null, settings(G));
  let freeContacts = 0;
  let freeUnconverged = 0;
  const fallSteps = 50;
  for (let k = 0; k < fallSteps; k++) {
    const res = step(free, 0).result;
    freeContacts += res.contacts.length;
    if (!res.converged) freeUnconverged++;
  }
  const expectedY = height - (G * DT * DT * fallSteps * (fallSteps + 1)) / 2;
  const checks = {
    actuatorNoContacts: contacts === 0,
    actuatorConverged: unconverged === 0,
    actuatorKinematics: rel(empty.s, expectedS) < 1e-9,
    freeSphereNoContacts: freeContacts === 0,
    freeSphereConverged: freeUnconverged === 0,
    freeSphereKinematics: Math.abs(sphere.position[1] - expectedY) < 1e-12,
  };
  return {
    control: "empty",
    actuatorTravelMm: empty.s / MM,
    expectedActuatorTravelMm: expectedS / MM,
    freeSphereYMm: sphere.position[1] / MM,
    expectedFreeSphereYMm: expectedY / MM,
    checks,
    passed: Object.values(checks).every(Boolean),
  };
}

// ---------------------------------------------------------------- fragment tests

interface FragmentSpec {
  half: Vec3;
  yawDeg: number;
}

const ARRANGEMENTS: Record<string, FragmentSpec[]> = {
  "1-fragment": [{ half: [0.15 * MM, 0.12 * MM, 0.12 * MM], yawDeg: 10 }],
  // Front fragments are the tallest so the ones behind clear the converging ceiling, and smaller
  // fragments behind put their vertices inside the face ahead of them.
  "2-fragment": [
    { half: [0.15 * MM, 0.14 * MM, 0.14 * MM], yawDeg: 0 },
    { half: [0.15 * MM, 0.1 * MM, 0.1 * MM], yawDeg: 0 },
  ],
  "3-fragment": [
    { half: [0.15 * MM, 0.15 * MM, 0.15 * MM], yawDeg: 0 },
    { half: [0.15 * MM, 0.12 * MM, 0.12 * MM], yawDeg: 0 },
    { half: [0.15 * MM, 0.09 * MM, 0.09 * MM], yawDeg: 0 },
  ],
};

/** Fragments in a chain along +x, front first, resting on the floor and touching each other. */
function placeChain(specs: FragmentSpec[], minGap: number) {
  const slope = (ENTRANCE_GAP - minGap) / CHANNEL_LENGTH;
  const bodies = specs.map((s, i) => boxFragment(i, s.half, s.yawDeg, [0, 0, 0]));
  // Front fragment: touch the incline if it is taller than the throat, else start 1.5 mm before it.
  const front = bodies[0];
  const local = front.shape.kind === "polyhedron" ? front.shape.vertices : [];
  const lift = -Math.min(...local.map((v) => v[1]));
  let x = Infinity;
  for (const v of local) x = Math.min(x, (ENTRANCE_GAP - (lift + v[1])) / slope - v[0]);
  const frontMaxX = Math.max(...local.map((v) => v[0]));
  if (!(x + frontMaxX < CHANNEL_LENGTH) || 2 * lift < minGap) x = CHANNEL_LENGTH - 1.5 * MM - frontMaxX;
  front.position = [x, lift, 0];
  for (let i = 1; i < bodies.length; i++) {
    const b = bodies[i];
    const verts = b.shape.kind === "polyhedron" ? b.shape.vertices : [];
    const ahead = bodies[i - 1];
    const aheadMinX = extentX(ahead)[0];
    b.position = [aheadMinX - Math.max(...verts.map((v) => v[0])), -Math.min(...verts.map((v) => v[1])), 0];
  }
  const rear = bodies[bodies.length - 1];
  return { bodies, plateX: extentX(rear)[0] };
}

// ---------------------------------------------------------------- ownership handoff

type Fragment = ReturnType<typeof boxFragment>;
let rapierParams: ReturnType<typeof browserParams>["params"] | null = null;
/** Steps of driver motion over which an open contact counts as imminent. */
const HORIZON_STEPS = 2;
/** Steps ahead at which a predicted load path captures a released cluster. */
const CAPTURE_STEPS = 8;
/** Penetration left after a capture correction: 0.1 nm, 0.01 N at the default stiffness. */
const CAPTURE_TOLERANCE = 1e-10;
/** Distance the approach runs start back from their blocked position, and the plate's gap behind the chain. */
const APPROACH = 1 * MM;
const APPROACH_PLATE_GAP = 0.2 * MM;
/**
 * Largest displacement a capture correction may apply: min(25 µm, 0.20 g), with g the local
 * clearance. An engineering heuristic, not a validated physical property.
 */
const CAPTURE_CORRECTION_CAP = 25e-6;
const CAPTURE_CORRECTION_FRACTION = 0.2;
const GROUP_SURFACE = 0x1;
const GROUP_ACTUATOR = 0x2;
const GROUP_RELEASED = 0x4;
const GROUP_OWNED = 0x8;
const groups = (member: number, filter: number) => (member << 16) | filter;
/** Half thickness of the fixed slabs behind the channel faces, and the cap on unbounded faces. */
const SLAB_HALF = 0.5 * MM;
const SLAB_CAP = 20 * MM;
const PLATE_HALF: Vec3 = [0.05 * MM, 0.3 * MM, 0.34 * MM];
/** Energy gained by released fragments beyond the actuator's work, as a fraction of the energy put in. */
const ENERGY_TOLERANCE = 0.01;

function quatFromBasis(x: Vec3, y: Vec3, z: Vec3): Quat {
  const [m00, m10, m20] = x;
  const [m01, m11, m21] = y;
  const [m02, m12, m22] = z;
  const trace = m00 + m11 + m22;
  if (trace > 0) {
    const s = 2 * Math.sqrt(trace + 1);
    return [(m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, s / 4];
  }
  if (m00 > m11 && m00 > m22) {
    const s = 2 * Math.sqrt(1 + m00 - m11 - m22);
    return [s / 4, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s];
  }
  if (m11 > m22) {
    const s = 2 * Math.sqrt(1 + m11 - m00 - m22);
    return [(m01 + m10) / s, s / 4, (m12 + m21) / s, (m02 - m20) / s];
  }
  const s = 2 * Math.sqrt(1 + m22 - m00 - m11);
  return [(m02 + m20) / s, (m12 + m21) / s, s / 4, (m10 - m01) / s];
}

interface Mirror {
  world: RAPIER.World;
  plate: RAPIER.RigidBody;
  plateCollider: RAPIER.Collider;
  /** Plate centre at driver coordinate 0. */
  plateOrigin: Vec3;
  bodies: RAPIER.RigidBody[];
  colliders: RAPIER.Collider[];
}

/** Rapier copy of the channel, actuator and fragments, with the Failure Mode settings and materials. */
function mirrorWorld(surfaces: RectSurface[], plateX: number, bodies: Fragment[], yawsDeg: number[]): Mirror {
  const p = rapierParams!;
  const world = new RAPIER.World({ x: 0, y: -G, z: 0 });
  world.lengthUnit = p.lengthUnitM;
  world.timestep = DT;
  world.numSolverIterations = p.solverIterations;
  world.numInternalPgsIterations = p.internalPgsIterations;
  world.integrationParameters.normalizedAllowedLinearError = p.normalizedAllowedLinearError;
  world.integrationParameters.normalizedPredictionDistance = 0.002;
  world.integrationParameters.contact_natural_frequency = p.contactNaturalFrequency;
  world.maxCcdSubsteps = p.ccd ? 2 : 0;
  const housing = (d: RAPIER.ColliderDesc) =>
    d
      .setFriction(Math.max(0, 2 * p.frictionPelletHousing - p.frictionPelletPellet))
      .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Average)
      .setRestitution(Math.max(0, 2 * p.restitutionPelletHopper - p.restitutionPelletPellet))
      .setRestitutionCombineRule(RAPIER.CoefficientCombineRule.Average);
  const fixed = world.createRigidBody(RAPIER.RigidBodyDesc.fixed());
  for (const s of surfaces) {
    const c = sub(s.center, scale(s.normal, SLAB_HALF));
    const q = quatFromBasis(s.u, s.normal, cross(s.u, s.normal));
    world.createCollider(
      housing(RAPIER.ColliderDesc.cuboid(Math.min(s.halfU, SLAB_CAP), SLAB_HALF, Math.min(s.halfV, SLAB_CAP)))
        .setTranslation(c[0], c[1], c[2])
        .setRotation({ x: q[0], y: q[1], z: q[2], w: q[3] })
        .setCollisionGroups(groups(GROUP_SURFACE, GROUP_RELEASED)),
      fixed,
    );
  }
  const plateOrigin: Vec3 = [plateX - PLATE_HALF[0], ENTRANCE_GAP / 2, 0];
  const plate = world.createRigidBody(RAPIER.RigidBodyDesc.kinematicPositionBased().setTranslation(...plateOrigin));
  const plateCollider = world.createCollider(housing(RAPIER.ColliderDesc.cuboid(...PLATE_HALF)).setCollisionGroups(groups(GROUP_ACTUATOR, GROUP_RELEASED)), plate);
  const rb: RAPIER.RigidBody[] = [];
  const colliders: RAPIER.Collider[] = [];
  bodies.forEach((b, i) => {
    const yaw = quatFromAxisAngle([0, 1, 0], (yawsDeg[i] * Math.PI) / 180);
    const body = world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(...b.position)
        .setLinearDamping(p.linearDamping)
        .setAngularDamping(p.angularDamping)
        .setCcdEnabled(p.ccd)
        .setCanSleep(false),
    );
    const [ix, iy, iz] = b.analyticInertia;
    colliders.push(
      world.createCollider(
        RAPIER.ColliderDesc.cuboid(...b.half)
          .setRotation({ x: yaw[0], y: yaw[1], z: yaw[2], w: yaw[3] })
          .setMassProperties(b.massKg, { x: 0, y: 0, z: 0 }, { x: ix, y: iy, z: iz }, { x: 0, y: 0, z: 0, w: 1 })
          .setFriction(p.frictionDebris)
          .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Average)
          .setRestitution(Math.max(0, 2 * p.restitutionDebris - p.restitutionPelletPellet))
          .setRestitutionCombineRule(RAPIER.CoefficientCombineRule.Average),
        body,
      ),
    );
    rb.push(body);
  });
  return { world, plate, plateCollider, plateOrigin, bodies: rb, colliders };
}

function mechanicalEnergy(b: PinchBody) {
  const w = mat3MulVec(worldInertia(b.inertia, b.rotation), b.angvel);
  return 0.5 * b.massKg * dot(b.linvel, b.linvel) + 0.5 * dot(b.angvel, w) + b.massKg * G * b.position[1];
}

/** Vertices and edge samples, so edge-through-face overlap is measured too. */
function worldContactPoints(b: PinchBody) {
  return b.shape.kind === "polyhedron" ? b.shape.contactPoints.map((v) => add(b.position, rotateByQuat(b.rotation, v))) : [];
}

type Owner = "solver" | "released";

interface OwnershipEvent {
  step: number;
  fragment: number;
  kind: "release" | "capture";
  /** Load-path residual of the cluster at the decision. */
  residual: number;
  via: string | null;
  energyJ: number;
  /** Deepest vertex penetration into the channel or the actuator when captured. */
  penetrationUm?: number;
}

/**
 * Steps a rig with per-cluster ownership. Each step: classify on the current poses, hand over any
 * fragment whose class changed, solve the loaded clusters, then step Rapier with the solver's
 * poses on its kinematic copies and the actuator at the solved coordinate.
 */
function ownershipRun(r: Rig, m: Mirror, driveForceN: number, options: RunOptions & { half: Vec3[]; clearance: (b: PinchBody) => number }) {
  const maxSteps = options.maxSteps ?? 6000;
  const minSteps = options.minSteps ?? 20;
  const driver = r.driver!;
  const owner: (Owner | null)[] = r.bodies.map(() => null);
  const events: OwnershipEvent[] = [];
  let reaction = 0;
  let last: { result: PinchSolveResult; balance: ReturnType<typeof balanceOf> } | null = null;
  let unresolved: Record<string, unknown> | null = null;
  const stats = {
    steps: 0,
    finished: false,
    solverSteps: 0,
    releasedSteps: 0,
    resolvedFragmentSteps: 0,
    releasedFragmentSteps: 0,
    releases: 0,
    captures: 0,
    imminentPathSteps: 0,
    predictedPathSteps: 0,
    drivenWithoutPathSteps: 0,
    undeterminedSteps: 0,
    captureCorrections: [] as Record<string, unknown>[],
    /** Solves by how the contact active set was found. */
    lcpMethods: {} as Record<string, number>,
    maxLcpSize: 0,
    maxClusterResidualReleased: 0,
    minClusterResidualReleased: Infinity,
    unconverged: 0,
    maxIterations: 0,
    maxPenetrationUm: 0,
    maxRelativeForceImbalance: 0,
    maxRelativeMomentImbalance: 0,
    forceUnbalancedSteps: 0,
    momentUnbalancedSteps: 0,
    meanSolveUs: 0,
    meanClassifyUs: 0,
    meanRapierUs: 0,
    peakCeilingN: 0,
    maxCentreXMm: -Infinity,
    maxStepTravelUm: 0,
    released: {
      crossingSteps: 0,
      maxPenetrationUm: 0,
      maxPenetrationSurface: "",
      maxFragmentOverlapUm: 0,
      maxBoundaryOverlapUm: 0,
      actuatorWorkJ: 0,
      energyInJ: 0,
      maxEnergyExcessJ: -Infinity,
      energyToleranceJ: 0,
      finalEnergyJ: 0,
    },
  };
  let solveMs = 0;
  let classifyMs = 0;
  let rapierMs = 0;
  let ledger = 0;
  const minHalf = options.half.map((h) => Math.min(...h));
  const restAt = () =>
    last !== null &&
    Math.abs(last.result.driverContactForce + driveForceN) <= 1e-6 * Math.max(Math.abs(driveForceN), 1e-12) &&
    Math.abs(r.v) < 1e-6 &&
    r.bodies.every((b) => b.locked || len(b.linvel) < 1e-6);
  const done = options.done ? () => options.done!(r, last?.result as PinchSolveResult) : restAt;
  const setPlate = (s: number) => m.plate.setNextKinematicTranslation({ x: m.plateOrigin[0] + driver.axis[0] * s, y: m.plateOrigin[1] + driver.axis[1] * s, z: m.plateOrigin[2] + driver.axis[2] * s });

  for (stats.steps = 1; stats.steps <= maxSteps; stats.steps++) {
    const stepIndex = stats.steps;
    let drive = driveForceN;
    if (r.maxRate !== undefined) {
      const servo = (driver.inertia * (Math.sign(driveForceN) * r.maxRate - r.v)) / DT;
      drive = Math.max(-Math.abs(driveForceN), Math.min(Math.abs(driveForceN), servo));
    }
    const rate = r.v + (drive * DT - reaction) / driver.inertia;
    const direction = Math.sign(driveForceN) || Math.sign(rate);
    const advance = direction * (r.settings.margin + HORIZON_STEPS * DT * Math.max(0, direction * rate));

    let t0 = performance.now();
    const classify = { driver, advance, reach: Math.abs(advance), margin: r.settings.margin, bodyFriction: r.settings.bodyFriction };
    const lp = findLoadPaths(r.bodies, r.surfaces, { ...classify, s: r.s });
    const lookahead = direction * Math.max(0, direction * rate) * CAPTURE_STEPS * DT;
    const ahead = findLoadPaths(predictedBodies(r.bodies, lp, driver, lookahead, CAPTURE_STEPS * DT, r.settings.margin), r.surfaces, { ...classify, s: r.s + lookahead });
    classifyMs += performance.now() - t0;
    if ([...lp.clusters, ...ahead.clusters].some((c) => c.via === "imminent-frictionless")) stats.imminentPathSteps++;
    if ([...lp.clusters, ...ahead.clusters].some((c) => c.via === "undetermined")) stats.undeterminedSteps++;
    // A chain the driver touches, or will touch within the capture horizon, stays with the solver.
    const touching = (contacts: typeof lp.contacts, members: number[]) => contacts.some((c) => c.driven && c.gap <= r.settings.margin && members.includes(c.a));
    for (const cluster of lp.clusters) {
      const aheadCluster = ahead.clusters.find((c) => c.loadPath && c.bodies.some((i) => cluster.bodies.includes(i)));
      const predicted = !cluster.loadPath && aheadCluster !== undefined;
      const driven = touching(lp.contacts, cluster.bodies);
      const drivenAhead = !driven && touching(ahead.contacts, cluster.bodies);
      const loaded = cluster.loadPath || predicted || driven || drivenAhead;
      const via = cluster.loadPath ? cluster.via : predicted ? `predicted ${aheadCluster!.via}` : driven ? "driver contact" : drivenAhead ? "predicted driver contact" : null;
      if (predicted) stats.predictedPathSteps++;
      if (!cluster.loadPath && !predicted && driven) stats.drivenWithoutPathSteps++;
      if (!loaded && Number.isFinite(cluster.residual)) {
        stats.maxClusterResidualReleased = Math.max(stats.maxClusterResidualReleased, cluster.residual);
        stats.minClusterResidualReleased = Math.min(stats.minClusterResidualReleased, Math.min(cluster.residual, ...ahead.clusters.filter((c) => c.bodies.some((i) => cluster.bodies.includes(i))).map((c) => c.residual)));
      }
      const capturing = loaded ? cluster.bodies.filter((i) => owner[i] === "released") : [];
      let correction: ReturnType<typeof correctPenetration> | null = null;
      if (capturing.length > 0) {
        const clearance = Math.min(...capturing.map((i) => options.clearance(r.bodies[i])));
        const limit = Math.min(CAPTURE_CORRECTION_CAP, CAPTURE_CORRECTION_FRACTION * clearance);
        correction = correctPenetration(r.bodies, capturing, r.surfaces, { s: r.s, margin: r.settings.margin, tolerance: CAPTURE_TOLERANCE, maxDisplacement: limit, gravity: r.settings.gravity });
        let releasedEnergy = 0;
        r.bodies.forEach((b, i) => {
          if (owner[i] === "released") releasedEnergy += mechanicalEnergy(correction!.bodies[i]);
        });
        const excess = releasedEnergy - ledger;
        const tolerance = ENERGY_TOLERANCE * (stats.released.energyInJ + Math.max(stats.released.actuatorWorkJ, 0)) + 1e-15;
        // Independent geometry check of the corrected poses: every sample point against every face and fragment.
        let verified = 0;
        for (const i of capturing) {
          const b = correction.bodies[i];
          for (const v of worldContactPoints(b)) for (const s of r.surfaces) for (const hit of s.query(v, 0, 0, r.s)) verified = Math.max(verified, -hit.gap);
          correction.bodies.forEach((o, j) => {
            if (j === i || o.shape.kind !== "polyhedron" || b.shape.kind !== "polyhedron") return;
            for (const v of worldContactPoints(b)) verified = Math.max(verified, -polyhedronSignedDistance(o.shape, o.position, o.rotation, v).distance);
            for (const v of worldContactPoints(o)) verified = Math.max(verified, -polyhedronSignedDistance(b.shape, b.position, b.rotation, v).distance);
          });
        }
        const detail = {
          step: stepIndex,
          fragments: capturing.map((i) => r.bodies[i].id),
          via,
          feasible: correction.feasible,
          reason: correction.reason,
          localClearanceUm: clearance * 1e6,
          displacementLimitUm: limit * 1e6,
          initialPenetrationUm: correction.initialPenetration * 1e6,
          initialPenetrationBySurfaceUm: Object.fromEntries(Object.entries(correction.initialBySurface).map(([k, v]) => [k, v * 1e6])),
          finalPenetrationUm: correction.finalPenetration * 1e6,
          verifiedPenetrationUm: verified * 1e6,
          displacementUm: correction.maxDisplacement * 1e6,
          potentialEnergyChangeJ: correction.potentialEnergyChangeJ,
          energyExcessAfterJ: excess,
          energyToleranceJ: tolerance,
          passes: correction.outerIterations,
          pgsIterations: correction.pgsIterations,
        };
        stats.captureCorrections.push(detail);
        if (!correction.feasible || excess > tolerance || verified > PENETRATION_LIMIT) {
          unresolved = { ...detail, stage: "capture", reason: correction.reason ?? (excess > tolerance ? "correction would add energy" : "independent check finds penetration") };
          break;
        }
        for (const i of capturing) {
          r.bodies[i].position = correction.bodies[i].position;
          r.bodies[i].rotation = correction.bodies[i].rotation;
        }
      }
      for (const i of cluster.bodies) {
        const want: Owner = loaded ? "solver" : "released";
        if (owner[i] === want) continue;
        const b = r.bodies[i];
        const rb = m.bodies[i];
        const energyJ = mechanicalEnergy(b);
        if (want === "released") {
          rb.setBodyType(RAPIER.RigidBodyType.Dynamic, true);
          rb.setTranslation({ x: b.position[0], y: b.position[1], z: b.position[2] }, true);
          rb.setRotation({ x: b.rotation[0], y: b.rotation[1], z: b.rotation[2], w: b.rotation[3] }, true);
          rb.setLinvel({ x: b.linvel[0], y: b.linvel[1], z: b.linvel[2] }, true);
          rb.setAngvel({ x: b.angvel[0], y: b.angvel[1], z: b.angvel[2] }, true);
          m.colliders[i].setCollisionGroups(groups(GROUP_RELEASED, GROUP_SURFACE | GROUP_ACTUATOR | GROUP_RELEASED | GROUP_OWNED));
          ledger += energyJ;
          stats.released.energyInJ += energyJ;
          stats.releases++;
          events.push({ step: stepIndex, fragment: b.id, kind: "release", residual: cluster.residual, via, energyJ });
        } else {
          if (owner[i] === "released") {
            ledger -= energyJ;
            stats.captures++;
            events.push({ step: stepIndex, fragment: b.id, kind: "capture", residual: cluster.residual, via, energyJ, penetrationUm: (correction?.initialPenetration ?? 0) * 1e6 });
          }
          rb.setBodyType(RAPIER.RigidBodyType.KinematicPositionBased, true);
          m.colliders[i].setCollisionGroups(groups(GROUP_OWNED, GROUP_RELEASED));
        }
        owner[i] = want;
      }
    }
    if (unresolved) break;

    const ownedIdx = r.bodies.map((_, i) => i).filter((i) => r.bodies[i].locked || owner[i] === "solver");
    const ownedFree = ownedIdx.filter((i) => !r.bodies[i].locked);
    let sNew = r.s + rate * DT;
    let vNew = rate;
    if (ownedFree.length > 0) {
      const owned = ownedIdx.map((i) => r.bodies[i]);
      const before = owned.map(snapshot);
      const input: PinchDriverInput = { driver, start: r.s, proposed: r.s + rate * DT, rate };
      t0 = performance.now();
      const result = solvePinchLcp(owned, r.surfaces, input, r.settings, r.states);
      solveMs += performance.now() - t0;
      const proposed = owned.map((b, k) => (b.locked ? b : { ...b, position: result.bodies[k].position, rotation: result.bodies[k].rotation, linvel: result.bodies[k].linvel, angvel: result.bodies[k].angvel }));
      const balance = balanceOf({ ...r, bodies: proposed }, result, before);
      stats.maxIterations = Math.max(stats.maxIterations, result.iterations);
      const method = `${result.lcp.method || "none"}${result.lcp.warmFailed ? " after warm start failed" : ""}`;
      stats.lcpMethods[method] = (stats.lcpMethods[method] ?? 0) + 1;
      stats.maxLcpSize = Math.max(stats.maxLcpSize, result.lcp.size);
      if (!result.converged || result.maxPenetrationM > PENETRATION_LIMIT || !balance.forceBalanced || !balance.momentBalanced) {
        if (!result.converged) stats.unconverged++;
        unresolved = {
          step: stepIndex,
          converged: result.converged,
          iterations: result.iterations,
          lcp: result.lcp,
          maxPenetrationUm: result.maxPenetrationM * 1e6,
          relativeForceImbalance: balance.relativeForce,
          relativeMomentImbalance: balance.relativeMoment,
          forceBalanced: balance.forceBalanced,
          momentBalanced: balance.momentBalanced,
          fragments: ownedFree.map((i) => r.bodies[i].id),
          clusters: lp.clusters.filter((c) => c.loadPath).map((c) => ({ ...c, bodies: c.bodies.map((i) => r.bodies[i].id) })),
        };
        break;
      }
      owned.forEach((b, k) => {
        if (b.locked) return;
        b.position = result.bodies[k].position;
        b.rotation = result.bodies[k].rotation;
        b.linvel = result.bodies[k].linvel;
        b.angvel = result.bodies[k].angvel;
      });
      sNew = result.driverCoordinate;
      vNew = result.driverRate;
      r.states = result.states;
      last = { result, balance };
      stats.solverSteps++;
      stats.resolvedFragmentSteps += ownedFree.length;
      stats.maxPenetrationUm = Math.max(stats.maxPenetrationUm, result.maxPenetrationM * 1e6);
      stats.maxRelativeForceImbalance = Math.max(stats.maxRelativeForceImbalance, balance.relativeForce);
      stats.maxRelativeMomentImbalance = Math.max(stats.maxRelativeMomentImbalance, balance.relativeMoment);
      stats.peakCeilingN = Math.max(stats.peakCeilingN, forcesBy(result).ceiling);
    } else {
      r.states = [];
    }

    setPlate(sNew);
    for (const i of ownedFree) {
      const b = r.bodies[i];
      m.bodies[i].setNextKinematicTranslation({ x: b.position[0], y: b.position[1], z: b.position[2] });
      m.bodies[i].setNextKinematicRotation({ x: b.rotation[0], y: b.rotation[1], z: b.rotation[2], w: b.rotation[3] });
    }
    t0 = performance.now();
    m.world.step();
    rapierMs += performance.now() - t0;

    const releasedIdx = r.bodies.map((_, i) => i).filter((i) => owner[i] === "released");
    const plateRate = (sNew - r.s) / DT;
    let impulse = 0;
    for (const i of releasedIdx) {
      m.world.contactPair(m.plateCollider, m.colliders[i], (manifold) => {
        const n = manifold.normal();
        const along = Math.abs(n.x * driver.axis[0] + n.y * driver.axis[1] + n.z * driver.axis[2]);
        for (let k = 0; k < manifold.numContacts(); k++) impulse += manifold.contactImpulse(k) * along;
      });
    }
    stats.released.actuatorWorkJ += impulse * plateRate;
    ledger += impulse * plateRate;
    reaction = impulse;
    r.s = sNew;
    r.v = vNew;

    if (releasedIdx.length > 0) {
      stats.releasedSteps++;
      stats.releasedFragmentSteps += releasedIdx.length;
      let energy = 0;
      for (const i of releasedIdx) {
        const b = r.bodies[i];
        const rb = m.bodies[i];
        const t = rb.translation();
        const q = rb.rotation();
        const lv = rb.linvel();
        const av = rb.angvel();
        b.position = [t.x, t.y, t.z];
        b.rotation = [q.x, q.y, q.z, q.w];
        b.linvel = [lv.x, lv.y, lv.z];
        b.angvel = [av.x, av.y, av.z];
        energy += mechanicalEnergy(b);
        let crossed = false;
        for (const s of r.surfaces) for (const hit of s.query(b.position, 0, 0, r.s)) if (hit.gap < 0) crossed = true;
        let depth = 0;
        let deepest = "";
        for (const v of worldContactPoints(b)) {
          for (const s of r.surfaces) {
            for (const hit of s.query(v, 0, 0, r.s)) {
              if (-hit.gap <= depth) continue;
              depth = -hit.gap;
              deepest = s.name;
            }
          }
        }
        if (crossed || depth >= minHalf[i]) stats.released.crossingSteps++;
        if (depth * 1e6 > stats.released.maxPenetrationUm) {
          stats.released.maxPenetrationUm = depth * 1e6;
          stats.released.maxPenetrationSurface = deepest;
        }
        for (const j of releasedIdx) {
          const o = r.bodies[j];
          if (j <= i || o.shape.kind !== "polyhedron" || b.shape.kind !== "polyhedron") continue;
          let overlap = 0;
          for (const v of worldContactPoints(b)) overlap = Math.max(overlap, -polyhedronSignedDistance(o.shape, o.position, o.rotation, v).distance);
          for (const v of worldContactPoints(o)) overlap = Math.max(overlap, -polyhedronSignedDistance(b.shape, b.position, b.rotation, v).distance);
          if (overlap >= Math.min(minHalf[i], minHalf[j])) stats.released.crossingSteps++;
          stats.released.maxFragmentOverlapUm = Math.max(stats.released.maxFragmentOverlapUm, overlap * 1e6);
        }
        for (const j of ownedFree) {
          const o = r.bodies[j];
          if (o.shape.kind !== "polyhedron" || b.shape.kind !== "polyhedron") continue;
          for (const v of worldContactPoints(b)) stats.released.maxBoundaryOverlapUm = Math.max(stats.released.maxBoundaryOverlapUm, -polyhedronSignedDistance(o.shape, o.position, o.rotation, v).distance * 1e6);
          for (const v of worldContactPoints(o)) stats.released.maxBoundaryOverlapUm = Math.max(stats.released.maxBoundaryOverlapUm, -polyhedronSignedDistance(b.shape, b.position, b.rotation, v).distance * 1e6);
        }
      }
      stats.released.finalEnergyJ = energy;
      stats.released.maxEnergyExcessJ = Math.max(stats.released.maxEnergyExcessJ, energy - ledger);
    }
    for (const b of r.bodies) {
      if (b.locked) continue;
      stats.maxCentreXMm = Math.max(stats.maxCentreXMm, b.position[0] / MM);
      stats.maxStepTravelUm = Math.max(stats.maxStepTravelUm, len(b.linvel) * DT * 1e6);
    }
    if (stepIndex >= minSteps && done()) {
      stats.finished = true;
      break;
    }
  }
  stats.steps = Math.min(stats.steps, maxSteps);
  stats.meanSolveUs = (1000 * solveMs) / Math.max(stats.solverSteps, 1);
  stats.meanClassifyUs = (1000 * classifyMs) / stats.steps;
  stats.meanRapierUs = (1000 * rapierMs) / stats.steps;
  stats.released.energyToleranceJ = ENERGY_TOLERANCE * (stats.released.energyInJ + Math.max(stats.released.actuatorWorkJ, 0)) + 1e-15;
  if (stats.minClusterResidualReleased === Infinity) stats.minClusterResidualReleased = 0;
  const allReleased = stats.solverSteps === 0;
  const outcome = unresolved ? "unresolved" : allReleased ? "released" : stats.releases === 0 ? "resolved" : "resolved-and-released";
  return { ...stats, outcome, unresolved, events, final: last, owners: owner };
}

/** Smallest floor-to-ceiling gap of the channel over a fragment's extent along x. */
function channelClearance(b: PinchBody, minGap: number) {
  const slope = (ENTRANCE_GAP - minGap) / CHANNEL_LENGTH;
  const [x0, x1] = extentX(b);
  if (x0 > THROAT_END) return Infinity;
  const x = Math.min(x1, THROAT_END);
  return x < 0 ? ENTRANCE_GAP : x <= CHANNEL_LENGTH ? ENTRANCE_GAP - slope * x : minGap;
}

/**
 * `approach` starts a blocked chain that far back from the wedge with the actuator a gap behind
 * it, so the chain is released at first and must be captured before the actuator reaches it.
 */
function fragmentRun(name: string, blocked: boolean, loadN: number, overrides: Partial<PinchSettings> = {}, maxRate?: number, approach = 0) {
  const minGap = blocked ? MIN_GAP : 0.4 * MM;
  const { surfaces } = channel(minGap, FRAGMENT_SURFACE_FRICTION, { sideWallZ: 0.35 * MM });
  const specs = ARRANGEMENTS[name];
  const chain = placeChain(specs, minGap);
  const bodies = chain.bodies;
  for (const b of bodies) b.position = [b.position[0] - approach, b.position[1], b.position[2]];
  const plateX = chain.plateX - approach - (approach > 0 ? APPROACH_PLATE_GAP : 0);
  const act = actuator([1, 0, 0], [plateX, 0.15 * MM, 0], FRAGMENT_SURFACE_FRICTION);
  const r = rig(bodies, [...surfaces, act.surface], act.driver, settings(G, { bodyFriction: FRAGMENT_BODY_FRICTION, ...overrides }));
  r.maxRate = maxRate;
  let initialOverlap = 0;
  for (const b of bodies) {
    const verts = b.shape.kind === "polyhedron" ? b.shape.vertices : [];
    for (const v of verts) for (const s of surfaces) for (const hit of s.query(add(b.position, v), 0, 0, 0)) initialOverlap = Math.max(initialOverlap, -hit.gap);
  }
  const mirror = mirrorWorld(surfaces as RectSurface[], plateX, bodies, specs.map((s) => s.yawDeg));
  const half = bodies.map((b) => b.half);
  const clearance = (b: PinchBody) => channelClearance(b, minGap);
  const out = blocked
    ? ownershipRun(r, mirror, loadN, { maxSteps: 6000, half, clearance })
    : ownershipRun(r, mirror, loadN, { maxSteps: 20000, half, clearance, done: (rr) => rr.bodies.every((b) => extentX(b)[0] > CHANNEL_LENGTH) });
  mirror.world.free();
  const res = out.final?.result ?? null;
  const f = res ? forcesBy(res) : { ceiling: 0, floor: 0, actuator: 0, side: 0, fragment: 0, blocker: 0, ceilingTangential: 0 };
  const frontReach = Math.max(...bodies.map((b) => extentX(b)[1]));
  const solverChecks = {
    noInitialOverlap: initialOverlap < 1e-12,
    noUnresolvedSolve: out.unresolved === null,
    forceBalance: out.forceUnbalancedSteps === 0,
    momentBalance: out.momentUnbalancedSteps === 0,
    penetrationUnder10um: out.maxPenetrationUm < PENETRATION_LIMIT * 1e6,
  };
  const releasedChecks = {
    noCrossing: out.released.crossingSteps === 0,
    noArtificialEnergy: out.releasedSteps === 0 || out.released.maxEnergyExcessJ <= out.released.energyToleranceJ,
    ownershipBoundary: out.released.maxBoundaryOverlapUm < Math.min(...half.map((h) => Math.min(...h))) * 1e6,
  };
  const held = {
    settled: out.finished,
    noCrossing: bodies.every((b) => b.position[0] < CHANNEL_LENGTH),
    actuatorHeld: rel(f.actuator, loadN) <= REACTION_TOLERANCE,
  };
  const corrections = out.captureCorrections as { initialPenetrationBySurfaceUm: Record<string, number> }[];
  const checks = !blocked
    ? { ...solverChecks, ...releasedChecks, allPassedThroat: out.finished }
    : approach > 0
      ? {
          ...solverChecks,
          ...releasedChecks,
          releasedFirst: out.events[0]?.kind === "release" && out.events[0].step === 1,
          capturedAll: out.captures === bodies.length && out.owners.every((o) => o === "solver"),
          capturedBeforeContact: corrections.length > 0 && corrections.every((c) => Object.keys(c.initialPenetrationBySurfaceUm).every((k) => !k.startsWith("ceiling") && !k.startsWith("side") && k !== "actuator")),
          ...held,
        }
      : { ...solverChecks, ownedThroughout: out.releases === 0 && out.resolvedFragmentSteps === out.steps * bodies.length, ...held };
  return {
    arrangement: name,
    channel: blocked ? (approach > 0 ? "blocked-approach-rim-speed" : "blocked") : maxRate === undefined ? "escapable" : "escapable-rim-speed",
    approachMm: approach / MM,
    actuatorSpeedCapMPerS: maxRate ?? null,
    minGapMm: minGap / MM,
    loadN,
    normalStiffnessNPerM: r.settings.normalStiffness,
    tangentialStiffnessNPerM: r.settings.tangentialStiffness,
    fragments: bodies.map((b, i) => ({
      id: b.id,
      halfExtentsMm: b.half.map((v) => v / MM),
      massKg: b.massKg,
      inertiaDiagonal: [b.inertia[0], b.inertia[4], b.inertia[8]],
      analyticInertiaDiagonal: b.analyticInertia,
      finalPositionMm: b.position.map((v) => v / MM),
      finalOwner: out.owners[i],
    })),
    initialOverlapUm: initialOverlap * 1e6,
    frontReachMm: frontReach / MM,
    outcome: out.outcome,
    ceilingN: f.ceiling,
    ceilingTangentialN: f.ceilingTangential,
    floorN: f.floor,
    sideN: f.side,
    fragmentContactN: f.fragment,
    actuatorN: f.actuator,
    ceilingOverLoad: f.ceiling / loadN,
    slidingContacts: res ? res.contacts.filter((c) => c.sliding).length : 0,
    balance: out.final?.balance ?? null,
    run: { ...out, final: undefined, owners: undefined },
    solve: res ? summarize(res) : null,
    checks,
    passed: Object.values(checks).every(Boolean),
  };
}

function inertiaCheck() {
  const b = boxFragment(0, [0.15 * MM, 0.12 * MM, 0.1 * MM], 0, [0, 0, 0]);
  const diag = [b.inertia[0], b.inertia[4], b.inertia[8]];
  const offDiagonal = Math.max(Math.abs(b.inertia[1]), Math.abs(b.inertia[2]), Math.abs(b.inertia[5]));
  const expectedMass = DENSITY * 8 * 0.15 * 0.12 * 0.1 * MM ** 3;
  return {
    massKg: b.massKg,
    expectedMassKg: expectedMass,
    inertiaDiagonal: diag,
    analyticInertiaDiagonal: b.analyticInertia,
    maxRelativeError: Math.max(rel(b.massKg, expectedMass), ...diag.map((v, i) => rel(v, b.analyticInertia[i]))),
    maxOffDiagonal: offDiagonal,
    passed: Math.max(rel(b.massKg, expectedMass), ...diag.map((v, i) => rel(v, b.analyticInertia[i]))) < 1e-9 && offDiagonal < 1e-9 * diag[0],
  };
}

// ---------------------------------------------------------------- main

async function main() {
  await initRapier();
  rapierParams = browserParams("Failure Mode", { pelletCount: 0, debrisCount: 0 }).params;
  const started = performance.now();
  const outDir = path.resolve(root, arg("out", "results/pinch/gate-a")!);

  const sphere = [] as ReturnType<typeof sphereWedge>[];
  for (const loadN of LOADS_N) for (const gravity of [0, G]) sphere.push(sphereWedge(loadN, gravity));
  const compression = LOADS_N.map((loadN) => directCompression(loadN, G));
  const sensitivity = [1e7, 1e8, 1e9].map((kn) => sphereWedge(FULL_LOAD, G, kn));
  const sphereBase = sensitivity.find((s) => s.normalStiffnessNPerM === 1e8)!;
  const sphereSensitivity = sensitivity.map((s) => ({
    normalStiffnessNPerM: s.normalStiffnessNPerM,
    ceilingN: s.ceilingN,
    floorN: s.floorN,
    ceilingChangeVsDefault: rel(s.ceilingN, sphereBase.ceilingN),
    maxPenetrationUm: s.run.maxPenetrationUm,
    stepsToRest: s.run.steps,
    passed: s.passed,
  }));
  const controls = [largerGap(0.31), largerGap(0.35), lateralEscape(), unloadAndReverse(), immovableBlocker(), emptyRuns()];
  const spherePassed = sphere.every((s) => s.passed) && compression.every((c) => c.passed) && controls.every((c) => c.passed) && sensitivity.every((s) => s.passed);

  let fragments: ReturnType<typeof fragmentRun>[] = [];
  let fragmentSensitivity: unknown[] = [];
  const inertia = inertiaCheck();
  if (spherePassed) {
    for (const name of Object.keys(ARRANGEMENTS)) {
      for (const loadN of [0.1, FULL_LOAD]) fragments.push(fragmentRun(name, true, loadN));
      fragments.push(fragmentRun(name, false, FULL_LOAD));
      fragments.push(fragmentRun(name, false, FULL_LOAD, {}, RIM_SPEED));
      fragments.push(fragmentRun(name, true, FULL_LOAD, {}, RIM_SPEED, APPROACH));
    }
    for (const name of Object.keys(ARRANGEMENTS)) {
      const base = fragments.find((f) => f.arrangement === name && f.channel === "blocked" && f.loadN === FULL_LOAD)!;
      const variants = [
        { normalStiffness: 1e7 },
        { normalStiffness: 1e9 },
        { tangentialStiffness: 1e7 },
        { tangentialStiffness: 1e9 },
      ].map((o) => fragmentRun(name, true, FULL_LOAD, o));
      fragmentSensitivity.push({
        arrangement: name,
        base: { ceilingN: base.ceilingN, floorN: base.floorN, actuatorN: base.actuatorN, maxPenetrationUm: base.run.maxPenetrationUm, indeterminate: base.solve?.indeterminate ?? null },
        variants: variants.map((v) => ({
          normalStiffnessNPerM: v.normalStiffnessNPerM,
          tangentialStiffnessNPerM: v.tangentialStiffnessNPerM,
          ceilingN: v.ceilingN,
          floorN: v.floorN,
          actuatorN: v.actuatorN,
          ceilingChange: rel(v.ceilingN, base.ceilingN),
          floorChange: rel(v.floorN, base.floorN),
          maxPenetrationUm: v.run.maxPenetrationUm,
          settled: v.run.finished,
          unconverged: v.run.unconverged,
          passed: v.passed,
        })),
      });
    }
  }
  const fragmentsPassed = spherePassed && inertia.passed && fragments.every((f) => f.passed);

  const report = {
    generated: new Date().toISOString(),
    gate: "A",
    description: "Pinch solver against analytic surfaces: sphere wedge load transmission, direct compression, controls, and angular fragment tests.",
    settings: {
      timestepS: DT,
      gravityMPerS2: G,
      sphereRadiusMm: RADIUS / MM,
      sphereMassKg: SPHERE_MASS,
      densityKgM3: DENSITY,
      entranceGapMm: ENTRANCE_GAP / MM,
      minimumGapMm: MIN_GAP / MM,
      channelLengthMm: CHANNEL_LENGTH / MM,
      actuatorMassKg: ACTUATOR_MASS,
      solver: defaultPinchSettings,
      contactSolver: "src/core/pinch/lcp.ts: semi-implicit velocity-level LCP with normal and tangential compliance and an 8-sided friction pyramid; active set by warm start or Lemke, then an exact re-solve and verification on the unperturbed problem",
      captureCorrectionLimit: "min(25 µm, 0.20 × local floor-to-ceiling clearance)",
      fragmentSurfaceFriction: FRAGMENT_SURFACE_FRICTION,
      fragmentBodyFriction: FRAGMENT_BODY_FRICTION,
    },
    acceptance: {
      sphere: "Floor and ceiling reactions within 5% of the analytic equilibrium at 1 mN, 100 mN and 1.180 N, with and without gravity; force and moment balance recomputed from contacts within 1e-4 of the largest contact force; penetration under 10 µm; no crossing; every step converged.",
      controls: "Larger gaps pass; the sphere escapes laterally from a narrow ceiling; unloading and reversing release the clamp; a locked blocker reacts the full load and is not moved; empty runs have no contacts and match free kinematics.",
      fragments: "Only after the sphere passes. A cluster is solver-owned while it has a load path or touches the driver, now or in the prediction CAPTURE_STEPS ahead; otherwise it is released to Rapier. A captured fragment's Rapier pose is corrected by the smallest mass-weighted displacement along contact normals, limited to min(25 µm, 0.20 × local clearance), checked independently for penetration under 10 µm and against the energy ledger; a correction that fails stops the run as unresolved. A solve that is not verified, leaves more than 10 µm of penetration or an unbalanced body is not applied and stops the run as unresolved. Blocked: solver-owned throughout, every solve resolved, settles with the actuator held, balance within 1e-4, penetration under 10 µm, no crossing. Blocked approach: starts 1 mm back with the actuator 0.2 mm behind, released at first, every fragment captured before the actuator or the ceiling touches it, then the blocked checks. Escapable: every fragment passes the throat; released fragments never put their centre or a contact point deeper than their smallest half extent behind a channel face or into another fragment, never gain more than 1% of the energy put in beyond the actuator's work, and never overlap a solver-owned fragment by that depth. Sensitivity to contact stiffness is reported.",
    },
    spherePassed,
    fragmentsPassed,
    runtimeS: (performance.now() - started) / 1000,
    sphere,
    compression,
    sphereSensitivity,
    controls,
    inertia,
    fragments,
    fragmentSensitivity,
  };
  fs.mkdirSync(outDir, { recursive: true });
  fs.writeFileSync(path.join(outDir, "gate-a.json"), JSON.stringify(report, null, 2) + "\n");

  const pct = (v: number) => `${(100 * v).toFixed(3)}%`;
  for (const s of sphere) {
    console.log(
      `wedge ${String(s.loadN).padEnd(18)} N g=${s.gravityMPerS2} | ceiling ${s.ceilingN.toExponential(4)} vs ${s.analyticCeilingN.toExponential(4)} (${pct(s.ceilingError)}) | floor ${s.floorN.toExponential(4)} vs ${s.analyticFloorN.toExponential(4)} (${pct(s.floorError)}) | amp ${s.amplification.toFixed(3)} | pen ${s.run.maxPenetrationUm.toFixed(4)} µm | bal F ${s.balance.relativeForce.toExponential(1)} M ${s.balance.relativeMoment.toExponential(1)} | steps ${s.run.steps} | ${s.passed ? "PASS" : "FAIL " + JSON.stringify(s.checks)}`,
    );
  }
  for (const c of compression) console.log(`compression ${c.loadN} N | floor ${c.floorN.toExponential(4)} vs ${c.analyticFloorN.toExponential(4)} (${pct(c.floorError)}) | ${c.passed ? "PASS" : "FAIL " + JSON.stringify(c.checks)}`);
  for (const s of sphereSensitivity) console.log(`sensitivity kn ${s.normalStiffnessNPerM.toExponential(0)} | ceiling ${s.ceilingN.toExponential(5)} (Δ ${pct(s.ceilingChangeVsDefault)}) | pen ${s.maxPenetrationUm.toFixed(4)} µm | steps ${s.stepsToRest} | ${s.passed ? "PASS" : "FAIL"}`);
  for (const c of controls) console.log(`control ${c.control}${"minGapMm" in c ? ` ${c.minGapMm} mm` : ""} | ${c.passed ? "PASS" : "FAIL"} ${JSON.stringify(c.checks)}`);
  console.log(`inertia check | max error ${inertia.maxRelativeError.toExponential(2)} | ${inertia.passed ? "PASS" : "FAIL"}`);
  for (const f of fragments) {
    const rr = f.run;
    const released = rr.releasedSteps > 0 ? ` | released pen ${rr.released.maxPenetrationUm.toFixed(1)} µm (${rr.released.maxPenetrationSurface}) fragment overlap ${rr.released.maxFragmentOverlapUm.toFixed(1)} µm crossing ${rr.released.crossingSteps} boundary ${rr.released.maxBoundaryOverlapUm.toFixed(1)} µm energy excess ${rr.released.maxEnergyExcessJ.toExponential(2)} J (tol ${rr.released.energyToleranceJ.toExponential(2)}, work ${rr.released.actuatorWorkJ.toExponential(2)})` : "";
    console.log(
      `${f.arrangement} ${f.channel.padEnd(19)} ${String(f.loadN).padEnd(18)} N | ${f.outcome} | solver steps ${rr.solverSteps} released steps ${rr.releasedSteps} releases ${rr.releases} captures ${rr.captures}${rr.unresolved ? ` | UNRESOLVED at step ${rr.unresolved.step}` : ""} | ceiling ${f.ceilingN.toExponential(3)} (×${f.ceilingOverLoad.toFixed(2)}) | act ${f.actuatorN.toExponential(3)} | pen ${rr.maxPenetrationUm.toFixed(3)} µm | bal F ${rr.maxRelativeForceImbalance.toExponential(1)} M ${rr.maxRelativeMomentImbalance.toExponential(1)}${released} | steps ${rr.steps} | lcp ${JSON.stringify(rr.lcpMethods)} max size ${rr.maxLcpSize} | solve ${rr.meanSolveUs.toFixed(0)} classify ${rr.meanClassifyUs.toFixed(0)} rapier ${rr.meanRapierUs.toFixed(0)} µs | ${f.passed ? "PASS" : "FAIL " + JSON.stringify(f.checks)}`,
    );
  }
  for (const s of fragmentSensitivity as any[]) {
    for (const v of s.variants) console.log(`fragment sensitivity ${s.arrangement} kn ${v.normalStiffnessNPerM.toExponential(0)} kt ${v.tangentialStiffnessNPerM.toExponential(0)} | ceiling Δ ${pct(v.ceilingChange)} floor Δ ${pct(v.floorChange)} | pen ${v.maxPenetrationUm.toFixed(3)} µm | ${v.passed ? "PASS" : "FAIL"}`);
  }
  console.log(`sphere ${spherePassed ? "PASSED" : "FAILED"} | fragments ${spherePassed ? (fragmentsPassed ? "PASSED" : "FAILED") : "not run"} | ${report.runtimeS.toFixed(1)} s`);
}

void main();
