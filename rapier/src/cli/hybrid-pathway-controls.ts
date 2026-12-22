/**
 * Empty, locked, and unlocked Case 2 controls on the application pathway.
 * Each case constructs DispenserSimulation and advances it with step(),
 * using the same Failure Mode configuration as the browser worker.
 */
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { DispenserSimulation, initRapier, type InitialParticle } from "../core/simulation";
import { mergeParams } from "../core/params";
import { parseStl } from "../core/stl";
import { irregularFragmentSpheres, spheresToPoints } from "../core/shapes";
import { particleClearance, surfaceFromMesh, type ParticleGeometry } from "../core/jamming";
import type { MeshData, Quat, Vec3 } from "../core/types";

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "../..");
const projectRoot = path.resolve(root, "..");
const MM = 0.001;
const LIMIT_UM = 10;
const TRACKING_DEG = 0.5;
const LOCKED_LIMIT_TOLERANCE_DEG = 0.03;

const load = (file: string): MeshData => {
  const bytes = fs.readFileSync(file);
  return parseStl(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer, path.basename(file), "mm");
};

const pair = JSON.parse(fs.readFileSync(path.join(projectRoot, "3d/Failure Mode/pair.json"), "utf8"));
const drumMesh = load(path.join(projectRoot, "3d/Failure Mode/Drum.stl"));
const hopperMesh = load(path.join(projectRoot, "3d/Failure Mode/Hopper.stl"));
const control = JSON.parse(fs.readFileSync(path.join(root, "results/jamming/hybrid/stage-4-locked-control.json"), "utf8"));
const position: Vec3 = control.initialPositionMm.map((v: number) => v * MM) as Vec3;
const spheres = irregularFragmentSpheres(0.3 * MM, { uniform: (a: number, b: number) => (a + b) / 2 } as never);
const spherePoints = spheresToPoints(spheres);
const predictedLimitDeg = control.locked.admissibleFraction * control.proposedRotationDeg;
const pivot: Vec3 = [
  pair.settings.rotorPivotMm[0] * MM,
  pair.settings.rotorPivotMm[1] * MM,
  pair.settings.rotorPivotMm[2] * MM,
];

type Condition = "empty" | "locked" | "unlocked";

function fragmentGeometry(pose: { position: Vec3; rotation: Quat }): ParticleGeometry {
  return { id: 0, kind: "debris", position: pose.position, rotation: pose.rotation, spheres: spherePoints, massKg: 1e-8 };
}

function penetrationUm(pose: { position: Vec3; rotation: Quat }, angleDeg: number) {
  const drum = surfaceFromMesh("drum", "drum", [drumMesh], 0.6, { kind: "rotation", axis: [0, 0, 1], pivot, angle: (angleDeg * Math.PI) / 180 }, 0.001);
  const hopper = surfaceFromMesh("hopper", "hopper", [hopperMesh], 0.6, { kind: "fixed" }, 0.001);
  return Math.max(0, -particleClearance(fragmentGeometry(pose), [drum, hopper])) * 1e6;
}

function particlePose(sim: DispenserSimulation) {
  const particle = sim.particles[0];
  if (!particle) return null;
  const t = particle.body.translation();
  const r = particle.body.rotation();
  return { position: [t.x, t.y, t.z] as Vec3, rotation: [r.x, r.y, r.z, r.w] as Quat };
}

function run(condition: Condition) {
  // Existing Case 2 controls used 8 kHz contacts, housing friction 0.5, restitution 0,
  // and a 1e-8 kg fragment. DispenserSimulation maps pair friction through Average
  // combine, so the pair coefficients below produce those housing values.
  const params = mergeParams({
    ...pair.settings,
    pelletCount: 0,
    debrisCount: 0,
    hybridJamming: true,
    contactNaturalFrequency: 8000,
    frictionPelletRotor: 0.55,
    frictionPelletHousing: 0.55,
    restitutionPelletPellet: 0,
    restitutionPelletRotor: 0,
    restitutionPelletHopper: 0,
    restitutionDebris: 0,
  });
  const initial: InitialParticle[] | undefined =
    condition === "empty"
      ? undefined
      : [{
          kind: "debris",
          positionM: position,
          rotation: [0, 0, 0, 1],
          sizeMm: 0.3,
          locked: condition === "locked",
          spheres,
          massKg: 1e-8,
        }];
  const sim = new DispenserSimulation(
    { rotor: drumMesh, hopper: hopperMesh, rotorId: "drum", hopperId: "hopper" },
    params,
    initial,
  );

  const speed = (params.motorSpeedRpm * 2 * Math.PI) / 60;
  const targetAngle = Math.PI / 180;
  const ramp = targetAngle / speed;
  const hold = 0.25;
  const reverseStart = ramp + hold;
  const reverseEnd = reverseStart + ramp;
  const total = reverseEnd + 0.05;
  const command = (time: number) => {
    if (time < ramp) return { angle: speed * time, velocity: speed, phase: "forward" };
    if (time < reverseStart) return { angle: targetAngle, velocity: 0, phase: "hold" };
    if (time < reverseEnd) return { angle: targetAngle - speed * (time - reverseStart), velocity: -speed, phase: "reverse" };
    return { angle: 0, velocity: 0, phase: "hold after reverse" };
  };

  const steps = Math.ceil(total / params.timestepS);
  let maxPenetrationUm = 0;
  let maxHoldAngle = -Infinity;
  let minHoldAngle = Infinity;
  let reverseMinimumAngle = Infinity;
  let maxTrackingError = 0;
  let holdTrackingError = 0;
  let obstructionDetected = false;
  let obstructionReleased = false;
  let unresolvedSeen = false;
  let motorStallSeen = false;
  let motorLagStallSeen = false;
  let torqueLimitedStallSeen = false;
  let maxDisplacementUm = 0;
  const startPose = particlePose(sim);

  for (let step = 1; step <= steps; step++) {
    const time = step * params.timestepS;
    const target = command(time);
    sim.driveCommand(target.angle, target.velocity);
    sim.step();
    const snap = sim.snapshot();
    const report = sim.obstructionReport();
    if (report.geometricObstruction) obstructionDetected = true;
    if (obstructionDetected && !report.geometricObstruction && (target.phase === "reverse" || target.phase === "hold after reverse")) {
      obstructionReleased = true;
    }
    if (report.numericalFailure) unresolvedSeen = true;
    if (report.motorStall || sim.stallEvents.length > 0) motorStallSeen = true;
    if (report.motorLagStall || sim.stallEvents.length > 0) motorLagStallSeen = true;
    if (report.torqueLimitedStall) torqueLimitedStallSeen = true;
    maxTrackingError = Math.max(maxTrackingError, Math.abs(snap.commandedAngleDeg - snap.actualAngleDeg));
    if (target.phase === "hold") {
      maxHoldAngle = Math.max(maxHoldAngle, snap.actualAngleDeg);
      minHoldAngle = Math.min(minHoldAngle, snap.actualAngleDeg);
      holdTrackingError = Math.max(holdTrackingError, Math.abs(snap.commandedAngleDeg - snap.actualAngleDeg));
    }
    if (target.phase === "reverse" || target.phase === "hold after reverse") {
      reverseMinimumAngle = Math.min(reverseMinimumAngle, snap.actualAngleDeg);
    }
    const pose = particlePose(sim);
    if (pose && startPose) {
      maxDisplacementUm = Math.max(
        maxDisplacementUm,
        Math.hypot(pose.position[0] - startPose.position[0], pose.position[1] - startPose.position[1], pose.position[2] - startPose.position[2]) * 1e6,
      );
      maxPenetrationUm = Math.max(maxPenetrationUm, penetrationUm(pose, snap.actualAngleDeg));
    }
  }

  const snap = sim.snapshot();
  const finalPose = particlePose(sim);
  const result = {
    condition,
    pathway: "DispenserSimulation.step()",
    hybridJamming: params.hybridJamming === true,
    hybridConstructed: sim.hybrid !== null,
    contactNaturalFrequencyHz: params.contactNaturalFrequency,
    timestepS: params.timestepS,
    predictedLimitDeg,
    commandedAngleDeg: snap.commandedAngleDeg,
    actualAngleDeg: snap.actualAngleDeg,
    holdAngleRangeDeg: Number.isFinite(maxHoldAngle) ? [minHoldAngle, maxHoldAngle] : null,
    holdTrackingErrorDeg: holdTrackingError,
    maximumTrackingErrorDeg: maxTrackingError,
    minimumAngleDuringReverseDeg: Number.isFinite(reverseMinimumAngle) ? reverseMinimumAngle : null,
    finalAngleDeg: snap.actualAngleDeg,
    maximumPenetrationUm: maxPenetrationUm,
    maximumFragmentDisplacementUm: maxDisplacementUm,
    obstructionDetected,
    obstructionReleased,
    unresolvedSeen,
    motorStallSeen,
    motorLagStallSeen,
    torqueLimitedStallSeen,
    stallEvents: sim.stallEvents.length,
    fragmentEnabled: sim.particles[0]?.body.isEnabled() ?? null,
    finalFragmentPositionMm: finalPose ? finalPose.position.map((v) => v * 1000) : null,
    reactionTorquePeakMicroNm: (sim.hybrid?.localReactionTorquePeakNm ?? 0) * 1e6,
    contactResistanceMicroNm: snap.contactResistanceTorqueNm * 1e6,
  };
  sim.free();
  return result;
}

await initRapier();
const empty = run("empty");
const locked = run("locked");
const unlocked = run("unlocked");

const emptyPass =
  empty.hybridConstructed &&
  empty.holdTrackingErrorDeg <= TRACKING_DEG &&
  Math.abs(empty.finalAngleDeg) <= TRACKING_DEG &&
  !empty.obstructionDetected &&
  !empty.motorLagStallSeen &&
  !empty.torqueLimitedStallSeen;
const lockedPass =
  locked.hybridConstructed &&
  locked.holdAngleRangeDeg !== null &&
  Math.abs(locked.holdAngleRangeDeg[1] - predictedLimitDeg) < LOCKED_LIMIT_TOLERANCE_DEG &&
  locked.maximumPenetrationUm <= LIMIT_UM &&
  locked.maximumFragmentDisplacementUm <= 1 &&
  locked.obstructionDetected &&
  locked.obstructionReleased &&
  (locked.minimumAngleDuringReverseDeg ?? 0) < (locked.holdAngleRangeDeg[0] - 0.05) &&
  !locked.motorLagStallSeen &&
  !locked.torqueLimitedStallSeen;
const unlockedPass =
  unlocked.hybridConstructed &&
  unlocked.maximumPenetrationUm <= LIMIT_UM &&
  unlocked.fragmentEnabled === true &&
  unlocked.finalFragmentPositionMm !== null &&
  unlocked.finalFragmentPositionMm[1] > -8 &&
  unlocked.maximumFragmentDisplacementUm > 1 &&
  unlocked.maximumFragmentDisplacementUm < 20000 &&
  unlocked.holdTrackingErrorDeg <= TRACKING_DEG &&
  Math.abs(unlocked.finalAngleDeg) <= TRACKING_DEG &&
  !unlocked.motorLagStallSeen &&
  !unlocked.torqueLimitedStallSeen;

const report = {
  generated: new Date().toISOString(),
  pathway: "DispenserSimulation.step(), same implementation as the browser worker",
  configuration: "DispenserSimulation pathway with Failure Mode pair settings, hybrid solver enabled, and the existing Case 2 contact, mass, and frequency settings",
  predictedLimitDeg,
  empty,
  locked,
  unlocked,
  emptyPass,
  lockedPass,
  unlockedPass,
  passed: emptyPass && lockedPass && unlockedPass,
};

const outDir = path.join(root, "results/jamming/hybrid");
fs.mkdirSync(outDir, { recursive: true });
fs.writeFileSync(path.join(outDir, "hybrid-pathway-controls.json"), JSON.stringify(report, null, 2));
console.log(JSON.stringify({ emptyPass, lockedPass, unlockedPass, passed: report.passed, empty, locked, unlocked }, null, 2));
if (!report.passed) process.exitCode = 1;
