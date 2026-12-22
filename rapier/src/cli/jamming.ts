/**
 * Stage 1 of the debris jamming benchmark.
 *
 * A rigid 0.3 mm sphere sits in a fixed converging channel whose gap narrows
 * from 0.6 mm to 0.132 mm. A force-limited piston pushes the sphere toward the
 * narrow end. Side walls prevent lateral escape.
 *
 * The negative control uses the same channel and piston without the sphere.
 * Overlap is measured from the sphere position and the analytic surfaces.
 */
import fs from "node:fs";
import path from "node:path";
import RAPIER from "@dimforge/rapier3d-compat";
import { defaultParams } from "../core/params";
import { initRapier } from "../core/simulation";

const MM = 0.001;
const SPHERE_DIAMETER = 0.3 * MM;
const SPHERE_RADIUS = SPHERE_DIAMETER / 2;
const MIN_GAP = 0.132 * MM;
const ENTRANCE_GAP = 0.6 * MM;
const CHANNEL_LENGTH = 4 * MM;
const SIDE_HALF_WIDTH = 0.25 * MM;
const TIMESTEP = 0.000125;
const DURATION_S = 2.0;
const HOLD_S = 0.5;
const STOP_DISPLACEMENT_M = 1e-6;
const OVERLAP_LIMIT_M = 10e-6;

// Failure Mode drum outer radius is about 7.03 mm from its pivot.
const DRUM_RADIUS_M = 0.007;
const CONTROLLER_TORQUE_NM = 0.02 * 0.35 + 0.0008 * ((15 * 2 * Math.PI) / 60);
const CONTROLLER_FORCE_N = CONTROLLER_TORQUE_NM / DRUM_RADIUS_M;
const LIMIT_FORCE_N = defaultParams.torqueLimitNm / DRUM_RADIUS_M;
// Drum surface speed at 15 rpm and 7 mm radius.
const TARGET_SPEED_M_S = ((defaultParams.motorSpeedRpm * 2 * Math.PI) / 60) * DRUM_RADIUS_M;
// Motor damping that reaches a 1.18 N force limit when speed falls 1% below the target.
const gainForMotor = CONTROLLER_FORCE_N / (0.01 * TARGET_SPEED_M_S);

// Ceiling underside: y = ENTRANCE_GAP - slope * x, for x from 0 to CHANNEL_LENGTH.
const slope = (ENTRANCE_GAP - MIN_GAP) / CHANNEL_LENGTH;
const ceilingNormalLength = Math.hypot(slope, 1);

function ceilingGap(x: number): number {
  if (x <= 0) return ENTRANCE_GAP;
  if (x >= CHANNEL_LENGTH) return MIN_GAP;
  return ENTRANCE_GAP - slope * x;
}

/** Signed distance from a point to the ceiling underside. Positive is inside the channel. */
function ceilingDistance(x: number, y: number): number {
  if (x >= CHANNEL_LENGTH) return MIN_GAP - y;
  if (x <= 0) return ENTRANCE_GAP - y;
  return (ENTRANCE_GAP - slope * x - y) / ceilingNormalLength;
}

function groups(membership: number, filter: number): number {
  return (((membership & 0xffff) << 16) | (filter & 0xffff)) >>> 0;
}
const CHANNEL = 0x0001;
const SPHERE = 0x0002;
const PISTON = 0x0004;
const collision = {
  channel: groups(CHANNEL, SPHERE),
  sphere: groups(SPHERE, CHANNEL | PISTON),
  piston: groups(PISTON, SPHERE),
};

interface Sample {
  timeS: number;
  pistonX: number;
  pistonVelocity: number;
  sphereX: number | null;
  sphereY: number | null;
  sphereZ: number | null;
  overlapFloor: number;
  overlapCeiling: number;
  overlapSides: number;
  localGap: number | null;
  pistonSphereForce: number;
  sphereChannelForce: number;
}

function surfaceMaterial(desc: RAPIER.ColliderDesc, friction: number, restitution: number) {
  return desc
    .setFriction(friction)
    .setRestitution(restitution)
    .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Average)
    .setRestitutionCombineRule(RAPIER.CoefficientCombineRule.Average)
    .setActiveEvents(RAPIER.ActiveEvents.CONTACT_FORCE_EVENTS)
    .setContactForceEventThreshold(0);
}

export async function runCase(options: {
  name: string;
  includeSphere: boolean;
  forceN: number;
  frequencyHz?: number;
  massFactor?: number;
  kinematicChannel?: boolean;
  solverIterations?: number;
  internalPgsIterations?: number;
  timestepS?: number;
}) {
  const p = defaultParams;
  const timestep = options.timestepS ?? TIMESTEP;
  const solverIterations = options.solverIterations ?? p.solverIterations;
  const internalPgsIterations = options.internalPgsIterations ?? p.internalPgsIterations;
  const world = new RAPIER.World({ x: 0, y: -p.gravity, z: 0 });
  world.lengthUnit = p.lengthUnitM;
  world.timestep = timestep;
  world.numSolverIterations = solverIterations;
  world.numInternalPgsIterations = internalPgsIterations;
  world.integrationParameters.normalizedAllowedLinearError = p.normalizedAllowedLinearError;
  world.integrationParameters.normalizedPredictionDistance = 0.002;
  world.integrationParameters.contact_natural_frequency = options.frequencyHz ?? p.contactNaturalFrequency;
  world.maxCcdSubsteps = p.ccd ? 2 : 0;
  const events = new RAPIER.EventQueue(true);

  // Debris-surface coefficients match the simulator: debris collider friction 0.6,
  // surface friction chosen so the average equals the pellet-surface pair coefficient.
  const surfaceFriction = Math.max(0, 2 * p.frictionPelletHousing - p.frictionPelletPellet);
  const surfaceRestitution = Math.max(0, 2 * p.restitutionPelletHopper - p.restitutionPelletPellet);
  const sphereFriction = p.frictionDebris;
  const sphereRestitution = Math.max(0, 2 * p.restitutionDebris - p.restitutionPelletPellet);

  const channelBody = world.createRigidBody(
    options.kinematicChannel ? RAPIER.RigidBodyDesc.kinematicPositionBased() : RAPIER.RigidBodyDesc.fixed(),
  );
  const channelStart = channelBody.translation();
  const channelStartRotation = channelBody.rotation();
  let channelMaximumDisplacement = 0;
  const thickness = 1 * MM;
  const addChannel = (desc: RAPIER.ColliderDesc) => {
    const collider = world.createCollider(
      surfaceMaterial(desc, surfaceFriction, surfaceRestitution).setCollisionGroups(collision.channel),
      channelBody,
    );
    return collider;
  };

  // Floor, top face at y = 0, extending before and after the converging section.
  const floorStart = -3 * MM;
  const floorEnd = CHANNEL_LENGTH + 3 * MM;
  addChannel(
    RAPIER.ColliderDesc.cuboid((floorEnd - floorStart) / 2, thickness / 2, 2 * MM).setTranslation(
      (floorStart + floorEnd) / 2,
      -thickness / 2,
      0,
    ),
  );

  // Inclined ceiling. Rotate a slab so its underside follows the converging gap.
  const angle = Math.atan(slope);
  const slabLength = CHANNEL_LENGTH / Math.cos(angle);
  const midX = CHANNEL_LENGTH / 2;
  const midGap = ceilingGap(midX);
  // Offset the slab center outward along its normal by half its thickness.
  const nx = Math.sin(angle);
  const ny = Math.cos(angle);
  addChannel(
    RAPIER.ColliderDesc.cuboid(slabLength / 2, thickness / 2, 2 * MM)
      .setTranslation(midX + nx * (thickness / 2), midGap + ny * (thickness / 2), 0)
      .setRotation({ x: 0, y: 0, z: Math.sin(-angle / 2), w: Math.cos(-angle / 2) }),
  );
  // Continue the ceiling at the minimum gap beyond the converging section.
  addChannel(
    RAPIER.ColliderDesc.cuboid(1.5 * MM, thickness / 2, 2 * MM).setTranslation(
      CHANNEL_LENGTH + 1.5 * MM,
      MIN_GAP + thickness / 2,
      0,
    ),
  );
  // Entrance ceiling at the entrance gap, behind the converging section.
  addChannel(
    RAPIER.ColliderDesc.cuboid(1.5 * MM, thickness / 2, 2 * MM).setTranslation(-1.5 * MM, ENTRANCE_GAP + thickness / 2, 0),
  );

  // Side walls.
  for (const sign of [-1, 1]) {
    addChannel(
      RAPIER.ColliderDesc.cuboid((floorEnd - floorStart) / 2, 2 * MM, thickness / 2).setTranslation(
        (floorStart + floorEnd) / 2,
        1 * MM,
        sign * (SIDE_HALF_WIDTH + thickness / 2),
      ),
    );
  }

  // Piston: dynamic, constrained to move along x by a prismatic joint with a force-limited velocity motor.
  const pistonHalfX = 0.1 * MM;
  const pistonStartX = -1.2 * MM;
  const pistonMass = 0.001;
  const pistonBody = world.createRigidBody(
    RAPIER.RigidBodyDesc.dynamic()
      .setTranslation(pistonStartX, ENTRANCE_GAP / 2, 0)
      .enabledTranslations(true, false, false)
      .enabledRotations(false, false, false)
      .setCcdEnabled(p.ccd)
      .setCanSleep(false)
      .setGravityScale(0),
  );
  const pistonCollider = world.createCollider(
    surfaceMaterial(
      RAPIER.ColliderDesc.cuboid(pistonHalfX, (ENTRANCE_GAP / 2) * 0.95, SIDE_HALF_WIDTH * 0.95).setMass(pistonMass),
      surfaceFriction,
      surfaceRestitution,
    ).setCollisionGroups(collision.piston),
    pistonBody,
  );

  const anchor = world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(pistonStartX, ENTRANCE_GAP / 2, 0));
  const joint = world.createImpulseJoint(
    RAPIER.JointData.prismatic({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }),
    anchor,
    pistonBody,
    true,
  ) as RAPIER.UnitImpulseJoint;
  joint.setContactsEnabled(false);
  joint.configureMotorVelocity(TARGET_SPEED_M_S, gainForMotor);
  joint.setMotorMaxForce(options.forceN);

  let sphereBody: RAPIER.RigidBody | null = null;
  let sphereCollider: RAPIER.Collider | null = null;
  const sphereStartX = -0.5 * MM;
  if (options.includeSphere) {
    const pelletVolume = (Math.PI * (p.pelletDiameterMm * MM / 2) ** 2 * p.pelletHeightMm * MM);
    const density = p.pelletMassKg / pelletVolume;
    const mass = density * (4 / 3) * Math.PI * SPHERE_RADIUS ** 3 * (options.massFactor ?? 1);
    sphereBody = world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(sphereStartX, SPHERE_RADIUS, 0)
        .setLinearDamping(p.linearDamping)
        .setAngularDamping(p.angularDamping)
        .setCcdEnabled(p.ccd)
        .setCanSleep(false),
    );
    sphereCollider = world.createCollider(
      surfaceMaterial(RAPIER.ColliderDesc.ball(SPHERE_RADIUS).setMass(mass), sphereFriction, sphereRestitution).setCollisionGroups(
        collision.sphere,
      ),
      sphereBody,
    );
  }

  const overlapOf = () => {
    if (!sphereBody) return { floor: 0, ceiling: 0, sides: 0, gap: null as number | null };
    const c = sphereBody.translation();
    return {
      floor: Math.max(0, SPHERE_RADIUS - c.y),
      ceiling: Math.max(0, SPHERE_RADIUS - ceilingDistance(c.x, c.y)),
      sides: Math.max(0, SPHERE_RADIUS - (SIDE_HALF_WIDTH - Math.abs(c.z))),
      gap: ceilingGap(c.x),
    };
  };
  const initialOverlap = overlapOf();

  const samples: Sample[] = [];
  const steps = Math.round(DURATION_S / timestep);
  const started = performance.now();
  let maxOverlap = 0;
  let maxOverlapTime = 0;
  let peakPistonSphereForce = 0;
  let peakSphereChannelForce = 0;
  let unstable = false;
  let maxPistonSphereOverlap = 0;
  let maxOverlapOverFloor = 0;
  let maxOverlapOverFloorTime = 0;
  let maxSphereXOverFloor = -Infinity;
  let sphereLeftFloor = false;
  let pistonSphereEvents = 0;
  for (let step = 0; step <= steps; step++) {
    let pistonSphereForce = 0;
    let sphereChannelForce = 0;
    if (step > 0) {
      if (options.kinematicChannel) {
        channelBody.setNextKinematicTranslation(channelStart);
        channelBody.setNextKinematicRotation(channelStartRotation);
      }
      world.step(events);
      events.drainContactForceEvents((event) => {
        const a = event.collider1();
        const b = event.collider2();
        const force = event.totalForceMagnitude();
        const handles = [a, b];
        if (sphereCollider && handles.includes(pistonCollider.handle) && handles.includes(sphereCollider.handle)) {
          pistonSphereEvents++;
          pistonSphereForce += force;
        } else if (sphereCollider && handles.includes(sphereCollider.handle)) {
          sphereChannelForce += force;
        }
      });
    }
    const channelPosition = channelBody.translation();
    channelMaximumDisplacement = Math.max(
      channelMaximumDisplacement,
      Math.hypot(channelPosition.x - channelStart.x, channelPosition.y - channelStart.y, channelPosition.z - channelStart.z),
    );
    const piston = pistonBody.translation();
    const velocity = pistonBody.linvel().x;
    const sphere = sphereBody?.translation() ?? null;
    const overlap = overlapOf();
    const overlapMax = Math.max(overlap.floor, overlap.ceiling, overlap.sides);
    if (sphere) {
      const dx = Math.max(Math.abs(sphere.x - piston.x) - pistonHalfX, 0);
      const pistonHalfY = (ENTRANCE_GAP / 2) * 0.95;
      const dy = Math.max(Math.abs(sphere.y - ENTRANCE_GAP / 2) - pistonHalfY, 0);
      const dz = Math.max(Math.abs(sphere.z) - SIDE_HALF_WIDTH * 0.95, 0);
      const outsideDistance = Math.hypot(dx, dy, dz);
      const inside = dx === 0 && dy === 0 && dz === 0;
      const pistonOverlap = inside
        ? SPHERE_RADIUS + Math.min(pistonHalfX - Math.abs(sphere.x - piston.x), pistonHalfY - Math.abs(sphere.y - ENTRANCE_GAP / 2))
        : Math.max(0, SPHERE_RADIUS - outsideDistance);
      maxPistonSphereOverlap = Math.max(maxPistonSphereOverlap, pistonOverlap);
    }
    if (overlapMax > maxOverlap) {
      maxOverlap = overlapMax;
      maxOverlapTime = step * timestep;
    }
    // The floor ends at x = 7 mm. Beyond it the sphere falls freely, and distance below the floor plane is not overlap with the floor.
    if (sphere && sphere.x >= floorStart && sphere.x <= floorEnd && overlapMax > maxOverlapOverFloor) {
      maxOverlapOverFloor = overlapMax;
      maxOverlapOverFloorTime = step * timestep;
    }
    if (sphere && sphere.x >= floorStart && sphere.x <= floorEnd) maxSphereXOverFloor = Math.max(maxSphereXOverFloor, sphere.x);
    if (sphere && sphere.x > floorEnd) sphereLeftFloor = true;
    peakPistonSphereForce = Math.max(peakPistonSphereForce, pistonSphereForce);
    peakSphereChannelForce = Math.max(peakSphereChannelForce, sphereChannelForce);
    if (![piston.x, velocity, sphere?.x ?? 0, sphere?.y ?? 0].every(Number.isFinite)) unstable = true;
    const sampleEvery = Math.max(1, Math.round(0.001 / timestep));
    if (step % sampleEvery === 0 || step === steps) {
      samples.push({
        timeS: step * timestep,
        pistonX: piston.x,
        pistonVelocity: velocity,
        sphereX: sphere?.x ?? null,
        sphereY: sphere?.y ?? null,
        sphereZ: sphere?.z ?? null,
        overlapFloor: overlap.floor,
        overlapCeiling: overlap.ceiling,
        overlapSides: overlap.sides,
        localGap: overlap.gap,
        pistonSphereForce,
        sphereChannelForce,
      });
    }
    if (unstable) break;
  }
  const runtimeMs = performance.now() - started;

  const end = samples[samples.length - 1];
  const holdStart = samples.find((s) => s.timeS >= end.timeS - HOLD_S) ?? samples[0];
  const holdSamples = samples.filter((s) => s.timeS >= holdStart.timeS);
  const holdDisplacement = Math.max(...holdSamples.map((s) => Math.abs(s.pistonX - end.pistonX)));
  const stoppedForHold = holdDisplacement <= STOP_DISPLACEMENT_M && Math.abs(end.pistonVelocity) < 1e-4;
  const holdOverlap = Math.max(...holdSamples.map((s) => Math.max(s.overlapFloor, s.overlapCeiling, s.overlapSides)));
  const holdPistonForce = holdSamples.reduce((sum, s) => sum + s.pistonSphereForce, 0) / holdSamples.length;
  const holdChannelForce = holdSamples.reduce((sum, s) => sum + s.sphereChannelForce, 0) / holdSamples.length;

  const sphereFinalX = end.sphereX;
  const narrowStartX = (ENTRANCE_GAP - SPHERE_DIAMETER) / slope;
  const spherePassedNarrowSection = sphereFinalX !== null && sphereFinalX > CHANNEL_LENGTH;
  const pistonTravel = end.pistonX - pistonStartX;

  let outcome: string;
  if (!options.includeSphere) {
    outcome = end.pistonX > CHANNEL_LENGTH && Math.abs(end.pistonVelocity - TARGET_SPEED_M_S) < 0.05 * TARGET_SPEED_M_S
      ? "actuator moved freely"
      : "actuator did not move freely";
  } else if (unstable) {
    outcome = "numerical instability";
  } else if (spherePassedNarrowSection || maxOverlapOverFloor > OVERLAP_LIMIT_M || maxPistonSphereOverlap > OVERLAP_LIMIT_M) {
    outcome = "failed: sphere passed through or overlap exceeded 10 µm";
  } else if (stoppedForHold && holdPistonForce > 0) {
    outcome = "sustained jam";
  } else {
    outcome = "failed: no sustained jam";
  }

  const result = {
    name: options.name,
    contactNaturalFrequencyHz: options.frequencyHz ?? p.contactNaturalFrequency,
    channelBodyType: options.kinematicChannel ? "stationary kinematic, position-based" : "fixed",
    channelIsKinematic: channelBody.isKinematic(),
    channelMaximumDisplacementUm: (channelMaximumDisplacement / MM) * 1000,
    solverIterations,
    internalPgsIterations,
    timestepS: timestep,
    includeSphere: options.includeSphere,
    sphereMassKg: options.includeSphere ? sphereBody?.mass() ?? null : null,
    sphereMassFactor: options.massFactor ?? 1,
    actuatorForceN: options.forceN,
    outcome,
    passed:
      options.includeSphere
        ? outcome === "sustained jam" && maxOverlapOverFloor <= OVERLAP_LIMIT_M && maxPistonSphereOverlap <= OVERLAP_LIMIT_M
        : outcome === "actuator moved freely",
    initialOverlapUm: {
      floor: initialOverlap.floor / MM * 1000,
      ceiling: initialOverlap.ceiling / MM * 1000,
      sides: initialOverlap.sides / MM * 1000,
    },
    pistonStartMm: pistonStartX / MM,
    pistonFinalMm: end.pistonX / MM,
    pistonTravelMm: pistonTravel / MM,
    pistonFinalVelocityMmS: (end.pistonVelocity / MM),
    pistonDisplacementDuringFinalHalfSecondUm: (holdDisplacement / MM) * 1000,
    stoppedForFinalHalfSecond: stoppedForHold,
    sphereStartMm: options.includeSphere ? { x: sphereStartX / MM, y: SPHERE_RADIUS / MM, z: 0 } : null,
    sphereFinalMm:
      sphereFinalX === null ? null : { x: sphereFinalX / MM, y: (end.sphereY ?? 0) / MM, z: (end.sphereZ ?? 0) / MM },
    gapWhereChannelHeightEqualsSphereDiameterMm: narrowStartX / MM,
    localGapAtFinalSpherePositionMm: end.localGap === null ? null : end.localGap / MM,
    spherePassedBeyondNarrowEnd: spherePassedNarrowSection,
    maximumPistonSphereOverlapUm: (maxPistonSphereOverlap / MM) * 1000,
    pistonSphereContactForceEvents: pistonSphereEvents,
    collisionGroups: {
      piston: "0x" + pistonCollider.collisionGroups().toString(16),
      sphere: sphereCollider ? "0x" + sphereCollider.collisionGroups().toString(16) : null,
    },
    maximumOverlapWhileOverFloorUm: (maxOverlapOverFloor / MM) * 1000,
    maximumOverlapWhileOverFloorTimeS: maxOverlapOverFloorTime,
    farthestSphereXWhileOverFloorMm: Number.isFinite(maxSphereXOverFloor) ? maxSphereXOverFloor / MM : null,
    sphereFellOffEndOfFloor: sphereLeftFloor,
    spherePassedThroughMinimumGapSection: Number.isFinite(maxSphereXOverFloor) && maxSphereXOverFloor > CHANNEL_LENGTH + SPHERE_RADIUS,
    maximumOverlapUm: (maxOverlap / MM) * 1000,
    maximumOverlapTimeS: maxOverlapTime,
    maximumOverlapDuringFinalHalfSecondUm: (holdOverlap / MM) * 1000,
    actuatorForceLimitN: options.forceN,
    peakPistonSphereForceN: peakPistonSphereForce,
    peakSphereChannelForceN: peakSphereChannelForce,
    meanPistonSphereForceDuringFinalHalfSecondN: holdPistonForce,
    meanSphereChannelForceDuringFinalHalfSecondN: holdChannelForce,
    unstable,
    runtimeMs,
    samples: samples.filter((_, i) => i % 10 === 0).map((s) => ({
      timeS: +s.timeS.toFixed(4),
      pistonXMm: +(s.pistonX / MM).toFixed(5),
      sphereXMm: s.sphereX === null ? null : +(s.sphereX / MM).toFixed(5),
      sphereYMm: s.sphereY === null ? null : +(s.sphereY / MM).toFixed(5),
      overlapUm: +((Math.max(s.overlapFloor, s.overlapCeiling, s.overlapSides) / MM) * 1000).toFixed(3),
      localGapMm: s.localGap === null ? null : +(s.localGap / MM).toFixed(5),
      pistonSphereForceN: +s.pistonSphereForce.toFixed(6),
    })),
  };
  world.free();
  events.free();
  return result;
}

const importedAsModule = process.argv[1] === undefined || !path.resolve(process.argv[1]).endsWith(`${path.sep}jamming.ts`);
if (!importedAsModule) {
await initRapier();

const stage = process.argv.includes("--stage=2") ? 2 : 1;
const frequencies = stage === 2 ? [120, 500, 2000, 8000] : [defaultParams.contactNaturalFrequency];

const results = [];
for (const frequencyHz of frequencies) {
  const suffix = stage === 2 ? `, ${frequencyHz} Hz` : "";
  results.push(
    await runCase({ name: `Negative control, no sphere, controller load${suffix}`, includeSphere: false, forceN: CONTROLLER_FORCE_N, frequencyHz }),
    await runCase({ name: `0.3 mm sphere, controller load${suffix}`, includeSphere: true, forceN: CONTROLLER_FORCE_N, frequencyHz }),
    await runCase({ name: `0.3 mm sphere, motor torque limit load${suffix}`, includeSphere: true, forceN: LIMIT_FORCE_N, frequencyHz }),
  );
}

const report = {
  generated: new Date().toISOString(),
  stage,
  description:
    "Rigid 0.3 mm sphere pushed by a force-limited piston through a fixed channel that converges from 0.6 mm to 0.132 mm. Side walls prevent lateral escape. The piston collides only with the sphere.",
  geometry: {
    sphereDiameterMm: SPHERE_DIAMETER / MM,
    entranceGapMm: ENTRANCE_GAP / MM,
    minimumGapMm: MIN_GAP / MM,
    convergingLengthMm: CHANNEL_LENGTH / MM,
    sideWallSeparationMm: (2 * SIDE_HALF_WIDTH) / MM,
  },
  settings: {
    contactNaturalFrequencyHz: frequencies,
    solverIterations: defaultParams.solverIterations,
    internalPgsIterations: defaultParams.internalPgsIterations,
    timestepS: TIMESTEP,
    lengthUnitM: defaultParams.lengthUnitM,
    normalizedAllowedLinearError: defaultParams.normalizedAllowedLinearError,
    allowedLinearErrorUm: defaultParams.normalizedAllowedLinearError * defaultParams.lengthUnitM * 1e6,
    normalizedPredictionDistance: 0.002,
    ccd: defaultParams.ccd,
    durationS: DURATION_S,
    sustainedJamDurationS: HOLD_S,
    pistonMassKg: 0.001,
    actuator: "Prismatic joint velocity motor targeting the drum surface speed, with motor force capped at the actuator force limit.",
    targetSpeedMmS: TARGET_SPEED_M_S / MM,
    drumRadiusForForceConversionMm: DRUM_RADIUS_M / MM,
    controllerTorqueMicroNm: CONTROLLER_TORQUE_NM * 1e6,
    controllerForceN: CONTROLLER_FORCE_N,
    motorLimitForceN: LIMIT_FORCE_N,
  },
  acceptance: {
    sustainedJamSeconds: HOLD_S,
    maximumOverlapUm: OVERLAP_LIMIT_M * 1e6,
    criterion: "The 300 µm sphere cannot pass through the 132 µm gap, the piston remains stopped for at least 0.5 s under sustained force, and overlap stays below 10 µm.",
  },
  results,
};

const outDir = path.resolve("results/jamming");
fs.mkdirSync(outDir, { recursive: true });
fs.writeFileSync(path.join(outDir, `stage-${stage}.json`), JSON.stringify(report, null, 2));

for (const r of results) {
  console.log(
    [
      r.name,
      r.outcome,
      `piston ${r.pistonStartMm.toFixed(3)} -> ${r.pistonFinalMm.toFixed(3)} mm`,
      r.sphereFinalMm ? `sphere final x ${r.sphereFinalMm.x.toFixed(4)} mm, y ${r.sphereFinalMm.y.toFixed(4)} mm` : "",
      `max overlap over floor ${r.maximumOverlapWhileOverFloorUm.toFixed(3)} µm at ${r.maximumOverlapWhileOverFloorTimeS.toFixed(4)} s`,
      `farthest sphere x over floor ${r.farthestSphereXWhileOverFloorMm === null ? "n/a" : r.farthestSphereXWhileOverFloorMm.toFixed(4)} mm`,
      `passed minimum-gap section ${r.spherePassedThroughMinimumGapSection}`,
      `fell off floor ${r.sphereFellOffEndOfFloor}`,
      `max piston-sphere overlap ${r.maximumPistonSphereOverlapUm.toFixed(3)} µm`,
      `piston-sphere force events ${r.pistonSphereContactForceEvents}`,
      `groups ${JSON.stringify(r.collisionGroups)}`,
      `final 0.5 s piston displacement ${r.pistonDisplacementDuringFinalHalfSecondUm.toFixed(3)} µm`,
      `mean piston-sphere force ${r.meanPistonSphereForceDuringFinalHalfSecondN.toFixed(5)} N`,
      `final speed ${r.pistonFinalVelocityMmS.toFixed(4)} mm/s`,
      `initial overlap ${JSON.stringify(r.initialOverlapUm)}`,
      `runtime ${r.runtimeMs.toFixed(0)} ms`,
    ]
      .filter(Boolean)
      .join(" | "),
  );
}
console.log(`gap equals sphere diameter at x = ${results[1].gapWhereChannelHeightEqualsSphereDiameterMm.toFixed(4)} mm`);
console.log(`controller force ${CONTROLLER_FORCE_N.toFixed(4)} N, limit force ${LIMIT_FORCE_N.toFixed(4)} N`);
}
