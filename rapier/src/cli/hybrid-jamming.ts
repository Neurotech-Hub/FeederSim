/**
 * Hybrid jamming validation, stages 1 and 2.
 *
 * Stage 1: rigid 0.3 mm sphere in a channel converging from 0.6 mm to 0.132 mm,
 * pushed by a force-limited piston, with a negative control without the sphere.
 * Stage 2: wider channel whose minimum gap exceeds the sphere diameter, and
 * unconstrained escape, checked for false jams.
 *
 * Rapier advances the bodies. The independent analyzer checks the analytic
 * surfaces and limits the piston to the last mechanically admissible position.
 */
import fs from "node:fs";
import path from "node:path";
import RAPIER from "@dimforge/rapier3d-compat";
import { analyzeJamming, boxMesh, particleClearance, particleSurfaceContacts, surfaceFromMesh, type ParticleGeometry, type SurfaceGeometry } from "../core/jamming";
import { defaultParams } from "../core/params";
import { initRapier } from "../core/simulation";

const MM = 0.001;
const SPHERE_DIAMETER = 0.3 * MM;
const SPHERE_RADIUS = SPHERE_DIAMETER / 2;
const CHANNEL_LENGTH = 4 * MM;
const ENTRANCE_GAP = 0.6 * MM;
const SIDE_HALF_WIDTH = 0.25 * MM;
const TIMESTEP = 0.000125;
const DURATION_S = 2.0;
const HOLD_S = 0.5;
const STOP_DISPLACEMENT_M = 1e-6;
const OVERLAP_LIMIT_M = 10e-6;
/** Geometric enforcement target, kept well below the 10 µm acceptance limit. */
const ENFORCEMENT_LIMIT_M = 1e-6;
const DRUM_RADIUS_M = 0.007;
const CONTROLLER_TORQUE_NM = 0.02 * 0.35 + 0.0008 * ((15 * 2 * Math.PI) / 60);
const CONTROLLER_FORCE_N = CONTROLLER_TORQUE_NM / DRUM_RADIUS_M;
const LIMIT_FORCE_N = defaultParams.torqueLimitNm / DRUM_RADIUS_M;
const TARGET_SPEED_M_S = ((defaultParams.motorSpeedRpm * 2 * Math.PI) / 60) * DRUM_RADIUS_M;
const gainForMotor = CONTROLLER_FORCE_N / (0.01 * TARGET_SPEED_M_S);

function groups(membership: number, filter: number): number {
  return (((membership & 0xffff) << 16) | (filter & 0xffff)) >>> 0;
}
const CHANNEL = 0x0001;
const SPHERE = 0x0002;
const PISTON = 0x0004;

function prismMesh(name: string, profile: [number, number][], z0: number, z1: number) {
  // Extrude a closed polygon in the x-y plane along z. Profile is counter-clockwise.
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

/** Rotate a mesh about the y axis around the origin. */
function rotateMeshY(mesh: ReturnType<typeof boxMesh>, angle: number) {
  const c = Math.cos(angle), s = Math.sin(angle);
  const vertices = new Float32Array(mesh.vertices);
  for (let i = 0; i < vertices.length; i += 3) {
    const x = vertices[i], z = vertices[i + 2];
    vertices[i] = c * x + s * z;
    vertices[i + 2] = -s * x + c * z;
  }
  return { ...mesh, vertices };
}

const ANGLED_WALL_ANGLE = (20 * Math.PI) / 180;

function angledWallMesh() {
  // Wall on the -z side. Its face approaches the centre line as x increases,
  // so contact with it pushes the sphere toward the open +z side.
  const length = 12 * MM;
  const thickness = 1 * MM;
  const wall = boxMesh("angled-side", [-length / 2, -thickness, -thickness], [length / 2, 2 * MM, 0]);
  const rotated = rotateMeshY(wall, -ANGLED_WALL_ANGLE);
  const vertices = new Float32Array(rotated.vertices);
  // Place the wall so that it meets the sphere while the channel is still wider
  // than the sphere, and then crosses toward +z. Contact before the sphere is
  // compressed between the floor and ceiling directs it toward the open side.
  for (let i = 0; i < vertices.length; i += 3) {
    vertices[i] += 0.6 * MM;
    vertices[i + 2] -= 0.32 * MM;
  }
  return { ...rotated, vertices };
}

function channelMeshes(minGap: number, sideWalls: boolean, angledSide = false) {
  const slope = (ENTRANCE_GAP - minGap) / CHANNEL_LENGTH;
  const thickness = 1 * MM;
  const floorStart = -3 * MM;
  const floorEnd = CHANNEL_LENGTH + 3 * MM;
  const zHalf = 2 * MM;
  const meshes = [
    boxMesh("floor", [floorStart, -thickness, -zHalf], [floorEnd, 0, zHalf]),
  ];
  // Ceiling solid above the underside. Underside follows entrance gap, slope, then minimum gap.
  const profile: [number, number][] = [
    [-3 * MM, ENTRANCE_GAP],
    [0, ENTRANCE_GAP],
    [CHANNEL_LENGTH, minGap],
    [CHANNEL_LENGTH + 3 * MM, minGap],
    [CHANNEL_LENGTH + 3 * MM, ENTRANCE_GAP + thickness],
    [-3 * MM, ENTRANCE_GAP + thickness],
  ];
  // Clockwise profile would reverse winding; reverse to counter-clockwise.
  meshes.push(prismMesh("ceiling", [...profile].reverse(), -zHalf, zHalf));
  if (sideWalls) {
    for (const sign of [-1, 1]) {
      const inner = sign * SIDE_HALF_WIDTH;
      const outer = sign * (SIDE_HALF_WIDTH + thickness);
      meshes.push(boxMesh(`side-${sign}`, [floorStart, -thickness, Math.min(inner, outer)], [floorEnd, 2 * MM, Math.max(inner, outer)]));
    }
  }
  if (angledSide) meshes.push(angledWallMesh());
  return { meshes, slope };
}

function ceilingDistance(x: number, y: number, minGap: number): number {
  const slope = (ENTRANCE_GAP - minGap) / CHANNEL_LENGTH;
  const length = Math.hypot(slope, 1);
  if (x >= CHANNEL_LENGTH) return minGap - y;
  if (x <= 0) return ENTRANCE_GAP - y;
  return (ENTRANCE_GAP - slope * x - y) / length;
}

export async function runHybridCase(options: {
  name: string;
  includeSphere: boolean;
  forceN: number;
  minGap: number;
  sideWalls: boolean;
  analyzer: boolean;
  angledSide?: boolean;
  reverseAtS?: number;
  resumeForwardAtS?: number;
}) {
  const p = defaultParams;
  const world = new RAPIER.World({ x: 0, y: -p.gravity, z: 0 });
  world.lengthUnit = p.lengthUnitM;
  world.timestep = TIMESTEP;
  world.numSolverIterations = p.solverIterations;
  world.numInternalPgsIterations = p.internalPgsIterations;
  world.integrationParameters.normalizedAllowedLinearError = p.normalizedAllowedLinearError;
  world.integrationParameters.normalizedPredictionDistance = 0.002;
  world.integrationParameters.contact_natural_frequency = p.contactNaturalFrequency;
  world.maxCcdSubsteps = p.ccd ? 2 : 0;

  const surfaceFriction = Math.max(0, 2 * p.frictionPelletHousing - p.frictionPelletPellet);
  const surfaceRestitution = Math.max(0, 2 * p.restitutionPelletHopper - p.restitutionPelletPellet);
  const material = (desc: RAPIER.ColliderDesc, friction: number, restitution: number) =>
    desc.setFriction(friction).setRestitution(restitution)
      .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Average)
      .setRestitutionCombineRule(RAPIER.CoefficientCombineRule.Average);

  const channelBody = world.createRigidBody(RAPIER.RigidBodyDesc.kinematicPositionBased());
  const thickness = 1 * MM;
  const floorStart = -3 * MM;
  const floorEnd = CHANNEL_LENGTH + 3 * MM;
  const addChannel = (desc: RAPIER.ColliderDesc) =>
    world.createCollider(material(desc, surfaceFriction, surfaceRestitution).setCollisionGroups(groups(CHANNEL, SPHERE)), channelBody);
  addChannel(RAPIER.ColliderDesc.cuboid((floorEnd - floorStart) / 2, thickness / 2, 2 * MM).setTranslation((floorStart + floorEnd) / 2, -thickness / 2, 0));
  const slope = (ENTRANCE_GAP - options.minGap) / CHANNEL_LENGTH;
  const angle = Math.atan(slope);
  const slabLength = CHANNEL_LENGTH / Math.cos(angle);
  const midX = CHANNEL_LENGTH / 2;
  const midGap = ENTRANCE_GAP - slope * midX;
  addChannel(
    RAPIER.ColliderDesc.cuboid(slabLength / 2, thickness / 2, 2 * MM)
      .setTranslation(midX + Math.sin(angle) * (thickness / 2), midGap + Math.cos(angle) * (thickness / 2), 0)
      .setRotation({ x: 0, y: 0, z: Math.sin(-angle / 2), w: Math.cos(-angle / 2) }),
  );
  addChannel(RAPIER.ColliderDesc.cuboid(1.5 * MM, thickness / 2, 2 * MM).setTranslation(CHANNEL_LENGTH + 1.5 * MM, options.minGap + thickness / 2, 0));
  addChannel(RAPIER.ColliderDesc.cuboid(1.5 * MM, thickness / 2, 2 * MM).setTranslation(-1.5 * MM, ENTRANCE_GAP + thickness / 2, 0));
  if (options.sideWalls) {
    for (const sign of [-1, 1]) {
      addChannel(RAPIER.ColliderDesc.cuboid((floorEnd - floorStart) / 2, 2 * MM, thickness / 2).setTranslation((floorStart + floorEnd) / 2, 1 * MM, sign * (SIDE_HALF_WIDTH + thickness / 2)));
    }
  }
  if (options.angledSide) {
    const wall = angledWallMesh();
    addChannel(RAPIER.ColliderDesc.trimesh(wall.vertices, wall.indices, RAPIER.TriMeshFlags.FIX_INTERNAL_EDGES));
  }

  const pistonHalfX = 0.1 * MM;
  const pistonStartX = -1.2 * MM;
  const pistonBody = world.createRigidBody(
    RAPIER.RigidBodyDesc.dynamic()
      .setTranslation(pistonStartX, ENTRANCE_GAP / 2, 0)
      .enabledTranslations(true, false, false)
      .enabledRotations(false, false, false)
      .setCcdEnabled(p.ccd)
      .setCanSleep(false)
      .setGravityScale(0),
  );
  world.createCollider(
    material(RAPIER.ColliderDesc.cuboid(pistonHalfX, (ENTRANCE_GAP / 2) * 0.95, SIDE_HALF_WIDTH * 0.95).setMass(0.001), surfaceFriction, surfaceRestitution)
      .setCollisionGroups(groups(PISTON, SPHERE)),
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
  const sphereStartX = -0.5 * MM;
  let sphereMass = 0;
  if (options.includeSphere) {
    const pelletVolume = Math.PI * ((p.pelletDiameterMm * MM) / 2) ** 2 * p.pelletHeightMm * MM;
    sphereMass = (p.pelletMassKg / pelletVolume) * (4 / 3) * Math.PI * SPHERE_RADIUS ** 3;
    sphereBody = world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(sphereStartX, SPHERE_RADIUS, 0)
        .setLinearDamping(p.linearDamping)
        .setAngularDamping(p.angularDamping)
        .setCcdEnabled(p.ccd)
        .setCanSleep(false),
    );
    world.createCollider(
      material(RAPIER.ColliderDesc.ball(SPHERE_RADIUS).setMass(sphereMass), p.frictionDebris, Math.max(0, 2 * p.restitutionDebris - p.restitutionPelletPellet))
        .setCollisionGroups(groups(SPHERE, CHANNEL | PISTON)),
      sphereBody,
    );
  }

  const { meshes } = channelMeshes(options.minGap, options.sideWalls, options.angledSide);
  const channelSurface = surfaceFromMesh("channel", "hopper", meshes, (surfaceFriction + p.frictionDebris) / 2, { kind: "fixed" }, 0.0005);
  const pistonMesh = boxMesh(
    "piston",
    [-pistonHalfX, ENTRANCE_GAP / 2 - (ENTRANCE_GAP / 2) * 0.95, -SIDE_HALF_WIDTH * 0.95],
    [pistonHalfX, ENTRANCE_GAP / 2 + (ENTRANCE_GAP / 2) * 0.95, SIDE_HALF_WIDTH * 0.95],
  );
  const pistonIndexSurface = surfaceFromMesh("piston", "actuator", [pistonMesh], (surfaceFriction + p.frictionDebris) / 2, { kind: "translation", offset: [pistonStartX, 0, 0] }, 0.0005);
  const pistonSurface = (x: number): SurfaceGeometry => ({ ...pistonIndexSurface, motion: { kind: "translation", offset: [x, 0, 0] } });

  const particle = (): ParticleGeometry[] => {
    if (!sphereBody) return [];
    const t = sphereBody.translation();
    const r = sphereBody.rotation();
    return [{
      id: 0,
      kind: "sphere",
      position: [t.x, t.y, t.z],
      rotation: [r.x, r.y, r.z, r.w],
      spheres: new Float32Array([0, 0, 0, SPHERE_RADIUS]),
      massKg: sphereMass,
    }];
  };

  const overlapOf = () => {
    if (!sphereBody) return { channel: 0, piston: 0 };
    const c = sphereBody.translation();
    const floor = Math.max(0, SPHERE_RADIUS - c.y);
    const ceiling = Math.max(0, SPHERE_RADIUS - ceilingDistance(c.x, c.y, options.minGap));
    const sides = options.sideWalls ? Math.max(0, SPHERE_RADIUS - (SIDE_HALF_WIDTH - Math.abs(c.z))) : 0;
    const piston = pistonBody.translation();
    const pistonHalfY = (ENTRANCE_GAP / 2) * 0.95;
    const dx = Math.max(Math.abs(c.x - piston.x) - pistonHalfX, 0);
    const dy = Math.max(Math.abs(c.y - ENTRANCE_GAP / 2) - pistonHalfY, 0);
    const dz = Math.max(Math.abs(c.z) - SIDE_HALF_WIDTH * 0.95, 0);
    const inside = dx === 0 && dy === 0 && dz === 0;
    const pistonOverlap = inside
      ? SPHERE_RADIUS + Math.min(pistonHalfX - Math.abs(c.x - piston.x), pistonHalfY - Math.abs(c.y - ENTRANCE_GAP / 2))
      : Math.max(0, SPHERE_RADIUS - Math.hypot(dx, dy, dz));
    const overFloor = c.x >= floorStart && c.x <= floorEnd;
    let channel = overFloor ? Math.max(floor, ceiling, sides) : 0;
    if (options.angledSide && overFloor) {
      const current = particle()[0];
      channel = Math.max(channel, Math.max(0, -particleClearance(current, [channelSurface])));
    }
    return { channel, piston: pistonOverlap };
  };

  const save = () => {
    const state = (body: RAPIER.RigidBody) => ({
      t: { ...body.translation() },
      r: { ...body.rotation() },
      v: { ...body.linvel() },
      w: { ...body.angvel() },
    });
    return { piston: state(pistonBody), sphere: sphereBody ? state(sphereBody) : null };
  };
  const restore = (saved: ReturnType<typeof save>) => {
    const apply = (body: RAPIER.RigidBody, s: NonNullable<ReturnType<typeof save>["sphere"]>) => {
      body.setTranslation(s.t, true);
      body.setRotation(s.r, true);
      body.setLinvel(s.v, true);
      body.setAngvel(s.w, true);
    };
    apply(pistonBody, saved.piston);
    if (sphereBody && saved.sphere) apply(sphereBody, saved.sphere);
  };

  const samples: { timeS: number; pistonX: number; pistonVelocity: number; sphereX: number | null; sphereY: number | null; sphereZ: number | null; overlap: number; classification: string }[] = [];
  const steps = Math.round(DURATION_S / TIMESTEP);
  const started = performance.now();
  let maxChannelOverlap = 0;
  let maxPistonOverlap = 0;
  let maxSphereX = -Infinity;
  let limitedSteps = 0;
  let rollbacks = 0;
  let unresolvedLimits = 0;
  let corrections = 0;
  let lastValid: ReturnType<typeof save> | null = null;
  const projectOutOfPenetration = (): boolean => {
    if (!sphereBody) return true;
    const start = save();
    for (let iteration = 0; iteration < 40; iteration++) {
      const overlap = overlapOf();
      if (overlap.channel <= ENFORCEMENT_LIMIT_M && overlap.piston <= ENFORCEMENT_LIMIT_M) return true;
      const current = particle()[0];
      const pistonX = pistonBody.translation().x;
      const contacts = [
        ...particleSurfaceContacts(current, channelSurface, ENFORCEMENT_LIMIT_M).contacts,
        ...particleSurfaceContacts(current, pistonSurface(pistonX), ENFORCEMENT_LIMIT_M).contacts,
      ].filter((contact) => contact.clearance < -ENFORCEMENT_LIMIT_M * 0.5);
      if (contacts.length === 0) break;
      // Cyclic projection onto the half-space of each penetrating contact.
      // The displacement stays local and follows the contact normals, including
      // the lateral component of an angled surface.
      const position = sphereBody.translation();
      let x = position.x, y = position.y, z = position.z;
      const origin = { x, y, z };
      for (const contact of contacts) {
        const moved = contact.normal[0] * (x - origin.x) + contact.normal[1] * (y - origin.y) + contact.normal[2] * (z - origin.z);
        const required = -contact.clearance - ENFORCEMENT_LIMIT_M * 0.5 - moved;
        if (required <= 0) continue;
        x += contact.normal[0] * required;
        y += contact.normal[1] * required;
        z += contact.normal[2] * required;
      }
      sphereBody.setTranslation({ x, y, z }, true);
    }
    let overlap = overlapOf();
    if (overlap.channel <= ENFORCEMENT_LIMIT_M && overlap.piston <= ENFORCEMENT_LIMIT_M) return true;
    // In a converging channel, moving back toward the wider entrance reduces
    // compression between the floor and ceiling. Use that only when the piston
    // does not block the backward motion.
    const position = sphereBody.translation();
    for (let i = 1; i <= 200; i++) {
      sphereBody.setTranslation({ x: position.x - i * 0.5e-6, y: position.y, z: position.z }, true);
      overlap = overlapOf();
      if (overlap.piston > ENFORCEMENT_LIMIT_M) break;
      if (overlap.channel <= ENFORCEMENT_LIMIT_M) return true;
    }
    restore(start);
    return false;
  };
  let axialMoves = 0;
  let commandReversed = false;
  let reversalStarted = false;
  let pistonAtReversal: number | null = null;
  let minimumPistonAfterReversal = Infinity;
  let pistonAfterResume: number | null = null;
  let maximumSphereZ = -Infinity;
  let minimumSphereZ = Infinity;
  let held = false;
  let heldX = 0;
  let lastClassification = "Free";
  const classifications: Record<string, number> = {};
  let stallStart: number | null = null;
  let longestStall = 0;
  let analyzerTimeMs = 0;

  let currentStep = 0;
  let fullAnalyses = 0;
  let proximitySkips = 0;
  let cachedJamSteps = 0;
  let lightweightChecks = 0;
  let cachedJam: {
    result: ReturnType<typeof analyzeJamming>;
    sphere: { x: number; y: number; z: number };
    pistonX: number;
    overlap: number;
    reversed: boolean;
    step: number;
  } | null = null;
  /** Periodic full reevaluation of a cached obstruction, in simulation steps. */
  const periodicCheckSteps = Math.round(0.1 / TIMESTEP);
  const movementThresholdM = 5e-6;
  const clearanceChangeThresholdM = 2e-6;

  const analyzeAt = (fromX: number, toX: number) => {
    const t0 = performance.now();
    fullAnalyses++;
    const current = [channelSurface, { ...pistonIndexSurface, motion: { kind: "translation" as const, offset: [fromX, 0, 0] as [number, number, number] } }];
    const proposed = [channelSurface, { ...pistonSurface(toX) }];
    const result = analyzeJamming(particle(), current, proposed, {
      gravity: [0, -p.gravity, 0],
      drumAxis: [0, 0, 1],
      drumPivot: [0, 0, 0],
      rotationDirection: 1,
      availableTorqueNm: options.forceN * DRUM_RADIUS_M,
      proximityM: 0.0002,
      contactDistanceM: 20e-6,
      penetrationLimitM: ENFORCEMENT_LIMIT_M,
      particleFriction: p.frictionDebris,
      axialDirection: [0, 0, 1],
    });
    analyzerTimeMs += performance.now() - t0;
    if (result.classification === "Geometric obstruction" && result.stallsMotor && sphereBody && !commandReversed) {
      const t = sphereBody.translation();
      const overlap = overlapOf();
      cachedJam = {
        result,
        sphere: { x: t.x, y: t.y, z: t.z },
        pistonX: pistonBody.translation().x,
        overlap: Math.max(overlap.channel, overlap.piston),
        reversed: commandReversed,
        step: currentStep,
      };
    } else if (result.classification !== "Geometric obstruction") {
      cachedJam = null;
    }
    return result;
  };

  /** Reuse an established obstruction while the configuration remains unchanged. */
  const cachedObstruction = (): ReturnType<typeof analyzeJamming> | null => {
    if (!cachedJam || !sphereBody || !held) return null;
    if (commandReversed !== cachedJam.reversed) return null;
    if (currentStep - cachedJam.step >= periodicCheckSteps) return null;
    const t = sphereBody.translation();
    const moved = Math.hypot(t.x - cachedJam.sphere.x, t.y - cachedJam.sphere.y, t.z - cachedJam.sphere.z);
    if (moved > movementThresholdM) return null;
    if (Math.abs(pistonBody.translation().x - cachedJam.pistonX) > movementThresholdM) return null;
    lightweightChecks++;
    const overlap = overlapOf();
    if (Math.abs(Math.max(overlap.channel, overlap.piston) - cachedJam.overlap) > clearanceChangeThresholdM) return null;
    if (overlap.channel > OVERLAP_LIMIT_M || overlap.piston > OVERLAP_LIMIT_M) return null;
    cachedJamSteps++;
    return cachedJam.result;
  };

  for (let step = 0; step <= steps; step++) {
    currentStep = step;
    if (process.env.HYBRID_PROGRESS && step % 200 === 0) {
      console.error(`progress ${options.name} step ${step} time ${(step * TIMESTEP).toFixed(3)} piston ${(pistonBody.translation().x / MM).toFixed(4)} analyzer ${analyzerTimeMs.toFixed(0)} ms rollbacks ${rollbacks} held ${held} class ${lastClassification} overlap ${JSON.stringify(overlapOf())} classes ${JSON.stringify(classifications)}`);
    }
    if (step > 0) {
      channelBody.setNextKinematicTranslation({ x: 0, y: 0, z: 0 });
      channelBody.setNextKinematicRotation({ x: 0, y: 0, z: 0, w: 1 });
      const time = step * TIMESTEP;
      if (options.reverseAtS !== undefined) {
        const reversing = time >= options.reverseAtS && (options.resumeForwardAtS === undefined || time < options.resumeForwardAtS);
        if (reversing !== commandReversed) {
          commandReversed = reversing;
          joint.configureMotorVelocity(reversing ? -TARGET_SPEED_M_S : TARGET_SPEED_M_S, gainForMotor);
          joint.setMotorMaxForce(options.forceN);
          if (reversing) {
            held = false;
            reversalStarted = true;
          }
        }
      }
      const before = save();
      const pistonBefore = before.piston.t.x;
      if (held && options.analyzer) {
        pistonBody.setTranslation({ x: heldX, y: ENTRANCE_GAP / 2, z: 0 }, true);
        pistonBody.setLinvel({ x: 0, y: 0, z: 0 }, true);
      }
      world.step();
      if (options.analyzer && sphereBody) {
        const pistonAfter = pistonBody.translation().x;
        const overlap = overlapOf();
        const movedForward = pistonAfter > pistonBefore + 1e-12;
        if (held) {
          // Reuse the established obstruction unless reversal, movement, a clearance
          // change, or the periodic check requires a full analysis.
          const result = cachedObstruction() ?? analyzeAt(heldX, heldX + Math.max(TARGET_SPEED_M_S * TIMESTEP, 1e-7));
          lastClassification = result.classification;
          // Release the hold when reversal is commanded, or when the obstruction
          // is no longer present. A displaceable particle must not keep the actuator stopped.
          if (commandReversed || !result.stallsMotor) held = false;
          if (pistonBody.translation().x > heldX) {
            pistonBody.setTranslation({ x: heldX, y: ENTRANCE_GAP / 2, z: 0 }, true);
            pistonBody.setLinvel({ x: 0, y: 0, z: 0 }, true);
          }
        } else if (!commandReversed && (movedForward || overlap.channel > ENFORCEMENT_LIMIT_M || overlap.piston > ENFORCEMENT_LIMIT_M)) {
          // Inexpensive proximity check. Full mechanical analysis runs only when
          // the piston is close to the sphere or either overlap exceeds the enforcement limit.
          const spherePosition = sphereBody.translation();
          const pistonFront = pistonAfter + pistonHalfX;
          const axialGap = spherePosition.x - SPHERE_RADIUS - pistonFront;
          const lateralSeparation = Math.abs(spherePosition.z) - SIDE_HALF_WIDTH * 0.95 - SPHERE_RADIUS;
          const approaching = axialGap <= 20e-6 && lateralSeparation <= 20e-6;
          const penetrating = overlap.channel > ENFORCEMENT_LIMIT_M || overlap.piston > ENFORCEMENT_LIMIT_M;
          if (!approaching && !penetrating) {
            proximitySkips++;
            lastClassification = "Free";
          } else {
          const result = analyzeAt(pistonBefore, Math.max(pistonAfter, pistonBefore));
          lastClassification = result.classification;
          const invalidOverlap = overlap.channel > ENFORCEMENT_LIMIT_M || overlap.piston > ENFORCEMENT_LIMIT_M;
          if (result.classification === "Geometric obstruction" || (invalidOverlap && result.classification === "Unresolved")) {
            // Unresolved interference limits the step so penetration cannot grow,
            // and it remains labelled Unresolved rather than Geometric obstruction.
            if (result.classification === "Unresolved") unresolvedLimits++;
            rollbacks++;
            restore(before);
            const admissibleX = pistonBefore + (Math.max(pistonAfter, pistonBefore) - pistonBefore) * result.admissibleFraction;
            held = true;
            heldX = Math.min(admissibleX, pistonBefore + Math.max(0, pistonAfter - pistonBefore));
            pistonBody.setTranslation({ x: heldX, y: ENTRANCE_GAP / 2, z: 0 }, true);
            pistonBody.setLinvel({ x: 0, y: 0, z: 0 }, true);
            // Advance the other bodies again while the piston is held at the admissible position.
            world.step();
            limitedSteps++;
          }
          }
        }
        // A displaceable particle that Rapier has pushed beyond the penetration limit
        // is moved to the feasible pose found by the escape analysis. The path to that
        // pose was checked for passage through a surface.
        const afterOverlap = overlapOf();
        if (afterOverlap.channel > ENFORCEMENT_LIMIT_M || afterOverlap.piston > ENFORCEMENT_LIMIT_M) {
          // Remove penetration by moving the sphere out of the contacting surfaces
          // along their normals. This corrects numerical overlap and does not move
          // the sphere along an escape direction that no force drives.
          const pistonX = pistonBody.translation().x;
          const correction = cachedObstruction() ?? analyzeAt(pistonX, pistonX + Math.max(TARGET_SPEED_M_S * TIMESTEP, 1e-7));
          lastClassification = correction.classification;
          const projected = projectOutOfPenetration();
          if (projected && (correction.classification !== "Geometric obstruction" || commandReversed)) {
            corrections++;
          } else if (correction.classification === "Displaceable debris" || correction.classification === "Free") {
            // The particle has a feasible motion. Do not restore its previous pose,
            // because that would erase displacement produced by contact with an
            // angled surface. Limit the piston if it still overlaps the sphere.
            const overlap = overlapOf();
            if (overlap.piston > ENFORCEMENT_LIMIT_M) {
              const sphereX = sphereBody.translation().x;
              const limitX = sphereX - SPHERE_RADIUS - pistonHalfX + ENFORCEMENT_LIMIT_M * 0.5;
              if (pistonBody.translation().x > limitX && pistonBody.translation().x > pistonBefore) {
                pistonBody.setTranslation({ x: Math.max(pistonBefore, limitX), y: ENTRANCE_GAP / 2, z: 0 }, true);
                pistonBody.setLinvel({ x: 0, y: 0, z: 0 }, true);
              }
            }
            projectOutOfPenetration();
            const remaining = overlapOf();
            if (remaining.channel > ENFORCEMENT_LIMIT_M || remaining.piston > ENFORCEMENT_LIMIT_M) {
              restore(before);
              if (lastValid) {
                const restored = overlapOf();
                if (restored.channel > ENFORCEMENT_LIMIT_M || restored.piston > ENFORCEMENT_LIMIT_M) restore(lastValid);
              }
            }
            corrections++;
          } else {
            // Reject the penetrating configuration and return to the state before this step.
            restore(before);
            const restoredOverlap = overlapOf();
            if (restoredOverlap.channel > ENFORCEMENT_LIMIT_M || restoredOverlap.piston > ENFORCEMENT_LIMIT_M) {
              if (lastValid) restore(lastValid);
            }
            if (!commandReversed && !held && pistonAfter >= pistonBefore && (lastClassification === "Geometric obstruction" || correction.classification === "Geometric obstruction")) {
              held = true;
              heldX = pistonBefore;
            }
            if (held) {
              pistonBody.setTranslation({ x: heldX, y: ENTRANCE_GAP / 2, z: 0 }, true);
              pistonBody.setLinvel({ x: 0, y: 0, z: 0 }, true);
            }
            rollbacks++;
          }
        }
        const validOverlap = overlapOf();
        if (validOverlap.channel <= ENFORCEMENT_LIMIT_M && validOverlap.piston <= ENFORCEMENT_LIMIT_M) lastValid = save();
        classifications[lastClassification] = (classifications[lastClassification] ?? 0) + 1;
      }
    }
    const piston = pistonBody.translation();
    const sphere = sphereBody?.translation() ?? null;
    const overlap = overlapOf();
    maxChannelOverlap = Math.max(maxChannelOverlap, overlap.channel);
    maxPistonOverlap = Math.max(maxPistonOverlap, overlap.piston);
    if (sphere && sphere.x >= floorStart && sphere.x <= floorEnd) maxSphereX = Math.max(maxSphereX, sphere.x);
    if (sphere) {
      maximumSphereZ = Math.max(maximumSphereZ, sphere.z);
      minimumSphereZ = Math.min(minimumSphereZ, sphere.z);
    }
    if (options.reverseAtS !== undefined && step * TIMESTEP >= options.reverseAtS) {
      if (pistonAtReversal === null) pistonAtReversal = piston.x;
      if (options.resumeForwardAtS === undefined || step * TIMESTEP < options.resumeForwardAtS) {
        minimumPistonAfterReversal = Math.min(minimumPistonAfterReversal, piston.x);
      } else {
        pistonAfterResume = piston.x;
      }
    }
    if (held) {
      if (stallStart === null) stallStart = step * TIMESTEP;
      longestStall = Math.max(longestStall, step * TIMESTEP - stallStart);
    } else if (stallStart !== null) {
      stallStart = null;
    }
    const sampleEvery = Math.max(1, Math.round(0.001 / TIMESTEP));
    if (step % sampleEvery === 0 || step === steps) {
      samples.push({
        timeS: step * TIMESTEP,
        pistonX: piston.x,
        pistonVelocity: pistonBody.linvel().x,
        sphereX: sphere?.x ?? null,
        sphereY: sphere?.y ?? null,
        sphereZ: sphere?.z ?? null,
        overlap: Math.max(overlap.channel, overlap.piston),
        classification: lastClassification,
      });
    }
  }
  const runtimeMs = performance.now() - started;
  const end = samples[samples.length - 1];
  const holdSamples = samples.filter((s) => s.timeS >= end.timeS - HOLD_S);
  const holdDisplacement = Math.max(...holdSamples.map((s) => Math.abs(s.pistonX - end.pistonX)));
  const stoppedForHold = holdDisplacement <= STOP_DISPLACEMENT_M && Math.abs(end.pistonVelocity) < 1e-4;
  const narrowStartX = (ENTRANCE_GAP - SPHERE_DIAMETER) / slope;
  const passed = end.sphereX !== null && end.sphereX > CHANNEL_LENGTH;

  let outcome: string;
  if (!options.includeSphere) {
    outcome = end.pistonX > CHANNEL_LENGTH && Math.abs(end.pistonVelocity - TARGET_SPEED_M_S) < 0.05 * TARGET_SPEED_M_S ? "actuator moved freely" : "actuator did not move freely";
  } else if (passed || maxChannelOverlap > OVERLAP_LIMIT_M || maxPistonOverlap > OVERLAP_LIMIT_M) {
    outcome = options.minGap < SPHERE_DIAMETER ? "failed: sphere passed through or overlap exceeded 10 µm" : "sphere passed through the wider channel";
  } else if (stoppedForHold && held) {
    outcome = "sustained jam";
  } else {
    outcome = "no sustained jam";
  }

  const stage1Pass = options.includeSphere
    ? outcome === "sustained jam" && maxChannelOverlap <= OVERLAP_LIMIT_M && maxPistonOverlap <= OVERLAP_LIMIT_M
    : outcome === "actuator moved freely";

  const result = {
    name: options.name,
    analyzer: options.analyzer,
    includeSphere: options.includeSphere,
    minimumGapMm: options.minGap / MM,
    sideWalls: options.sideWalls,
    sphereMassKg: options.includeSphere ? sphereMass : null,
    actuatorForceN: options.forceN,
    outcome,
    stage1Pass,
    falseJam: options.minGap > SPHERE_DIAMETER && (held || outcome === "sustained jam"),
    pistonStartMm: pistonStartX / MM,
    pistonFinalMm: end.pistonX / MM,
    pistonFinalVelocityMmS: end.pistonVelocity / MM,
    pistonDisplacementDuringFinalHalfSecondUm: holdDisplacement * 1e6,
    stoppedForFinalHalfSecond: stoppedForHold,
    sphereFinalMm: end.sphereX === null ? null : { x: end.sphereX / MM, y: (end.sphereY ?? 0) / MM },
    gapWhereChannelHeightEqualsSphereDiameterMm: narrowStartX / MM,
    farthestSphereXWhileOverFloorMm: Number.isFinite(maxSphereX) ? maxSphereX / MM : null,
    spherePassedBeyondNarrowEnd: passed,
    maximumChannelOverlapUm: maxChannelOverlap * 1e6,
    maximumPistonSphereOverlapUm: maxPistonOverlap * 1e6,
    analyzerHeldPiston: held,
    limitedSteps,
    rollbacks,
    unresolvedLimits,
    fullAnalyses,
    proximitySkips,
    cachedJamSteps,
    lightweightChecks,
    penetrationCorrections: corrections,
    axialEscapeMoves: axialMoves,
    reversalStarted,
    pistonAtReversalMm: pistonAtReversal === null ? null : pistonAtReversal / MM,
    minimumPistonAfterReversalMm: Number.isFinite(minimumPistonAfterReversal) ? minimumPistonAfterReversal / MM : null,
    pistonAfterResumeMm: pistonAfterResume === null ? null : pistonAfterResume / MM,
    sphereZRangeMm: sphereBody ? [minimumSphereZ / MM, maximumSphereZ / MM] : null,
    sphereFinalZMm: sphereBody ? sphereBody.translation().z / MM : null,
    angledSide: Boolean(options.angledSide),
    longestAnalyzerStallS: longestStall,
    classifications,
    finalClassification: lastClassification,
    analyzerTimeMs,
    runtimeMs,
    samples: samples.filter((_, i) => i % 20 === 0).map((s) => ({
      timeS: +s.timeS.toFixed(4),
      pistonXMm: +(s.pistonX / MM).toFixed(5),
      sphereXMm: s.sphereX === null ? null : +(s.sphereX / MM).toFixed(5),
      sphereYMm: s.sphereY === null ? null : +(s.sphereY / MM).toFixed(5),
      sphereZMm: s.sphereZ === null ? null : +(s.sphereZ / MM).toFixed(5),
      pistonVelocityMmS: +(s.pistonVelocity / MM).toFixed(5),
      overlapUm: +(s.overlap * 1e6).toFixed(3),
      classification: s.classification,
    })),
  };
  world.free();
  return result;
}

const direct = process.argv[1] && path.resolve(process.argv[1]).endsWith(`${path.sep}hybrid-jamming.ts`);
if (direct) {
  await initRapier();
  const stage = process.argv.includes("--stage=2") ? 2 : 1;
  const results: Awaited<ReturnType<typeof runHybridCase>>[] = [];
  if (stage === 1) {
    results.push(
      await runHybridCase({ name: "Negative control, no sphere", includeSphere: false, forceN: CONTROLLER_FORCE_N, minGap: 0.132 * MM, sideWalls: true, analyzer: true }),
      await runHybridCase({ name: "0.3 mm sphere, controller load", includeSphere: true, forceN: CONTROLLER_FORCE_N, minGap: 0.132 * MM, sideWalls: true, analyzer: true }),
      await runHybridCase({ name: "0.3 mm sphere, motor torque limit load", includeSphere: true, forceN: LIMIT_FORCE_N, minGap: 0.132 * MM, sideWalls: true, analyzer: true }),
    );
  } else {
    results.push(
      await runHybridCase({ name: "0.400 mm gap, 0.300 mm sphere", includeSphere: true, forceN: CONTROLLER_FORCE_N, minGap: 0.4 * MM, sideWalls: true, analyzer: true }),
      await runHybridCase({ name: "0.132 mm gap with angled surface directing the sphere toward an open side", includeSphere: true, forceN: CONTROLLER_FORCE_N, minGap: 0.132 * MM, sideWalls: false, angledSide: true, analyzer: true }),
      await runHybridCase({ name: "Trapped sphere followed by actuator reversal", includeSphere: true, forceN: CONTROLLER_FORCE_N, minGap: 0.132 * MM, sideWalls: true, analyzer: true, reverseAtS: 1.0, resumeForwardAtS: 1.5 }),
    );
  }
  const overlapOk = (r: (typeof results)[number]) => r.maximumChannelOverlapUm <= OVERLAP_LIMIT_M * 1e6 && r.maximumPistonSphereOverlapUm <= OVERLAP_LIMIT_M * 1e6;
  const passed = stage === 1
    ? results.every((r) => r.stage1Pass)
    : results[0].spherePassedBeyondNarrowEnd && !results[0].analyzerHeldPiston && overlapOk(results[0]) &&
      (results[1].sphereFinalZMm ?? 0) > SIDE_HALF_WIDTH / MM && !results[1].analyzerHeldPiston && overlapOk(results[1]) &&
      results[2].reversalStarted &&
      results[2].pistonAtReversalMm !== null &&
      results[2].minimumPistonAfterReversalMm !== null &&
      results[2].minimumPistonAfterReversalMm < results[2].pistonAtReversalMm - 0.1 &&
      results[2].pistonAfterResumeMm !== null &&
      results[2].pistonAfterResumeMm > results[2].minimumPistonAfterReversalMm + 0.05 &&
      overlapOk(results[2]);
  const report = {
    generated: new Date().toISOString(),
    stage,
    passed,
    acceptance: stage === 1
      ? "Correct geometric entrapment, jam sustained for at least 0.5 s, overlap at most 10 µm, and a negative control that moves freely."
      : "A 0.400 mm gap passes the 0.300 mm sphere freely; an angled surface directing the sphere toward an open side produces lateral escape; a trapped sphere is released when the actuator reverses, and movement resumes. Overlap stays at most 10 µm.",
    results,
  };
  const outDir = path.resolve("results/jamming/hybrid");
  fs.mkdirSync(outDir, { recursive: true });
  fs.writeFileSync(path.join(outDir, `stage-${stage}.json`), JSON.stringify(report, null, 2));
  for (const r of results) {
    console.log([
      r.name,
      r.outcome,
      `piston ${r.pistonStartMm.toFixed(3)} -> ${r.pistonFinalMm.toFixed(3)} mm`,
      r.sphereFinalMm ? `sphere final x ${r.sphereFinalMm.x.toFixed(4)} mm` : "",
      `channel overlap ${r.maximumChannelOverlapUm.toFixed(3)} µm`,
      `piston-sphere overlap ${r.maximumPistonSphereOverlapUm.toFixed(3)} µm`,
      `final 0.5 s displacement ${r.pistonDisplacementDuringFinalHalfSecondUm.toFixed(3)} µm`,
      `held ${r.analyzerHeldPiston}`,
      `rollbacks ${r.rollbacks}`,
      `full analyses ${r.fullAnalyses}`,
      `proximity skips ${r.proximitySkips}`,
      `cached jam steps ${r.cachedJamSteps}`,
      `lightweight checks ${r.lightweightChecks}`,
      `stall ${r.longestAnalyzerStallS.toFixed(3)} s`,
      `classification ${r.finalClassification}`,
      `classes ${JSON.stringify(r.classifications)}`,
      `runtime ${r.runtimeMs.toFixed(0)} ms`,
      `analyzer ${r.analyzerTimeMs.toFixed(0)} ms`,
    ].filter(Boolean).join(" | "));
  }
  console.log(`stage ${stage} passed: ${passed}`);
  if (!passed) process.exitCode = 1;
}
