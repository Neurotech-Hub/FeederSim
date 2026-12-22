import RAPIER from "@dimforge/rapier3d-compat";
import { buildRotorCollision, type RotorCollision } from "./collision";
import { collisionGroups } from "./collision-groups";
import { HybridJamming, assertDrumHopperCollisionExcluded, type HybridParticle, type HybridStepReport } from "./jamming/hybrid";
import type { StepPhase, StepProfiler } from "./profiler";
import { EngineeringMetrics } from "./engineering";
import { HeuristicResistance, boundedBrake } from "./heuristic-resistance";
import { clamp, cross, dot, normalize, quatFromMatrix, Rng, rotateByQuat, twistAngle } from "./math";
import {
  filletedCylinderPoints,
  filletedCylinderSpheres,
  simplifiedPelletSpheres,
  irregularFragmentPoints,
  irregularFragmentSpheres,
  spherePartsRadius,
  spherePoints,
  spheresToPoints,
  type SpherePart,
} from "./shapes";
import { TriangleIndex } from "./spatial";
import { diskMesh, meshBounds, meshQuality, signedVolume } from "./stl";
import type {
  ContactLoadPoint,
  Crossing,
  CycleResult,
  MeshData,
  ParticleInfo,
  Quat,
  ReplayFrame,
  SimulationParams,
  TorqueSample,
  Vec3,
} from "./types";

let rapierReady: Promise<void> | null = null;
export function initRapier(): Promise<void> {
  if (!rapierReady) rapierReady = RAPIER.init();
  return rapierReady;
}

export interface InitialParticle {
  kind: "pellet" | "debris";
  positionM: Vec3;
  rotation: Quat;
  scale?: number;
  sizeMm?: number;
  /** Create a fixed body that the hybrid solver must not reposition. */
  locked?: boolean;
  /** Optional exact collision spheres in the particle frame. */
  spheres?: SpherePart[];
  /** Optional mass override for a diagnostic particle. Default debris mass is unchanged. */
  massKg?: number;
}

export interface SimulationGeometry {
  rotor: MeshData;
  hopper: MeshData;
  rotorId: string;
  hopperId: string;
  /** Optional collision mesh supplied separately for the rotor. */
  rotorColliderMesh?: MeshData | null;
}

interface Particle {
  info: ParticleInfo;
  body: RAPIER.RigidBody;
  collider: RAPIER.Collider;
  colliders: RAPIER.Collider[];
  previousX: number;
  counted: boolean;
  disabled: boolean;
  boundRadius: number;
}

export interface GeometryInspection {
  rotor: ReturnType<typeof meshQuality> & { boundsMm: ReturnType<typeof boundsMm> };
  hopper: ReturnType<typeof meshQuality> & { boundsMm: ReturnType<typeof boundsMm> };
  rotorMassKg: number;
  alignment: string[];
  pocketFloorMm: number | null;
}

function boundsMm(mesh: MeshData) {
  const b = meshBounds(mesh);
  return {
    min: b.min.map((v) => v * 1000),
    max: b.max.map((v) => v * 1000),
    size: b.size.map((v) => v * 1000),
  };
}

interface ResistanceBin {
  surface: "drum" | "hopper";
  x: number;
  y: number;
  z: number;
  weight: number;
  pellet: number;
  debris: number;
}

interface ResistanceContact {
  particle: number;
  kind: "pellet" | "debris";
  surface: "drum" | "hopper";
  x: number;
  y: number;
  z: number;
  resistance: number;
  force: number;
}

export type ForceCrossCheckCategory = "drumHopper" | "drumParticle" | "hopperParticle" | "drumBlocker" | "particleParticle";

export interface ForceCrossCheckEntry {
  events: number;
  eventsWithForce: number;
  peakEventForceN: number;
  peakEventVectorForceN: number;
  eventImpulseNs: number;
  peakManifoldImpulseNs: number;
  manifoldImpulseNs: number;
  solverContacts: number;
  geometricContacts: number;
  eventsWithForceAndZeroManifoldImpulse: number;
  eventsWithForceAndNoSolverContacts: number;
}

function createForceCrossCheck(): Record<ForceCrossCheckCategory, ForceCrossCheckEntry> {
  const entry = (): ForceCrossCheckEntry => ({
    events: 0,
    eventsWithForce: 0,
    peakEventForceN: 0,
    peakEventVectorForceN: 0,
    eventImpulseNs: 0,
    peakManifoldImpulseNs: 0,
    manifoldImpulseNs: 0,
    solverContacts: 0,
    geometricContacts: 0,
    eventsWithForceAndZeroManifoldImpulse: 0,
    eventsWithForceAndNoSolverContacts: 0,
  });
  return {
    drumHopper: entry(),
    drumParticle: entry(),
    hopperParticle: entry(),
    drumBlocker: entry(),
    particleParticle: entry(),
  };
}

export class DispenserSimulation {
  readonly params: SimulationParams;
  readonly geometry: SimulationGeometry;
  world!: RAPIER.World;
  rotorBody!: RAPIER.RigidBody;
  rotorColliders: RAPIER.Collider[] = [];
  hopperColliders: RAPIER.Collider[] = [];
  particles: Particle[] = [];
  rotorCollision!: RotorCollision;
  timeS = 0;
  stepCount = 0;
  phase: "initial" | "settling" | "settled" | "rotating" | "finished" = "initial";
  rotationStartS: number | null = null;
  commandedAngle = 0;
  actualAngle = 0;
  private previousTwist = 0;
  private previousOmega = 0;
  motorTorque = 0;
  contactResistanceTorque = 0;
  crossings: Crossing[] = [];
  torqueSamples: TorqueSample[] = [];
  replay: ReplayFrame[] = [];
  contactLoads: ContactLoadPoint[] = [];
  private pelletColliderOwner = new Map<number, number>();
  private frictionBins = new Map<string, ResistanceBin>();
  private stallResistanceBins = new Map<string, ResistanceBin>();
  private pendingStallBins = new Map<string, ResistanceBin>();
  private stallCandidateActive = false;
  private readonly frictionBinM = 0.0005;
  stallEvents: { startS: number; endS: number | null; commandedAngleDeg: number; actualAngleDeg: number; cycle: number }[] = [];
  private stallSince: number | null = null;
  private lagging = false;
  private cyclesToRun = 0;
  private commandHold = false;
  private commandTargetLimit: number | null = null;
  private drivenCommand: { angle: number; velocity: number } | null = null;
  private nextTorqueSample = 0;
  private nextReplaySample = 0;
  private nextPenetrationSample = 0;
  maxPenetrationM = 0;
  forceCrossCheck = createForceCrossCheck();
  placementWarnings: string[] = [];
  axis: Vec3;
  pivot: Vec3;
  private rotorInertiaAxis = 1e-7;
  settledSnapshot: Uint8Array | null = null;
  private settledParticleState: { position: Vec3; rotation: Quat }[] | null = null;
  private settledAngle = 0;
  blocker: RAPIER.Collider | null = null;
  private colliderKind = new Map<number, "rotor" | "housing" | "pellet" | "debris" | "blocker">();
  private eventQueue: RAPIER.EventQueue;
  hybrid: HybridJamming | null = null;
  hybridStep: HybridStepReport | null = null;
  hybridCollisionCheck: ReturnType<typeof assertDrumHopperCollisionExcluded> | null = null;
  rapierStepTimeMs = 0;
  /** Optional per-step timing. Null in normal runs. */
  profiler: StepProfiler | null = null;
  private engineeringMetrics: EngineeringMetrics | null = null;
  private heuristicResistanceModel: HeuristicResistance | null = null;
  heuristicTorque = 0;
  rapierResidualResistanceTorque = 0;
  /** Cumulative resistance statistics collected on every physics step during rotation. */
  private resistanceMetricSteps = 0;
  private resistanceMetricDurationS = 0;
  private resistanceMetricSumNm = 0;
  private resistanceMetricValuesNm: number[] = [];
  private resistingWorkJ = 0;
  private timeAboveResistanceThresholdS = 0;
  private confinedFragmentExposureFragmentS = 0;
  inspection!: GeometryInspection;
  private housingIndex!: TriangleIndex;
  private rotorIndex!: TriangleIndex;
  wallTimeStart = 0;

  constructor(geometry: SimulationGeometry, params: SimulationParams, initialParticles?: InitialParticle[]) {
    this.geometry = geometry;
    this.params = params;
    this.axis = normalize(params.rotorAxis);
    this.pivot = [params.rotorPivotMm[0] / 1000, params.rotorPivotMm[1] / 1000, params.rotorPivotMm[2] / 1000];
    this.eventQueue = new RAPIER.EventQueue(true);
    this.build(initialParticles);
  }

  private gravityVector(): RAPIER.Vector {
    const d = normalize(this.params.gravityDirection);
    return { x: d[0] * this.params.gravity, y: d[1] * this.params.gravity, z: d[2] * this.params.gravity };
  }

  private closures(): MeshData[] {
    if (!this.params.closeAxialEnds) return [];
    return [diskMesh("bearing_end_closure", -0.031, 0.0066), diskMesh("motor_end_closure", 0.0289, 0.0082)];
  }

  private materialForHousing(desc: RAPIER.ColliderDesc, frictionPair: number, restitutionPair: number): RAPIER.ColliderDesc {
    // Average combination: housing coefficient is chosen so pellet-housing equals the requested pair coefficient.
    const housingFriction = 2 * frictionPair - this.params.frictionPelletPellet;
    const housingRestitution = 2 * restitutionPair - this.params.restitutionPelletPellet;
    return desc
      .setFriction(Math.max(0, housingFriction))
      .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Average)
      .setRestitution(Math.max(0, housingRestitution))
      .setRestitutionCombineRule(RAPIER.CoefficientCombineRule.Average);
  }

  private build(initialParticles?: InitialParticle[]) {
    const p = this.params;
    this.world = new RAPIER.World(this.gravityVector());
    this.world.lengthUnit = p.lengthUnitM;
    this.world.timestep = p.timestepS;
    this.world.numSolverIterations = p.solverIterations;
    this.world.numInternalPgsIterations = p.internalPgsIterations;
    this.world.integrationParameters.normalizedAllowedLinearError = p.normalizedAllowedLinearError;
    this.world.integrationParameters.normalizedPredictionDistance = 0.002;
    this.world.integrationParameters.contact_natural_frequency = this.hopperConfiguration === "legacy" ? 120 : 8000;
    this.world.maxCcdSubsteps = p.ccd ? 2 : 0;

    // Fixed anchor and dynamic rotor connected by a revolute joint about the shaft axis.
    const anchor = this.world.createRigidBody(
      RAPIER.RigidBodyDesc.fixed().setTranslation(this.pivot[0], this.pivot[1], this.pivot[2]),
    );
    this.rotorBody = this.world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(this.pivot[0], this.pivot[1], this.pivot[2])
        .setCanSleep(false)
        .setAngularDamping(0)
        .setGravityScale(0)
        .setCcdEnabled(p.ccd),
    );
    const joint = this.world.createImpulseJoint(
      RAPIER.JointData.revolute(
        { x: 0, y: 0, z: 0 },
        { x: 0, y: 0, z: 0 },
        { x: this.axis[0], y: this.axis[1], z: this.axis[2] },
      ),
      anchor,
      this.rotorBody,
      true,
    );
    joint.setContactsEnabled(false);

    const rotorMesh = this.geometry.rotorColliderMesh ?? this.geometry.rotor;
    const mode = this.geometry.rotorColliderMesh ? "trimesh" : p.rotorCollider;
    this.rotorCollision = buildRotorCollision(rotorMesh, mode, this.geometry.rotorId + (this.geometry.rotorColliderMesh ? ":supplied" : ""));
    const rotorDesc = this.materialForHousing(this.rotorCollision.desc, p.frictionPelletRotor, p.restitutionPelletRotor);
    // Shift collider so it stays in CAD coordinates when the body origin is at the pivot.
    rotorDesc.setTranslation(-this.pivot[0], -this.pivot[1], -this.pivot[2]);
    // Direct drum–hopper collision is excluded. Pellets and debris still collide with the drum.
    rotorDesc.setCollisionGroups(collisionGroups.drum);
    rotorDesc.setActiveEvents(RAPIER.ActiveEvents.CONTACT_FORCE_EVENTS);
    rotorDesc.setContactForceEventThreshold(0);
    if (mode === "prism-compound") {
      rotorDesc.setMass(Math.abs(signedVolume(rotorMesh)) * p.rotorDensity);
    } else {
      rotorDesc.setDensity(p.rotorDensity);
    }
    const rotorCollider = this.world.createCollider(rotorDesc, this.rotorBody);
    this.rotorColliders.push(rotorCollider);
    this.colliderKind.set(rotorCollider.handle, "rotor");

    const housingBody = this.world.createRigidBody(
      this.hopperConfiguration === "legacy"
        ? RAPIER.RigidBodyDesc.fixed()
        : RAPIER.RigidBodyDesc.kinematicPositionBased(),
    );
    const hopperDesc = this.materialForHousing(
      RAPIER.ColliderDesc.trimesh(this.geometry.hopper.vertices, this.geometry.hopper.indices, RAPIER.TriMeshFlags.FIX_INTERNAL_EDGES),
      p.frictionPelletHousing,
      p.restitutionPelletHopper,
    );
    hopperDesc.setCollisionGroups(collisionGroups.hopper);
    hopperDesc.setActiveEvents(RAPIER.ActiveEvents.CONTACT_FORCE_EVENTS);
    hopperDesc.setContactForceEventThreshold(0);
    const hopperCollider = this.world.createCollider(hopperDesc, housingBody);
    this.hopperColliders.push(hopperCollider);
    this.colliderKind.set(hopperCollider.handle, "housing");
    const closures = this.closures();
    for (const closure of closures) {
      const desc = this.materialForHousing(
        RAPIER.ColliderDesc.trimesh(closure.vertices, closure.indices, RAPIER.TriMeshFlags.FIX_INTERNAL_EDGES),
        p.frictionPelletHousing,
        p.restitutionPelletHopper,
      );
      desc.setCollisionGroups(collisionGroups.hopper);
      desc.setActiveEvents(RAPIER.ActiveEvents.CONTACT_FORCE_EVENTS);
      desc.setContactForceEventThreshold(0);
      const collider = this.world.createCollider(desc, housingBody);
      this.hopperColliders.push(collider);
      this.colliderKind.set(collider.handle, "housing");
    }


    const inertia = this.rotorBody.mass();
    void inertia;
    this.rotorInertiaAxis = this.estimateRotorInertia();

    this.housingIndex = new TriangleIndex([this.geometry.hopper, ...closures]);
    this.rotorIndex = new TriangleIndex([this.geometry.rotor]);
    this.inspection = this.inspectGeometry();
    this.createParticles(initialParticles);
    if (p.hybridJamming) this.enableHybridJamming();
    this.recordReplayFrame(true);
  }

  /** Provisional default: stationary kinematic hopper. Legacy: fixed hopper, retained for comparison. */
  get hopperConfiguration(): "provisional" | "legacy" {
    return this.params.hopperConfiguration === "legacy" ? "legacy" : "provisional";
  }

  /** Enable the experimental hybrid analyzer. The hopper becomes a stationary kinematic body. */
  enableHybridJamming() {
    for (const collider of this.hopperColliders) collider.parent()?.setBodyType(RAPIER.RigidBodyType.KinematicPositionBased, true);
    this.hybridCollisionCheck = assertDrumHopperCollisionExcluded(
      this.rotorColliders,
      this.hopperColliders,
      this.particles.flatMap((particle) => particle.colliders),
    );
    this.hybrid = new HybridJamming(this.geometry.rotorColliderMesh ?? this.geometry.rotor, this.geometry.hopper, this.params);
    this.hybrid.drumInertiaAxis = this.rotorInertiaAxis;
  }

  hybridParticles(): HybridParticle[] {
    return this.particles.map((particle) => ({
      id: particle.info.id,
      kind: particle.info.kind,
      locked: particle.info.locked === true || particle.body.isFixed(),
      body: particle.body,
      spheres: particle.info.spheres,
      massKg: particle.info.massKg,
      boundRadius: particle.boundRadius,
    }));
  }

  /** Recheck collision exclusion after a saved world has replaced the constructed world. */
  verifyHybridCollisionGroups() {
    if (!this.params.hybridJamming && !this.hybrid) return null;
    this.hybridCollisionCheck = assertDrumHopperCollisionExcluded(
      this.rotorColliders,
      this.hopperColliders,
      this.particles.flatMap((particle) => particle.colliders),
    );
    return this.hybridCollisionCheck;
  }

  private estimateRotorInertia(): number {
    // Inertia about the shaft from the rotor mass properties reported by Rapier.
    const principal = this.rotorBody.principalInertia();
    const frame = this.rotorBody.principalInertiaLocalFrame();
    const q: Quat = [frame.x, frame.y, frame.z, frame.w];
    const axes: Vec3[] = [
      rotateByQuat(q, [1, 0, 0]),
      rotateByQuat(q, [0, 1, 0]),
      rotateByQuat(q, [0, 0, 1]),
    ];
    const values = [principal.x, principal.y, principal.z];
    let inertia = 0;
    for (let i = 0; i < 3; i++) inertia += values[i] * dot(axes[i], this.axis) ** 2;
    if (!(inertia > 0)) inertia = 1e-7;
    return inertia;
  }

  private inspectGeometry(): GeometryInspection {
    const rotorBounds = boundsMm(this.geometry.rotor);
    const hopperBounds = boundsMm(this.geometry.hopper);
    const alignment: string[] = [];
    alignment.push(
      `Rotor bounds, mm: x ${rotorBounds.min[0].toFixed(2)} to ${rotorBounds.max[0].toFixed(2)}, y ${rotorBounds.min[1].toFixed(2)} to ${rotorBounds.max[1].toFixed(2)}, z ${rotorBounds.min[2].toFixed(2)} to ${rotorBounds.max[2].toFixed(2)}.`,
    );
    alignment.push(
      `Hopper bounds, mm: x ${hopperBounds.min[0].toFixed(2)} to ${hopperBounds.max[0].toFixed(2)}, y ${hopperBounds.min[1].toFixed(2)} to ${hopperBounds.max[1].toFixed(2)}, z ${hopperBounds.min[2].toFixed(2)} to ${hopperBounds.max[2].toFixed(2)}.`,
    );
    const rotorInside =
      rotorBounds.min.every((v, i) => v >= hopperBounds.min[i] - 0.01) &&
      rotorBounds.max.every((v, i) => v <= hopperBounds.max[i] + 0.01);
    alignment.push(
      rotorInside
        ? "The rotor bounding box lies inside the hopper bounding box in the shared CAD coordinates."
        : "The rotor bounding box extends outside the hopper bounding box. Check alignment and units.",
    );
    if (rotorBounds.size[0] > 1000 || rotorBounds.size[0] < 0.1) {
      alignment.push("The rotor size is unusual for millimetre CAD. Confirm the STL units.");
    }
    let pocketFloorMm: number | null = null;
    // Find the pocket floor along +X at the origin by ray parity transitions.
    let previous = this.rotorIndex.inside(0, 0, 0);
    for (let x = 0; x <= 0.008; x += 0.00001) {
      const inside = this.rotorIndex.inside(x, 0, 0);
      if (previous && !inside) {
        pocketFloorMm = x * 1000;
        break;
      }
      previous = inside;
    }
    if (pocketFloorMm !== null) alignment.push(`Rotor surface along +X at y = 0, z = 0 changes from solid to open at x = ${pocketFloorMm.toFixed(3)} mm, the pocket floor when a pocket faces +X.`);
    return {
      rotor: { ...meshQuality(this.geometry.rotor), boundsMm: rotorBounds },
      hopper: { ...meshQuality(this.geometry.hopper), boundsMm: hopperBounds },
      rotorMassKg: this.rotorBody.mass(),
      alignment,
      pocketFloorMm,
    };
  }

  private createParticles(initial?: InitialParticle[]) {
    const p = this.params;
    const rng = new Rng(p.seed);
    const placed: { c: Vec3; r: number }[] = [];
    const specs: { kind: "pellet" | "debris"; hull: Float32Array; spheres: SpherePart[]; mass: number; sizeMm: number; scale: number; rotation: Quat; position?: Vec3; capsule?: { halfHeight: number; radius: number }; locked?: boolean }[] = [];

    const pelletSpec = (scale: number, rotation: Quat, position?: Vec3) => {
      const diameter = (p.pelletDiameterMm * scale) / 1000;
      const height = (p.pelletHeightMm * scale) / 1000;
      const fillet = (p.pelletFilletMm * scale) / 1000;
      const hull = p.pelletShape === "sphere" ? spherePoints(diameter / 2) : filletedCylinderPoints(diameter, height, fillet);
      let spheres: SpherePart[] =
        p.pelletShape === "sphere"
          ? [{ center: [0, 0, 0], radius: diameter / 2 }]
          : filletedCylinderSpheres(diameter, height, fillet, Math.max(6, Math.round(p.pelletRingCount)));
      let capsule: { halfHeight: number; radius: number } | undefined;
      if (p.pelletShape !== "sphere" && p.pelletCollider === "spheres-8") spheres = simplifiedPelletSpheres(diameter, height, fillet, 8);
      if (p.pelletShape !== "sphere" && p.pelletCollider === "spheres-4") spheres = simplifiedPelletSpheres(diameter, height, fillet, 4);
      if (p.pelletShape !== "sphere" && p.pelletCollider === "capsule") {
        // Capsule axis along local X, spanning the pellet diameter. Its radius matches half the pellet height.
        const radius = height / 2;
        const halfHeight = Math.max(0, diameter / 2 - radius);
        capsule = { halfHeight, radius };
        spheres = [
          { center: [-halfHeight, 0, 0], radius },
          { center: [0, 0, 0], radius },
          { center: [halfHeight, 0, 0], radius },
        ];
      }
      return { kind: "pellet" as const, hull, spheres, mass: p.pelletMassKg, sizeMm: p.pelletDiameterMm * scale, scale, rotation, position, capsule };
    };
    const debrisSpec = (sizeMm: number, rotation: Quat, position?: Vec3, locked = false, exactSpheres?: SpherePart[]) => {
      const size = sizeMm / 1000;
      const hull = p.debrisShape === "sphere" ? spherePoints(size / 2) : irregularFragmentPoints(size, rng);
      const spheres: SpherePart[] = exactSpheres ?? (p.debrisShape === "sphere" ? [{ center: [0, 0, 0], radius: size / 2 }] : irregularFragmentSpheres(size, rng));
      let volume = 0;
      for (const s of spheres) volume += (4 / 3) * Math.PI * s.radius ** 3;
      if (spheres.length > 1) volume *= 0.7;
      const pelletVolume = this.pelletVolume(p.pelletDiameterMm / 1000, p.pelletHeightMm / 1000, p.pelletFilletMm / 1000);
      const density = p.pelletMassKg / pelletVolume;
      return { kind: "debris" as const, hull, spheres, mass: Math.max(density * volume, 1e-12), sizeMm, scale: 1, rotation, position, locked };
    };

    if (initial && initial.length > 0) {
      for (const item of initial) {
        if (item.kind === "pellet") specs.push(pelletSpec(item.scale ?? 1, item.rotation, item.positionM));
        else {
          const spec = debrisSpec(item.sizeMm ?? 1, item.rotation, item.positionM, item.locked === true, item.spheres);
          if (item.massKg !== undefined) spec.mass = item.massKg;
          specs.push(spec);
        }
      }
    } else {
      for (let i = 0; i < p.pelletCount; i++) {
        const scale = rng.uniform(1 - p.pelletSizeVariation, 1 + p.pelletSizeVariation);
        specs.push(pelletSpec(scale, rng.quaternion()));
      }
      for (let i = 0; i < p.debrisCount; i++) {
        specs.push(debrisSpec(rng.uniform(p.debrisMinMm, p.debrisMaxMm), rng.quaternion()));
      }
    }

    const hopperBounds = meshBounds(this.geometry.hopper);
    specs.forEach((spec, id) => {
      const radius = spherePartsRadius(spec.spheres);
      let position = spec.position;
      if (!position) {
        let accepted = false;
        const clearance = spec.kind === "pellet" ? 0.0004 : 0.0002;
        for (let attempt = 0; attempt < 6000 && !accepted; attempt++) {
          // Reservoir on the +X side unless the pair supplies its own placement region.
          // Larger loads use more of the reservoir.
          const wide = p.pelletCount + p.debrisCount > 40;
          let x: number;
          let y: number;
          let z: number;
          if (p.placementRegionMm) {
            const region = wide ? p.placementRegionMm.wide : p.placementRegionMm.normal;
            x = rng.uniform(region.minMm[0], region.maxMm[0]) / 1000;
            y = rng.uniform(region.minMm[1], region.maxMm[1]) / 1000;
            z = rng.uniform(region.minMm[2], region.maxMm[2]) / 1000;
          } else {
            x = rng.uniform(wide ? 0.012 : 0.018, wide ? 0.047 : 0.043);
            const lateral = wide ? 0.023 : 0.016;
            y = rng.uniform(-lateral, lateral);
            z = rng.uniform(-lateral, lateral);
          }
          const candidate: Vec3 = [x, y, z];
          if (candidate[0] + radius > hopperBounds.max[0] - 0.002) continue;
          if (placed.some((o) => Math.hypot(o.c[0] - x, o.c[1] - y, o.c[2] - z) < o.r + radius + clearance)) continue;
          if (!this.placementClear(candidate, spec.rotation, spheresToPoints(spec.spheres), spec.kind === "pellet" ? 0.00015 : 0.00005)) continue;
          position = candidate;
          accepted = true;
        }
        if (!accepted || !position) {
          this.placementWarnings.push(`Could not place ${spec.kind} ${id} without overlap. It was omitted.`);
          return;
        }
      }
      if (!position) return;
      placed.push({ c: position, r: radius });
      const bodyDesc = spec.locked ? RAPIER.RigidBodyDesc.fixed() : RAPIER.RigidBodyDesc.dynamic();
      const body = this.world.createRigidBody(
        bodyDesc
          .setTranslation(position[0], position[1], position[2])
          .setRotation({ x: spec.rotation[0], y: spec.rotation[1], z: spec.rotation[2], w: spec.rotation[3] })
          .setLinearDamping(p.linearDamping)
          .setAngularDamping(p.angularDamping)
          .setCcdEnabled(p.ccd)
          .setCanSleep(p.particleSleeping === true),
      );
      const colliders: RAPIER.Collider[] = [];
      const volumeSum = spec.spheres.reduce((sum, s) => sum + s.radius ** 3, 0);
      if (spec.capsule) {
        // Rapier capsules have their axis along local Y. Rotate it onto local X.
        const desc = RAPIER.ColliderDesc.capsule(spec.capsule.halfHeight, spec.capsule.radius)
          .setRotation({ x: 0, y: 0, z: Math.SQRT1_2, w: Math.SQRT1_2 })
          .setMass(spec.mass)
          .setFriction(p.frictionPelletPellet)
          .setRestitution(p.restitutionPelletPellet)
          .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Average)
          .setRestitutionCombineRule(RAPIER.CoefficientCombineRule.Average)
          .setActiveEvents(RAPIER.ActiveEvents.CONTACT_FORCE_EVENTS)
          .setContactForceEventThreshold(0)
          .setCollisionGroups(collisionGroups.particle);
        const collider = this.world.createCollider(desc, body);
        this.colliderKind.set(collider.handle, spec.kind);
        this.pelletColliderOwner.set(collider.handle, this.particles.length);
        this.particles.push({
          info: { id, kind: spec.kind, massKg: spec.mass, sizeMm: spec.sizeMm, scale: spec.scale, hull: spec.hull, spheres: spheresToPoints(spec.spheres), locked: spec.locked === true },
          body,
          collider,
          colliders: [collider],
          previousX: this.outletCoordinate({ x: position[0], y: position[1], z: position[2] }),
          counted: false,
          disabled: false,
          boundRadius: radius,
        });
      } else {
      // Both paths weight each ball by r³. The compound's principal inertia matches the analytic r³-weighted
      // tensor; Rapier's sum over separate ball colliders keeps the trace but misses the principal moments by about 5%.
      const compound = p.compoundColliders === "all" || (p.compoundColliders === "pellets" && spec.kind === "pellet");
      const parts = compound
        ? [RAPIER.ColliderDesc.compound(
            spec.spheres.map((sphere) => new RAPIER.Ball(sphere.radius)),
            spec.spheres.map((sphere) => ({ x: sphere.center[0], y: sphere.center[1], z: sphere.center[2] })),
            spec.spheres.map(() => ({ x: 0, y: 0, z: 0, w: 1 })),
          ).setMass(spec.mass)]
        : spec.spheres.map((sphere) =>
            RAPIER.ColliderDesc.ball(sphere.radius)
              .setTranslation(sphere.center[0], sphere.center[1], sphere.center[2])
              .setMass((spec.mass * sphere.radius ** 3) / volumeSum),
          );
      for (const desc of parts) {
        if (spec.kind === "pellet") {
          desc.setFriction(p.frictionPelletPellet).setRestitution(p.restitutionPelletPellet);
        } else {
          desc.setFriction(p.frictionDebris).setRestitution(Math.max(0, 2 * p.restitutionDebris - p.restitutionPelletPellet));
        }
        desc
          .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Average)
          .setRestitutionCombineRule(RAPIER.CoefficientCombineRule.Average)
          .setActiveEvents(p.particleContactEvents === false ? 0 : RAPIER.ActiveEvents.CONTACT_FORCE_EVENTS)
          .setContactForceEventThreshold(0)
          .setCollisionGroups(collisionGroups.particle);
        const collider = this.world.createCollider(desc, body);
        this.colliderKind.set(collider.handle, spec.kind);
        this.pelletColliderOwner.set(collider.handle, this.particles.length);
        colliders.push(collider);
      }
      const collider = colliders[0];
      this.particles.push({
        info: { id, kind: spec.kind, massKg: spec.mass, sizeMm: spec.sizeMm, scale: spec.scale, hull: spec.hull, spheres: spheresToPoints(spec.spheres), locked: spec.locked === true },
        body,
        collider,
        colliders,
        previousX: this.outletCoordinate({ x: position[0], y: position[1], z: position[2] }),
        counted: false,
        disabled: false,
        boundRadius: radius,
      });
      }
    });
  }

  private pelletVolume(diameter: number, height: number, fillet: number): number {
    const r = diameter / 2;
    const f = Math.min(fillet, r, height / 2);
    // Solid of revolution of the filleted profile, integrated numerically.
    const steps = 400;
    let volume = 0;
    const dy = height / steps;
    for (let i = 0; i < steps; i++) {
      const y = -height / 2 + (i + 0.5) * dy;
      const straight = height / 2 - f;
      let radius: number;
      if (Math.abs(y) <= straight) radius = r;
      else {
        const dz = Math.abs(y) - straight;
        radius = r - f + Math.sqrt(Math.max(0, f * f - dz * dz));
      }
      volume += Math.PI * radius * radius * dy;
    }
    return volume;
  }

  private placementClear(center: Vec3, rotation: Quat, hull: Float32Array, margin: number): boolean {
    if (this.housingIndex.inside(center[0], center[1], center[2]) || this.rotorIndex.inside(center[0], center[1], center[2])) return false;
    for (let i = 0; i < hull.length; i += 4) {
      const local: Vec3 = [hull[i], hull[i + 1], hull[i + 2]];
      const required = hull[i + 3] + margin;
      const w = rotateByQuat(rotation, local);
      const x = center[0] + w[0], y = center[1] + w[1], z = center[2] + w[2];
      if (this.housingIndex.inside(x, y, z) || this.rotorIndex.inside(x, y, z)) return false;
      if (this.housingIndex.distance(x, y, z, required) < required) return false;
      if (this.rotorIndex.distance(x, y, z, required) < required) return false;
    }
    return true;
  }

  /** Commanded angular speed magnitude, rad/s. */
  get commandedSpeed(): number {
    return (this.params.motorSpeedRpm * 2 * Math.PI) / 60;
  }

  private updateCommand() {
    if (this.phase !== "rotating") return;
    if (this.drivenCommand) {
      this.commandedAngle = this.drivenCommand.angle;
      return;
    }
    const p = this.params;
    if (this.commandHold) return;
    const direction = p.rotationDirection;
    const indexAngle = (p.indexAngleDeg * Math.PI) / 180;
    const indexDuration = indexAngle / this.commandedSpeed;
    const cycleDuration = indexDuration + p.pauseBetweenIndexesS;
    const elapsed = this.timeS - (this.rotationStartS ?? this.timeS);
    const cycle = Math.floor(elapsed / cycleDuration);
    let angle: number;
    if (cycle >= this.cyclesToRun) {
      angle = this.cyclesToRun * indexAngle;
      this.commandHold = true;
    } else {
      const within = elapsed - cycle * cycleDuration;
      angle = cycle * indexAngle + Math.min(within, indexDuration) * this.commandedSpeed;
    }
    if (this.commandTargetLimit !== null) angle = Math.min(angle, this.commandTargetLimit);
    this.commandedAngle = direction * angle;
  }

  private applyMotor() {
    const p = this.params;
    const direction = p.rotationDirection;
    let targetVelocity = 0;
    if (this.drivenCommand && this.phase === "rotating") {
      targetVelocity = this.drivenCommand.velocity;
    } else if (this.phase === "rotating" && !this.commandHold) {
      const indexAngle = (p.indexAngleDeg * Math.PI) / 180;
      const indexDuration = indexAngle / this.commandedSpeed;
      const cycleDuration = indexDuration + p.pauseBetweenIndexesS;
      const elapsed = this.timeS - (this.rotationStartS ?? this.timeS);
      const within = elapsed - Math.floor(elapsed / cycleDuration) * cycleDuration;
      if (within < indexDuration) targetVelocity = direction * this.commandedSpeed;
    }
    const omega = dot([this.rotorBody.angvel().x, this.rotorBody.angvel().y, this.rotorBody.angvel().z], this.axis);
    const error = this.commandedAngle - this.actualAngle;
    // Bounded PD controller. The position term is limited so a stalled rotor does not
    // request an unbounded catch-up speed; torque is clamped to the motor limit.
    const limitedError = clamp(error, -0.35, 0.35);
    let torque = p.controllerKp * limitedError + p.controllerKd * (targetVelocity - omega);
    const limit = Math.max(0, p.torqueLimitNm);
    torque = clamp(torque, -limit, limit);
    this.motorTorque = torque;
    this.rotorBody.resetTorques(true);
    this.rotorBody.addTorque({ x: this.axis[0] * torque, y: this.axis[1] * torque, z: this.axis[2] * torque }, true);
    return omega;
  }

  private readAngle() {
    const q = this.rotorBody.rotation();
    const twist = twistAngle([q.x, q.y, q.z, q.w], this.axis);
    let delta = twist - this.previousTwist;
    while (delta > Math.PI) delta -= 2 * Math.PI;
    while (delta < -Math.PI) delta += 2 * Math.PI;
    this.actualAngle += delta;
    this.previousTwist = twist;
  }

  step(): void {
    const prof = this.profiler;
    const stepStarted = prof ? performance.now() : 0;
    let lapStarted = stepStarted;
    const lap = (phase: StepPhase) => {
      if (!prof) return;
      const now = performance.now();
      prof.add(phase, now - lapStarted);
      lapStarted = now;
    };
    this.updateCommand();
    const angleBeforeStep = this.actualAngle;
    const rotatingAtStepStart = this.phase === "rotating";
    const omegaBefore = this.applyMotor();
    this.heuristicTorque = 0;
    // Confinement is measured by default. Additional resistance is applied only when the experimental model is enabled.
    const confinementBudget = this.heuristicResistance.refreshBudget();
    if (this.params.heuristicDebrisResistance === true) {
      const model = this.heuristicResistance;
      const budget = confinementBudget;
      this.heuristicTorque = boundedBrake(omegaBefore, this.motorTorque, this.params.timestepS, this.rotorInertiaAxis, budget);
      if (this.heuristicTorque !== 0) {
        this.rotorBody.addTorque(
          { x: this.axis[0] * this.heuristicTorque, y: this.axis[1] * this.heuristicTorque, z: this.axis[2] * this.heuristicTorque },
          true,
        );
      }
      model.recordApplied(this.heuristicTorque);
    }
    lap("command");
    if (this.hybrid) {
      const drumOmega = this.rotorBody.angvel();
      this.hybrid.capture(this.hybridParticles(), this.actualAngle, [drumOmega.x, drumOmega.y, drumOmega.z]);
      lap("jamCapture");
    }
    const rapierStarted = performance.now();
    this.world.step(this.eventQueue);
    this.rapierStepTimeMs += performance.now() - rapierStarted;
    if (prof) lapStarted = rapierStarted;
    lap("worldStep");
    this.timeS += this.params.timestepS;
    this.stepCount++;
    this.readAngle();
    if (this.hybrid) {
      this.hybridStep = this.hybrid.resolve(
        this.hybridParticles(),
        this.rotorBody,
        this.actualAngle,
        this.timeS,
        this.commandedAngle,
        this.phase === "rotating",
      );
      // Hybrid may roll the drum back. Keep the unwrapped shaft angle; twistAngle()
      // only reports (-pi, pi] and would reset the turn count past 180°.
      this.readAngle();
      lap("jamResolve");
    }
    const av = this.rotorBody.angvel();
    const omegaAfter = dot([av.x, av.y, av.z], this.axis);
    // Axial angular impulse balance: I (omega_after - omega_before) = (motor torque + contact torque) dt.
    // The revolute joint applies no torque about its free axis.
    const contactTorque = (this.rotorInertiaAxis * (omegaAfter - omegaBefore)) / this.params.timestepS - this.motorTorque;
    // Resistance opposing the commanded direction is positive.
    // With the heuristic brake applied, this residual includes that brake, so it is the total resistance.
    this.contactResistanceTorque = -this.params.rotationDirection * contactTorque;
    this.rapierResidualResistanceTorque = -this.params.rotationDirection * (contactTorque - this.heuristicTorque);
    this.heuristicResistanceModel?.recordResidual(contactTorque - this.heuristicTorque);
    if (rotatingAtStepStart && this.rotationStartS !== null) {
      const dt = this.params.timestepS;
      const resistance = this.contactResistanceTorque;
      this.resistanceMetricSteps++;
      this.resistanceMetricDurationS += dt;
      this.resistanceMetricSumNm += resistance;
      this.resistanceMetricValuesNm.push(resistance);
      // Angle change along the commanded direction. Positive resistance during forward motion adds positive work.
      const angleChange = this.params.rotationDirection * (this.actualAngle - angleBeforeStep);
      this.resistingWorkJ += resistance * angleChange;
      const thresholdNm = this.resistanceThresholdNm;
      if (resistance > thresholdNm) this.timeAboveResistanceThresholdS += dt;
      this.confinedFragmentExposureFragmentS += this.heuristicResistance.eligibleFragments * dt;
    }
    this.previousOmega = omegaAfter;
    this.checkCrossings();
    lap("crossings");
    this.checkStall();
    lap("stall");
    this.collectContactLoads();
    lap("contactLoads");
    if (this.timeS + 1e-12 >= this.nextTorqueSample) {
      this.sampleTorque();
      this.nextTorqueSample += 1 / this.params.torqueSampleHz;
    }
    lap("torqueSample");
    if (this.params.recordReplay && this.timeS + 1e-12 >= this.nextReplaySample) {
      this.recordReplayFrame();
      this.nextReplaySample += 1 / this.params.replaySampleHz;
    }
    lap("replay");
    if (this.phase === "rotating" && this.commandHold && this.rotationFinished()) {
      this.phase = "finished";
      for (const event of this.stallEvents) if (event.endS === null) event.endS = this.timeS;
    }
    this.engineering.afterStep();
    if (prof) prof.endStep(performance.now() - stepStarted);
  }

  /** Singulation and debris-outcome measurements. Created on first use; reads poses only. */
  get engineering(): EngineeringMetrics {
    if (!this.engineeringMetrics) this.engineeringMetrics = new EngineeringMetrics(this);
    return this.engineeringMetrics;
  }

  /** Optional confinement-based debris resistance estimate. */
  get resistanceThresholdNm(): number {
    const value = this.params.resistanceThresholdMicroNm;
    return (value === undefined || !Number.isFinite(value) ? 100 : Math.max(0, value)) / 1e6;
  }

  private resetResistanceMetrics() {
    this.resistanceMetricSteps = 0;
    this.resistanceMetricDurationS = 0;
    this.resistanceMetricSumNm = 0;
    this.resistanceMetricValuesNm = [];
    this.resistingWorkJ = 0;
    this.timeAboveResistanceThresholdS = 0;
    this.confinedFragmentExposureFragmentS = 0;
  }

  /** Resistance statistics over rotation, using every physics step. Resistance is the total inferred resistance. */
  resistanceMetrics() {
    const sorted = [...this.resistanceMetricValuesNm].sort((a, b) => a - b);
    let percentile95: number | null = null;
    if (sorted.length > 0) {
      const position = 0.95 * (sorted.length - 1);
      const lower = Math.floor(position);
      const upper = Math.ceil(position);
      percentile95 = sorted[lower] + (sorted[upper] - sorted[lower]) * (position - lower);
    }
    const initialDebrisCount = this.particles.filter((particle) => particle.info.kind === "debris").length;
    const normalizedExposure =
      initialDebrisCount > 0 && this.resistanceMetricDurationS > 0
        ? this.confinedFragmentExposureFragmentS / (initialDebrisCount * this.resistanceMetricDurationS)
        : null;
    return {
      interval: "rotation",
      steps: this.resistanceMetricSteps,
      durationS: this.resistanceMetricDurationS,
      meanResistanceNm: this.resistanceMetricSteps > 0 ? this.resistanceMetricSumNm / this.resistanceMetricSteps : null,
      percentile95ResistanceNm: percentile95,
      resistingWorkJ: this.resistingWorkJ,
      resistingWorkDefinition: "W = integral of total inferred resistance torque with respect to drum angle along the commanded direction, in joules.",
      resistanceThresholdMicroNm: this.resistanceThresholdNm * 1e6,
      timeAboveResistanceThresholdS: this.timeAboveResistanceThresholdS,
      confinedFragmentExposureFragmentS: this.confinedFragmentExposureFragmentS,
      confinedFragmentExposureDefinition: "Integral of the number of eligible confined fragments over rotation time, in fragment-seconds.",
      initialDebrisCount,
      normalizedConfinedFragmentExposure: normalizedExposure,
      normalizedConfinedFragmentExposureDefinition:
        "Confined-fragment exposure divided by the initial debris count and the rotation duration. It is the average fraction of the initial debris that was eligible as confined during rotation.",
      validation: "Unvalidated. Inferred from the rotor angular-impulse balance.",
    };
  }

  get heuristicResistance(): HeuristicResistance {
    if (!this.heuristicResistanceModel) this.heuristicResistanceModel = new HeuristicResistance(this, this.engineering);
    return this.heuristicResistanceModel;
  }

  get rotorInertia(): number {
    return this.rotorInertiaAxis;
  }

  private rotationFinished(): boolean {
    const p = this.params;
    const indexAngle = (p.indexAngleDeg * Math.PI) / 180;
    const duration = this.cyclesToRun * (indexAngle / this.commandedSpeed + p.pauseBetweenIndexesS);
    const elapsed = this.timeS - (this.rotationStartS ?? this.timeS);
    // Continue briefly after the command reaches its end so released pellets can cross the outlet.
    return elapsed >= duration + 0.5;
  }

  private sampleTorque() {
    let penetration = 0;
    let maxImpulse = 0;
    const measurePenetration = this.timeS + 1e-12 >= this.nextPenetrationSample;
    if (measurePenetration) this.nextPenetrationSample = this.timeS + 0.05;
    if (measurePenetration) for (const collider of this.rotorColliders) {
      this.world.contactPairsWith(collider, (other) => {
        this.world.contactPair(collider, other, (manifold) => {
          const n = manifold.numSolverContacts();
          for (let i = 0; i < n; i++) {
            const d = manifold.solverContactDist(i);
            if (d < 0) penetration = Math.max(penetration, -d);
          }
          for (let i = 0; i < manifold.numContacts(); i++) {
            maxImpulse = Math.max(maxImpulse, Math.abs(manifold.contactImpulse(i)));
            const d = manifold.contactDist(i);
            if (d < 0) penetration = Math.max(penetration, -d);
          }
        });
      });
    }
    if (measurePenetration) for (const particle of this.particles) {
      if (particle.disabled) continue;
      for (const particleCollider of particle.colliders) this.world.contactPairsWith(particleCollider, (other) => {
        this.world.contactPair(particleCollider, other, (manifold) => {
          for (let i = 0; i < manifold.numContacts(); i++) {
            const d = manifold.contactDist(i);
            if (d < 0) penetration = Math.max(penetration, -d);
          }
        });
      });
    }
    this.maxPenetrationM = Math.max(this.maxPenetrationM, penetration);
    const av = this.rotorBody.angvel();
    this.torqueSamples.push({
      timeS: this.timeS,
      rotorAngleDeg: (this.actualAngle * 180) / Math.PI,
      commandedAngleDeg: (this.commandedAngle * 180) / Math.PI,
      angularVelocityRadS: dot([av.x, av.y, av.z], this.axis),
      motorTorqueNm: this.motorTorque,
      contactResistanceTorqueNm: this.contactResistanceTorque,
      confinedFragments: this.heuristicResistance.eligibleFragments,
      invalidConfinementCandidates: this.heuristicResistance.invalidCandidates,
      ...(this.params.heuristicDebrisResistance === true
        ? {
            heuristicResistanceNm: -this.params.rotationDirection * this.heuristicTorque,
            heuristicBudgetNm: this.heuristicResistance.budgetNm,
            rapierResidualResistanceNm: this.rapierResidualResistanceTorque,
          }
        : {}),
      maxPenetrationMm: penetration * 1000,
      maxContactImpulseNs: maxImpulse,
    });
  }

  /**
   * Cross-check contact-force events against the contact manifolds of the same collider pair.
   * Contact-force events report the force the solver applied. Manifold impulses are read separately.
   */
  private recordForceCrossCheck(
    event: RAPIER.TempContactForceEvent,
    c1: RAPIER.Collider,
    c2: RAPIER.Collider,
    kind1: string | undefined,
    kind2: string | undefined,
    force: number,
  ) {
    const kinds = [kind1, kind2];
    let category: ForceCrossCheckCategory | null = null;
    if (kinds.includes("rotor") && kinds.includes("housing")) category = "drumHopper";
    else if (kinds.includes("rotor") && (kinds.includes("pellet") || kinds.includes("debris"))) category = "drumParticle";
    else if (kinds.includes("housing") && (kinds.includes("pellet") || kinds.includes("debris"))) category = "hopperParticle";
    else if (kinds.includes("rotor") && kinds.includes("blocker")) category = "drumBlocker";
    else if ((kind1 === "pellet" || kind1 === "debris") && (kind2 === "pellet" || kind2 === "debris")) category = "particleParticle";
    if (!category) return;

    const entry = this.forceCrossCheck[category];
    entry.events++;
    if (force > 0) entry.eventsWithForce++;
    entry.peakEventForceN = Math.max(entry.peakEventForceN, force);
    entry.eventImpulseNs += force * this.params.timestepS;
    const vector = event.totalForce();
    entry.peakEventVectorForceN = Math.max(entry.peakEventVectorForceN, Math.hypot(vector.x, vector.y, vector.z));

    let manifoldImpulse = 0;
    let solverContacts = 0;
    let geometricContacts = 0;
    this.world.contactPair(c1, c2, (manifold) => {
      solverContacts += manifold.numSolverContacts();
      geometricContacts += manifold.numContacts();
      for (let i = 0; i < manifold.numContacts(); i++) {
        manifoldImpulse = Math.max(
          manifoldImpulse,
          Math.abs(manifold.contactImpulse(i)),
          Math.hypot(manifold.contactTangentImpulseX(i), manifold.contactTangentImpulseY(i)),
        );
      }
    });
    entry.peakManifoldImpulseNs = Math.max(entry.peakManifoldImpulseNs, manifoldImpulse);
    entry.manifoldImpulseNs += manifoldImpulse;
    entry.solverContacts += solverContacts;
    entry.geometricContacts += geometricContacts;
    if (force > 0 && manifoldImpulse === 0) entry.eventsWithForceAndZeroManifoldImpulse++;
    if (force > 0 && solverContacts === 0) entry.eventsWithForceAndNoSolverContacts++;
  }

  forceCrossCheckReport() {
    const report: Record<string, unknown> = {};
    for (const [category, entry] of Object.entries(this.forceCrossCheck)) {
      report[category] = {
        ...entry,
        agreement:
          entry.eventsWithForce === 0
            ? "no contact-force events with nonzero force"
            : entry.eventsWithForceAndZeroManifoldImpulse === 0
              ? "manifold impulses accompany the contact-force events"
              : `${entry.eventsWithForceAndZeroManifoldImpulse} of ${entry.eventsWithForce} contact-force events with nonzero force had zero manifold impulse`,
      };
    }
    return report;
  }

  private collectContactLoads() {
    const hz = this.params.contactLoadSampleHz;
    const stride = hz && hz > 0 ? Math.max(1, Math.round(1 / (hz * this.params.timestepS))) : 1;
    if (this.stepCount % stride !== 0) {
      this.eventQueue.clear();
      return;
    }
    const rotation = this.rotorBody.rotation();
    const translation = this.rotorBody.translation();
    const inverse: Quat = [-rotation.x, -rotation.y, -rotation.z, rotation.w];
    const dispensing = this.phase === "rotating";
    const contacts: ResistanceContact[] = [];
    const particleLinks = new Map<number, Set<number>>();
    const drumParticles = new Set<number>();
    const hopperParticles = new Set<number>();
    const direction = this.params.rotationDirection;
    // A sampled step stands for `stride` steps of accumulated resistance.
    const dt = this.params.timestepS * stride;

    const link = (a: number, b: number) => {
      if (a === b) return;
      if (!particleLinks.has(a)) particleLinks.set(a, new Set());
      if (!particleLinks.has(b)) particleLinks.set(b, new Set());
      particleLinks.get(a)!.add(b);
      particleLinks.get(b)!.add(a);
    };

    const prof = this.profiler;
    prof?.count("sampledSteps");
    this.eventQueue.drainContactForceEvents((event) => {
      prof?.count("forceEvents");
      const force = event.totalForceMagnitude();
      const c1 = this.world.getCollider(event.collider1());
      const c2 = this.world.getCollider(event.collider2());
      const kind1 = this.colliderKind.get(c1.handle);
      const kind2 = this.colliderKind.get(c2.handle);
      if (this.params.forceCrossCheck !== false) this.recordForceCrossCheck(event, c1, c2, kind1, kind2, force);
      const rotorInvolved = kind1 === "rotor" || kind2 === "rotor";
      if (rotorInvolved && force >= this.params.contactLoadThresholdN) {
        prof?.count("manifoldQueries");
        this.world.contactPair(c1, c2, (manifold) => {
          for (let i = 0; i < manifold.numSolverContacts(); i++) {
            const point = manifold.solverContactPoint(i);
            if (!point) continue;
            if (this.contactLoads.length < 2000) {
              this.contactLoads.push({ x: point.x, y: point.y, z: point.z, impulseNs: force * dt });
            }
          }
        });
      }
      if (!dispensing) return;

      const particle1 = kind1 === "pellet" || kind1 === "debris";
      const particle2 = kind2 === "pellet" || kind2 === "debris";
      if (particle1 && particle2) {
        const a = this.pelletColliderOwner.get(c1.handle);
        const b = this.pelletColliderOwner.get(c2.handle);
        if (a === undefined || b === undefined || a === b) return;
        let touching = false;
        prof?.count("manifoldQueries");
        this.world.contactPair(c1, c2, (manifold) => {
          for (let i = 0; i < manifold.numContacts(); i++) {
            if (manifold.contactDist(i) <= 0) touching = true;
          }
        });
        if (touching) link(a, b);
        return;
      }
      if (!particle1 && !particle2) return;
      const particleFirst = particle1;
      const particleCollider = particleFirst ? c1 : c2;
      const otherKind = particleFirst ? kind2 : kind1;
      if (otherKind !== "rotor" && otherKind !== "housing") return;
      const surface: "drum" | "hopper" = otherKind === "rotor" ? "drum" : "hopper";
      const particleIndex = this.pelletColliderOwner.get(particleCollider.handle);
      if (particleIndex === undefined) return;
      const particleKind = this.particles[particleIndex]?.info.kind ?? "pellet";

      // Rapier's contact-force vector is the force applied to the second collider.
      const forceVector = event.totalForce();
      const forceOnOther = particleFirst
        ? [forceVector.x, forceVector.y, forceVector.z]
        : [-forceVector.x, -forceVector.y, -forceVector.z];
      const points: { x: number; y: number; z: number }[] = [];
      prof?.count("manifoldQueries");
      this.world.contactPair(c1, c2, (manifold, flipped) => {
        const localToFirst = particleFirst !== flipped;
        for (let i = 0; i < manifold.numContacts(); i++) {
          if (manifold.contactDist(i) > 0) continue;
          const local = localToFirst ? manifold.localContactPoint1(i) : manifold.localContactPoint2(i);
          if (!local) continue;
          const owner = localToFirst ? c1 : c2;
          const q = owner.rotation();
          const t = owner.translation();
          const rotated = rotateByQuat([q.x, q.y, q.z, q.w], [local.x, local.y, local.z]);
          points.push({ x: rotated[0] + t.x, y: rotated[1] + t.y, z: rotated[2] + t.z });
        }
      });
      if (!points.length) return;
      if (surface === "drum") drumParticles.add(particleIndex);
      else hopperParticles.add(particleIndex);

      const forceMagnitude = Math.hypot(forceVector.x, forceVector.y, forceVector.z);
      const share = 1 / points.length;
      for (const point of points) {
        let resistance = 0;
        if (surface === "drum") {
          const lever: Vec3 = [point.x - this.pivot[0], point.y - this.pivot[1], point.z - this.pivot[2]];
          const torque = cross(lever, [forceOnOther[0] * share, forceOnOther[1] * share, forceOnOther[2] * share]);
          const axial = dot(torque, this.axis);
          resistance = Math.max(0, -direction * axial) * dt;
        }
        let x = point.x;
        let y = point.y;
        let z = point.z;
        if (surface === "drum") {
          const local = rotateByQuat(inverse, [x - translation.x, y - translation.y, z - translation.z]);
          x = local[0];
          y = local[1];
          z = local[2];
        }
        contacts.push({
          particle: particleIndex,
          kind: particleKind,
          surface,
          x,
          y,
          z,
          resistance,
          force: forceMagnitude * share,
        });
      }
    });

    if (!dispensing) {
      this.updateStallResistance(new Map());
      return;
    }

    // Load paths: groups of touching particles that reach both the drum and the hopper.
    const componentOf = new Map<number, number>();
    const components: { drum: boolean; hopper: boolean }[] = [];
    const seeds = new Set<number>([...drumParticles, ...hopperParticles, ...particleLinks.keys()]);
    for (const seed of seeds) {
      if (componentOf.has(seed)) continue;
      const id = components.length;
      const component = { drum: false, hopper: false };
      components.push(component);
      const stack = [seed];
      componentOf.set(seed, id);
      while (stack.length) {
        const current = stack.pop()!;
        if (drumParticles.has(current)) component.drum = true;
        if (hopperParticles.has(current)) component.hopper = true;
        for (const next of particleLinks.get(current) ?? []) {
          if (componentOf.has(next)) continue;
          componentOf.set(next, id);
          stack.push(next);
        }
      }
    }

    const stepBins = new Map<string, ResistanceBin>();
    for (const contact of contacts) {
      if (contact.surface !== "drum" || !(contact.resistance > 0)) continue;
      this.addResistance(stepBins, contact, contact.resistance);
    }

    const bridgedDrumResistance = new Map<number, number>();
    const hopperForce = new Map<number, number>();
    for (const contact of contacts) {
      const component = componentOf.get(contact.particle);
      if (component === undefined) continue;
      const group = components[component];
      if (!group.drum || !group.hopper) continue;
      if (contact.surface === "drum") {
        bridgedDrumResistance.set(component, (bridgedDrumResistance.get(component) ?? 0) + contact.resistance);
      } else {
        hopperForce.set(component, (hopperForce.get(component) ?? 0) + contact.force);
      }
    }
    for (const contact of contacts) {
      if (contact.surface !== "hopper") continue;
      const component = componentOf.get(contact.particle);
      if (component === undefined) continue;
      const resistance = bridgedDrumResistance.get(component) ?? 0;
      const totalForce = hopperForce.get(component) ?? 0;
      if (!(resistance > 0) || !(totalForce > 0)) continue;
      this.addResistance(stepBins, contact, resistance * (contact.force / totalForce));
    }

    for (const [key, bin] of stepBins) this.mergeResistance(this.frictionBins, key, bin);
    this.updateStallResistance(stepBins);
  }

  private addResistance(bins: Map<string, ResistanceBin>, contact: ResistanceContact, value: number) {
    if (!(value > 0)) return;
    const ix = Math.floor(contact.x / this.frictionBinM);
    const iy = Math.floor(contact.y / this.frictionBinM);
    const iz = Math.floor(contact.z / this.frictionBinM);
    const key = `${contact.surface}:${ix}:${iy}:${iz}`;
    let bin = bins.get(key);
    if (!bin) {
      bin = { surface: contact.surface, x: 0, y: 0, z: 0, weight: 0, pellet: 0, debris: 0 };
      bins.set(key, bin);
    }
    bin.x += contact.x * value;
    bin.y += contact.y * value;
    bin.z += contact.z * value;
    bin.weight += value;
    if (contact.kind === "debris") bin.debris += value;
    else bin.pellet += value;
  }

  private mergeResistance(target: Map<string, ResistanceBin>, key: string, source: ResistanceBin) {
    let bin = target.get(key);
    if (!bin) {
      bin = { surface: source.surface, x: 0, y: 0, z: 0, weight: 0, pellet: 0, debris: 0 };
      target.set(key, bin);
    }
    bin.x += source.x;
    bin.y += source.y;
    bin.z += source.z;
    bin.weight += source.weight;
    bin.pellet += source.pellet;
    bin.debris += source.debris;
  }

  private updateStallResistance(stepBins: Map<string, ResistanceBin>) {
    const candidate = this.phase === "rotating" && this.stallSince !== null;
    if (!candidate) {
      this.pendingStallBins.clear();
      this.stallCandidateActive = false;
      return;
    }
    if (!this.stallCandidateActive) {
      this.pendingStallBins.clear();
      this.stallCandidateActive = true;
    }
    if (this.lagging) {
      for (const [key, bin] of this.pendingStallBins) this.mergeResistance(this.stallResistanceBins, key, bin);
      this.pendingStallBins.clear();
      for (const [key, bin] of stepBins) this.mergeResistance(this.stallResistanceBins, key, bin);
    } else {
      for (const [key, bin] of stepBins) this.mergeResistance(this.pendingStallBins, key, bin);
    }
  }

  frictionHeatmap() {
    const convert = (bins: Map<string, ResistanceBin>) => {
      const out: { surface: "drum" | "hopper"; x: number; y: number; z: number; pellet: number; debris: number }[] = [];
      for (const bin of bins.values()) {
        if (!(bin.weight > 0)) continue;
        out.push({
          surface: bin.surface,
          x: bin.x / bin.weight,
          y: bin.y / bin.weight,
          z: bin.z / bin.weight,
          pellet: bin.pellet,
          debris: bin.debris,
        });
      }
      return out;
    };
    return { dispensing: convert(this.frictionBins), stall: convert(this.stallResistanceBins) };
  }

  private outletAxis(outlet = this.params.outlets[0]): 0 | 1 | 2 {
    if (outlet?.planeAxis === "y") return 1;
    if (outlet?.planeAxis === "z") return 2;
    return 0;
  }

  private outletPlane(): number {
    const outlet = this.params.outlets[0];
    return (outlet?.planePositionMm ?? outlet?.planeXmm ?? -10) / 1000;
  }

  private outletCoordinate(position: { x: number; y: number; z: number }): number {
    const axis = this.outletAxis();
    return axis === 1 ? position.y : axis === 2 ? position.z : position.x;
  }

  private classifyOutlet(xMm: number, yMm: number, zMm: number): string {
    for (const outlet of this.params.outlets) {
      const axis = this.outletAxis(outlet);
      let first: number;
      let second: number;
      let firstRange: [number, number];
      let secondRange: [number, number];
      if (axis === 1) {
        first = xMm;
        second = zMm;
        firstRange = outlet.xRangeMm ?? outlet.yRangeMm;
        secondRange = outlet.zRangeMm;
      } else if (axis === 2) {
        first = xMm;
        second = yMm;
        firstRange = outlet.xRangeMm ?? outlet.zRangeMm;
        secondRange = outlet.yRangeMm;
      } else {
        first = yMm;
        second = zMm;
        firstRange = outlet.yRangeMm;
        secondRange = outlet.zRangeMm;
      }
      if (first >= firstRange[0] && first <= firstRange[1] && second >= secondRange[0] && second <= secondRange[1]) return outlet.name;
    }
    return "outside_outlet_openings";
  }

  private cycleAt(timeS: number): number {
    if (this.rotationStartS === null || timeS < this.rotationStartS) return 0;
    const p = this.params;
    const cycleDuration = ((p.indexAngleDeg * Math.PI) / 180) / this.commandedSpeed + p.pauseBetweenIndexesS;
    return Math.min(this.cyclesToRun, Math.floor((timeS - this.rotationStartS) / cycleDuration) + 1);
  }

  private checkCrossings() {
    const plane = this.outletPlane();
    const exitDirection = this.params.outlets[0]?.exitDirection ?? -1;
    for (const particle of this.particles) {
      if (particle.disabled) continue;
      const pos = particle.body.translation();
      const coordinate = this.outletCoordinate(pos);
      const crossed = exitDirection < 0
        ? particle.previousX >= plane && coordinate < plane
        : particle.previousX <= plane && coordinate > plane;
      if (!particle.counted && crossed) {
        particle.counted = true;
        const fraction = (particle.previousX - plane) / Math.max(1e-15, particle.previousX - coordinate);
        const previous = particle.body.translation();
        void previous;
        const yMm = pos.y * 1000;
        const zMm = pos.z * 1000;
        void fraction;
        this.crossings.push({
          id: particle.info.id,
          kind: particle.info.kind,
          timeS: this.timeS,
          timeSinceRotationS: this.rotationStartS === null ? 0 : this.timeS - this.rotationStartS,
          rotorAngleDeg: (this.actualAngle * 180) / Math.PI,
          commandedAngleDeg: (this.commandedAngle * 180) / Math.PI,
          cycle: this.cycleAt(this.timeS),
          outlet: this.classifyOutlet(pos.x * 1000, yMm, zMm),
          yMm,
          zMm,
          massKg: particle.info.massKg,
        });
      }
      particle.previousX = coordinate;
      // Particles that have travelled far beyond the dispenser no longer interact with it.
      if (pos.x < -0.25 || pos.x > 0.3 || Math.abs(pos.y) > 0.3 || Math.abs(pos.z) > 0.3) {
        particle.body.setEnabled(false);
        particle.disabled = true;
      }
    }
  }

  private checkStall() {
    if (this.phase !== "rotating") return;
    const lagDeg = Math.abs(this.commandedAngle - this.actualAngle) * (180 / Math.PI);
    const av = this.rotorBody.angvel();
    const speed = Math.abs(dot([av.x, av.y, av.z], this.axis));
    const lagging = lagDeg > this.params.stallAngleLagDeg && speed < 0.25 * this.commandedSpeed;
    if (lagging) {
      if (this.stallSince === null) this.stallSince = this.timeS;
      if (!this.lagging && this.timeS - this.stallSince >= this.params.stallDurationS) {
        this.lagging = true;
        this.stallEvents.push({
          startS: this.stallSince,
          endS: null,
          commandedAngleDeg: (this.commandedAngle * 180) / Math.PI,
          actualAngleDeg: (this.actualAngle * 180) / Math.PI,
          cycle: this.cycleAt(this.timeS),
        });
      }
    } else {
      if (this.lagging) {
        const event = this.stallEvents[this.stallEvents.length - 1];
        if (event && event.endS === null) event.endS = this.timeS;
      }
      this.lagging = false;
      this.stallSince = null;
    }
  }

  recordReplayFrame(force = false) {
    if (!this.params.recordReplay && !force) return;
    const data = new Float32Array(this.particles.length * 7);
    this.particles.forEach((particle, i) => {
      const t = particle.body.translation();
      const r = particle.body.rotation();
      data.set([t.x, t.y, t.z, r.x, r.y, r.z, r.w], i * 7);
    });
    const q = this.rotorBody.rotation();
    this.replay.push({ timeS: this.timeS, rotorRotation: [q.x, q.y, q.z, q.w], particles: data });
  }

  startSettling() {
    this.phase = "settling";
  }

  saveSettledState() {
    this.settledSnapshot = this.world.takeSnapshot();
    this.settledParticleState = this.particles.map((particle) => {
      const t = particle.body.translation();
      const r = particle.body.rotation();
      return { position: [t.x, t.y, t.z], rotation: [r.x, r.y, r.z, r.w] };
    });
    this.settledAngle = this.actualAngle;
    this.phase = "settled";
  }

  restoreSettledState(): boolean {
    if (!this.settledParticleState) return false;
    this.settledParticleState.forEach((state, i) => {
      const particle = this.particles[i];
      if (!particle) return;
      particle.body.setEnabled(true);
      particle.disabled = false;
      particle.body.setTranslation({ x: state.position[0], y: state.position[1], z: state.position[2] }, true);
      particle.body.setRotation({ x: state.rotation[0], y: state.rotation[1], z: state.rotation[2], w: state.rotation[3] }, true);
      particle.body.setLinvel({ x: 0, y: 0, z: 0 }, true);
      particle.body.setAngvel({ x: 0, y: 0, z: 0 }, true);
      particle.previousX = this.outletCoordinate({ x: state.position[0], y: state.position[1], z: state.position[2] });
      particle.counted = false;
    });
    this.rotorBody.setRotation({ x: 0, y: 0, z: 0, w: 1 }, true);
    this.rotorBody.setAngvel({ x: 0, y: 0, z: 0 }, true);
    this.actualAngle = 0;
    this.previousTwist = 0;
    this.commandedAngle = 0;
    void this.settledAngle;
    this.crossings = [];
    this.engineeringMetrics?.reset();
    this.heuristicResistanceModel?.reset();
    this.heuristicTorque = 0;
    this.resetResistanceMetrics();
    this.torqueSamples = [];
    this.replay = [];
    this.stallEvents = [];
    this.contactLoads = [];
    this.forceCrossCheck = createForceCrossCheck();
    this.frictionBins.clear();
    this.stallResistanceBins.clear();
    this.pendingStallBins.clear();
    this.stallCandidateActive = false;
    this.timeS = 0;
    this.stepCount = 0;
    this.rotationStartS = null;
    this.commandHold = false;
    this.drivenCommand = null;
    this.phase = "settled";
    this.nextReplaySample = 0;
    this.nextTorqueSample = 0;
    this.recordReplayFrame(true);
    return true;
  }

  startRotation(cycles: number, angleLimitDeg?: number) {
    this.drivenCommand = null;
    this.cyclesToRun = cycles;
    this.commandTargetLimit = angleLimitDeg === undefined ? null : (angleLimitDeg * Math.PI) / 180;
    this.rotationStartS = this.timeS;
    this.commandHold = false;
    this.phase = "rotating";
  }

  /**
   * Drive the existing motor controller toward a commanded angle and speed.
   * Diagnostic controls use this so they step through the same controller as the browser.
   */
  driveCommand(angleRad: number, velocityRadS: number) {
    this.drivenCommand = { angle: angleRad, velocity: velocityRadS };
    this.commandHold = false;
    if (this.rotationStartS === null) this.rotationStartS = this.timeS;
    this.phase = "rotating";
  }

  obstructionReport() {
    const hybrid = this.hybridStep;
    const geometricObstruction = hybrid?.obstruction === true;
    const numericalFailure = (hybrid?.unresolved ?? 0) > 0;
    const av = this.rotorBody.angvel();
    const speed = Math.abs(dot([av.x, av.y, av.z], this.axis));
    const lagDeg = Math.abs(this.commandedAngle - this.actualAngle) * (180 / Math.PI);
    const atTorqueLimit = Math.abs(this.motorTorque) >= Math.max(0, this.params.torqueLimitNm) - 1e-12;
    const slow = speed < 0.25 * this.commandedSpeed;
    // Torque-limited stall is reported from the motor limit and rotor speed.
    // It does not wait for the 15° lag threshold, and it is not used when the
    // hybrid solver has already identified a geometric obstruction.
    const torqueLimitedStall =
      this.phase === "rotating" &&
      atTorqueLimit &&
      slow &&
      lagDeg > 0.05 &&
      !geometricObstruction;
    const motorLagStall = this.stallEvents.some((event) => event.endS === null) || this.lagging;
    return {
      geometricObstruction,
      numericalFailure,
      torqueLimitedStall,
      motorStall: motorLagStall || torqueLimitedStall,
      motorLagStall,
      motorStallEvents: this.stallEvents.length,
      unresolvedContacts: hybrid?.unresolved ?? 0,
      reactionTorqueNm: this.hybrid?.localReactionTorqueNm ?? 0,
      reactionTorquePeakNm: this.hybrid?.localReactionTorquePeakNm ?? 0,
      drumConstrained: hybrid?.drumConstrained === true,
    };
  }

  kineticEnergy(): number {
    let energy = 0;
    for (const particle of this.particles) {
      if (particle.disabled) continue;
      const v = particle.body.linvel();
      const w = particle.body.angvel();
      energy += 0.5 * particle.info.massKg * (v.x * v.x + v.y * v.y + v.z * v.z);
      energy += 0.5 * particle.info.massKg * 1e-6 * (w.x * w.x + w.y * w.y + w.z * w.z);
    }
    return energy;
  }

  maxParticleSpeed(): number {
    let max = 0;
    for (const particle of this.particles) {
      if (particle.disabled) continue;
      const v = particle.body.linvel();
      max = Math.max(max, Math.hypot(v.x, v.y, v.z));
    }
    return max;
  }

  snapshot() {
    const data = new Float32Array(this.particles.length * 7);
    this.particles.forEach((particle, i) => {
      const t = particle.body.translation();
      const r = particle.body.rotation();
      data.set([t.x, t.y, t.z, r.x, r.y, r.z, r.w], i * 7);
    });
    const q = this.rotorBody.rotation();
    const av = this.rotorBody.angvel();
    return {
      timeS: this.timeS,
      rotationStartS: this.rotationStartS,
      phase: this.phase,
      rotorRotation: [q.x, q.y, q.z, q.w] as Quat,
      particles: data,
      actualAngleDeg: (this.actualAngle * 180) / Math.PI,
      commandedAngleDeg: (this.commandedAngle * 180) / Math.PI,
      angularVelocityRadS: dot([av.x, av.y, av.z], this.axis),
      motorTorqueNm: this.motorTorque,
      contactResistanceTorqueNm: this.contactResistanceTorque,
      heuristicResistance: this.params.heuristicDebrisResistance === true ? this.heuristicResistance.state() : null,
      confinement: (() => {
        const { fragments, ...state } = this.heuristicResistance.state();
        void fragments;
        return state;
      })(),
      hopperConfiguration: this.hopperConfiguration,
      rapierResidualResistanceNm: this.rapierResidualResistanceTorque,
      resistanceMetrics: this.resistanceMetrics(),
      stepCount: this.stepCount,
      hybridEnabled: this.hybrid !== null,
      ...this.obstructionReport(),
    };
  }

  particleDescriptions() {
    return this.particles.map((particle) => ({
      id: particle.info.id,
      kind: particle.info.kind,
      massKg: particle.info.massKg,
      sizeMm: particle.info.sizeMm,
      scale: particle.info.scale,
      hull: Array.from(particle.info.hull),
      spheres: Array.from(particle.info.spheres),
    }));
  }

  cycleResults(): CycleResult[] {
    const results: CycleResult[] = [];
    const rewardNames = new Set(this.params.outlets.filter((o) => o.role === "reward").map((o) => o.name));
    const debrisNames = new Set(this.params.outlets.filter((o) => o.role === "debris").map((o) => o.name));
    const indexAngle = this.params.indexAngleDeg;
    const p = this.params;
    const cycleDuration = ((p.indexAngleDeg * Math.PI) / 180) / this.commandedSpeed + p.pauseBetweenIndexesS;
    const elapsedRotation = this.rotationStartS === null ? 0 : this.timeS - this.rotationStartS;
    const completedCycles = this.phase === "finished" ? this.cyclesToRun : Math.min(this.cyclesToRun, Math.floor(elapsedRotation / cycleDuration + 1e-9));
    for (let cycle = 1; cycle <= completedCycles; cycle++) {
      const events = this.crossings.filter((c) => c.cycle === cycle);
      const reward = events.filter((c) => c.kind === "pellet" && rewardNames.has(c.outlet));
      const samples = this.torqueSamples.filter((s) => {
        const start = (cycle - 1) * indexAngle;
        const angle = Math.abs(s.commandedAngleDeg);
        return angle >= start && angle <= cycle * indexAngle + 1e-9 && (this.rotationStartS === null || s.timeS >= this.rotationStartS);
      });
      let classification: CycleResult["classification"];
      if (reward.length === 1) classification = "single-pellet reward";
      else if (reward.length === 0) classification = "missed reward";
      else classification = "multiple pellets";
      results.push({
        cycle,
        rewardPellets: reward.length,
        rewardPelletIds: reward.map((c) => c.id),
        debrisOutletPellets: events.filter((c) => c.kind === "pellet" && debrisNames.has(c.outlet)).length,
        rewardDebris: events.filter((c) => c.kind === "debris" && rewardNames.has(c.outlet)).length,
        debrisOutletDebris: events.filter((c) => c.kind === "debris" && debrisNames.has(c.outlet)).length,
        classification,
        stalled: this.stallEvents.some((s) => s.cycle === cycle),
        peakMotorTorqueNm: Math.max(0, ...samples.map((s) => Math.abs(s.motorTorqueNm))),
        peakContactResistanceTorqueNm: Math.max(0, ...samples.map((s) => s.contactResistanceTorqueNm)),
        achievedAngleDeg: (this.actualAngle * 180) / Math.PI,
      });
    }
    return results;
  }

  massBalance() {
    const plane = this.outletPlane();
    const exitDirection = this.params.outlets[0]?.exitDirection ?? -1;
    const bounds = meshBounds(this.geometry.hopper);
    const initial = this.particles.reduce((sum, p) => sum + p.info.massKg, 0);
    const countedIds = new Set(this.crossings.map((c) => c.id));
    const counted = this.crossings.reduce((sum, c) => sum + c.massKg, 0);
    let retained = 0;
    let elsewhere = 0;
    const elsewhereIds: number[] = [];
    for (const particle of this.particles) {
      if (countedIds.has(particle.info.id)) continue;
      const pos = particle.body.translation();
      const coordinate = this.outletCoordinate(pos);
      const beyondOutlet = exitDirection < 0 ? coordinate < plane : coordinate > plane;
      const customFrame = this.outletAxis() !== 0 || Boolean(this.params.placementRegionMm);
      const outside = customFrame
        ? beyondOutlet ||
          pos.x < bounds.min[0] || pos.x > bounds.max[0] ||
          pos.y < bounds.min[1] || pos.y > bounds.max[1] ||
          pos.z < bounds.min[2] || pos.z > bounds.max[2]
        : pos.x < plane || pos.x > 0.05 || Math.abs(pos.z) > 0.031 || Math.abs(pos.y) > 0.03;
      if (outside) {
        elsewhere += particle.info.massKg;
        elsewhereIds.push(particle.info.id);
      } else retained += particle.info.massKg;
    }
    return {
      initialMassMg: initial * 1e6,
      countedMassMg: counted * 1e6,
      retainedMassMg: retained * 1e6,
      outsideWithoutCountedCrossingMg: elsewhere * 1e6,
      particlesOutsideWithoutCountedCrossing: elsewhereIds,
      balanceErrorMg: (initial - counted - retained - elsewhere) * 1e6,
      uniqueCountedParticles: countedIds.size,
      crossingRecords: this.crossings.length,
    };
  }

  outletCounts() {
    const counts: Record<string, { pellets: number; debris: number }> = {};
    for (const outlet of this.params.outlets) counts[outlet.name] = { pellets: 0, debris: 0 };
    counts.outside_outlet_openings = { pellets: 0, debris: 0 };
    for (const crossing of this.crossings) {
      const entry = counts[crossing.outlet] ?? (counts[crossing.outlet] = { pellets: 0, debris: 0 });
      if (crossing.kind === "pellet") entry.pellets++;
      else entry.debris++;
    }
    return counts;
  }

  addBlocker() {
    // A fixed obstacle placed in the path of a pocket lip, used only by the stall validation.
    const body = this.world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(0.0048, 0.0035, 0));
    this.blocker = this.world.createCollider(
      RAPIER.ColliderDesc.cuboid(0.0015, 0.0012, 0.0015).setFriction(0.8).setCollisionGroups(collisionGroups.blocker),
      body,
    );
    this.colliderKind.set(this.blocker.handle, "blocker");
  }

  bodyCounts() {
    return { bodies: this.world.bodies.len(), colliders: this.world.colliders.len(), particles: this.particles.length };
  }

  free() {
    this.world.free();
    this.eventQueue.free();
  }
}

export function orientationFromMatrix(matrix: number[][]): Quat {
  return quatFromMatrix(matrix);
}

export function momentArmTorque(point: Vec3, impulse: Vec3, pivot: Vec3, axis: Vec3): number {
  const r: Vec3 = [point[0] - pivot[0], point[1] - pivot[1], point[2] - pivot[2]];
  return dot(cross(r, impulse), axis);
}
