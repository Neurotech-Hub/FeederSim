export type Vec3 = [number, number, number];
export type Quat = [number, number, number, number];

export interface MeshData {
  /** Vertex coordinates in metres, in the assembled CAD coordinate system. */
  vertices: Float32Array;
  indices: Uint32Array;
  triangleCount: number;
  name: string;
}

export type RotorColliderMode = "trimesh" | "prism-compound" | "vhacd";
export type DriveMode = "torque-limited" | "hold";

export interface OutletDefinition {
  name: string;
  role: "reward" | "debris";
  planeXmm: number;
  yRangeMm: [number, number];
  zRangeMm: [number, number];
  /** Axis normal to the counting plane. Defaults to x. */
  planeAxis?: "x" | "y" | "z";
  /** Position of the counting plane along planeAxis, in mm. Defaults to planeXmm. */
  planePositionMm?: number;
  /** Direction of travel that counts as leaving. Defaults to -1. */
  exitDirection?: 1 | -1;
  /** Extent of the opening along X, used when the counting plane is normal to Y or Z. */
  xRangeMm?: [number, number];
}

export interface PlacementRegionMm {
  minMm: Vec3;
  maxMm: Vec3;
}

export interface SimulationParams {
  cadUnits: "mm" | "m" | "in";
  unitsConfirmed: boolean;
  rotorAxis: Vec3;
  rotorPivotMm: Vec3;
  gravityDirection: Vec3;
  gravity: number;

  pelletCount: number;
  pelletMassKg: number;
  pelletDiameterMm: number;
  pelletHeightMm: number;
  pelletFilletMm: number;
  pelletSizeVariation: number;
  pelletShape: "filleted-cylinder" | "sphere";
  pelletRingCount: number;
  /** Experimental pellet collision approximation. The default keeps the existing sphere compound. */
  pelletCollider?: "spheres-38" | "spheres-8" | "spheres-4" | "capsule";
  /**
   * Experimental. Build each pellet (or each pellet and fragment) as one compound collider of its
   * spheres instead of one collider per sphere. The spheres are unchanged, and the principal inertia
   * matches the analytic r³-weighted tensor of the spheres. It runs faster, but in Failure Mode
   * settling tests debris fragments escaped through the hopper wall, so it is not the default.
   * Defaults to "none", one collider per sphere.
   */
  compoundColliders?: "none" | "pellets" | "all";
  /**
   * Experimental hybrid jamming analysis. Disabled by default, which keeps the
   * existing Rapier-only simulation. When enabled, proposed particle movement and
   * drum rotation are checked against the mesh geometry before they are accepted.
   */
  hybridJamming?: boolean;
  /**
   * Rate at which contact-force events are read for contact loads and the resistance
   * heatmap. Each sample is weighted by the number of steps it represents. Unset reads every step.
   */
  contactLoadSampleHz?: number;
  /** Cross-check every contact-force event against its manifold. Validation only; doubles contact bookkeeping. */
  forceCrossCheck?: boolean;
  /**
   * Performance candidate. Allow pellets and debris to sleep when they stop moving.
   * Defaults to false, which keeps every particle active as in the existing configuration.
   */
  particleSleeping?: boolean;
  /**
   * Performance candidate. Generate contact-force events on particle colliders.
   * Defaults to true. When false, particle contact loads and the resistance heatmap are not recorded.
   */
  particleContactEvents?: boolean;
  /**
   * Experimental confinement-based debris resistance. Disabled by default.
   * The estimate is uncalibrated and is not a validated prediction of jamming.
   */
  heuristicDebrisResistance?: boolean;
  /** Confinement threshold for the experimental debris resistance, in micrometres. Default 25. */
  heuristicConfinementUm?: number;
  /** Effective tangential resisting force of a fully confined fragment, in newtons. Default 0.1. */
  heuristicForceN?: number;
  /** Resistance threshold used for the time spent above a resistance threshold, in µN·m. Default 100. */
  resistanceThresholdMicroNm?: number;

  debrisCount: number;
  debrisMinMm: number;
  debrisMaxMm: number;
  debrisShape: "irregular" | "sphere";

  frictionPelletPellet: number;
  frictionPelletRotor: number;
  frictionPelletHousing: number;
  frictionDebris: number;
  restitutionPelletPellet: number;
  restitutionPelletPla: number;
  restitutionPelletRotor: number;
  restitutionPelletHopper: number;
  drumMaterial: string;
  hopperMaterial: string;
  restitutionDebris: number;
  linearDamping: number;
  angularDamping: number;

  motorSpeedRpm: number;
  indexAngleDeg: number;
  rotationDirection: 1 | -1;
  torqueLimitNm: number;
  pauseBetweenIndexesS: number;
  controllerKp: number;
  controllerKd: number;
  stallAngleLagDeg: number;
  stallDurationS: number;
  indexes: number;

  timestepS: number;
  solverIterations: number;
  internalPgsIterations: number;
  lengthUnitM: number;
  normalizedAllowedLinearError: number;
  contactNaturalFrequency: number;
  /**
   * Hopper contact configuration.
   * "provisional": stationary kinematic hopper with an 8 kHz contact frequency. Default.
   * "legacy": fixed hopper with a 120 Hz contact frequency, retained for comparison.
   */
  hopperConfiguration?: "provisional" | "legacy";
  ccd: boolean;
  seed: number;

  settleTimeS: number;
  settleUntilRest: boolean;
  rotorCollider: RotorColliderMode;
  closeAxialEnds: boolean;
  rotorDensity: number;
  replaySampleHz: number;
  recordReplay: boolean;
  torqueSampleHz: number;
  contactLoadThresholdN: number;
  outlets: OutletDefinition[];
  /** Initial particle placement box, in mm. Omitted regions use the reservoir on the +X side. */
  placementRegionMm?: {
    normal: PlacementRegionMm;
    wide: PlacementRegionMm;
  } | null;
}

export interface ParticleInfo {
  id: number;
  kind: "pellet" | "debris";
  massKg: number;
  sizeMm: number;
  scale: number;
  /** Convex hull points in the particle's local frame, metres. Used for display of the target surface. */
  hull: Float32Array;
  /** Collision spheres in the particle frame: x, y, z, radius, repeated. */
  spheres: Float32Array;
  /** Fixed or locked particles are never repositioned by the hybrid solver. */
  locked?: boolean;
  /** Local axis of the cylinder, used for rendering. */
}

export interface Crossing {
  id: number;
  kind: "pellet" | "debris";
  timeS: number;
  timeSinceRotationS: number;
  rotorAngleDeg: number;
  commandedAngleDeg: number;
  cycle: number;
  outlet: string;
  yMm: number;
  zMm: number;
  massKg: number;
}

export interface TorqueSample {
  timeS: number;
  rotorAngleDeg: number;
  commandedAngleDeg: number;
  angularVelocityRadS: number;
  motorTorqueNm: number;
  contactResistanceTorqueNm: number;
  maxPenetrationMm: number;
  maxContactImpulseNs: number;
  /** Present when the experimental debris resistance is enabled. */
  heuristicResistanceNm?: number;
  heuristicBudgetNm?: number;
  rapierResidualResistanceNm?: number;
  confinedFragments?: number;
  invalidConfinementCandidates?: number;
}

export interface CycleResult {
  cycle: number;
  rewardPellets: number;
  rewardPelletIds: number[];
  debrisOutletPellets: number;
  rewardDebris: number;
  debrisOutletDebris: number;
  classification: "single-pellet reward" | "missed reward" | "multiple pellets";
  stalled: boolean;
  peakMotorTorqueNm: number;
  peakContactResistanceTorqueNm: number;
  achievedAngleDeg: number;
}

export interface ReplayFrame {
  timeS: number;
  rotorRotation: Quat;
  /** x, y, z, qx, qy, qz, qw for each particle, in particle order. */
  particles: Float32Array;
}

export interface ContactLoadPoint {
  x: number;
  y: number;
  z: number;
  impulseNs: number;
}
